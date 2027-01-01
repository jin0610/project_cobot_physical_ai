"""
    뉴로메카 Modbus TCP 로 읽을 수 있는 데이터를 모두 읽어 표로 저장 (읽기만 함, DCP2/DCP3 로봇 공통)
    실행 : python3 read_all_modbus.py [ROBOT_IP]
"""
import csv
import math
import os
import socket
import struct
import sys
import time
from datetime import datetime

ROBOT_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.10.241"     # DCP2: .241, DCP3: .240
PORT = 502
UNIT_ID = 1
TIMEOUT_SEC = 3
USER_COUNT = 1000                   # 사용자 영역(0~999)을 0번부터 몇 개 읽을지. 0 이면 읽지 않음

HEAD = ["번호", "구분", "주소", "항목", "값", "단위", "원래 값", "자료형", "결과", "읽은 시각", "걸린 시간(ms)", "비고"]
WIDTH = [7, 12, 14, 34, 16, 10, 18, 10, 26, 15, 10, 50]
J = [f"J{i}" for i in range(1, 7)]
J7 = J + ["J7"]
XYZ = ["x", "y", "z", "rx", "ry", "rz"]
F6 = ["Fx", "Fy", "Fz", "Tx", "Ty", "Tz"]
DEG = 180 / math.pi
V320 = "v3.2.0 이후. 토크 센서가 있는 로봇만"
V340 = "v3.4.0 이후"
V342 = "v3.4.2 이후"
NCS2 = "v3.4.2-NCS2 이후"
OLD = "v3.4.0 까지"


def names(title, parts):
    return [f"{title} {p}" for p in parts]


# (구분, 시작 주소, 항목 이름, 자료형, 배율, 단위, 비고)   값 = 원래 값 x 배율
# u16/s16: 레지스터 1개, f32/s32: 2개(낮은 주소가 하위 16bit), u32: 2개(낮은 주소가 상위 16bit)
ITEMS = [
    ("상태", 1010, ["컨트롤러 동작 중", "서보 준비"], "u16", 1, "0/1", ""),
    ("상태", 1012, ["에러"], "u16", 1, "0/1", "v2.3.0, v3.0.0 에서는 비상정지"),
    ("상태", 1013, ["충돌 감지"], "u16", 1, "0/1", ""),
    ("상태", 1014, ["비상정지"], "u16", 1, "0/1", "v2.3.0, v3.0.0 에서는 에러"),
    ("상태", 1015, ["이동 중", "이동 완료", "홈 위치", "제로 위치", "리셋 중"], "u16", 1, "0/1", ""),
    ("상태", 1020, ["로봇 전원 차단"], "u16", 1, "0/1", V342),
    ("상태", 1021, ["운전 상태 코드"], "u16", 1, "", V342 + ". VIOLATE 2, IDLE 6, MOVING 7, TEACHING 8, COLLISION 9, STOP_AND_OFF 10"),
    ("상태", 1022, ["정지 종류"], "u16", 1, "", V342 + ". CAT0 0, CAT1 1, CAT2 2, 없음 65535"),
    ("상태", 1023, ["에러 이벤트 번호"], "u16", 1, "", V342),
    ("상태", 1024, ["운전 모드"], "u16", 1, "", NCS2 + ". 미사용 0, 수동 1, 로컬 자동 2, 외부 자동 3"),
    ("상태", 1025, ["시뮬레이션 모드", "감속 모드"], "u16", 1, "0/1", NCS2),
    ("상태", 1040, ["등록된 기본 프로그램 번호"], "u16", 1, "", ""),
    ("상태", 1080, ["직접교시 중"], "u16", 1, "0/1", ""),
    ("상태", 1081, ["티칭(조그) 중"], "u16", 1, "0/1", "v3.4.2 이후에는 프로그램 실행이 아닌 이동 중"),
    ("상태", 1082, ["Conty 연결", "프로그램 실행 중", "프로그램 일시정지"], "u16", 1, "0/1", ""),
    ("상태", 1085, ["관절 속도율", "TCP 속도율", "관절 가속도율", "TCP 가속도율"], "u16", 1, "%", V342),
    ("상태", 1089, ["프로그램 속도율", "모션 속도율 기준"], "u16", 0.01, "%", NCS2),
    ("상태", 1099, ["상태 확장 버전"], "u16", 1, "", NCS2 + ". 지원하면 1"),
    ("관절", 1300, names("각도", J), "s16", DEG / 1000, "deg", ""),
    ("관절", 1310, names("속도", J), "s16", DEG / 1000, "deg/s", ""),
    ("관절", 1350, names("토크 센서", J7), "s16", 1, "Nm", V320),
    ("관절", 1360, names("토크 센서 원시값1", J7), "s16", 1, "Nm", V320),
    ("관절", 1370, names("토크 센서 원시값2", J7), "s16", 1, "Nm", V320),
    ("관절", 1380, names("토크", J), "s16", 1, "Nm", ""),
    ("관절", 1400, names("각도", J), "f32", DEG, "deg", ""),
    ("관절", 1420, names("속도", J), "f32", DEG, "deg/s", ""),
    ("관절", 1500, names("토크 센서", J7), "f32", 1, "Nm", V320),
    ("관절", 1520, names("토크 센서 원시값1", J7), "f32", 1, "Nm", V320),
    ("관절", 1540, names("토크 센서 원시값2", J7), "f32", 1, "Nm", V320),
    ("관절", 1560, names("토크", J), "f32", 1, "Nm", ""),
    ("TCP", 1600, names("좌표", XYZ[:3]), "s16", 0.1, "mm", ""),
    ("TCP", 1603, names("좌표", XYZ[3:]), "s16", DEG / 1000, "deg", ""),
    ("TCP", 1610, names("속도", XYZ[:3]), "s16", 0.1, "mm/s", ""),
    ("TCP", 1613, names("속도", XYZ[3:]), "s16", DEG / 1000, "deg/s", ""),
    ("TCP", 1700, names("좌표", XYZ[:3]), "f32", 1000, "mm", ""),
    ("TCP", 1706, names("좌표", XYZ[3:]), "f32", DEG, "deg", ""),
    ("TCP", 1720, names("속도", XYZ[:3]), "f32", 1000, "mm/s", ""),
    ("TCP", 1726, names("속도", XYZ[3:]), "f32", DEG, "deg/s", ""),
    ("설정값", 1620, ["툴 무게"], "u16", 1, "g", V340),
    ("설정값", 1621, names("툴 무게중심", XYZ[:3]), "u16", 1, "mm", V340),
    ("설정값", 1624, names("툴 관성", ["xx", "yy", "zz", "xy", "zy", "xz"]), "u16", 1, "g·m²", V340),
    ("에러", 2900, ["에러 코드"], "u16", 1, "", "v3.4.2 이후에는 에러 비트 0~15"),
    ("에러", 2901, ["에러 값 1", "에러 값 2"], "s16", 1, "", "v3.4.2 이후 2902 는 실수 값 x 1000"),
    ("에러", 2903, ["에러 값 3"], "s16", 1, "", OLD),
    ("에러", 2904, ["에러 값 4", "에러 값 5", "에러 값 6"], "s16", 0.001, "", OLD),
    ("에러", 2910, ["에러 비트 0~31", "에러 비트 32~63"], "u32", 1, "", NCS2),
    ("입출력", 3000, names("DI", range(32)), "u16", 1, "0/1", ""),
    ("입출력", 3200, names("AI", range(4)), "u16", 0.001, "V", ""),
    ("입출력", 3304, names("툴 DI", range(4)), "u16", 1, "0/1", V340),
    ("센서", 3400, names("로봇 쪽 F/T 원시값", F6), "s16", 1, "", OLD),
    ("센서", 3406, names("로봇 쪽 F/T", F6), "s32", 1, "N, Nm", OLD),
    ("센서", 3420, names("컨트롤 박스 쪽 F/T 원시값", F6), "s16", 1, "", OLD),
    ("센서", 3426, names("컨트롤 박스 쪽 F/T", F6), "f32", 1, "N, Nm", OLD),
    ("장치", 3500, ["그리퍼 상태", "그리퍼 위치"], "u16", 1, "", V342 + ". DH RS485 그리퍼만"),
    ("장치", 4020, ["컨베이어 추적 상태"], "u16", 1, "0/1", V342),
] + [("사용자 영역", a, names("사용자 레지스터", range(a, min(a + 100, USER_COUNT))), "u16", 1, "", "")
     for a in range(0, USER_COUNT, 100)]


def recv(size):
    data = b""
    while len(data) < size:
        part = sock.recv(size - len(data))
        if not part:
            raise ConnectionError("로봇이 연결을 끊음")
        data += part
    return data


def read(address, count):
    """레지스터 읽기 (FC03)."""
    sock.sendall(struct.pack(">HHHBBHH", 1, 0, 6, UNIT_ID, 3, address, count))
    length = struct.unpack(">H", recv(6)[4:])[0]
    body = recv(length)
    if body[1] & 0x80:
        reason = {1: "지원하지 않는 기능", 2: "없는 주소", 3: "잘못된 개수"}.get(body[2], "")
        raise ValueError(f"Modbus 예외 {body[2]} {reason}")
    return struct.unpack(f">{count}H", body[3:3 + count * 2])


def convert(regs, kind):
    if kind == "u16":
        return regs[0]
    if kind == "s16":
        return regs[0] - 65536 if regs[0] > 32767 else regs[0]
    if kind == "u32":
        return regs[0] * 65536 + regs[1]
    return struct.unpack(">f" if kind == "f32" else ">i", struct.pack(">HH", regs[1], regs[0]))[0]


def save(name):
    """rows 를 csv 로 저장하고, openpyxl 이 설치되어 있으면 보기 좋은 xlsx 도 저장."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"{name}_{datetime.now():%Y%m%d_%H%M%S}")
    with open(path + ".csv", "w", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerows([HEAD] + rows)
    print(f"[저장] {path}.csv")
    try:
        from openpyxl import Workbook
        from openpyxl.styles import Alignment, Border, Font, Side
    except ImportError:
        return
    book = Workbook()
    sheet = book.active
    sheet.title = name
    line = Side(style="thin", color="BFBFBF")
    for row in [HEAD] + rows:
        sheet.append(row)
    for cells in sheet.iter_rows():
        for cell in cells:
            cell.border = Border(line, line, line, line)
            cell.alignment = Alignment(vertical="center", wrap_text=True)
            cell.font = Font(name="맑은 고딕", size=10, bold=cell.row == 1)
            if isinstance(cell.value, str) and cell.value.startswith("="):
                cell.data_type = "s"                # "=" 로 시작하는 글자가 수식으로 바뀌지 않게
    for i, width in enumerate(WIDTH):
        sheet.column_dimensions["ABCDEFGHIJKL"[i]].width = width
    sheet.freeze_panes = "A2"
    sheet.auto_filter.ref = sheet.dimensions
    book.save(path + ".xlsx")
    print(f"[저장] {path}.xlsx")


def connect():
    return socket.create_connection((ROBOT_IP, PORT), TIMEOUT_SEC)


rows = []
try:
    sock = connect()
except OSError as e:
    sys.exit(f"[ERROR] Modbus 에 연결할 수 없습니다: {ROBOT_IP}:{PORT} ({e})")

try:
    for group, address, items, kind, scale, unit, note in ITEMS:
        size = 1 if kind in ("u16", "s16") else 2
        now, start = datetime.now(), time.perf_counter()
        regs, result = None, "성공"
        try:
            if sock is None:                        # 앞 항목에서 연결이 끊겼으면 다시 연결
                sock = connect()
            regs = read(address, len(items) * size)
        except ValueError as e:
            result = f"실패: {e}"
        except OSError as e:
            result = f"실패: {e}"
            if sock:
                sock.close()
            sock = None
        ms = round((time.perf_counter() - start) * 1000, 1)
        for i, label in enumerate(items):
            first = address + i * size
            value = raw = ""
            if regs:
                part = regs[i * size:(i + 1) * size]
                value = convert(part, kind)
                value = value if scale == 1 and isinstance(value, int) else round(value * scale, 4)
                raw = ", ".join(map(str, part))
                if value != value or value in (float("inf"), float("-inf")):
                    value = str(value)              # nan, inf 는 글자로 저장
            rows.append([len(rows) + 1, group, first if size == 1 else f"{first}~{first + 1}", label, value, unit, raw,
                         kind, result, now.strftime("%H:%M:%S.%f")[:-3], ms, note])
        print(f"{address} {items[0]}: {result}")
except KeyboardInterrupt:
    print("\n[중단] 지금까지 읽은 값만 저장합니다.")
finally:
    if sock:
        sock.close()
    if rows:
        save("indy7_modbus")
