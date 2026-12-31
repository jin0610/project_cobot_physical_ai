"""
    Indy7 DCP2 패키지로 읽을 수 있는 데이터를 모두 읽어 표로 저장 (읽기만 함)
    실행 : python3 read_all_dcp2.py [ROBOT_IP]
    주의 : 동시 연결이 1개뿐이므로 수집이나 시나리오를 종료한 뒤 실행
"""
import csv
import ctypes
import os
import socket
import sys
import time
from datetime import datetime
from neuromeka import IndyDCP2
from neuromeka.indydcp2 import CMD_GET_ENDTOOL_DO, Data, err_to_string

ROBOT_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.10.241"
ROBOT_NAME = "NRMK-Indy7"
TIMEOUT_SEC = 3
VAR_COUNT = 20                      # 직접변수를 0번부터 몇 개 읽을지 (최대 20)

HEAD = ["번호", "구분", "함수", "항목", "값", "단위", "결과", "읽은 시각", "걸린 시간(ms)", "비고"]
WIDTH = [7, 12, 34, 30, 22, 16, 26, 15, 10, 50]
J = [f"J{i}" for i in range(1, 7)]
XYZ = ["x", "y", "z", "rx", "ry", "rz"]
POSE = ["m", "m", "m", "deg", "deg", "deg"]
FORCE = ["N", "N", "N", "Nm", "Nm", "Nm"]
F6 = ["Fx", "Fy", "Fz", "Tx", "Ty", "Tz"]
JTS = "토크 센서가 있는 로봇만"
FT = "F/T 센서가 있을 때만"
RAW = "뉴로메카 문서에 값의 뜻이 없음"


def names(title, parts):
    return [f"{title} {p}" for p in parts]


# (구분, 함수, 인자, 항목 이름, 단위, 비고)
ITEMS = [
    ("상태", "get_robot_status", (), {"ready": "서보 준비", "emergency": "비상정지", "collision": "충돌 감지", "error": "에러",
                                   "busy": "이동 중", "movedone": "이동 완료", "home": "홈 위치", "zero": "제로 위치",
                                   "resetting": "리셋 중", "teaching": "티칭(조그) 중", "direct_teaching": "직접교시 중"}, "0/1", ""),
    ("상태", "get_program_state", (), {"running": "프로그램 실행 중", "pause": "프로그램 일시정지"}, "0/1", ""),
    ("상태", "is_conty_connected", (), ["Conty 연결"], "0/1", ""),
    ("상태", "get_servo_state", (), names("서보 켜짐", J) + names("브레이크", J), "0/1", ""),
    ("상태", "get_last_emergency_info", (), ["마지막 비상정지 코드"] + names("마지막 비상정지 정수값", "123")
     + names("마지막 비상정지 실수값", "123"), "", ""),
    ("상태", "get_robot_running_time", (), ["리셋 후 동작 시간"], "초", ""),
    ("상태", "get_cmode", (), ["제어 모드"], "", ""),
    ("상태", "get_reduced_mode", (), ["감속 모드"], "0/1", ""),
    ("관절", "get_joint_pos", (), names("각도", J), "deg", ""),
    ("관절", "get_joint_vel", (), names("속도", J), "deg/s", ""),
    ("관절", "get_control_torque", (), names("제어 토크", J), "Nm", ""),
    ("관절", "get_control_torque_jts", (), names("토크 센서", J), "Nm", JTS),
    ("관절", "get_control_torque_jts_raw1", (), names("토크 센서 원시값1", J), "Nm", JTS),
    ("관절", "get_control_torque_jts_raw2", (), names("토크 센서 원시값2", J), "Nm", JTS),
    ("TCP", "get_task_pos", (), names("좌표", XYZ), POSE, "Base 기준"),
    ("TCP", "get_task_vel", (), names("속도", XYZ), "문서에 없음", "m/s, deg/s 로 추정"),
    ("입출력", "get_di", (), names("DI", range(32)), "0/1", ""),
    ("입출력", "get_do", (), names("DO", range(32)), "0/1", ""),
] + [("입출력", "get_ai", (i,), [f"AI {i}"], "0~10000", "0~10 V") for i in range(4)] \
  + [("입출력", "get_ao", (i,), [f"AO {i}"], "0~10000", "0~10 V") for i in range(4)] \
  + [("입출력", "get_endtool_do", (i,), [f"툴 DO {name}"], "0/1", "") for i, name in ((0, "NPN"), (1, "PNP"), (3, "eModi"))] + [
    ("센서", "get_robot_ft", (), names("로봇 쪽 F/T", F6), FORCE, FT),
    ("센서", "get_robot_ft_raw", (), names("로봇 쪽 F/T 원시값", F6), "", FT),
    ("센서", "get_cb_ft", (), names("컨트롤 박스 쪽 F/T", F6), FORCE, FT),
    ("센서", "get_cb_ft_raw", (), names("컨트롤 박스 쪽 F/T 원시값", F6), "", FT),
    ("설정값", "get_joint_vel_level", (), ["관절 이동 속도 단계"], "1~9", ""),
    ("설정값", "get_task_vel_level", (), ["TCP 이동 속도 단계"], "1~9", ""),
    ("설정값", "get_collision_level", (), ["충돌 감지 단계"], "1~5", ""),
    ("설정값", "get_reduced_speed_ratio", (), ["감속 모드 속도율"], "문서에 없음", ""),
    ("설정값", "get_default_tcp", (), names("기본 TCP", XYZ), POSE, ""),
    ("설정값", "get_tcp_comp", (), names("TCP 보정값", XYZ), POSE, ""),
    ("설정값", "get_reference_frame", (), names("기준 좌표계", XYZ), POSE, ""),
    ("설정값", "get_task_base", (), ["TCP 이동 기준"], "", "0: 기준 좌표계, 1: 툴"),
    ("설정값", "get_joint_waypoint_time", (), ["관절 경유점 이동 시간"], "초", ""),
    ("설정값", "get_task_waypoint_time", (), ["TCP 경유점 이동 시간"], "초", ""),
    ("설정값", "get_joint_blend_radius", (), ["관절 블렌딩 반경"], "deg", ""),
    ("설정값", "get_task_blend_radius", (), ["TCP 블렌딩 반경"], "m", ""),
    ("설정값", "get_default_program_idx", (), ["등록된 기본 프로그램 번호"], "", ""),
] + [("변수", "read_direct_variables", (kind, 0, VAR_COUNT), names(f"직접변수 {name}", range(VAR_COUNT)), "", "")
     for name, kind in (("B", 0), ("W", 1), ("I", 2), ("L", 3), ("F", 4), ("D", 5), ("M", 10))] + [
    ("원시값", "get_servo_num", (), ["서보 개수"], "", RAW),
] + [("원시값", "get_servo_tx", (i,), names(f"서보 {i} TX", range(5)), "", RAW) for i in range(6)] \
  + [("원시값", "get_servo_rx", (i,), names(f"서보 {i} RX", range(5)), "", RAW) for i in range(6)] \
  + [("원시값", "get_indy7_servo_tx", (0,), names("Indy7 서보 TX", range(30)), "", RAW)]


class Indy(IndyDCP2):
    """패키지에서 문제가 되는 부분 세 곳만 고침."""
    error = 0

    def check_header(self, *args):                  # 거절되면 에러코드가 진짜 값처럼 돌아오므로 따로 기억
        self.error = super().check_header(*args)
        return self.error

    def _recv_message(self, buf, size):             # 로봇이 연결을 끊으면 프로그램이 통째로 죽는 문제
        data = b""
        while len(data) < size:
            part = self.sock_fd.recv(size - len(data))
            if not part:
                raise ConnectionError("로봇이 연결을 끊음")
            data += part
        ctypes.memmove(buf, data, size)
        return buf

    def get_endtool_do(self, kind):                 # 패키지 3.4.2.1 은 이 로봇이 요구하는 종류 번호를 보내지 않음
        request = Data()
        request.intVal = kind
        error, data, _ = self._handle_command(CMD_GET_ENDTOOL_DO, request, 4)
        return error or data.charVal


def connect():
    robot = Indy(ROBOT_IP, ROBOT_NAME)
    robot.set_timeout_sec(TIMEOUT_SEC)
    socket.setdefaulttimeout(TIMEOUT_SEC)
    if not robot.connect():
        raise ConnectionError("로봇에 연결할 수 없음")
    return robot


def flat(value):
    """여러 겹의 목록을 한 줄로 펴고 numpy 값을 파이썬 값으로 바꾼다."""
    if isinstance(value, (list, tuple)):
        return [v for part in value for v in flat(part)]
    return [value.item() if hasattr(value, "item") else value]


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


rows = []
try:
    indy = connect()
except ConnectionError as e:
    sys.exit(f"[ERROR] {e}: {ROBOT_IP}")

try:
    for group, func, args, items, unit, note in ITEMS:
        title = f"{func}({', '.join(map(str, args))})"
        now, start = datetime.now(), time.perf_counter()
        values, result = None, "성공"
        try:
            if indy is None:                        # 앞 항목에서 연결이 끊겼으면 다시 연결
                indy = connect()
                start = time.perf_counter()
            value = getattr(indy, func)(*args)
            if indy.error:
                result = f"실패: {err_to_string(indy.error)}"
            elif isinstance(items, dict):
                values = [value[key] for key in items]
                labels = [f"{label} ({key})" for key, label in items.items()]
            else:
                values, labels = flat(value)[:len(items)], items
                if None in values or len(values) < len(items):
                    values, result = None, "실패: 값이 없음"
        except Exception as e:
            result = f"실패: {e or type(e).__name__}"
            if indy:
                indy.disconnect()
            indy = None
        ms = round((time.perf_counter() - start) * 1000, 1)
        if values is None:
            values, labels = [""], [f"{list(items)[0]} 등 {len(items)}개" if len(items) > 1 else list(items)[0]]
        for i, (label, v) in enumerate(zip(labels, values)):
            rows.append([len(rows) + 1, group, title, label, v, unit[i] if isinstance(unit, list) else unit,
                         result, now.strftime("%H:%M:%S.%f")[:-3], ms, note])
        print(f"{title}: {result}")
except KeyboardInterrupt:
    print("\n[중단] 지금까지 읽은 값만 저장합니다.")
finally:
    if indy:
        indy.disconnect()
    if rows:
        save("indy7_dcp2")
