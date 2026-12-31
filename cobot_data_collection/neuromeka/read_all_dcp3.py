"""
    Indy7 DCP3 패키지로 읽을 수 있는 데이터를 모두 읽어 표로 저장 (읽기만 함)
    실행 : python3 read_all_dcp3.py [ROBOT_IP]
"""
import csv
import os
import socket
import sys
import time
from datetime import datetime
from neuromeka import IndyDCP3

ROBOT_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.10.240"
TIMEOUT_SEC = 3

HEAD = ["번호", "구분", "함수", "키", "항목", "값", "단위", "결과", "읽은 시각", "걸린 시간(ms)", "비고"]
WIDTH = [7, 12, 34, 34, 34, 22, 16, 26, 15, 10, 50]
XYZ = ["x", "y", "z", "rx", "ry", "rz"]
FT = "F/T 센서가 있을 때만"
CRI = "CRI 기능을 쓸 때만"

# (구분, 함수, 설명, 비고)
ITEMS = [
    ("상태", "get_control_data", "현재 상태", "op_state: VIOLATE 2, IDLE 5, MOVING 6, TEACHING 7, COLLISION 8, STOP_AND_OFF 9"),
    ("상태", "get_control_state", "제어 상태", ""),
    ("이동", "get_motion_data", "이동 상태", ""),
    ("관절", "get_servo_data", "서보", "전류, 온도의 단위는 문서에 없음"),
    ("상태", "get_violation_data", "에러", ""),
    ("상태", "get_violation_message_queue", "쌓인 에러 목록", ""),
    ("상태", "get_stop_state", "정지 종류", ""),
    ("상태", "get_program_data", "프로그램", "program_state: IDLE 0, RUNNING 1, PAUSING 2, STOPPING 3"),
    ("상태", "check_auto_mode", "자동 모드", ""),
    ("상태", "check_reduced_mode", "감속 모드", ""),
    ("상태", "get_safety_control_data", "안전 상태", ""),
    ("상태", "get_safety_function_state", "안전 기능 상태", ""),
    ("상태", "get_tact_time", "택트 타임", ""),
    ("입출력", "get_di", "DI", "0: OFF, 1: ON, 2: 미사용"),
    ("입출력", "get_do", "DO", "0: OFF, 1: ON, 2: 미사용"),
    ("입출력", "get_ai", "AI", "단위는 문서에 없음"),
    ("입출력", "get_ao", "AO", "단위는 문서에 없음"),
    ("입출력", "get_endtool_di", "툴 DI", "미사용 0, PNP 2/-2, NPN 1/-1"),
    ("입출력", "get_endtool_do", "툴 DO", "미사용 0, PNP 2/-2, NPN 1/-1"),
    ("입출력", "get_endtool_ai", "툴 AI", "RevE 엔드툴 보드만"),
    ("입출력", "get_endtool_ao", "툴 AO", "RevE 엔드툴 보드만"),
    ("입출력", "get_endtool_rs485_rx", "툴 RS485 수신", ""),
    ("입출력", "get_endtool_rs485_tx", "툴 RS485 송신", ""),
    ("입출력", "get_io_data", "입출력 전체", "위의 입출력을 한 번에 읽는 함수"),
    ("센서", "get_ft_sensor_data", "F/T 센서", FT),
    ("센서", "get_transformed_ft_sensor_data", "F/T 센서 변환값", FT),
    ("센서", "get_load_factors", "관절 부하", ""),
    ("장치", "get_gripper_data", "그리퍼", "Robotiq, DH 그리퍼를 등록했을 때만"),
    ("장치", "get_conveyor_state", "컨베이어 상태", "컨베이어가 있을 때만"),
    ("장치", "get_conveyor", "컨베이어 설정", "컨베이어가 있을 때만"),
    ("장치", "get_sander_command", "샌더", "샌더가 있을 때만"),
    ("정보", "get_device_info", "장치 정보", ""),
    ("정보", "get_control_info", "컨트롤러 정보", "control_version 으로 Modbus 지원 항목을 확인"),
    ("설정값", "get_home_pos", "홈 위치", ""),
    ("설정값", "get_ref_frame", "설정된", ""),
    ("설정값", "get_tool_property", "툴", ""),
    ("설정값", "get_friction_comp", "마찰 보상", ""),
    ("설정값", "get_coll_sens_level", "충돌 감지 단계", ""),
    ("설정값", "get_coll_sens_param", "충돌 감지 기준값", ""),
    ("설정값", "get_coll_policy", "충돌 시 동작", ""),
    ("설정값", "get_safety_limits", "안전 한계값", ""),
    ("설정값", "get_safety_stop_config", "한계 초과 시 정지 종류", ""),
    ("설정값", "get_reduced_ratio", "감속 모드 비율", ""),
    ("설정값", "get_reduced_speed", "감속 모드 속도", ""),
    ("설정값", "get_custom_control_mode", "사용자 제어 모드", ""),
    ("설정값", "get_custom_control_gain", "사용자 제어 게인", ""),
    ("설정값", "get_ft_sensor_config", "F/T 센서 설정", ""),
    ("설정값", "get_auto_servo_off", "자동 서보 Off", ""),
    ("설정값", "get_di_config_list", "DI 기능 설정", ""),
    ("설정값", "get_do_config_list", "DO 기능 설정", ""),
    ("설정값", "get_teleop_params", "원격 조작 설정", ""),
    ("설정값", "get_kinematics_params", "기구학(DH) 파라미터", ""),
    ("변수", "get_bool_variable", "Bool 변수", ""),
    ("변수", "get_int_variable", "Int 변수", ""),
    ("변수", "get_float_variable", "Float 변수", ""),
    ("변수", "get_jpos_variable", "JPos 변수", ""),
    ("변수", "get_tpos_variable", "TPos 변수", ""),
    ("CRI", "is_cri_active", "CRI 활성", CRI),
    ("CRI", "is_cri_login", "CRI 로그인", CRI),
    ("CRI", "get_cri_proj_list", "CRI 프로젝트 목록", CRI),
    ("CRI", "get_cri", "충돌 위험도", CRI),
]

# 키 -> (항목 이름, 단위). 여기 없는 키는 함수 설명을 항목 이름으로 씀
JOINT = {"q": ("각도", "deg"), "qdot": ("속도", "deg/s"), "qddot": ("가속도", "deg/s²"),
         "qdes": ("목표 각도", "deg"), "qdotdes": ("목표 속도", "deg/s"), "qddotdes": ("목표 가속도", "deg/s²"),
         "tau": ("제어 토크", "Nm"), "tau_act": ("실제 토크", "Nm"), "tau_ext": ("외력 토크", "Nm"),
         "temperatures": ("온도", "℃ (추정)"), "voltages": ("전압", "V"), "currents": ("전류", "문서에 없음"),
         "servo_actives": ("서보 켜짐", ""), "brake_actives": ("브레이크", ""), "status_codes": ("서보 상태 코드", ""),
         "percents": ("부하율", "%"), "torques": ("부하 토크", "문서에 없음"), "jpos": ("관절 위치", "deg")}
TCP = {"p": ("좌표", "mm", "deg"), "pdot": ("속도", "mm/s", "deg/s"), "pddot": ("가속도", "mm/s²", "deg/s²"),
       "pdes": ("목표 좌표", "mm", "deg"), "pdotdes": ("목표 속도", "mm/s", "deg/s"),
       "pddotdes": ("목표 가속도", "mm/s²", "deg/s²"), "ref_frame": ("기준 좌표계", "mm", "deg"),
       "tool_frame": ("툴 좌표계", "mm", "deg"), "fpos": ("기준 좌표계", "mm", "deg"), "tpos": ("좌표", "mm", "deg")}
GENERAL = ("현재 상태", "제어 상태", "이동 상태", "서보", "에러")          # 항목 이름 앞에 붙이지 않을 설명
PLAIN = ("state", "voltage", "value", "on", "enable", "level")       # 함수 설명만으로 뜻이 통하는 키
ONE = {"program_state": ("상태", ""), "program_name": ("이름", ""), "program_alarm": ("알람", ""),
       "program_annotation": ("메모", ""), "cmd_id": ("명령 번호", ""), "sub_cmd_id": ("하위 명령 번호", ""),
       "robot_serial": ("시리얼 번호", ""), "payload": ("가반하중", ""), "controller_ver": ("컨트롤러 버전", ""),
       "control_version": ("버전", ""), "robot_model": ("로봇 모델", ""), "auto_mode": ("자동 모드", ""),
       "reduced_mode": ("감속 모드", ""), "enabler_pressed": ("인에이블 버튼", ""),
       "gripper_type": ("종류", ""), "gripper_position": ("위치", ""), "gripper_state": ("상태", ""),
       "velocity": ("속도", ""), "triggered": ("트리거", ""), "mass": ("무게", ""),
       "running_hours": ("운영 시간", "시"), "running_mins": ("운영 시간", "분"), "running_secs": ("운영 시간", "초"),
       "op_state": ("운전 상태 코드", ""), "sim_mode": ("시뮬레이션 모드", ""), "traj_state": ("궤적 상태", ""),
       "traj_progress": ("전체 진행률", "%"), "cur_traj_progress": ("현재 모션 진행률", "%"), "is_in_motion": ("이동 중", ""),
       "is_target_reached": ("목표 도달", ""), "is_pausing": ("일시정지", ""), "is_stopping": ("정지 중", ""),
       "has_motion": ("모션 있음", ""), "speed_ratio": ("속도율", "%"), "motion_id": ("모션 번호", ""),
       "remain_distance": ("남은 거리", "mm"), "motion_queue_size": ("대기 중인 모션 수", ""),
       "violation_code": ("에러 코드", ""), "violation_str": ("에러 메시지", ""), "j_index": ("에러가 난 관절", ""),
       "ft_Fx": ("Fx", "N"), "ft_Fy": ("Fy", "N"), "ft_Fz": ("Fz", "N"),
       "ft_Tx": ("Tx", "Nm"), "ft_Ty": ("Ty", "Nm"), "ft_Tz": ("Tz", "Nm")}


def expand(desc, data, path=""):
    """돌려받은 dict 를 값 하나당 (키, 항목, 값, 단위) 한 줄로 편다."""
    out = []
    for key, value in data.items():
        full = path + key
        if key == "response" or (key == "msg" and not value):
            continue
        if isinstance(value, dict):
            out += expand(f"{desc} {key}", value, full + ".")
        elif isinstance(value, list) and value and isinstance(value[0], dict):      # 신호, 변수 목록
            label = desc if key in ("signals", "variables") else f"{desc} {key}"
            for i, part in enumerate(value):
                number = part.get("address", part.get("addr", part.get("port", i)))
                rest = {k: v for k, v in part.items() if k not in ("address", "addr", "port")}
                out += expand(f"{label} {number}", rest, f"{full}[{i}].")
        elif isinstance(value, list):
            for i, v in enumerate(value):
                if key in JOINT:
                    name, unit = f"{JOINT[key][0]} J{i + 1}", JOINT[key][1]
                elif key in TCP and i < 6:
                    name, unit = f"{TCP[key][0]} {XYZ[i]}", TCP[key][1 if i < 3 else 2]
                else:
                    name, unit = f"{i + 1}" if key == "states" else f"{key} {i + 1}", ""
                out.append((f"{full}[{i}]", name if desc in GENERAL else f"{desc} {name}", v, unit))
            if not value:
                out.append((full, f"{desc} {key} (비어 있음)", "", ""))
        else:
            name, unit = ONE.get(key, ("" if key in PLAIN else key, ""))
            if key == "value" and isinstance(value, str):       # 64bit 정수는 글자로 옴
                value = int(value)
            out.append((full, name if desc in GENERAL else f"{desc} {name}".strip(), value, unit))
    return out


def group_of(group, key):
    """상태 함수 안에 섞여 있는 관절, TCP 값의 구분을 나눈다."""
    key = key.split("[")[0]
    return group if group != "상태" else "관절" if key in JOINT else "TCP" if key in TCP else "상태"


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
try:                                                # 연결 확인 (20001: 제어 포트)
    socket.create_connection((ROBOT_IP, 20001), TIMEOUT_SEC).close()
except OSError as e:
    sys.exit(f"[ERROR] 로봇에 연결할 수 없습니다: {ROBOT_IP} ({e})")
indy = IndyDCP3(ROBOT_IP)

try:
    for group, func, desc, note in ITEMS:
        now, start = datetime.now(), time.perf_counter()
        result = "성공"
        try:
            data = getattr(indy, func)()
            values = expand(desc, {"variables": data} if isinstance(data, list) else data)
            if not values:
                result = "성공 (등록된 값 없음)"
        except Exception as e:
            values = []
            result = f"실패: {e.code().name} {e.details()[:60]}" if hasattr(e, "code") else f"실패: {e}"
        ms = round((time.perf_counter() - start) * 1000, 1)
        for key, label, value, unit in values or [("", desc, "", "")]:
            if isinstance(value, bool):
                value = int(value)
            rows.append([len(rows) + 1, group_of(group, key), f"{func}()", key, label, value, unit,
                         result, now.strftime("%H:%M:%S.%f")[:-3], ms, note])
        print(f"{func}(): {result}")
except KeyboardInterrupt:
    print("\n[중단] 지금까지 읽은 값만 저장합니다.")
finally:
    if rows:
        save("indy7_dcp3")
