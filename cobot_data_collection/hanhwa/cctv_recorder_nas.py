import subprocess
import os
import csv
import io
import time
import threading
import traceback
from datetime import datetime
import sys

try:
    from pymodbus.client import ModbusTcpClient
except ImportError:
    ModbusTcpClient = None


# ============================================================
# 전달인자: front IP, side IP, 로봇1 IP, 로봇2 IP  (총 4개)
# IP 대신 "-"를 넣으면 그 장치는 생략(동작 안 함).
# 포트는 고정값(카메라=554, 로봇 Modbus=502)이라 전달인자로 받지 않음.
#
# 예: python3 cctv_recorder.py 192.168.10.50 192.168.10.51 192.168.20.10 192.168.20.11
# 예: python3 cctv_recorder.py 192.168.10.50 - 192.168.20.10 -     (front카메라 + 로봇1만)
# 예: python3 cctv_recorder.py - - 192.168.20.10 -                 (로봇1만)
# 예: nohup python3 cctv_recorder.py 192.168.10.50 192.168.10.51 192.168.20.10 192.168.20.11 &     백그라운드실행
# ============================================================
if len(sys.argv) != 14:
    # print("사용법: python3 cctv_recorder.py <frontIP|-> <sideIP|-> <ROBOT1_IP|-> <ROBOT2_IP|->")
    # print("예시:   python3 cctv_recorder.py 192.168.10.50 192.168.10.51 192.168.20.10 192.168.20.11")
    # print("예시:   python3 cctv_recorder.py 192.168.0.40 192.168.0.41 192.168.0.221 - ")
    # print("사용법: python3 cctv_recorder_nas.py <frontIP|-> <sideIP|-> <ROBOT1_IP|-> <NAS_FOLDER|->")
    print("예시: python3 cctv_recorder_nas.py 192.168.10.40 192.168.10.41 192.168.10.220 hcr5_1 hw hcr5 1 1 1 1 0 0 0")
    sys.exit(1)

FRONT_IP = sys.argv[1]
SIDE_IP = sys.argv[2]
ROBOT_IP = sys.argv[3]
NAS_FOLDER = sys.argv[4]
MANUFACTURER = sys.argv[5]
MODEL = sys.argv[6]
ROBOT_NUM = int(sys.argv[7])
CONDITION = int(sys.argv[8])
DIRECTION = int(sys.argv[9])
ACTION_TYPE = int(sys.argv[10])
WEIGHT_CODE = int(sys.argv[11])
SPARE01 = int(sys.argv[12]) if sys.argv[12] != "-" else 0
SPARE02 = int(sys.argv[13]) if sys.argv[13] != "-" else 0

FILE_INFO = f"{MANUFACTURER}_{MODEL}_{ROBOT_NUM:02d}_{CONDITION:02d}_{DIRECTION:02d}_{ACTION_TYPE:02d}_{WEIGHT_CODE:07d}_{SPARE01:02d}_{SPARE02:02d}"

if not NAS_FOLDER.strip() or NAS_FOLDER in (".", "..") or "/" in NAS_FOLDER or "\\" in NAS_FOLDER:
    print("[ERROR] 올바른 NAS 폴더명을 입력해주세요.")
    sys.exit(1)

CAMERAS = []
if FRONT_IP != "-":
    CAMERAS.append((FRONT_IP, "front"))
if SIDE_IP != "-":
    CAMERAS.append((SIDE_IP, "side"))

ROBOTS = []
if ROBOT_IP != "-":
    ROBOTS.append((ROBOT_IP, "robot_sensor"))

if not CAMERAS and not ROBOTS:
    print("카메라, 로봇 모두 \"-\"로 생략되어 실행할 대상이 없습니다.")
    sys.exit(1)

if ROBOTS and ModbusTcpClient is None:
    print("[경고] pymodbus 라이브러리가 설치되어 있지 않습니다.")
    print("       로봇 통신을 사용하려면 먼저 아래 명령으로 설치하세요:")
    print("       pip install pymodbus")
    print("       (설치 없이도 카메라 녹화는 정상 동작합니다. 로봇은 건너뜁니다.)")


SEGMENT_MINUTES = 10                                                             # 녹화 시간(분)
RECONNECT_WAIT_SEC = 20                                                          # 재연결 시도 간격(초)
THREAD_RESTART_WAIT_SEC = 5                                                      # 스레드가 예외로 죽었을 때 재시작 대기(초)
SAVE_RETRY_SEC = 30                                                              # CSV 저장 실패 시 재시도 간격(초)
MAX_PENDING_SEGMENTS = 6                                                         # 저장 실패한 CSV 구간을 메모리에 보관할 최대 개수(6개=1시간)
FFMPEG_PATH = "ffmpeg"                                                           # 리눅스 경로지정 안해도됨
MOUNT_PATH = "/mnt/nas/cctv"                                                       # 녹화 파일을 저장할 기준 폴더
BASE_DIR = os.path.join(MOUNT_PATH, NAS_FOLDER)
#BASE_DIR = "/home/pi/cctv"                                                      # 녹화 파일을 저장할 기준 폴더(테스트 용)

# 카메라별로 계정/비밀번호가 다른 경우 발생 각각 따로지정
CAMERA_CREDENTIALS = {
    "front": ("admin", "sd!!2828"),
    "side": ("admin", "sd!!2828"),
    #"front": ("admin", "sd!!2828"),                // 계정 비밀번호 수정 필요 시   
    #"side": ("admin", "sd!!2828"),                 // 계정 비밀번호 수정 필요 시 
}


def log(msg):
    """스레드 안에서 쓰는 print. 터미널이 닫혔거나 로그 파일(nohup.out)을 쓸 수 없어도
    출력 실패 때문에 스레드가 죽지 않게 한다."""
    try:
        print(msg, flush=True)
    except (OSError, ValueError):
        pass


def run_forever(name, stop_event, target, *args):
    """target을 실행하고, 예외로 죽으면 원인을 로그에 남긴 뒤 다시 실행한다.
    target이 정상적으로 return하면(종료 신호, pymodbus 미설치 등) 재시작하지 않는다."""
    while not stop_event.is_set():
        try:
            target(*args)
            return
        except Exception:
            log(f"[{name}] {datetime.now():%Y-%m-%d %H:%M:%S} 스레드가 예외로 중단됨. "
                f"{THREAD_RESTART_WAIT_SEC}초 후 재시작합니다.\n{traceback.format_exc()}")
            stop_event.wait(timeout=THREAD_RESTART_WAIT_SEC)


def build_rtsp_url(camera_ip, camera_name):
    user, password = CAMERA_CREDENTIALS[camera_name]
    #return f"rtsp://{user}:{password}@{camera_ip}:554/trackID=1"                       # ip주소(IDIS사 cctv url)
    return f"rtsp://{user}:{password}@{camera_ip}:554/ISAPI/Streaming/channels/101"    # ip주소(하이크비전 cctv url)
    #return f"rtsp://{user}:{password}@{camera_ip}:554/profile1/media.smp"               # ip주소(samsung cctv)


def get_category(file_name):
    name = file_name.lower()
    if name.endswith(".csv"):
        return "robot"
    if name.endswith(".mp4"):
        if "_front" in name:
            return "front"
        if "_side" in name:
            return "side"
    raise ValueError(f"저장 폴더를 결정할 수 없는 파일명입니다: {file_name}")

def build_day_dir(save_dir, dt):
    # 폴더 생성 년월일시분
    day_dir = os.path.join(save_dir, dt.strftime("%Y"), dt.strftime("%m"), dt.strftime("%d"))
    os.makedirs(day_dir, exist_ok=True)
    return day_dir


"""ffmpeg를 실행해 RTSP 스트림을 H.264지정한 간격으로 파일 분할 저장."""
def start_ffmpeg(rtsp_url, day_dir, camera_name):
    output_pattern = os.path.join(day_dir, f"%Y%m%d_%Hh_%Mm_{FILE_INFO}_{camera_name}.mp4")
    cmd = [
        FFMPEG_PATH,
        "-rtsp_transport", "tcp",   # udp로 변경가능
        "-i", rtsp_url,
        "-c:v", "copy",
        "-an",                      # 오디오 제외.
        "-f", "segment",
        "-segment_time", str(SEGMENT_MINUTES * 60),
        "-segment_atclocktime", "1",   # 매 정각 마다 저장 옵션
        "-reset_timestamps", "1",
        "-strftime", "1",
        "-movflags", "frag_keyframe+empty_moov+default_base_moof",
        output_pattern,
    ]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def stop_ffmpeg_gracefully(proc):
    """ffmpeg에 'q'를 보내 현재 파일을 안전하게 마무리하고 종료시킨다."""
    if proc.poll() is not None:
        return  # 이미 종료됨

    try:
        proc.stdin.write(b"q")
        proc.stdin.flush()
    except (OSError, ValueError):
        pass

    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        log("[경고] ffmpeg가 응답하지 않아 강제 종료합니다.")
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


def record_camera(camera_ip, camera_name, stop_event):
    """카메라 한 대를 담당하는 녹화 루프. front/side 각각 스레드로 동시에 돈다."""
    log(f"[{camera_name}] 스레드 시작 {datetime.now().strftime('%H:%M:%S.%f')[:-3]} (여기서부터 이 카메라 혼자 RTSP 연결 시도)")
    rtsp_url = build_rtsp_url(camera_ip, camera_name)
    #save_dir = os.path.join(BASE_DIR, camera_name)  # front 또는 side
    save_dir = BASE_DIR  # front/side/robot 전부 같은 날짜 폴더에 모으고, 파일명으로만 구분
    os.makedirs(save_dir, exist_ok=True)

    while not stop_event.is_set():
        today = datetime.now().date()
        day_dir = build_day_dir(save_dir, datetime.now())
        proc = start_ffmpeg(rtsp_url, day_dir, camera_name)
        log(f"[{camera_name}] 녹화 시작 -> {day_dir} 에 {SEGMENT_MINUTES}분 단위로 H.264 저장")

        while True:
            if stop_event.wait(timeout=5):
                log(f"[{camera_name}] 종료 신호 수신. 안전하게 마무리하는 중...")
                stop_ffmpeg_gracefully(proc)
                log(f"[{camera_name}] 종료 완료.")
                return

            if proc.poll() is not None:
                log(f"[{camera_name}] ffmpeg 종료 (code={proc.returncode}). "
                    f"{RECONNECT_WAIT_SEC}초 후 재연결합니다.")
                break

            if datetime.now().date() != today:
                log(f"[{camera_name}] 날짜가 바뀜.")
                stop_ffmpeg_gracefully(proc)
                break

        time.sleep(RECONNECT_WAIT_SEC)



# 로봇(Modbus TCP) 관련 설정
MODBUS_PORT = 502          # Modbus TCP 기본 포트
MODBUS_UNIT_ID = 1         # 슬레이브/유닛 ID. 장비마다 다르면 여기 수정
POLL_INTERVAL_SEC = 0.001      # 로봇 값을 읽는 주기(초). 실제 주기 = 읽기 소요시간(실측 평균 ~8.3ms) + 이 값.
                           # 예: 0(or 0.001)=최대속도(~초당120회), 0.01=~초당55회, 1=초당1회
ADDRESS_BASE = 0

# ------------------------------------------------------------
# 메모리맵(HCR5) 기준, Robot State / Joint / TCP / Current / Digital IO 5개 그룹을
# 각각 별도 함수로 읽어온다. 주소가 이어진 구간은 Modbus 호출 1번으로 한번에 읽는다.
# 1회 폴링당 호출 수: Robot State 1 + Joint 4 + TCP 1 + Current 1 + Digital IO 2 = 총 9회.
# ------------------------------------------------------------

ROBOT_STATE_FIELDS = [
    "conn_status",      # 257 컨트롤러 연결 상태 (1:True, 0:False)
    "servo_status",     # 258 서보 On/Off (1:On, 0:Off)
    "emergency_stop",   # 259 비상정지 (1:True, 0:False)
    "direct_teaching",  # 260 다이렉트 티칭 (1:True, 0:False)
    "safety_stop",      # 261 안전정지 (1:True, 0:False)
    "manual_control",   # 262 수동모드 (1:True, 0:False)
]

JOINT_FIELDS = []
for _axis in range(1, 7):
    JOINT_FIELDS += [
        f"joint{_axis}_angle",     # 300~305, 1/10 degree
        f"joint{_axis}_velocity",  # 310~315, 1/10 degree/s
        f"joint{_axis}_current",   # 320~325, mA
        f"joint{_axis}_temp",      # 330~335, 섭씨
    ]

TCP_FIELDS = ["tcp_x", "tcp_y", "tcp_z", "tcp_rx", "tcp_ry", "tcp_rz"]  # 400~405

CURRENT_FIELDS = ["power", "voltage", "current"]  # 500(1/10 W), 501(mV), 502(mA)

DIGITAL_INPUT_FIELDS = ["gripper_status"]
DIGITAL_OUPUT_FIELDS = ["gripper_control"]

FIELDNAMES = ["timestamp"] + ROBOT_STATE_FIELDS + JOINT_FIELDS + TCP_FIELDS + CURRENT_FIELDS + DIGITAL_INPUT_FIELDS + DIGITAL_OUPUT_FIELDS


USE_INPUT_REGISTERS = True


def _read_holding(client, address, count):
    """pymodbus 버전마다 유닛ID 키워드 이름이 달라서
    (구버전: unit= -> slave= -> 최신버전: device_id=) 순서대로 다 시도해본다."""
    read_fn = client.read_input_registers if USE_INPUT_REGISTERS else client.read_holding_registers
    for kwargs in (
        {"count": count, "device_id": MODBUS_UNIT_ID},  # pymodbus 3.8+ (최신)
        {"count": count, "slave": MODBUS_UNIT_ID},       # pymodbus 3.x 중간 버전들
        {"count": count, "unit": MODBUS_UNIT_ID},        # pymodbus 2.x
    ):
        try:
            return read_fn(address, **kwargs)
        except TypeError:
            continue
    return read_fn(address, count=count)


def _to_signed(raw):
    """Modbus 레지스터는 기본 unsigned 16bit라서, 음수가 나올 수 있는 값은 직접 보정."""
    return raw - 65536 if raw > 32767 else raw


def _empty_result(fields):
    return {name: "" for name in fields}


def read_robot_state(client):
    """Robot State 그룹 (257~262): 서보/비상정지/안전정지 등 상태값. 전부 0 또는 1."""
    protocol_address = 257 - ADDRESS_BASE
    try:
        resp = _read_holding(client, protocol_address, len(ROBOT_STATE_FIELDS))
    except Exception as e:
        log(f"[modbus] Robot State 읽기 실패: {e}")
        return _empty_result(ROBOT_STATE_FIELDS)

    if resp is None or resp.isError():
        log(f"[modbus] Robot State 읽기 실패 (주소 {protocol_address}, 개수 {len(ROBOT_STATE_FIELDS)}): {resp}")
        return _empty_result(ROBOT_STATE_FIELDS)

    regs = resp.registers
    return {name: regs[i] for i, name in enumerate(ROBOT_STATE_FIELDS)}


def _read_joint_block(client, start_address, count, block_name):
    """Joint 하위 블록(각도/속도/전류/온도) 하나를 6개씩 따로 읽는다.
    300~335 사이에 빈 구간(306~309 등)이 있어서 한 번에 36개로 묶어 읽으면
    그 빈 구간 때문에 전체가 거부되므로, 블록별로 나눠서 읽는다."""
    protocol_address = start_address - ADDRESS_BASE
    try:
        resp = _read_holding(client, protocol_address, count)
    except Exception as e:
        log(f"[modbus] Joint-{block_name} 읽기 실패: {e}")
        return None
    if resp is None or resp.isError():
        log(f"[modbus] Joint-{block_name} 읽기 실패 (주소 {protocol_address}, 개수 {count}): {resp}")
        return None
    return resp.registers


def read_joint(client):
    """Joint 그룹 (300~335): 6축 각도/각속도/전류/온도. 블록별(6개씩)로 따로 읽는다."""
    angle_regs = _read_joint_block(client, 300, 6, "각도")
    velocity_regs = _read_joint_block(client, 310, 6, "각속도")
    current_regs = _read_joint_block(client, 320, 6, "전류")
    temp_regs = _read_joint_block(client, 330, 6, "온도")

    result = {}
    for axis in range(1, 7):
        idx = axis - 1
        result[f"joint{axis}_angle"] = _to_signed(angle_regs[idx]) * 0.1 if angle_regs else ""
        result[f"joint{axis}_velocity"] = _to_signed(velocity_regs[idx]) * 0.1 if velocity_regs else ""
        result[f"joint{axis}_current"] = _to_signed(current_regs[idx]) if current_regs else ""
        result[f"joint{axis}_temp"] = temp_regs[idx] if temp_regs else ""
    return result


def read_tcp(client):
    """TCP 그룹 (400~405): TCP 좌표 x,y,z,rx,ry,rz. 좌표/각도 모두 1/10 단위라 0.1 곱함."""
    protocol_address = 400 - ADDRESS_BASE
    try:
        resp = _read_holding(client, protocol_address, len(TCP_FIELDS))
    except Exception as e:
        log(f"[modbus] TCP 읽기 실패: {e}")
        return _empty_result(TCP_FIELDS)

    if resp is None or resp.isError():
        log(f"[modbus] TCP 읽기 실패 (주소 {protocol_address}, 개수 {len(TCP_FIELDS)}): {resp}")
        return _empty_result(TCP_FIELDS)

    regs = resp.registers
    return {name: _to_signed(regs[i]) * 0.1 for i, name in enumerate(TCP_FIELDS)}


def read_current(client):
    """Current 그룹 (500~502): 소비전력(500, 1/10 W), 평균전압(501, mV), 총전류(502, mA)."""
    protocol_address = 500 - ADDRESS_BASE
    try:
        resp = _read_holding(client, protocol_address, len(CURRENT_FIELDS))
    except Exception as e:
        log(f"[modbus] Current 읽기 실패: {e}")
        return _empty_result(CURRENT_FIELDS)

    if resp is None or resp.isError():
        log(f"[modbus] Current 읽기 실패 (주소 {protocol_address}, 개수 {len(CURRENT_FIELDS)}): {resp}")
        return _empty_result(CURRENT_FIELDS)

    regs = resp.registers
    return {
        "power": regs[0] * 0.1,
        "voltage": regs[1],
        "current": regs[2],
    }
    
def read_digital_input(client):
    """Digital Input 그룹: Digital Input 1번(21)"""
    protocol_address = 21 - ADDRESS_BASE
    try:
        resp = _read_holding(client, protocol_address, len(DIGITAL_INPUT_FIELDS))
    except Exception as e:
        log(f"[modbus] Digital Input 읽기 실패: {e}")
        return _empty_result(DIGITAL_INPUT_FIELDS)

    if resp is None or resp.isError():
        log(f"[modbus] Digital Input 읽기 실패 (주소 {protocol_address}, 개수 {len(DIGITAL_INPUT_FIELDS)}): {resp}")
        return _empty_result(DIGITAL_INPUT_FIELDS)

    regs = resp.registers
    return {"gripper_status": regs[0]}

def read_digital_output(client):
    """Digital output 그룹: Digital Output 1번(2)."""
    protocol_address = 2 - ADDRESS_BASE
    try:
        resp = _read_holding(client, protocol_address, len(DIGITAL_OUPUT_FIELDS))
    except Exception as e:
        log(f"[modbus] Digital Output 읽기 실패: {e}")
        return _empty_result(DIGITAL_OUPUT_FIELDS)

    if resp is None or resp.isError():
        log(f"[modbus] Digital Output 읽기 실패 (주소 {protocol_address}, 개수 {len(DIGITAL_OUPUT_FIELDS)}): {resp}")
        return _empty_result(DIGITAL_OUPUT_FIELDS)

    regs = resp.registers
    return {"gripper_control": regs[0] % 16}
    
def read_modbus_registers(client):
    """Robot State / Joint / TCP / Current / Digital IO 5개 그룹을 각각 읽어서 한 행(row)으로 합친다."""
    result = {}
    result.update(read_robot_state(client))
    result.update(read_joint(client))
    result.update(read_tcp(client))
    result.update(read_current(client))
    result.update(read_digital_input(client))
    result.update(read_digital_output(client))
    return result


def current_window_start(dt):
    """카메라 ffmpeg의 -segment_atclocktime과 똑같은 기준으로, SEGMENT_MINUTES 단위
    정각 경계(0,10,20,30,40,50분 등)로 맞춘 '현재 구간의 시작 시각'을 반환한다.
    로봇 CSV도 이 경계가 바뀌는 시점에 저장하면 영상 segment 끊기는 시점과 항상 일치한다."""
    minute = (dt.minute // SEGMENT_MINUTES) * SEGMENT_MINUTES
    return dt.replace(minute=minute, second=0, microsecond=0)


def row_to_csv(row):
    """행 하나를 CSV 한 줄(문자열)로 바꾼다. dict 그대로 쌓으면 10분에 로봇 1대당 200MB 이상
    차지하므로, 문자열로 바꿔서 쌓는다."""
    line = io.StringIO()
    csv.DictWriter(line, fieldnames=FIELDNAMES).writerow(row)
    return line.getvalue()


def flush_buffer(day_dir, buffer, window_start, robot_name):
    """buffer(이번 10분 구간에 쌓인 행들)를 영상 segment처럼 독립된 새 CSV 파일 하나로 저장한다. 
    저장경로는 영상저장경로와 동일"""
    if not buffer:
        return

    filename = window_start.strftime(f"%Y%m%d_%Hh_%Mm_{FILE_INFO}_{robot_name}.csv")
    path = os.path.join(day_dir, filename)

    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        csv.DictWriter(f, fieldnames=FIELDNAMES).writeheader()
        f.writelines(buffer)


def new_robot_state():
    """로봇 스레드가 재시작돼도 유지되어야 하는 데이터. 스레드 밖(main)에서 만들어 넘겨준다."""
    return {
        "client": None,     # 마지막으로 쓴 Modbus 연결 (재시작 시 이전 연결을 닫기 위해 보관)
        "window": None,     # 지금 쌓고 있는 구간의 시작 시각
        "buffer": [],       # 지금 구간에 쌓인 CSV 줄들
        "pending": [],      # 아직 저장하지 못한 구간들 [(구간 시작 시각, CSV 줄들), ...]
        "next_retry": 0.0,  # 저장 실패 후 다음 재시도 시각 (time.monotonic 기준)
    }


def close_window(state, robot_name):
    """지금 구간을 마감해서 저장 대기열(pending)로 옮긴다."""
    if state["buffer"]:
        state["pending"].append((state["window"], state["buffer"]))
        state["buffer"] = []
        state["next_retry"] = 0.0
    while len(state["pending"]) > MAX_PENDING_SEGMENTS:
        lost_window, lost_rows = state["pending"].pop(0)
        log(f"[{robot_name}] [경고] 저장 실패가 계속되어 {lost_window:%Y-%m-%d %H:%M} 구간 {len(lost_rows)}행을 버립니다.")


def save_pending(state, robot_name):
    """대기 중인 구간을 오래된 것부터 저장한다. 실패하면 버리지 않고 SAVE_RETRY_SEC 후 다시 시도한다."""
    while state["pending"]:
        window, rows = state["pending"][0]
        try:
            # NAS가 빠진 상태에서 쓰면 라즈베리파이 SD카드에 저장되므로 먼저 확인
            if not os.path.ismount(MOUNT_PATH):
                raise OSError(f"NAS가 마운트되어 있지 않습니다: {MOUNT_PATH}")
            flush_buffer(build_day_dir(BASE_DIR, window), rows, window, robot_name)
        except Exception as e:
            log(f"[{robot_name}] {datetime.now():%Y-%m-%d %H:%M:%S} CSV 저장 실패 ({window:%H:%M} 구간, "
                f"대기 {len(state['pending'])}개): {e!r} -> {SAVE_RETRY_SEC}초 후 재시도")
            state["next_retry"] = time.monotonic() + SAVE_RETRY_SEC
            return
        state["pending"].pop(0)
        log(f"[{robot_name}] CSV 저장 완료: {window:%Y-%m-%d %H:%M} 구간 {len(rows)}행")


def poll_robot(robot_ip, robot_name, stop_event, state):
    """로봇 한 대를 담당하는 폴링 루프. POLL_INTERVAL_SEC마다 읽어서 버퍼에 쌓고,
    영상 segment와 똑같이 SEGMENT_MINUTES(정각 10분 등) 경계가 바뀔 때 CSV로 저장한다."""
    log(f"[{robot_name}] 스레드 시작 {datetime.now().strftime('%H:%M:%S.%f')[:-3]} (여기서부터 이 로봇 혼자 Modbus 연결 시도)")
    if ModbusTcpClient is None:
        log(f"[{robot_name}] pymodbus 미설치로 통신을 시작할 수 없습니다. (pip install pymodbus)")
        return

    if state["client"] is not None:  # 예외로 죽었다가 재시작된 경우, 이전 연결을 먼저 정리
        try:
            state["client"].close()
        except Exception:
            pass
    client = state["client"] = ModbusTcpClient(robot_ip, port=MODBUS_PORT)

    # 1회 폴링(Robot State+Joint 4블록+TCP+Current+Digital IO 2개 = 총 9번 요청) 실제 소요시간 측정용
    read_duration_sum = 0.0
    read_duration_count = 0

    log(f"[{robot_name}] 로봇 통신 시작 -> {robot_ip}:{MODBUS_PORT}, "
          f"{POLL_INTERVAL_SEC}초 주기로 읽어서 {SEGMENT_MINUTES}분(영상 segment) 경계마다 CSV 저장")

    while not stop_event.is_set():
        now = datetime.now()
        window = current_window_start(now)

        if window != state["window"]:
            close_window(state, robot_name)
            state["window"] = window

        if state["pending"] and time.monotonic() >= state["next_retry"]:
            save_pending(state, robot_name)

        try:
            if not client.is_socket_open():
                client.connect()
        except Exception as e:
            log(f"[{robot_name}] 연결 실패: {e}")

        row = {"timestamp": now.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]}
        if client.is_socket_open():
            read_start = time.perf_counter()
            row.update(read_modbus_registers(client))
            read_elapsed = time.perf_counter() - read_start
            read_duration_sum += read_elapsed
            read_duration_count += 1
            if read_duration_count >= 100:
                avg_ms = (read_duration_sum / read_duration_count) * 1000
                max_hz = 1000 / avg_ms if avg_ms > 0 else float("inf")
                log(f"[{robot_name}] 1회 폴링(9번 요청) 평균 소요시간: {avg_ms:.1f} ms "
                      f"-> 이 장비/네트워크에서 낼 수 있는 이론적 최대 속도 ~{max_hz:.1f}회/초")
                read_duration_sum = 0.0
                read_duration_count = 0
        else:
            for name in FIELDNAMES[1:]:
                row[name] = ""

        state["buffer"].append(row_to_csv(row))

        if stop_event.wait(timeout=POLL_INTERVAL_SEC):
            break

    log(f"[{robot_name}] 종료 신호 수신. 남은 데이터 저장 중...")
    close_window(state, robot_name)
    save_pending(state, robot_name)
    if state["pending"]:
        log(f"[{robot_name}] [경고] 저장하지 못한 구간 {len(state['pending'])}개가 남은 채 종료합니다.")
    try:
        client.close()
    except Exception:
        pass
    log(f"[{robot_name}] 종료 완료.")


def main():
    # NAS 마운트 확인
    if not os.path.ismount(MOUNT_PATH):
        print(f"[ERROR] NAS가 마운트되어 있지 않습니다: {MOUNT_PATH}")
        sys.exit(1)

     # NAS 저장 폴더 생성 및 확인
    try:
        if not os.path.isdir(BASE_DIR):
            os.makedirs(BASE_DIR, exist_ok=True)
            print(f"[INFO] NAS 저장 폴더 생성: {BASE_DIR}")
        else:
            print(f"[INFO] NAS 저장 폴더 확인: {BASE_DIR}")

    except OSError as e:
        print(f"[ERROR] NAS 저장 폴더 생성 실패: {e}")
        sys.exit(1)

    print(f"[INFO] NAS 저장 경로: {BASE_DIR}")
    
    stop_event = threading.Event()
    threads = []

    print(f"[main] 스레드 생성 시작 {datetime.now().strftime('%H:%M:%S.%f')[:-3]}")

    for camera_ip, camera_name in CAMERAS:
        t = threading.Thread(target=run_forever, args=(camera_name, stop_event, record_camera,
                                                       camera_ip, camera_name, stop_event), daemon=True)
        t.start()
        threads.append(t)

    for robot_ip, robot_name in ROBOTS:
        t = threading.Thread(target=run_forever, args=(robot_name, stop_event, poll_robot,
                                                       robot_ip, robot_name, stop_event, new_robot_state()), daemon=True)
        t.start()
        threads.append(t)

    print(f"[main] 스레드 생성 끝 {datetime.now().strftime('%H:%M:%S.%f')[:-3]} (총 {len(threads)}개 모두 던져짐)")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\n[종료] 프로그램을 종료합니다. 모든 카메라/로봇을 안전하게 마무리하는 중...")
        stop_event.set()
        for t in threads:
            t.join(timeout=15)
        print("[종료] 완료되었습니다.")


if __name__ == "__main__":
    main()
