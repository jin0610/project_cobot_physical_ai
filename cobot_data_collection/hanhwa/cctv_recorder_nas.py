import subprocess
import os
import csv
import time
import threading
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
if len(sys.argv) != 6:
    #print("사용법: python3 cctv_recorder.py <frontIP|-> <sideIP|-> <ROBOT1_IP|-> <ROBOT2_IP|->")
    #print("예시:   python3 cctv_recorder.py 192.168.10.50 192.168.10.51 192.168.20.10 192.168.20.11")
    # print("예시:   python3 cctv_recorder.py 192.168.0.40 192.168.0.41 192.168.0.221 - ")
    # print("사용법: python3 cctv_recorder_nas.py <frontIP|-> <sideIP|-> <ROBOT1_IP|-> <ROBOT2_IP|-> <NAS_FOLDER>")
    print("예시: python3 cctv_recorder_nas.py 192.168.10.40 192.168.10.41 192.168.10.220 - hcr_5_1_cctv")
    sys.exit(1)

FRONT_IP = sys.argv[1]
SIDE_IP = sys.argv[2]
ROBOT1_IP = sys.argv[3]
ROBOT2_IP = sys.argv[4]
NAS_FOLDER = sys.argv[5]

if not NAS_FOLDER.strip() or NAS_FOLDER in (".", "..") or "/" in NAS_FOLDER or "\\" in NAS_FOLDER:
    print("[ERROR] 올바른 NAS 폴더명을 입력해주세요.")
    sys.exit(1)

CAMERAS = []
if FRONT_IP != "-":
    CAMERAS.append((FRONT_IP, "front"))
if SIDE_IP != "-":
    CAMERAS.append((SIDE_IP, "side"))

ROBOTS = []
if ROBOT1_IP != "-":
    ROBOTS.append((ROBOT1_IP, "robot1"))
if ROBOT2_IP != "-":
    ROBOTS.append((ROBOT2_IP, "robot2"))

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
    output_pattern = os.path.join(day_dir, f"%Y%m%d_%Hh_%Mm_{camera_name}.mp4")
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
        print("[경고] ffmpeg가 응답하지 않아 강제 종료합니다.")
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


def record_camera(camera_ip, camera_name, stop_event):
    """카메라 한 대를 담당하는 녹화 루프. front/side 각각 스레드로 동시에 돈다."""
    print(f"[{camera_name}] 스레드 시작 {datetime.now().strftime('%H:%M:%S.%f')[:-3]} (여기서부터 이 카메라 혼자 RTSP 연결 시도)")
    rtsp_url = build_rtsp_url(camera_ip, camera_name)
    #save_dir = os.path.join(BASE_DIR, camera_name)  # front 또는 side
    save_dir = BASE_DIR  # front/side/robot 전부 같은 날짜 폴더에 모으고, 파일명으로만 구분
    os.makedirs(save_dir, exist_ok=True)

    while not stop_event.is_set():
        today = datetime.now().date()
        day_dir = build_day_dir(save_dir, datetime.now())
        proc = start_ffmpeg(rtsp_url, day_dir, camera_name)
        print(f"[{camera_name}] 녹화 시작 -> {day_dir} 에 {SEGMENT_MINUTES}분 단위로 H.264 저장")

        while True:
            if stop_event.wait(timeout=5):
                print(f"[{camera_name}] 종료 신호 수신. 안전하게 마무리하는 중...")
                stop_ffmpeg_gracefully(proc)
                print(f"[{camera_name}] 종료 완료.")
                return

            if proc.poll() is not None:
                print(f"[{camera_name}] ffmpeg 종료 (code={proc.returncode}). "
                      f"{RECONNECT_WAIT_SEC}초 후 재연결합니다.")
                break

            if datetime.now().date() != today:
                print(f"[{camera_name}] 날짜가 바뀜.")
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
# 메모리맵(HCR5) 기준, Robot State / Joint / TCP / Current 4개 그룹을
# 각각 별도 함수로 읽어온다. 그룹마다 주소가 이어져 있어서(연속 주소) 그룹당
# Modbus 호출 1번으로 한번에 읽는다 (매 1초마다 그룹당 1회, 총 4회 호출).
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

FIELDNAMES = ["timestamp"] + ROBOT_STATE_FIELDS + JOINT_FIELDS + TCP_FIELDS + CURRENT_FIELDS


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
        print(f"[modbus] Robot State 읽기 실패: {e}")
        return _empty_result(ROBOT_STATE_FIELDS)

    if resp is None or resp.isError():
        print(f"[modbus] Robot State 읽기 실패 (주소 {protocol_address}, 개수 {len(ROBOT_STATE_FIELDS)}): {resp}")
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
        print(f"[modbus] Joint-{block_name} 읽기 실패: {e}")
        return None
    if resp is None or resp.isError():
        print(f"[modbus] Joint-{block_name} 읽기 실패 (주소 {protocol_address}, 개수 {count}): {resp}")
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
        print(f"[modbus] TCP 읽기 실패: {e}")
        return _empty_result(TCP_FIELDS)

    if resp is None or resp.isError():
        print(f"[modbus] TCP 읽기 실패 (주소 {protocol_address}, 개수 {len(TCP_FIELDS)}): {resp}")
        return _empty_result(TCP_FIELDS)

    regs = resp.registers
    return {name: _to_signed(regs[i]) * 0.1 for i, name in enumerate(TCP_FIELDS)}


def read_current(client):
    """Current 그룹 (500~502): 소비전력(500, 1/10 W), 평균전압(501, mV), 총전류(502, mA)."""
    protocol_address = 500 - ADDRESS_BASE
    try:
        resp = _read_holding(client, protocol_address, len(CURRENT_FIELDS))
    except Exception as e:
        print(f"[modbus] Current 읽기 실패: {e}")
        return _empty_result(CURRENT_FIELDS)

    if resp is None or resp.isError():
        print(f"[modbus] Current 읽기 실패 (주소 {protocol_address}, 개수 {len(CURRENT_FIELDS)}): {resp}")
        return _empty_result(CURRENT_FIELDS)

    regs = resp.registers
    return {
        "power": regs[0] * 0.1,
        "voltage": regs[1],
        "current": regs[2],
    }


def read_modbus_registers(client):
    """Robot State / Joint / TCP / Current 4개 그룹을 각각 읽어서 한 행(row)으로 합친다."""
    result = {}
    result.update(read_robot_state(client))
    result.update(read_joint(client))
    result.update(read_tcp(client))
    result.update(read_current(client))
    return result


def current_window_start(dt):
    """카메라 ffmpeg의 -segment_atclocktime과 똑같은 기준으로, SEGMENT_MINUTES 단위
    정각 경계(0,10,20,30,40,50분 등)로 맞춘 '현재 구간의 시작 시각'을 반환한다.
    로봇 CSV도 이 경계가 바뀌는 시점에 저장하면 영상 segment 끊기는 시점과 항상 일치한다."""
    minute = (dt.minute // SEGMENT_MINUTES) * SEGMENT_MINUTES
    return dt.replace(minute=minute, second=0, microsecond=0)


def flush_buffer(day_dir, buffer, window_start, robot_name):
    """buffer(이번 10분 구간에 쌓인 행들)를 영상 segment처럼 독립된 새 CSV 파일 하나로 저장한다. 
    저장경로는 영성저장경로와 동일"""
    if not buffer:
        return

    filename = window_start.strftime(f"%Y%m%d_%Hh_%Mm_{robot_name}.csv")
    path = os.path.join(day_dir, filename)

    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
        writer.writeheader()
        for row in buffer:
            writer.writerow(row)


def poll_robot(robot_ip, robot_name, stop_event):
    """로봇 한 대를 담당하는 폴링 루프. POLL_INTERVAL_SEC마다 읽어서 버퍼에 쌓고,
    영상 segment와 똑같이 SEGMENT_MINUTES(정각 10분 등) 경계가 바뀔 때 CSV로 저장한다."""
    print(f"[{robot_name}] 스레드 시작 {datetime.now().strftime('%H:%M:%S.%f')[:-3]} (여기서부터 이 로봇 혼자 Modbus 연결 시도)")
    if ModbusTcpClient is None:
        print(f"[{robot_name}] pymodbus 미설치로 통신을 시작할 수 없습니다. (pip install pymodbus)")
        return

    save_dir = BASE_DIR  # front/side/robot 전부 같은 날짜 폴더에 모으고, 파일명으로만 구분
    #save_dir = os.path.join(BASE_DIR, "robot")
    os.makedirs(save_dir, exist_ok=True)

    client = ModbusTcpClient(robot_ip, port=MODBUS_PORT)

    buffer = []
    current_day_dir = None
    today = None
    current_window = None  # 지금 몇 번째 SEGMENT_MINUTES 구간인지 (영상 segment와 동기화용)

    # 1회 폴링(Robot State+Joint 4블록+TCP+Current = 총 7번 요청) 실제 소요시간 측정용
    read_duration_sum = 0.0
    read_duration_count = 0

    print(f"[{robot_name}] 로봇 통신 시작 -> {robot_ip}:{MODBUS_PORT}, "
          f"{POLL_INTERVAL_SEC}초 주기로 읽어서 {SEGMENT_MINUTES}분(영상 segment) 경계마다 CSV 저장")

    while not stop_event.is_set():
        now = datetime.now()
        window = current_window_start(now)

        if current_window is None:
            current_window = window
            today = now.date()
            current_day_dir = build_day_dir(save_dir, now)
        elif window != current_window:
            if buffer:
                flush_buffer(current_day_dir, buffer, current_window, robot_name)
                buffer = []
            current_window = window
            if now.date() != today:
                today = now.date()
                current_day_dir = build_day_dir(save_dir, now)
                print(f"[{robot_name}] 날짜가 바뀜 -> {current_day_dir}")

        try:
            if not client.is_socket_open():
                client.connect()
        except Exception as e:
            print(f"[{robot_name}] 연결 실패: {e}")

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
                print(f"[{robot_name}] 1회 폴링(7번 요청) 평균 소요시간: {avg_ms:.1f} ms "
                      f"-> 이 장비/네트워크에서 낼 수 있는 이론적 최대 속도 ~{max_hz:.1f}회/초")
                read_duration_sum = 0.0
                read_duration_count = 0
        else:
            for name in FIELDNAMES[1:]:
                row[name] = ""

        buffer.append(row)

        if stop_event.wait(timeout=POLL_INTERVAL_SEC):
            break

    print(f"[{robot_name}] 종료 신호 수신. 남은 데이터 저장 중...")
    if buffer:
        flush_buffer(current_day_dir, buffer, current_window, robot_name)
    try:
        client.close()
    except Exception:
        pass
    print(f"[{robot_name}] 종료 완료.")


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
        t = threading.Thread(target=record_camera, args=(camera_ip, camera_name, stop_event), daemon=True)
        t.start()
        threads.append(t)

    for robot_ip, robot_name in ROBOTS:
        t = threading.Thread(target=poll_robot, args=(robot_ip, robot_name, stop_event), daemon=True)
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
