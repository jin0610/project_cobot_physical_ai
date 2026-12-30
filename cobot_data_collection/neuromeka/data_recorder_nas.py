"""
실행: python3 data_recorder_nas.py <frontIP|-> <sideIP|-> <ROBOT_IP> <시나리오|-> [NAS_FOLDER]
예시: python3 data_recorder_nas.py 192.168.0.60 192.168.0.61 192.168.0.230 neuro_s1

종료: Ctrl+C, 또는 nohup으로 띄웠으면  pkill -f data_recorder_nas.py
"""
import os
import subprocess
import sys
import csv
import time
import threading
import importlib
import signal
from datetime import datetime
from robot_utils import Robot

# ===== 전달인자 (front -> side -> robot 순서) =====
# IP 대신 "-"를 입력하면 해당 카메라 생략, 시나리오 대신 "-"를 입력하면 수집/녹화만
if len(sys.argv) not in (5, 6):
    print("사용법: python3 data_recorder_nas.py <frontIP|-> <sideIP|-> <ROBOT_IP> <시나리오|-> [NAS_FOLDER]")
    sys.exit(1)

FRONT_IP = sys.argv[1]
SIDE_IP = sys.argv[2]
ROBOT_IP = sys.argv[3]
SCENARIO_NAME = sys.argv[4]
NAS_FOLDER = sys.argv[5] if len(sys.argv) == 6 else None

if NAS_FOLDER is not None:
    if not NAS_FOLDER.strip() or NAS_FOLDER in (".", "..") or "/" in NAS_FOLDER or "\\" in NAS_FOLDER:
        print("[ERROR] 올바른 NAS 폴더명을 입력해주세요.")
        sys.exit(1)

# 시나리오 불러오기 (로봇 연결 전에 먼저 확인)
SCENARIO = None
if SCENARIO_NAME != "-":
    module_name = SCENARIO_NAME[:-3] if SCENARIO_NAME.endswith(".py") else SCENARIO_NAME
    try:
        SCENARIO = importlib.import_module(module_name)
    except ImportError as e:
        print(f"[ERROR] 시나리오 '{module_name}' 을(를) 불러오지 못했습니다: {e}")
        sys.exit(1)
    if not callable(getattr(SCENARIO, "run", None)):
        print(f"[ERROR] 시나리오 '{module_name}' 에 run(robot, stop) 함수가 없습니다.")
        sys.exit(1)

CAMERAS = []
if FRONT_IP != "-":
    CAMERAS.append((FRONT_IP, "front"))
if SIDE_IP != "-":
    CAMERAS.append((SIDE_IP, "side"))

# ===== 설정 =====
SEGMENT_MINUTES = 10                                                             # 저장 단위(분)
MOUNT_PATH = "/mnt/nas/cctv"                                                     # NAS 마운트 경로
BASE_DIR = os.path.join(MOUNT_PATH, NAS_FOLDER) if NAS_FOLDER else MOUNT_PATH    # 저장 기준 폴더
#BASE_DIR = "/home/pi/cctv"                                                      # 저장 기준 폴더(테스트 용)
ROBOT_FILE_NAME = "robot1"                                                       # 파일명 끝 (YYYYMMDD_HHh_MMm_robot1.csv)
RECONNECT_WAIT_SEC = 20                                                          # 카메라 재연결 시도 간격(초)
FFMPEG_PATH = "ffmpeg"                                                           # 리눅스 경로지정 안해도됨

# 카메라별로 계정/비밀번호가 다른 경우 각각 따로 지정
CAMERA_CREDENTIALS = {
    "front": ("admin", "sd!!2828"),
    "side": ("admin", "sd!!2828"),
}

# ===== CSV 컬럼: 한화 40개(순서 고정) + 뉴로메카 추가 =====
XYZ = ["x", "y", "z", "rx", "ry", "rz"]
STATUS_KEYS = ["ready", "busy", "movedone", "home", "zero", "resetting",
               "teaching", "direct_teaching", "emergency", "collision", "error"]
HEADER = (["timestamp", "conn_status", "servo_status", "emergency_stop",
           "direct_teaching", "safety_stop", "manual_control"]
          + [f"joint{j}_{k}" for j in range(1, 7) for k in ("angle", "velocity", "current", "temp")]
          + [f"tcp_{a}" for a in XYZ] + ["power", "voltage", "current"]
          # ---- 여기부터 뉴로메카 추가 ----
          + [f"joint{j}_torque" for j in range(1, 7)]
          + [f"tcp_v{a}" for a in XYZ]
          + [f"status_{k}" for k in STATUS_KEYS])

stop = threading.Event()


def build_day_dir(save_dir, dt):
    # 폴더 생성 년/월/일
    day_dir = os.path.join(save_dir, dt.strftime("%Y"), dt.strftime("%m"), dt.strftime("%d"))
    os.makedirs(day_dir, exist_ok=True)
    return day_dir


# ===== CCTV 녹화 (cctv_only_recorder_nas.py 그대로) =====
def build_rtsp_url(camera_ip, camera_name):
    user, password = CAMERA_CREDENTIALS[camera_name]
    #return f"rtsp://{user}:{password}@{camera_ip}:554/trackID=1"                       # ip주소(IDIS사 cctv url)
    return f"rtsp://{user}:{password}@{camera_ip}:554/ISAPI/Streaming/channels/101"    # ip주소(하이크비전 cctv url)
    #return f"rtsp://{user}:{password}@{camera_ip}:554/profile1/media.smp"               # ip주소(samsung cctv)


def start_ffmpeg(rtsp_url, day_dir, camera_name):
    """ffmpeg를 실행해 RTSP 스트림을 H.264 그대로 지정한 간격으로 파일 분할 저장."""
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
            proc.wait()


def record_camera(camera_ip, camera_name, stop_event):
    """카메라 한 대를 담당하는 녹화 루프. front/side 각각 스레드로 동시에 돈다."""
    print(f"[{camera_name}] 스레드 시작 {datetime.now().strftime('%H:%M:%S.%f')[:-3]} (여기서부터 이 카메라 혼자 RTSP 연결 시도)")
    rtsp_url = build_rtsp_url(camera_ip, camera_name)
    save_dir = BASE_DIR
    #save_dir = os.path.join(BASE_DIR, camera_name)  # front 또는 side
    os.makedirs(save_dir, exist_ok=True)

    while not stop_event.is_set():
        today = datetime.now().date()
        day_dir = build_day_dir(save_dir, datetime.now())
        try:
            proc = start_ffmpeg(rtsp_url, day_dir, camera_name)
        except OSError as e:
            print(f"[{camera_name}] FFmpeg 실행 실패: {e}")
            stop_event.wait(RECONNECT_WAIT_SEC)
            continue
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

        stop_event.wait(RECONNECT_WAIT_SEC)


# ===== 로봇 데이터 수집 =====
def read_row(robot):
    now = datetime.now()
    st = robot.call("get_robot_status")
    q, qd = robot.call("get_joint_pos"), robot.call("get_joint_vel")
    p, v = robot.call("get_task_pos"), robot.call("get_task_vel")
    tau = robot.call("get_control_torque")

    row = dict.fromkeys(HEADER, 0)            # 뉴로메카에 없는 한화 항목은 0
    row["timestamp"] = now.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    row["conn_status"] = 1
    row["servo_status"] = int(bool(st.get("ready")))
    row["emergency_stop"] = int(bool(st.get("emergency")))
    row["direct_teaching"] = int(bool(st.get("direct_teaching")))
    for j in range(6):
        row[f"joint{j+1}_angle"] = q[j]
        row[f"joint{j+1}_velocity"] = qd[j]
        row[f"joint{j+1}_torque"] = tau[j]
    for i, a in enumerate(XYZ):
        row[f"tcp_{a}"] = round(p[i] * 1000, 4) if i < 3 else p[i]   # m -> mm (한화 단위)
        row[f"tcp_v{a}"] = v[i]
    for k in STATUS_KEYS:
        row[f"status_{k}"] = int(bool(st.get(k)))
    return now, row


def save(rows, start):
    """10분 구간 데이터를 CSV 1개로 저장. 경로: BASE_DIR/YYYY/MM/DD/YYYYMMDD_HHh_MMm_robot1.csv"""
    if not rows:
        return
    # day_dir = build_day_dir(os.path.join(BASE_DIR, "robot"), start)
    day_dir = build_day_dir(BASE_DIR, start)
    path = os.path.join(day_dir, start.strftime(f"%Y%m%d_%Hh_%Mm_{ROBOT_FILE_NAME}.csv"))
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=HEADER)
        w.writeheader()
        w.writerows(rows)
    print("저장:", path, len(rows), "행")


def collect(robot):
    rows, window = [], None
    while not stop.is_set():
        try:
            now, row = read_row(robot)
        except Exception as e:
            print("수집 실패:", e)
            time.sleep(1)
            continue
        w = now.replace(minute=now.minute // SEGMENT_MINUTES * SEGMENT_MINUTES, second=0, microsecond=0)
        if window and w != window:                 # 10분 경계 -> 저장
            save(rows, window)
            rows = []
        window = w
        rows.append(row)
    save(rows, window)                             # 종료 시 남은 것 저장


def on_terminate(signum, frame):
    """kill(SIGTERM) / 터미널·SSH 끊김(SIGHUP)도 Ctrl+C와 똑같이 처리:
    stop_motion -> CSV 저장 -> ffmpeg 마무리 -> 연결 해제.
    정리 도중 같은 신호가 또 와도 끊기지 않게 이후 신호는 무시한다.
    (kill -9 는 프로그램이 받을 수 없어서 정리 없이 바로 죽음)"""
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    print(f"[INFO] 종료 신호 수신 ({signal.Signals(signum).name})")
    raise KeyboardInterrupt


def main():
    # kill / pkill 로 한 번에 종료 (Ctrl+C와 같은 정리 과정)
    signal.signal(signal.SIGTERM, on_terminate)
    if signal.getsignal(signal.SIGHUP) != signal.SIG_IGN:   # nohup 으로 실행하면 SSH 끊겨도 계속 돌도록 그대로 둠
        signal.signal(signal.SIGHUP, on_terminate)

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

    # 카메라 녹화 시작 (카메라마다 스레드 1개, 로봇과 무관하게 계속 녹화)
    if CAMERAS:
        try:
            subprocess.run([FFMPEG_PATH, "-version"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
        except (OSError, subprocess.CalledProcessError) as e:
            print(f"[ERROR] FFmpeg 실행 실패: {e}")
            sys.exit(1)
    cam_threads = []
    for camera_ip, camera_name in CAMERAS:
        ct = threading.Thread(target=record_camera, args=(camera_ip, camera_name, stop), daemon=True)
        ct.start()
        cam_threads.append(ct)

    robot = Robot(ROBOT_IP)
    robot.call("connect")
    t = threading.Thread(target=collect, args=(robot,))   # 로봇 데이터 수집 스레드 (이동과 무관하게 계속)
    t.start()
    try:
        if SCENARIO:
            print(f"[INFO] 시나리오 실행: {SCENARIO.__name__}")
            SCENARIO.run(robot, stop)
            print("[INFO] 시나리오가 끝났습니다.")
        else:
            print("[INFO] 시나리오 없이 수집/녹화만 합니다. 종료: Ctrl+C")
            while not stop.is_set():
                time.sleep(1)
    except KeyboardInterrupt:
        print("종료 중...")
    except Exception as e:
        print("에러:", e)
    finally:
        if SCENARIO:                           # 시나리오가 움직인 경우에만 정지 (수집 전용 모드에서 Conty 동작은 건드리지 않음)
            try:
                robot.call("stop_motion")
            except Exception as e:
                print("stop_motion 실패:", e)
        stop.set()                             # 수집 + 카메라 스레드 모두 종료 신호
        t.join()
        for ct in cam_threads:
            ct.join(timeout=20)                # ffmpeg가 현재 영상 파일을 마무리할 때까지 대기
        robot.call("disconnect")


if __name__ == "__main__":
    main()
