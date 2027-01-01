"""
    뉴로메카 Indy7: CCTV 녹화 + 로봇 데이터 CSV 수집 + 시나리오 실행 

    전달인자 14개 :
        python3 data_recorder_nas_dcp2.py <frontIP|-> <sideIP|-> <ROBOT_IP> <NAS_FOLDER> <시나리오|->
                               <제조사> <모델> <로봇번호> <조건> <방향> <동작> <무게코드> <예비1|-> <예비2|->
    예시:
        python3 data_recorder_nas_dcp2.py 192.168.10.44 192.168.10.45 192.168.10.230 indy7_1 neuro_s1_dcp2 nr indy7 1 1 1 1 0 0 0

    - 설정파일(config_dcp2.ini)과 동일한 위치에 있어야 함.
    - 시나리오 위치 : scenarios 폴더
"""
import os
import subprocess
import sys
import ctypes
import time
import threading
import importlib
import signal
import traceback
from datetime import datetime
from robot_utils_dcp2 import Robot, load_config, read_params, STATUS_FIELDS

STATUS_KEYS = list(STATUS_FIELDS)                   # CSV 의 상태 열 이름

# ===== 전달인자 =====
USAGE = ("사용법: python3 data_recorder_nas_dcp2.py <frontIP|-> <sideIP|-> <ROBOT_IP> <NAS_FOLDER> <시나리오|-> "
         "<제조사> <모델> <로봇번호> <조건> <방향> <동작> <무게코드> <예비1|-> <예비2|->\n"
         "예시: python3 data_recorder_nas_dcp2.py 192.168.10.92 192.168.10.93 192.168.10.241 indy7_2 neuro_s1_dcp2 "
         "nm indy7 2 1 1 1 0 0 0")
if len(sys.argv) != 15:
    print(USAGE)
    sys.exit(1)

FRONT_IP = sys.argv[1]
SIDE_IP = sys.argv[2]
ROBOT_IP = sys.argv[3]
NAS_FOLDER = sys.argv[4]
SCENARIO_NAME = sys.argv[5]
try:
    MANUFACTURER = sys.argv[6]
    MODEL = sys.argv[7]
    ROBOT_NUM = int(sys.argv[8])
    CONDITION = int(sys.argv[9])
    DIRECTION = int(sys.argv[10])
    ACTION_TYPE = int(sys.argv[11])
    WEIGHT_CODE = int(sys.argv[12])
    SPARE01 = int(sys.argv[13]) if sys.argv[13] != "-" else 0
    SPARE02 = int(sys.argv[14]) if sys.argv[14] != "-" else 0
except ValueError:
    print("[ERROR] 8~14번 전달인자는 숫자여야 합니다 (예비1/2는 '-' 가능).")
    print(USAGE)
    sys.exit(1)

FILE_INFO = f"{MANUFACTURER}_{MODEL}_{ROBOT_NUM:02d}_{CONDITION:02d}_{DIRECTION:02d}_{ACTION_TYPE:02d}_{WEIGHT_CODE:07d}_{SPARE01:02d}_{SPARE02:02d}"

if not NAS_FOLDER.strip() or NAS_FOLDER in (".", "..") or "/" in NAS_FOLDER or "\\" in NAS_FOLDER:
    print("[ERROR] 올바른 NAS 폴더명을 입력해주세요.")
    sys.exit(1)

# ===== 설정파일 (이 파일과 같은 폴더의 config_dcp2.ini 를 자동으로 찾음) =====
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config_dcp2.ini")
try:
    CFG = load_config(CONFIG_PATH)
    C = CFG["collect"] if CFG.has_section("collect") else {}
    MOUNT_PATH = C.get("mount_path", "/mnt/nas/cctv")
    ROBOT_FILE_NAME = C.get("robot_file_name", "robot_sensor")
    SEGMENT_MINUTES = int(C.get("segment_minutes", "10"))
    SAMPLE_PERIOD_SEC = float(C.get("sample_period_sec", "0.008"))
    CAMERA_USER = C.get("camera_user", "admin")
    CAMERA_PASSWORD = C.get("camera_password", "sd!!2828")
except Exception as e:
    print(f"[ERROR] 설정파일 오류 ({CONFIG_PATH}): {e!r}")
    sys.exit(1)
CAMERA_CREDENTIALS = {"front": (CAMERA_USER, CAMERA_PASSWORD), "side": (CAMERA_USER, CAMERA_PASSWORD)}

# 시나리오 불러오기 (로봇 연결 전에 먼저 확인)
SCENARIO = None
if SCENARIO_NAME != "-":
    module_name = SCENARIO_NAME[:-3] if SCENARIO_NAME.endswith(".py") else SCENARIO_NAME
    sys.path.insert(0, os.path.join(HERE, "scenarios"))
    try:
        SCENARIO = importlib.import_module(module_name)
        read_params(CFG)
    except ImportError as e:
        print(f"[ERROR] 시나리오 'scenarios/{module_name}.py' 을(를) 불러오지 못했습니다: {e}")
        sys.exit(1)
    except ValueError as e:
        print(f"[ERROR] 설정파일 오류 ({CONFIG_PATH}): {e}")
        sys.exit(1)
    if not callable(getattr(SCENARIO, "Scenario", None)):
        print(f"[ERROR] 시나리오 '{module_name}' 에 class Scenario 가 없습니다.")
        sys.exit(1)

CAMERAS = []
if FRONT_IP != "-":
    CAMERAS.append((FRONT_IP, "front"))
if SIDE_IP != "-":
    CAMERAS.append((SIDE_IP, "side"))

# ===== 고정값 (한화와 동일) =====
BASE_DIR = os.path.join(MOUNT_PATH, NAS_FOLDER)
RECONNECT_WAIT_SEC = 5              # ffmpeg 이 죽었을 때 다시 켜기까지 대기(초). 이 시간만큼 영상이 비므로 짧게
CAMERA_TIMEOUT_SEC = 10             # 카메라에서 아무것도 안 올 때의 제한 시간(초). ffmpeg 이 두 번 기다려서 실제로는 약 20초 뒤에 끊고 다시 연결
THREAD_RESTART_WAIT_SEC = 5         # 스레드가 예외로 죽었을 때 재시작 대기(초)
SAVE_RETRY_SEC = 30                 # CSV 저장 실패 시 재시도 간격(초)
MAX_PENDING_SEGMENTS = 3            # 저장 실패한 CSV 구간을 메모리에 보관할 최대 개수(3개=30분)
FFMPEG_PATH = "ffmpeg"

# ===== CSV 컬럼: 한화 40개(순서 고정) + 뉴로메카 추가 =====
XYZ = ["x", "y", "z", "rx", "ry", "rz"]
HANWHA_FIELDS = (["timestamp", "conn_status", "servo_status", "emergency_stop",
                  "direct_teaching", "safety_stop", "manual_control"]
                 + [f"joint{j}_{k}" for j in range(1, 7) for k in ("angle", "velocity", "current", "temp")]
                 + [f"tcp_{a}" for a in XYZ] + ["power", "voltage", "current"])
# 그리퍼 신호 (CSV 열 이름, 번호). DI = 그리퍼 상태, DO = 보낸 명령
GRIP_DI = [("gripper_close_status", 8), ("gripper_open_status", 9)]
GRIP_DO = [("gripper_close_control", 8), ("gripper_open_control", 9)]
EXTRA_FIELDS = ([f"joint{j}_torque" for j in range(1, 7)]
                + [f"tcp_v{a}" for a in XYZ]
                + [f"status_{k}" for k in STATUS_KEYS]
                + [name for name, _ in GRIP_DI + GRIP_DO])
FIELDNAMES = HANWHA_FIELDS + EXTRA_FIELDS

stop = threading.Event()


def log(msg):
    """nohup.out 에 바로 기록되게 flush. 출력 실패로 스레드가 죽지 않게 한다."""
    try:
        print(msg, flush=True)
    except (OSError, ValueError):
        pass


def run_forever(name, target, *args):
    """target 이 예외로 죽으면 로그를 남기고 다시 실행."""
    while not stop.is_set():
        try:
            target(*args)
            return
        except Exception:
            log(f"[{name}] {datetime.now():%Y-%m-%d %H:%M:%S} 스레드가 예외로 중단됨. "
                f"{THREAD_RESTART_WAIT_SEC}초 후 재시작합니다.\n{traceback.format_exc()}")
            stop.wait(THREAD_RESTART_WAIT_SEC)


def build_day_dir(dt):
    # 폴더 생성 년/월/일
    if not os.path.ismount(MOUNT_PATH):              # NAS 가 빠졌는데 쓰면 이 컴퓨터 디스크에 저장됨
        raise OSError(f"NAS가 마운트되어 있지 않습니다: {MOUNT_PATH}")
    day_dir = os.path.join(BASE_DIR, dt.strftime("%Y"), dt.strftime("%m"), dt.strftime("%d"))
    os.makedirs(day_dir, exist_ok=True)
    return day_dir


# ===== CCTV 녹화 =====
def build_rtsp_url(camera_ip, camera_name):
    user, password = CAMERA_CREDENTIALS[camera_name]
    #return f"rtsp://{user}:{password}@{camera_ip}:554/trackID=1"                       # ip주소(IDIS사 cctv url)
    return f"rtsp://{user}:{password}@{camera_ip}:554/ISAPI/Streaming/channels/101"    # ip주소(하이크비전 cctv url)
    #return f"rtsp://{user}:{password}@{camera_ip}:554/profile1/media.smp"               # ip주소(samsung cctv)


_libc = ctypes.CDLL(None)


def _die_with_parent():
    """이 프로그램이 강제 종료(kill -9, 비정상 종료)돼도 ffmpeg 이 혼자 남지 않게 한다 (리눅스 PR_SET_PDEATHSIG)."""
    _libc.prctl(1, signal.SIGTERM)


def start_ffmpeg(camera_ip, camera_name, day_dir):
    """ffmpeg를 실행해 RTSP 스트림을 재인코딩 없이 지정한 간격으로 NAS 에 바로 분할 저장."""
    output_pattern = os.path.join(day_dir, f"%Y%m%d_%Hh_%Mm_{FILE_INFO}_{camera_name}.mp4")
    first = datetime.now().strftime(output_pattern)
    if os.path.exists(first):                        # 같은 분에 다시 켜지면 앞 영상을 덮어쓰므로 이름을 바꿔 둠
        os.rename(first, f"{first[:-4]}_until{datetime.now():%Ss}.mp4")
    cmd = [
        FFMPEG_PATH,
        "-nostats", "-loglevel", "error",
        "-rtsp_transport", "tcp",
        "-timeout", str(CAMERA_TIMEOUT_SEC * 1000000),
        "-i", build_rtsp_url(camera_ip, camera_name),
        "-c:v", "copy",
        "-an",
        "-f", "segment",
        "-segment_time", str(SEGMENT_MINUTES * 60),
        "-segment_atclocktime", "1",
        "-reset_timestamps", "1",
        "-strftime", "1",
        # segment 에서는 -movflags 가 무시되므로 이렇게 넘겨야 함. 중간에 죽어도 그때까지의 영상이 재생됨
        "-segment_format_options", "movflags=frag_keyframe+empty_moov+default_base_moof",
        output_pattern,
    ]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE, preexec_fn=_die_with_parent)


def stop_ffmpeg(proc):
    """ffmpeg에 'q'를 보내 현재 파일을 안전하게 마무리하고 종료시킨다."""
    try:
        proc.stdin.write(b"q")
        proc.stdin.close()
    except (OSError, ValueError):                    # 이미 종료됨
        pass
    for next_step in (proc.terminate, proc.kill):
        try:
            proc.wait(timeout=7)
            return
        except subprocess.TimeoutExpired:
            next_step()
    proc.wait()


def record_camera(camera_ip, camera_name):
    """카메라 한 대를 담당하는 녹화 루프. front/side 각각 스레드로 동시에 돈다."""
    while not stop.is_set():
        today = datetime.now().date()
        day_dir = build_day_dir(datetime.now())
        proc = start_ffmpeg(camera_ip, camera_name, day_dir)
        log(f"[{camera_name}] {datetime.now():%Y-%m-%d %H:%M:%S} 녹화 시작 -> {day_dir} ({SEGMENT_MINUTES}분 단위)")
        # 종료 신호, ffmpeg 종료, 날짜 변경(저장 폴더가 바뀜) 중 하나가 생길 때까지 녹화
        while proc.poll() is None and datetime.now().date() == today and not stop.wait(1):
            pass
        failed = proc.poll() is not None
        stop_ffmpeg(proc)
        if failed and not stop.is_set():
            log(f"[{camera_name}] {datetime.now():%Y-%m-%d %H:%M:%S} ffmpeg 종료 (code={proc.returncode}). "
                f"{RECONNECT_WAIT_SEC}초 후 재연결합니다.")
            stop.wait(RECONNECT_WAIT_SEC)
    log(f"[{camera_name}] 녹화 종료 완료.")


# ===== 로봇 데이터 읽기 =====
def _arr6(value, name):
    """SDK 는 실패하면 리스트 대신 에러코드(int)를 돌려준다 -> 예외로 바꿈"""
    if not isinstance(value, list) or len(value) != 6:
        raise RuntimeError(f"{name} 읽기 실패: {value}")
    return value


def read_robot(robot):
    """한 행 읽기 (통신 7번). 상태값(ready/emergency ...)은 매 응답에 같이 오므로 따로 묻지 않는다."""
    q = _arr6(robot.call("get_joint_pos"), "joint_pos")            # deg
    qd = _arr6(robot.call("get_joint_vel"), "joint_vel")           # deg/s
    p = _arr6(robot.call("get_task_pos"), "task_pos")              # m, deg
    v = _arr6(robot.call("get_task_vel"), "task_vel")
    tau = _arr6(robot.call("get_control_torque"), "torque")
    di, do = robot.call("get_di"), robot.call("get_do")            # 번호 순서대로 0/1
    if not isinstance(di, list) or not isinstance(do, list):
        raise RuntimeError(f"DI/DO 읽기 실패: {di}, {do}")
    st = robot.status

    row = {"conn_status": 1, "servo_status": st["ready"], "emergency_stop": st["emergency"],
           "direct_teaching": st["direct_teaching"]}
    for j in range(6):
        row[f"joint{j+1}_angle"] = round(q[j], 4)
        row[f"joint{j+1}_velocity"] = round(qd[j], 4)
        row[f"joint{j+1}_torque"] = round(tau[j], 4)
    for i, a in enumerate(XYZ):
        row[f"tcp_{a}"] = round(p[i] * 1000 if i < 3 else p[i], 4)  # m -> mm (한화 단위)
        row[f"tcp_v{a}"] = round(v[i], 6)
    for k in STATUS_KEYS:
        row[f"status_{k}"] = st[k]
    row.update({name: di[i] for name, i in GRIP_DI})
    row.update({name: do[i] for name, i in GRIP_DO})
    return row


# ===== CSV 저장 =====
def current_window_start(dt):
    """영상 -segment_atclocktime 과 같은 경계(0,10,20..분)로 맞춘 현재 구간 시작 시각."""
    minute = (dt.minute // SEGMENT_MINUTES) * SEGMENT_MINUTES
    return dt.replace(minute=minute, second=0, microsecond=0)


def save_csv(window, rows):
    # 예: 20261220_00h_00m_nm_indy7_02_..._robot_sensor.csv
    path = os.path.join(build_day_dir(window), f"{window:%Y%m%d_%Hh_%Mm}_{FILE_INFO}_{ROBOT_FILE_NAME}.csv")
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        f.write(",".join(FIELDNAMES) + "\r\n")
        f.writelines(rows)


def save_loop(pending, poll_done):
    """마감된 구간을 저장하는 스레드. NAS 가 느려도 로봇 수집은 멈추지 않는다. 실패하면 SAVE_RETRY_SEC 후 다시."""
    while pending or not poll_done.is_set():
        if not pending:
            poll_done.wait(1)
            continue
        last_try = poll_done.is_set()
        window, rows, fail = pending[0]
        try:
            save_csv(window, rows)
        except Exception as e:
            log(f"[{ROBOT_FILE_NAME}] {datetime.now():%Y-%m-%d %H:%M:%S} CSV 저장 실패 ({window:%H:%M} 구간): {e!r}")
            if last_try:
                log(f"[{ROBOT_FILE_NAME}] [경고] 저장하지 못한 구간 {len(pending)}개가 남은 채 종료합니다.")
                return
            poll_done.wait(SAVE_RETRY_SEC)
            continue
        pending.pop(0)
        log(f"[{ROBOT_FILE_NAME}] CSV 저장 완료: {window:%Y-%m-%d %H:%M} 구간 {len(rows)}행 (읽기 실패 {fail}행)")


def poll_robot(robot, state, pending):
    """SAMPLE_PERIOD_SEC 마다 한 행 읽어서 쌓고, 10분 경계가 바뀌면 저장 스레드로 넘긴다.
    읽기가 주기보다 오래 걸리면 기다리지 않고 바로 다음 행을 읽는다 (= 가능한 최대 속도)."""
    log(f"[{ROBOT_FILE_NAME}] 수집 시작: 주기 {SAMPLE_PERIOD_SEC}초")

    def close_window():
        if state["rows"]:
            pending.append((state["window"], state["rows"], state["fail"]))
            state["rows"], state["fail"] = [], 0
        if len(pending) > MAX_PENDING_SEGMENTS:
            lost = pending.pop(1)                          # 0번은 지금 저장 중일 수 있음
            log(f"[{ROBOT_FILE_NAME}] [경고] 저장 실패가 계속되어 {lost[0]:%Y-%m-%d %H:%M} 구간 {len(lost[1])}행을 버립니다.")

    next_t = time.monotonic()
    last_err_log = 0.0
    while not stop.is_set():
        now = datetime.now()
        window = current_window_start(now)
        if window != state["window"]:
            close_window()
            state["window"] = window
        try:
            row = read_robot(robot)
        except Exception as e:                             # 재연결은 robot.call 이 알아서 함
            row = {}                                       # 실패 행은 빈칸 (시간축 유지)
            state["fail"] += 1
            if time.monotonic() - last_err_log > 10:
                log(f"[{ROBOT_FILE_NAME}] {now:%Y-%m-%d %H:%M:%S} 로봇 읽기 실패: {e!r}")
                last_err_log = time.monotonic()
        row["timestamp"] = now.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        # 뉴로메카에서 못 읽는 한화 항목은 빈칸(null). 메모리를 줄이려고 CSV 한 줄 문자열로 쌓는다
        state["rows"].append(",".join([str(row.get(k, "")) for k in FIELDNAMES]) + "\r\n")

        next_t = max(next_t + SAMPLE_PERIOD_SEC, time.monotonic())     # 밀렸으면 따라잡지 않음
        stop.wait(next_t - time.monotonic())
    close_window()


def _on_sigterm(signum, frame):
    raise KeyboardInterrupt                     # pkill 도 Ctrl+C 와 같이 마지막 구간 저장 후 종료


def main():
    signal.signal(signal.SIGTERM, _on_sigterm)
    print(f"[INFO] 설정파일: {CONFIG_PATH}")
    print(f"[INFO] 파일명 앞부분: {FILE_INFO}")

    # NAS 마운트 확인
    if not os.path.ismount(MOUNT_PATH):
        print(f"[ERROR] NAS가 마운트되어 있지 않습니다: {MOUNT_PATH}")
        sys.exit(1)
    try:
        if not os.path.isdir(BASE_DIR):
            os.makedirs(BASE_DIR, exist_ok=True)
            print(f"[INFO] NAS 저장 폴더 생성: {BASE_DIR}")
        else:
            print(f"[INFO] NAS 저장 폴더 확인: {BASE_DIR}")
    except OSError as e:
        print(f"[ERROR] NAS 저장 폴더 생성 실패: {e}")
        sys.exit(1)

    if CAMERAS:
        try:
            subprocess.run([FFMPEG_PATH, "-version"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
        except (OSError, subprocess.CalledProcessError) as e:
            print(f"[ERROR] FFmpeg 실행 실패: {e}")
            sys.exit(1)

    robot = Robot(ROBOT_IP)
    if not robot.connect():
        print(f"[ERROR] 로봇 연결 실패: {ROBOT_IP}")
        sys.exit(1)
    if SCENARIO:
        try:
            robot.check_ready()
        except Exception as e:
            print(f"[ERROR] {e}")
            sys.exit(1)

    cam_threads = []
    for camera_ip, camera_name in CAMERAS:
        ct = threading.Thread(target=run_forever, args=(camera_name, record_camera, camera_ip, camera_name), daemon=True)
        ct.start()
        cam_threads.append(ct)

    pending = []                               # 저장 대기 구간 [(시작 시각, 행 목록, 실패 수)]
    poll_done = threading.Event()
    state = {"window": None, "rows": [], "fail": 0}
    poller = threading.Thread(target=run_forever, args=(ROBOT_FILE_NAME, poll_robot, robot, state, pending))
    saver = threading.Thread(target=save_loop, args=(pending, poll_done))
    poller.start()
    saver.start()
    try:
        if SCENARIO:
            log(f"[INFO] 시나리오 실행: {SCENARIO.__name__}")
            try:
                SCENARIO.Scenario(robot, CFG).start()
                log("[INFO] 시나리오가 끝났습니다.")
            except Exception as e:             # 로봇 이동이 실패해도 녹화/수집은 계속한다
                log(f"[경고] {datetime.now():%Y-%m-%d %H:%M:%S} 시나리오 중단, 로봇은 더 움직이지 않습니다: {e!r}\n"
                    f"[경고] 녹화와 수집은 계속합니다. 로봇을 다시 움직이려면 종료(Ctrl+C 또는 pkill) 후 다시 실행하세요.")
                robot.stop()
                while True:
                    time.sleep(1)
        else:
            log("[INFO] 시나리오 없이 수집/녹화만 합니다. 종료: Ctrl+C 또는 pkill")
            while True:
                time.sleep(1)
    except KeyboardInterrupt:
        log("종료 중...")
    finally:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if SCENARIO:                           # 시나리오가 움직인 경우에만 정지
            robot.stop()
        stop.set()
        poller.join()
        poll_done.set()
        saver.join()
        for ct in cam_threads:
            ct.join(timeout=20)
        log("[INFO] 종료 완료")
        try:
            robot.indy.disconnect()
        except Exception:
            pass


if __name__ == "__main__":
    main()
