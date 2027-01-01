"""
    Indy7 DCP2 공통 함수
    - Robot        : 로봇 연결, 이동, 정지, 좌표 계산 (연결 1개를 수집과 시나리오가 나눠 사용)
    - ScenarioBase : 시나리오 공통 (위치 계산, go, grip)
"""
import configparser
import ctypes
import json
import math
import os
import signal
import socket
import sys
import threading
import time
import numpy as np
from neuromeka import IndyDCP2

CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config_dcp2.ini")
JOINT_LIMITS = [175, 175, 175, 175, 175, 215]       # Indy7 관절 한계 ±(deg), J1~J6
DO_CLOSE, DO_OPEN = 8, 9                          # 그리퍼 DO 번호: 닫기, 열기
TIMEOUT_SEC = 3                                     # 로봇 연결/응답 제한 시간
RECONNECT_SEC = 5                                   # 연결 실패 후 다시 시도하는 간격
COMM_LOST_LIMIT_SEC = 30                            # 이동 중 통신이 끊겼을 때 기다리는 최대 시간

# 상태 이름 -> SDK 의 robot_status 안에 있는 이름
STATUS_FIELDS = {"ready": "is_robot_ready", "busy": "is_busy", "movedone": "is_move_finished",
                 "home": "is_home", "zero": "is_zero", "resetting": "is_in_resetting",
                 "teaching": "is_teaching_mode", "direct_teaching": "is_direct_teaching_mode",
                 "emergency": "is_emergency_stop", "collision": "is_collided", "error": "is_error_state"}


# ===== 1. 설정 읽기 =====
def load_config(path=CONFIG_PATH):
    if not os.path.isfile(path):
        raise FileNotFoundError(f"설정 파일이 없습니다: {path}")
    cfg = configparser.ConfigParser(inline_comment_prefixes=(";",), interpolation=None)
    cfg.read(path, encoding="utf-8")
    return cfg


def read_params(cfg):
    """[position], [speed], [limit] 값을 숫자로 바꿔 돌려준다."""
    try:
        pos, speed, limit = cfg["position"], cfg["speed"], cfg["limit"]
        c = {k: float(pos[k]) for k in ("xy_dist", "z_dist", "up_dist", "joint1_move", "j6", "tool_len")}
        c.update({k: float(limit[k]) for k in ("min_xy", "max_xy", "j1_limit", "min_tip_z")})
        for k in ("init_joint", "ref_joint"):
            c[k] = [float(v) for v in json.loads(pos[k])]
            if len(c[k]) != 6:
                raise ValueError(f"{k} 는 관절값 6개여야 합니다.")
        c["level"] = {k: int(speed[f"{k}_vel_level"]) for k in ("init", "move", "down")}
        c["collision_level"] = speed.get("collision_level", "").strip()
    except KeyError as e:
        raise ValueError(f"설정 파일에 {e} 이(가) 없습니다.")
    if not all(1 <= v <= 9 for v in c["level"].values()):
        raise ValueError(f"속도 레벨은 1~9 이어야 합니다: {c['level']}")
    return c


# ===== 2. 로봇 =====
def move_progress(start, now, target):
    """이동 진행률 (%). 가장 많이 움직이는 관절 기준"""
    i = max(range(6), key=lambda k: abs(target[k] - start[k]))
    length = target[i] - start[i]
    return 100.0 if abs(length) < 0.5 else (now[i] - start[i]) / length * 100


def run_action(action, start, now, target):
    print(f"[동작] {time.strftime('%H:%M:%S')} {action.__name__}: 이동 {move_progress(start, now, target):.0f}% 지점, "
          f"관절 {[round(a, 1) for a in now]}", flush=True)
    action()


class Robot:
    """DCP2 는 동시 연결이 1개뿐이라 수집 스레드와 시나리오가 연결 하나를 Lock 으로 나눠 쓴다.
    로봇 상태는 모든 응답에 같이 오므로 call 할 때마다 self.status 에 저장해 통신 횟수를 줄인다."""

    def __init__(self, ip, name="NRMK-Indy7"):
        self.indy = IndyDCP2(ip, name)
        self.indy._recv_message = self._recv
        self.lock = threading.Lock()
        self.turn = threading.Lock()                # 수집과 이동이 번갈아 통신하게 하는 순서표
        self.connected = False
        self.next_connect = 0.0
        self.status = {}
        self.status_time = 0.0

    def _recv(self, buf, size):
        """SDK 수신 함수 대체. 로봇이 연결을 끊으면 SDK 는 프로그램 전체를 죽이므로(Segmentation fault) 예외로 바꾼다."""
        data = b""
        while len(data) < size:
            chunk = self.indy.sock_fd.recv(size - len(data))
            if not chunk:
                raise ConnectionError("로봇이 연결을 끊었습니다")
            data += chunk
        ctypes.memmove(buf, data, size)
        return buf

    def _connect(self):
        if time.monotonic() < self.next_connect:
            raise ConnectionError("로봇 연결 끊김 (재연결 대기 중)")
        self.indy.set_timeout_sec(TIMEOUT_SEC)
        socket.setdefaulttimeout(TIMEOUT_SEC)
        if not self.indy.connect():
            self.next_connect = time.monotonic() + RECONNECT_SEC
            raise ConnectionError("로봇 연결 실패")
        self.indy.sock_fd.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.connected = True

    def connect(self):
        with self.lock:
            try:
                self._connect()
                return True
            except ConnectionError:
                return False

    def call(self, name, *args):
        """SDK 함수 호출. 예) robot.call("get_joint_pos")
        오류가 나면 연결을 버리고 다음 호출에서 새로 연결한다 (늦게 온 응답이 다음 값으로 읽히는 것 방지)."""
        with self.turn:
            self.lock.acquire()
        try:
            if not self.connected:
                self._connect()
            try:
                self.indy.sock_fd.setsockopt(socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1)    # 응답 지연 줄이기
                out = getattr(self.indy, name)(*args)
            except BaseException:
                self.connected = False
                self.indy.disconnect()
                if self.indy.lock.locked():         # SDK 는 오류가 나면 내부 Lock 을 풀지 않아 다음부터 멈춤
                    self.indy.lock.release()
                raise
            self.status = {k: int(getattr(self.indy.robot_status, f)) for k, f in STATUS_FIELDS.items()}
            self.status_time = time.monotonic()
            return out
        finally:
            self.lock.release()

    def get_status(self, max_age=0.15):
        """max_age 초 안에 받은 상태가 있으면 그것을 쓰고, 없으면 새로 물어본다."""
        if time.monotonic() - self.status_time > max_age:
            self.call("check")
        return dict(self.status)

    # --- 이동 ---
    def check_ready(self):
        st = self.get_status(max_age=0)
        if not st["ready"] or st["emergency"] or st["error"] or st["collision"]:
            raise RuntimeError(f"로봇이 준비 상태가 아닙니다. basic/status_reset_dcp2.py 로 리셋한 뒤 다시 실행하세요: {st}")

    def send(self, name, *args):
        """명령 전송. SDK 는 거절되면 예외 대신 에러코드를 돌려준다. 몇 번 다시 보내고 안 되면 멈춘다."""
        for _ in range(5):
            error = self.call(name, *args)
            if not error:
                return
            time.sleep(0.3)
        raise RuntimeError(f"{name} 명령이 거절되었습니다 (에러코드 {error})")

    def wait_move(self, start=None, target=None, at=None, action=None):
        """이동이 끝날 때까지 대기. action 이 있으면 at(%) 지점을 지날 때 한 번 실행하고
        그때의 관절값을 돌려준다."""
        action_q = None
        time.sleep(0.2)
        last_ok = time.monotonic()
        while True:
            try:
                q = self.call("get_joint_pos") if action else None
                st = self.get_status()
                last_ok = time.monotonic()
            except (OSError, IndexError):
                if time.monotonic() - last_ok > COMM_LOST_LIMIT_SEC:
                    raise
                time.sleep(0.5)
                continue
            if st["emergency"] or st["collision"] or st["error"]:
                raise RuntimeError(f"로봇 이상: {st}")
            if action and move_progress(start, q, target) >= at:
                run_action(action, start, q, target)
                action, action_q = None, q
                continue
            if not st["busy"]:
                if action:
                    raise RuntimeError(f"{at}% 지점에 가기 전에 멈춰서 동작을 실행하지 못했습니다.")
                return action_q
            time.sleep(0.02 if action else 0.1)

    def stop(self):
        for _ in range(3):
            try:
                self.next_connect = 0.0
                error = self.call("stop_motion")
                if not error:
                    return
            except Exception as e:
                error = repr(e)
            time.sleep(0.3)
        print(f"[ERROR] 정지 명령을 보내지 못했습니다. 비상정지 버튼을 누르세요: {error}", flush=True)

    # --- 위치 계산 (로봇 이동 없음) ---
    def pose_to_joint(self, pose, hint):
        """역기구학. 좌표 [x, y, z(m), rx, ry, rz(deg)] -> 관절각(deg). hint 와 가장 비슷한 팔 모양을 고른다."""
        q = self.call("get_inv_kin", [float(v) for v in pose], [float(v) for v in hint])
        if not isinstance(q, list) or len(q) != 6:
            raise RuntimeError(f"갈 수 없는 위치입니다: {[round(float(v), 3) for v in pose]}")
        return q

    def joint_to_pose(self, target):
        """정기구학. 관절각(deg) -> 좌표. SDK 에 이 함수가 없어서 역기구학을 거꾸로 풀어 찾는다(뉴턴법).
        현재 자세의 좌표에서 출발해 5도씩 target 쪽으로 옮겨 가며 계산한다."""
        start = np.array(self.call("get_joint_pos"), dtype=float)
        pose = np.array(self.call("get_task_pos"), dtype=float)
        target = np.array(target, dtype=float)
        delta = np.array([5e-4] * 3 + [5e-2] * 3)       # 기울기를 구할 때 움직여 보는 양: 0.5mm, 0.05deg
        steps = max(1, int(np.ceil(np.max(np.abs(target - start)) / 5)))
        for k in range(1, steps + 1):
            goal = start + (target - start) * k / steps
            slope = None
            for _ in range(8):
                q = np.array(self.pose_to_joint(pose, goal))
                if np.max(np.abs(goal - q)) < 1e-3:
                    break
                if slope is None:
                    slope = np.column_stack([(np.array(self.pose_to_joint(pose + d, goal)) - q) / d.sum()
                                             for d in np.diag(delta)])
                move = np.linalg.lstsq(slope, goal - q, rcond=None)[0]
                limit = max(np.max(np.abs(move[:3])) / 0.02, np.max(np.abs(move[3:])) / 5, 1)   # 한 번에 2cm, 5deg 까지만
                pose = pose + move / limit
            else:
                raise RuntimeError("기준 자세 좌표 계산 실패. basic/go_home_dcp2.py 로 홈으로 옮긴 뒤 다시 실행하세요.")
        return pose.tolist()


# ===== 3. 시나리오 =====
class ScenarioBase:
    """모든 시나리오의 공통 부분. scenarios/ 의 파일은 이 class 를 이어받아 run() 에 순서만 적는다."""

    def __init__(self, robot, cfg):
        self.robot = robot                          # 로봇 연결
        self.c = read_params(cfg)                   # config 값
        self.points = {}                            # 계산된 위치 (initPos, p1, p1Up, p2, p2Up)
        self.now_speed = None                       # 지금 로봇에 설정된 속도 (init, move, down)

    def start(self):
        """위치를 계산한 뒤 run() 을 실행한다."""
        self.robot.check_ready()
        self.points = self.make_points()            # 문제가 있으면 예외 -> 움직이지 않음
        if self.c["collision_level"]:
            self.robot.send("set_collision_level", int(self.c["collision_level"]))
        self.run()

    def run(self):
        raise NotImplementedError("시나리오 파일의 class 에 run() 을 적어야 합니다.")

    def go(self, point, speed, at=None, action=None):
        """지점으로 이동하고 끝날 때까지 대기. 예) self.go("p1Up", "down")
        이동 중 동작: self.go("p2Up", "move", at=50, action=self.grip_open)  -> 50% 지점에서 열기"""
        if action and not 0 < at < 100:
            raise ValueError(f"at 은 0~100 사이여야 합니다: {at}")
        if speed != self.now_speed:
            self.robot.send("set_joint_vel_level", self.c["level"][speed])
            self.now_speed = speed
        start = self.robot.call("get_joint_pos") if action else None
        self.robot.send("joint_move_to", self.points[point])
        return self.robot.wait_move(start, self.points[point], at, action)

    def grip(self, number, value):
        """DO 번호에 신호 전달. 예) self.grip(8, 1)"""
        self.robot.send("set_do", number, value)

    def grip_open(self):
        self.grip(DO_OPEN, 1)
        time.sleep(0.2)
        self.grip(DO_OPEN, 0)

    def grip_close(self):
        self.grip(DO_CLOSE, 1)
        time.sleep(0.2)
        self.grip(DO_CLOSE, 0)
        time.sleep(1)

    def make_points(self):
        """설정값으로 initPos, p1, p1Up, p2, p2Up 의 관절값을 계산한다 (한화 시나리오와 같은 방식)."""
        robot, c = self.robot, self.c
        if not c["min_xy"] <= c["xy_dist"] <= c["max_xy"]:
            raise ValueError(f"xy_dist {c['xy_dist']} 가 허용 범위 {c['min_xy']}~{c['max_xy']} 밖입니다.")
        if c["z_dist"] - c["tool_len"] < c["min_tip_z"]:
            raise ValueError(f"그리퍼 끝 높이 {c['z_dist'] - c['tool_len']} 가 min_tip_z {c['min_tip_z']} 보다 낮습니다.")
        j1_a = c["init_joint"][0]                       # Point1 의 J1 = 초기 위치의 J1
        j1_b = j1_a + c["joint1_move"]
        if max(abs(j1_a), abs(j1_b)) > c["j1_limit"]:
            raise ValueError(f"J1 {j1_a}, {j1_b} 이 허용 범위 ±{c['j1_limit']} 밖입니다.")

        # 기준 자세에서 옆 오프셋(y)과 툴 방향(rx, ry, rz)을 얻고, 피타고라스로 앞 거리(x)를 구한다
        x, y, z, rx, ry, rz = robot.joint_to_pose(c["ref_joint"])
        print(f"[계산] 기준 자세: 수평거리 {math.hypot(x, y) * 1000:.1f} mm, 높이 {z * 1000:.1f} mm, 옆 오프셋 {y * 1000:.1f} mm")
        xy = c["xy_dist"] / 1000
        if xy <= abs(y):
            raise ValueError("xy_dist 가 옆 오프셋보다 작아 계산할 수 없습니다.")
        x = math.copysign(math.sqrt(xy ** 2 - y ** 2), x)

        down = robot.pose_to_joint([x, y, c["z_dist"] / 1000, rx, ry, rz], c["ref_joint"])
        up = robot.pose_to_joint([x, y, (c["z_dist"] + c["up_dist"]) / 1000, rx, ry, rz], down)

        # J1 은 Base 회전이라 J1 만 바꿔도 거리와 높이는 그대로
        points = {"initPos": c["init_joint"],
                  "p1": [j1_a] + down[1:5] + [c["j6"]], "p1Up": [j1_a] + up[1:5] + [c["j6"]],
                  "p2": [j1_b] + down[1:5] + [c["j6"]], "p2Up": [j1_b] + up[1:5] + [c["j6"]]}
        for name, q in points.items():
            print(f"[계산] {name:8s}= {[round(v, 2) for v in q]}", flush=True)
            if any(abs(v) > limit for v, limit in zip(q, JOINT_LIMITS)):
                raise ValueError(f"{name} 이 관절 한계 ±{JOINT_LIMITS} 밖입니다.")
        return points


# ===== 4. 시나리오 파일만 실행 =====
def _on_sigterm(signum, frame):
    raise KeyboardInterrupt


def scenario_main(scenario_class):
    """시나리오 파일만 실행할 때: python3 scenarios/<시나리오>.py <ROBOT_IP> [--check]"""
    args = [a for a in sys.argv[1:] if a != "--check"]
    if len(args) != 1 or args[0].startswith("-"):
        sys.exit(f"사용법: python3 {sys.argv[0]} <ROBOT_IP> [--check]   (--check: 계산만, 로봇 이동 없음)")
    signal.signal(signal.SIGTERM, _on_sigterm)      # pkill 도 Ctrl+C 처럼 정지시키고 종료
    robot = Robot(args[0])
    if not robot.connect():
        sys.exit(f"[ERROR] 로봇 연결 실패: {args[0]}")
    try:
        cfg = load_config()
        if "--check" in sys.argv:
            scenario_class(robot, cfg).make_points()
            print("[확인] 계산 성공. 로봇은 움직이지 않았습니다.")
        else:
            print("[INFO] 시나리오 실행 (수집 없음). 종료: Ctrl+C")
            scenario_class(robot, cfg).start()
    except KeyboardInterrupt:
        robot.stop()
        print("[중단] 사용자가 중지했습니다.")
    except Exception as e:
        robot.stop()
        sys.exit(f"[ERROR] {e}")
    finally:
        robot.indy.disconnect()
