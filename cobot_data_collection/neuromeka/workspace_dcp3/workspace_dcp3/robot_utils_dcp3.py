"""
    Indy7 DCP3 공통 함수
    - Robot        : 로봇 연결, 이동, 정지, 좌표 계산
    - ScenarioBase : 시나리오 공통 (위치 계산, go, grip)
    단위: 관절 deg, 좌표 mm / deg
"""
import collections
import configparser
import json
import math
import os
import signal
import sys
import time
import grpc
from neuromeka import IndyDCP3

CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config_dcp3.ini")
LIMIT_MARGIN_DEG = 2                                # 관절 한계에서 이만큼 안쪽까지만 이동
DO_CLOSE, DO_OPEN = 8, 9                          # 그리퍼 DO 번호: 닫기, 열기
TIMEOUT_SEC = 3                                     # 로봇 응답 제한 시간
COMM_LOST_LIMIT_SEC = 10                            # 이동 중 통신이 끊겼을 때 기다리는 최대 시간

# 로봇 동작 상태(op_state) 번호
OP_IDLE = 5                                         # 대기
OP_NORMAL = (5, 6, 7, 10, 17, 18)                   # 정상 (대기, 이동 중, 직접교시 등). 이 밖이면 이동을 멈춘다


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
        c = {k: float(pos[k]) for k in ("xy_dist", "z_dist", "up_dist", "joint1_move", "j6", "j4_offset", "tool_len")}
        c.update({k: float(limit[k]) for k in ("min_xy", "max_xy", "j1_limit", "min_tip_z")})
        for k in ("init_joint", "ref_joint"):
            c[k] = [float(v) for v in json.loads(pos[k])]
            if len(c[k]) != 6:
                raise ValueError(f"{k} 는 관절값 6개여야 합니다.")
        c["vel"] = {k: int(speed[f"{k}_vel"]) for k in ("init", "move", "down")}
        c["acc_ratio"] = int(speed["acc_ratio"])
        c["collision_level"] = speed.get("collision_level", "").strip()
    except KeyError as e:
        raise ValueError(f"설정 파일에 {e} 이(가) 없습니다.")
    if not all(1 <= v <= 100 for v in c["vel"].values()) or not 1 <= c["acc_ratio"] <= 900:
        raise ValueError(f"속도는 1~100, 가속도는 1~900 (%) 이어야 합니다: {c['vel']}, {c['acc_ratio']}")
    return c


# ===== 2. 로봇 =====
class _CallDetails(collections.namedtuple("_CallDetails", ("method", "timeout", "metadata", "credentials",
                                                           "wait_for_ready", "compression")),
                   grpc.ClientCallDetails):
    pass


class _Timeout(grpc.UnaryUnaryClientInterceptor):
    """SDK 는 요청에 제한 시간이 없어서 랜선이 빠지면 계속 기다린다. 모든 요청에 제한 시간을 붙인다."""

    def intercept_unary_unary(self, continuation, details, request):
        return continuation(_CallDetails(details.method, TIMEOUT_SEC, details.metadata, details.credentials,
                                         getattr(details, "wait_for_ready", None),
                                         getattr(details, "compression", None)), request)


def distance(a, b):
    return math.sqrt(sum((p - q) ** 2 for p, q in zip(a[:3], b[:3])))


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
    """DCP3 는 여러 스레드가 동시에 불러도 되고, 끊기면 다음 요청 때 스스로 다시 연결한다."""

    def __init__(self, ip):
        self.indy = IndyDCP3(robot_ip=ip)
        for name in ("control", "device", "config", "rtde"):
            stub_class = type(getattr(self.indy, name))
            channel = getattr(self.indy, name + "_channel")
            setattr(self.indy, name, stub_class(grpc.intercept_channel(channel, _Timeout())))

    def connect(self):
        try:
            self.call("get_control_data")
            return True
        except grpc.RpcError:
            return False

    def call(self, name, *args, **kwargs):
        """SDK 함수 호출. 예) robot.call("get_control_data")"""
        return getattr(self.indy, name)(*args, **kwargs)

    # --- 이동 ---
    def problem(self, state):
        """상태 번호 + 로봇이 알려주는 원인 (비상정지, 충돌, 한계 초과 등)"""
        try:
            return f"op_state {state}, {self.call('get_violation_data')['violation_str']}"
        except grpc.RpcError:
            return f"op_state {state}"

    def check_ready(self):
        state = self.call("get_control_data")["op_state"]
        if state != OP_IDLE:
            raise RuntimeError("로봇이 대기 상태가 아닙니다. basic/status_reset_dcp3.py 로 리셋한 뒤 다시 실행하세요: "
                               + self.problem(state))

    def move_joint(self, q, vel, acc, at=None, action=None):
        """관절 이동 후 도착할 때까지 대기. vel, acc: %. action 이 있으면 at(%) 지점을 지날 때 한 번 실행하고
        그때의 관절값을 돌려준다."""
        action_q = None
        start = self.call("get_control_data")["q"] if action else None
        result = self.call("movej", q, vel_ratio=vel, acc_ratio=acc)
        time.sleep(0.1)
        last_ok = time.monotonic()
        stopped_at = None
        while True:
            try:
                d = self.call("get_control_data")
                m = self.call("get_motion_data")
                last_ok = time.monotonic()
            except grpc.RpcError:                       # 통신이 잠깐 끊기면 다시 연결될 때까지 기다린다
                if time.monotonic() - last_ok > COMM_LOST_LIMIT_SEC:
                    raise
                time.sleep(0.5)
                continue
            if d["op_state"] not in OP_NORMAL:
                raise RuntimeError("로봇 이상: " + self.problem(d["op_state"]))
            if action and move_progress(start, d["q"], q) >= at:
                run_action(action, start, d["q"], q)
                action, action_q = None, d["q"]
                continue
            if m["is_in_motion"] or m["is_pausing"]:
                stopped_at = None
            elif m["is_target_reached"] and max(abs(a - b) for a, b in zip(d["q"], q)) < 0.5:
                return action_q                         # '도착' 표시는 이전 이동의 것일 수 있어 실제 관절값도 확인
            else:
                stopped_at = stopped_at or time.monotonic()
                if time.monotonic() - stopped_at > 5:
                    raise RuntimeError(f"목표에 도착하지 않고 멈춰 있습니다. 목표 {q}, 현재 {d['q']}, 명령 응답 {result}")
            time.sleep(0.02 if action else 0.05)

    def stop(self):
        for _ in range(3):
            try:
                self.call("stop_motion", 2)            # 2 = 부드럽게 정지 (전원/브레이크는 그대로)
                return
            except grpc.RpcError as e:
                error = e.details()
            time.sleep(0.3)
        print(f"[ERROR] 정지 명령을 보내지 못했습니다. 비상정지 버튼을 누르세요: {error}", flush=True)

    # --- 위치 계산 (로봇 이동 없음) ---
    def joint_to_pose(self, q):
        """정기구학. 관절각(deg) -> 좌표 [x, y, z(mm), rx, ry, rz(deg)]"""
        res = self.call("forward_kin", q)
        if len(res["tpos"]) != 6:
            raise RuntimeError(f"정기구학 실패: {res}")
        return res["tpos"]

    def pose_to_joint(self, pose, hint):
        """역기구학. 좌표 -> 관절각(deg). hint 와 가장 가까운 팔 모양을 고른다."""
        res = self.call("inverse_kin", pose, hint)
        # 구한 관절값의 좌표가 목표와 2mm 넘게 다르면 갈 수 없는 위치
        if len(res["jpos"]) != 6 or distance(self.joint_to_pose(res["jpos"]), pose) > 2:
            raise RuntimeError(f"갈 수 없는 위치입니다: {[round(v, 1) for v in pose]}")
        return res["jpos"]


# ===== 3. 시나리오 =====
class ScenarioBase:
    """모든 시나리오의 공통 부분. scenarios/ 의 파일은 이 class 를 이어받아 run() 에 순서만 적는다."""

    def __init__(self, robot, cfg):
        self.robot = robot                          # 로봇 연결
        self.c = read_params(cfg)                   # config 값
        self.points = {}                            # 계산된 위치 (initPos, p1, p1Up, p2, p2Up)

    def start(self):
        """위치를 계산한 뒤 run() 을 실행한다."""
        self.robot.check_ready()
        self.points = self.make_points()            # 문제가 있으면 예외 -> 움직이지 않음
        if self.c["collision_level"]:
            self.robot.call("set_coll_sens_level", int(self.c["collision_level"]))
        self.run()

    def run(self):
        raise NotImplementedError("시나리오 파일의 class 에 run() 을 적어야 합니다.")

    def go(self, point, speed, at=None, action=None):
        """지점으로 이동하고 끝날 때까지 대기. 예) self.go("p1Up", "down")
        이동 중 동작: self.go("p2Up", "move", at=50, action=self.grip_open)  -> 50% 지점에서 열기"""
        if action and not 0 < at < 100:
            raise ValueError(f"at 은 0~100 사이여야 합니다: {at}")
        return self.robot.move_joint(self.points[point], self.c["vel"][speed], self.c["acc_ratio"], at, action)

    def grip(self, number, value):
        """DO 번호에 신호 전달. 예) self.grip(8, 1)"""
        self.robot.call("set_do", [{"address": number, "state": value}])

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

        # 로봇이 표시하는 현재 위치와 계산한 위치가 같아야 거리와 높이를 믿을 수 있다
        d = robot.call("get_control_data")
        if any(abs(v) > 1e-3 for v in d["ref_frame"]) or distance(robot.joint_to_pose(d["q"]), d["p"]) > 5:
            raise RuntimeError(f"로봇이 표시하는 위치가 Base 기준이 아닙니다. 기준 좌표계 {d['ref_frame']}, "
                               f"툴 좌표계 {d['tool_frame']} 설정을 확인하세요.")

        # 기준 자세에서 옆 오프셋(y)과 툴 방향(rx, ry, rz)을 얻고, 피타고라스로 앞 거리(x)를 구한다
        x, y, z, rx, ry, rz = robot.joint_to_pose(c["ref_joint"])
        print(f"[계산] 기준 자세: 수평거리 {math.hypot(x, y):.1f} mm, 높이 {z:.1f} mm, 옆 오프셋 {y:.1f} mm")
        if c["xy_dist"] <= abs(y):
            raise ValueError("xy_dist 가 옆 오프셋보다 작아 계산할 수 없습니다.")
        x = math.copysign(math.sqrt(c["xy_dist"] ** 2 - y ** 2), x)

        down = robot.pose_to_joint([x, y, c["z_dist"], rx, ry, rz], c["ref_joint"])
        up = robot.pose_to_joint([x, y, c["z_dist"] + c["up_dist"], rx, ry, rz], down)
        for q in (down, up):
            q[3] += c["j4_offset"]                      # J4 0점이 틀어진 만큼 보정

        # J1 은 Base 회전이라 J1 만 바꿔도 거리와 높이는 그대로
        points = {"initPos": c["init_joint"],
                  "p1": [j1_a] + down[1:5] + [c["j6"]], "p1Up": [j1_a] + up[1:5] + [c["j6"]],
                  "p2": [j1_b] + down[1:5] + [c["j6"]], "p2Up": [j1_b] + up[1:5] + [c["j6"]]}
        s = robot.call("get_safety_limits")             # 로봇에 설정된 관절 한계. 못 읽으면 ±175
        lows, highs = s.get("joint_lower_limits"), s.get("joint_upper_limits")
        if not lows or not highs or len(lows) != 6 or len(highs) != 6:
            lows, highs = [-175] * 6, [175] * 6
        for name, q in points.items():
            print(f"[계산] {name:8s}= {[round(v, 2) for v in q]}", flush=True)
            for v, low, high in zip(q, lows, highs):
                if not low + LIMIT_MARGIN_DEG <= v <= high - LIMIT_MARGIN_DEG:
                    raise ValueError(f"{name} 의 {v:.1f}° 가 관절 한계 {low:.0f}~{high:.0f}° 의 {LIMIT_MARGIN_DEG}° 안쪽을 벗어납니다.")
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
            print("[INFO] 시나리오 실행. 종료: Ctrl+C")
            scenario_class(robot, cfg).start()
    except KeyboardInterrupt:
        robot.stop()
        print("[중단] 사용자가 중지했습니다.")
    except Exception as e:
        robot.stop()
        sys.exit(f"[ERROR] {e}")
