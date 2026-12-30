"""
뉴로메카 Indy7 공통 함수 모음 (시나리오 파일들이 같이 사용)
- Robot     : IndyDCP2 연결 1개를 여러 스레드가 Lock으로 나눠 쓰게 감싼 클래스
- 이동/상태 : check_ready, set_speed, wait_move, move_joint
- 좌표 계산 : pose_to_joint, joint_to_pose (로봇 이동 없음)
"""
import threading
import time
import numpy as np
from neuromeka import IndyDCP2


# ===== 로봇 통신 (수집 스레드 + 시나리오가 객체 1개 공유 -> Lock) =====
class Robot:
    def __init__(self, ip, name="NRMK-Indy7"):
        self.indy = IndyDCP2(ip, name)
        self.lock = threading.Lock()

    def call(self, name, *args):
        with self.lock:
            return getattr(self.indy, name)(*args)

    def has(self, name):
        return hasattr(self.indy, name)


# ===== 상태/속도 =====
def check_ready(robot):
    """시작 전 상태 확인. 자동 리셋은 하지 않음
    (reset_robot을 보내면 제어 프로그램 TaskMan이 재시작되면서 연결이 끊김)."""
    st = robot.call("get_robot_status")
    if st.get("emergency") or st.get("error") or st.get("collision") or not st.get("ready"):
        raise RuntimeError(f"로봇이 준비 상태가 아닙니다. Conty에서 리셋 후 다시 실행하세요: {st}")


def set_speed(robot, joint_level, task_level):
    """뉴로메카는 1~9 레벨 하나로 속도+가속도를 같이 정함.
    SDK 버전마다 함수 이름이 달라서(vel_level / boundary_level) 있는 쪽으로 호출."""
    for level, names in [(joint_level, ["set_joint_vel_level", "set_joint_boundary_level"]),
                         (task_level, ["set_task_vel_level", "set_task_boundary_level"])]:
        name = next((n for n in names if robot.has(n)), None)
        if name:
            robot.call(name, level)
            print(f"[INFO] {name}({level})")
        else:
            print(f"[경고] 속도 설정 함수를 찾지 못함: {names}")


# ===== 이동 =====
def wait_move(robot):
    time.sleep(0.2)
    while True:
        st = robot.call("get_robot_status")
        if st.get("emergency") or st.get("collision") or st.get("error"):
            raise RuntimeError(f"로봇 이상: {st}")
        if not st.get("busy"):
            return
        time.sleep(0.1)


def move_joint(robot, name, q):
    #print(f"[이동] {name}")
    robot.call("joint_move_to", q)
    wait_move(robot)


# ===== 좌표 계산 (로봇 이동 없음) =====
def pose_to_joint(robot, pose, q_init):
    """JS convertPoseToJoint 와 동일 (컨트롤러의 역기구학 get_inv_kin 사용)."""
    q = robot.call("get_inv_kin", [float(v) for v in pose], [float(v) for v in q_init])
    if not isinstance(q, list) or len(q) != 6:
        raise RuntimeError(f"역기구학 실패 (도달 불가 위치?): {list(pose)}")
    return q


def joint_to_pose(robot, q_target):
    """JS convertJointToPose 와 동일.
    SDK에 정기구학 함수가 없어서, 역기구학을 반복 호출해 q_target이 나오는 좌표를 찾는다 (뉴턴법).
    로봇은 움직이지 않고, Conty에 설정된 TCP가 그대로 반영된다."""
    q_target = np.array(q_target, dtype=float)
    p = np.array(robot.call("get_task_pos"), dtype=float)    # 현재 좌표에서 출발
    h = np.array([1e-4] * 3 + [1e-2] * 3)                    # 미분 간격: 0.1mm, 0.01deg
    for _ in range(50):
        q = np.array(pose_to_joint(robot, p, q_target))
        err = q_target - q
        if np.max(np.abs(err)) < 1e-4:
            return p.tolist()
        J = np.column_stack([(np.array(pose_to_joint(robot, p + h[i] * np.eye(6)[i], q_target)) - q) / h[i]
                             for i in range(6)])                # d(관절각)/d(좌표)
        dp = np.linalg.solve(J, err)
        scale = min(1.0, 0.05 / max(np.max(np.abs(dp[:3])), 1e-9),
                    10.0 / max(np.max(np.abs(dp[3:])), 1e-9))
        p = p + dp * scale                                     # 한 번에 5cm / 10deg 까지만
    raise RuntimeError("기준점 좌표 계산 실패 (수렴 안 함)")
