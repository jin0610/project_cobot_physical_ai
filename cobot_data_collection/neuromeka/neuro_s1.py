"""
시나리오 s1: Indy7 Pick & Place 무한 반복
단독 실행하지 않고 data_recorder_nas.py 에서 불러서 실행:
    python3 data_recorder_nas.py <frontIP|-> <sideIP|-> <ROBOT_IP> s1 [NAS_FOLDER]

새 시나리오를 만들 때는 이 파일을 복사해 s2.py 등으로 저장하고
run(robot, stop) 함수만 바꾸면 된다.
"""
from robot_utils import (check_ready, set_speed, wait_move, move_joint,
                         pose_to_joint, joint_to_pose)

# ===== 이동 변수 (한화 JS와 동일한 의미) =====
BASE_POINT = [0.0, -45.0, -90.0, 0.0, -45.0, 0.0]   # 기준 포인트 (관절각, deg)
INIT_LEN = 0.03        # m  : 기준점에서 물건+그리퍼 높이만큼 올림 -> point1 (30mm)
UP_DOWN_LEN = 0.2      # m  : 집은 후 들어올리는 높이 -> point1Up (200mm)
JOINT1_MOVE = 90       # deg: point2 = point1에서 1축만 이만큼 뺀 위치

# ===== 속도/가속도 (뉴로메카는 1~9 레벨 하나로 속도+가속도를 같이 정함) =====
JOINT_VEL_LEVEL = 3    # 관절 이동 레벨 (1=느림 ~ 9=빠름) : home, 모든 point 이동
TASK_VEL_LEVEL = 3     # 직선 이동 레벨 (1=느림 ~ 9=빠름) : 현재 미사용


def make_points(robot):
    """JS와 같은 계산: 기준점 +INIT_LEN = point1, +UP_DOWN_LEN = point1Up, point2 = 1축만 이동."""
    base_pose = joint_to_pose(robot, BASE_POINT)
    p1_pose = base_pose[:2] + [base_pose[2] + INIT_LEN] + base_pose[3:]
    p1_up_pose = base_pose[:2] + [base_pose[2] + INIT_LEN + UP_DOWN_LEN] + base_pose[3:]

    point1 = pose_to_joint(robot, p1_pose, BASE_POINT)
    point1_up = pose_to_joint(robot, p1_up_pose, point1)
    point2 = [point1[0] - JOINT1_MOVE] + point1[1:]
    point2_up = [point1_up[0] - JOINT1_MOVE] + point1_up[1:]

    # print("기준점 좌표", [round(v, 4) for v in base_pose])
    # for name, q in [("point1", point1), ("point1Up", point1_up),
    #                 ("point2", point2), ("point2Up", point2_up)]:
    #     print(name, [round(v, 2) for v in q])
    return point1, point1_up, point2, point2_up


def run(robot, stop):
    """data_recorder_nas.py 가 호출하는 시나리오 본체.
    robot: robot_utils.Robot (연결은 이미 되어 있음)
    stop : 종료 신호(threading.Event). 설정되면 반복을 멈춘다."""
    set_speed(robot, JOINT_VEL_LEVEL, TASK_VEL_LEVEL)
    check_ready(robot)

    print("[이동] home")                        # 1. 초기 위치
    robot.call("go_home")
    wait_move(robot)

    # point 계산은 home에 도착한 뒤에 (계산 출발점이 현재 좌표라서, 매번 같은 home에서 시작해야 안정적)
    point1, point1_up, point2, point2_up = make_points(robot)   # 계산만 (이동 없음)

    cycle = 0
    while not stop.is_set():                   # 2~7 무한 반복
        for name, q in [("point1", point1), ("point1Up", point1_up), ("point2Up", point2_up),
                        ("point2", point2), ("point2Up", point2_up), ("point1Up", point1_up)]:
            if stop.is_set():
                return
            move_joint(robot, name, q)
        cycle += 1
        #print("사이클", cycle, "완료")
