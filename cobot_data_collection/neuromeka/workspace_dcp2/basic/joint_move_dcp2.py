"""
    Indy7 DCP2 관절 하나씩 이동
    실행 : python3 joint_move_dcp2.py
    사용 : "관절번호 각도" 입력 (예: 1 30 -> J1을 30°로 이동). q 입력 시 종료
"""
import sys
import time
from neuromeka import IndyDCP2

ROBOT_IP = "192.168.10.241"
ROBOT_NAME = "NRMK-Indy7"
JOINT_VEL_LEVEL = 3         # 이동 속도 1(느림) ~ 9(빠름)
JOINT_LIMITS = [173, 173, 173, 173, 173, 213]   # 입력 가능한 각도 ±(deg). 로봇 한계(175, J6은 215)보다 2° 안쪽

# 1. 연결
indy = IndyDCP2(ROBOT_IP, ROBOT_NAME)
if not indy.connect():
    sys.exit("[ERROR] 로봇에 연결할 수 없습니다.")

try:
    indy.set_joint_vel_level(JOINT_VEL_LEVEL)
    while True:
        # 2. 상태 확인
        status = indy.get_robot_status()
        if not status["ready"] or status["busy"] or status["emergency"] or status["collision"] or status["error"]:
            sys.exit(f"[ERROR] 이동할 수 없는 상태입니다. status_reset_dcp2.py를 먼저 실행하세요.\n{status}")
        joints = indy.get_joint_pos()
        print("\n[현재 각도]", [round(v, 2) for v in joints])

        # 3. 관절 번호와 각도 입력
        text = input("관절번호 각도 (종료 q): ").strip()
        if text.lower() == "q":
            break
        try:
            number, angle = text.split()
            index, angle = int(number) - 1, float(angle)
        except ValueError:
            print("'관절번호 각도' 형식으로 입력하세요. (예: 1 30)")
            continue
        if not 0 <= index <= 5 or not abs(angle) <= JOINT_LIMITS[index]:
            print("관절번호는 1~6, 각도는 ±173° (J6은 ±213°) 안에서 입력하세요.")
            continue

        # 4. 이동
        joints[index] = angle
        error = indy.joint_move_to(joints)
        if error:
            sys.exit(f"[ERROR] 이동 명령이 거절되었습니다. (에러코드 {error})")

        # 5. 이동이 끝날 때까지 대기 (이상이 생기면 위의 상태 확인에서 종료)
        time.sleep(0.2)
        while indy.get_robot_status()["busy"]:
            time.sleep(0.2)
except KeyboardInterrupt:
    # 통신 도중 끊긴 연결로는 정지 명령이 나가지 않으므로 새로 연결해서 정지
    indy.disconnect()
    indy = IndyDCP2(ROBOT_IP, ROBOT_NAME)
    indy.connect()
    indy.stop_motion()
    print("\n[STOP]")
finally:
    # 6. 연결 해제
    indy.disconnect()
