"""
    Indy7 DCP3 관절 하나씩 이동
    실행 : python3 joint_move_dcp3.py
    사용 : "관절번호 각도" 입력 (예: 1 30 -> J1을 30°로 이동). q 입력 시 종료
"""
import sys
import time
from neuromeka import IndyDCP3

ROBOT_IP = "192.168.10.240"
VEL_RATIO = 10                                  # 이동 속도 (최대 속도의 %)
JOINT_LIMITS = [173, 173, 173, 173, 173, 213]   # 입력 가능한 각도 ±(deg). 로봇 한계(175, J6은 215)보다 2° 안쪽

indy = IndyDCP3(ROBOT_IP)
try:
    while True:
        # 1. 상태 확인 (op_state 5 = 대기)
        data = indy.get_control_data()
        if data["op_state"] != 5:
            sys.exit(f"[ERROR] 이동할 수 없는 상태입니다. (op_state {data['op_state']}) status_reset_dcp3.py를 먼저 실행하세요.")
        joints = list(data["q"])
        print("\n[현재 각도]", [round(v, 2) for v in joints])

        # 2. 관절 번호와 각도 입력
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

        # 3. 이동하고 끝날 때까지 대기 (이상이 생기면 위의 상태 확인에서 종료)
        joints[index] = angle
        indy.movej(joints, vel_ratio=VEL_RATIO, acc_ratio=100)
        time.sleep(0.5)
        while indy.get_motion_data()["is_in_motion"]:
            time.sleep(0.2)
except KeyboardInterrupt:
    indy.stop_motion(2)                         # 2 = 부드럽게 정지
    print("\n[STOP]")
except Exception as e:
    sys.exit(f"[ERROR] 통신 오류. 로봇이 움직이고 있으면 비상정지 버튼을 누르세요: {e}")
