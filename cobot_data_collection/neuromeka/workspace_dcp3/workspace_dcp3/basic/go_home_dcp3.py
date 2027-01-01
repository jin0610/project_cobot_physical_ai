"""
    Indy7 DCP3 home 위치로 이동
    실행 : python3 go_home_dcp3.py
"""
import sys
import time
from neuromeka import IndyDCP3

ROBOT_IP = "192.168.10.240"
HOME = [25, -15, -90, -10, -75, 0]      # home 관절값 J1~J6 (config_dcp3.ini 의 init_joint 와 같은 값)
VEL_RATIO = 10                          # 이동 속도 (최대 속도의 %)

# 1. 연결 및 상태 확인 (op_state 5 = 대기, 6 = 이동 중)
indy = IndyDCP3(ROBOT_IP)
try:
    state = indy.get_control_data()["op_state"]
except Exception as e:
    sys.exit(f"[ERROR] 로봇에 연결할 수 없습니다: {e}")
if state != 5:
    sys.exit(f"[ERROR] 이동할 수 없는 상태입니다. (op_state {state}) status_reset_dcp3.py를 먼저 실행하세요.")

try:
    # 2. home 이동
    print("[이동] home", HOME)
    indy.movej(HOME, vel_ratio=VEL_RATIO, acc_ratio=100)

    # 3. 이동이 끝날 때까지 대기
    time.sleep(0.5)
    while indy.get_motion_data()["is_in_motion"]:
        time.sleep(0.2)

    # 4. 결과 확인
    data = indy.get_control_data()
    if data["op_state"] != 5 or max(abs(a - b) for a, b in zip(data["q"], HOME)) > 0.5:
        sys.exit(f"[ERROR] home에 도착하지 못했습니다. (op_state {data['op_state']}) 현재 각도: {data['q']}")
    print("[완료]", [round(v, 2) for v in data["q"]])
except KeyboardInterrupt:
    indy.stop_motion(2)                 # 2 = 부드럽게 정지
    print("[STOP]")
