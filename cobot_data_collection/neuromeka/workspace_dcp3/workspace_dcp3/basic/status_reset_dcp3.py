"""
    Indy7 DCP3 상태 확인 및 리셋
    실행 : python3 status_reset_dcp3.py
"""
import sys
import time
from neuromeka import IndyDCP3

ROBOT_IP = "192.168.10.240"

# 1. 연결 및 상태 확인 (op_state 5 = 대기)
indy = IndyDCP3(ROBOT_IP)
try:
    state = indy.get_control_data()["op_state"]
except Exception as e:
    sys.exit(f"[ERROR] 로봇에 연결할 수 없습니다: {e}")
print("[현재 상태] op_state", state)
if state in (5, 6, 7, 10, 17, 18):
    sys.exit("[INFO] 정상 상태입니다. 리셋하지 않습니다.")
print("[원인]", indy.get_violation_data()["violation_str"])

# 2. 리셋
print("[RESET]", indy.recover())

# 3. 결과 확인 (최대 15초)
for _ in range(15):
    time.sleep(1)
    state = indy.get_control_data()["op_state"]
    if state == 5:
        sys.exit("[완료] 정상 상태로 돌아왔습니다.")
print(f"[ERROR] 리셋되지 않았습니다. op_state {state}, 원인:", indy.get_violation_data()["violation_str"])
