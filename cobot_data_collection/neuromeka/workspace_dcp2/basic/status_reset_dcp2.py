"""
    Indy7 DCP2 상태 확인 및 리셋
    실행 : python3 status_reset_dcp2.py
"""
import sys
from neuromeka import IndyDCP2

ROBOT_IP = "192.168.10.241"
ROBOT_NAME = "NRMK-Indy7"

# 1. 연결
indy = IndyDCP2(ROBOT_IP, ROBOT_NAME)
if not indy.connect():
    sys.exit("[ERROR] 로봇에 연결할 수 없습니다. 방금 리셋했다면 잠시 뒤 다시 실행하세요.")

try:
    # 2. 상태 확인
    status = indy.get_robot_status()
    print("[현재 상태]", status)
    if status["ready"] and not (status["emergency"] or status["collision"] or status["error"]):
        print("[INFO] 정상 상태입니다. 리셋하지 않습니다.")
    else:
        # 3. 리셋 (로봇이 바로 연결을 끊으면 SDK가 Segmentation fault로 끝날 수 있지만, 신호는 이미 전송된 상태)
        print("[RESET] 리셋 신호를 보냅니다. 1분 정도 뒤에 다시 실행해서 상태를 확인하세요.", flush=True)
        indy.reset_robot()
finally:
    # 4. 연결 해제
    indy.disconnect()
