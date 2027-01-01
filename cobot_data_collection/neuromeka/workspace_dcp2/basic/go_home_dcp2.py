"""
    Indy7 DCP2 home 위치로 이동
    실행 : python3 go_home_dcp2.py
    정지 : Ctrl+C
    주의 : 동시 연결이 1개뿐이므로 수집이나 시나리오를 종료한 뒤 실행
"""
import sys
import time
from neuromeka import IndyDCP2

ROBOT_IP = "192.168.10.241"
ROBOT_NAME = "NRMK-Indy7"
JOINT_VEL_LEVEL = 3         # 이동 속도 1(느림) ~ 9(빠름)

# 1. 연결
indy = IndyDCP2(ROBOT_IP, ROBOT_NAME)
if not indy.connect():
    sys.exit("[ERROR] 로봇에 연결할 수 없습니다.")

try:
    # 2. 상태 확인
    status = indy.get_robot_status()
    if not status["ready"] or status["busy"] or status["emergency"] or status["collision"] or status["error"]:
        sys.exit(f"[ERROR] 이동할 수 없는 상태입니다. status_reset_dcp2.py를 먼저 실행하세요.\n{status}")

    # 3. home 이동
    indy.set_joint_vel_level(JOINT_VEL_LEVEL)
    print("[이동] home")
    error = indy.go_home()
    if error:
        sys.exit(f"[ERROR] 이동 명령이 거절되었습니다. (에러코드 {error})")

    # 4. 이동이 끝날 때까지 대기
    while True:
        time.sleep(0.2)
        status = indy.get_robot_status()
        if status["emergency"] or status["collision"] or status["error"]:
            sys.exit(f"[ERROR] 이동 중 이상 발생: {status}")
        if not status["busy"]:
            break
    print("[완료]", [round(v, 2) for v in indy.get_joint_pos()])
except KeyboardInterrupt:
    # 통신 도중 끊긴 연결로는 정지 명령이 나가지 않으므로 새로 연결해서 정지
    indy.disconnect()
    indy = IndyDCP2(ROBOT_IP, ROBOT_NAME)
    indy.connect()
    indy.stop_motion()
    print("[STOP]")
finally:
    # 5. 연결 해제
    indy.disconnect()
