"""
Indy7 home 위치로 이동
실행: python3 go_home.py <ROBOT_IP>
"""
import sys
import time
from neuromeka import IndyDCP2

if len(sys.argv) != 2:
    print("사용법: python3 go_home.py <ROBOT_IP>")
    sys.exit(1)

JOINT_VEL_LEVEL = 3    # 이동 속도 레벨 (1=느림 ~ 9=빠름)

indy = IndyDCP2(sys.argv[1], "NRMK-Indy7")
indy.connect()
try:
    st = indy.get_robot_status()
    if st.get("emergency") or st.get("error") or st.get("collision") or not st.get("ready"):
        print("[ERROR] 로봇이 준비 상태가 아닙니다. Conty에서 리셋 후 다시 실행하세요:", st)
        sys.exit(1)

    for name in ("set_joint_vel_level", "set_joint_boundary_level"):
        if hasattr(indy, name):
            getattr(indy, name)(JOINT_VEL_LEVEL)
            break

    print("[이동] home")
    indy.go_home()
    time.sleep(0.2)
    while True:
        st = indy.get_robot_status()
        if st.get("emergency") or st.get("error") or st.get("collision"):
            print("[ERROR] 이동 중 이상 발생:", st)
            break
        if not st.get("busy"):
            print("[완료] home 도착:", [round(v, 2) for v in indy.get_joint_pos()])
            break
        time.sleep(0.1)
except KeyboardInterrupt:
    indy.stop_motion()
    print("정지")
finally:
    indy.disconnect()

