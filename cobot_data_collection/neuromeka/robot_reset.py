"""
뉴로메카 Indy7 상태 리셋 (IndyDCP2)

실행: python3 robot_reset.py <ROBOT_IP>
예시: python3 robot_reset.py 192.168.0.222

동작
  1. 현재 상태 확인 -> 이미 정상(ready)이면 리셋하지 않고 종료
  2. reset_robot 전송 (제어 프로그램 TaskMan이 재시작되면서 연결이 끊기는 것이 정상)
  3. 다시 연결될 때까지 기다린 뒤 상태 확인 -> 정상이면 성공

주의
  - data_recorder_nas.py가 돌고 있을 때는 실행하지 마세요. 리셋하면 수집 쪽 연결도 끊깁니다.
  - 하드웨어 비상정지 버튼이 눌려 있으면 리셋해도 풀리지 않습니다. 버튼을 먼저 해제하세요.
"""
import sys
import time

from neuromeka import IndyDCP2

ROBOT_NAME = "NRMK-Indy7"
WAIT_SEC = 90            # 리셋 후 다시 정상이 될 때까지 기다리는 최대 시간
RETRY_SEC = 2            # 재접속 시도 간격


def read_status(ip):
    """연결 -> 상태 읽기 -> 연결 해제. 연결이 안 되면 None."""
    indy = IndyDCP2(ip, ROBOT_NAME)
    try:
        indy.connect()
        return indy.get_robot_status()
    except Exception:
        return None
    finally:
        try:
            indy.disconnect()
        except Exception:
            pass


def is_ok(st):
    return (st is not None and st.get("ready") and not st.get("resetting")
            and not st.get("emergency") and not st.get("error") and not st.get("collision"))


def main():
    if len(sys.argv) != 2:
        sys.exit("사용법: python3 robot_reset.py <ROBOT_IP>")
    ip = sys.argv[1]

    # 1. 현재 상태
    st = read_status(ip)
    if st is None:
        sys.exit(f"[ERROR] 로봇({ip})에 연결할 수 없습니다. 전원·네트워크를 확인하세요.")
    print("[현재 상태]", st)
    if is_ok(st):
        print("[INFO] 이미 정상 상태입니다. 리셋하지 않습니다.")
        return

    # 2. 리셋 전송 (TaskMan 재시작으로 연결이 끊기거나 SDK가 응답 해석 에러를 내도 정상)
    print("[리셋] reset_robot 전송...")
    indy = IndyDCP2(ip, ROBOT_NAME)
    try:
        indy.connect()
        indy.reset_robot()
    except Exception as e:
        print(f"[리셋] 연결이 끊겼습니다 (예상된 동작): {e}")
    finally:
        try:
            indy.disconnect()
        except Exception:
            pass

    # 3. 다시 정상이 될 때까지 대기
    print(f"[대기] 제어 프로그램 재시작 대기 (최대 {WAIT_SEC}초)...")
    time.sleep(5)
    deadline = time.time() + WAIT_SEC
    while time.time() < deadline:
        st = read_status(ip)
        if is_ok(st):
            print("[완료] 정상 상태로 돌아왔습니다:", st)
            return
        print("  ...", "연결 대기 중" if st is None else st)
        time.sleep(RETRY_SEC)

    # 실패
    print("[실패] 시간 안에 정상 상태가 되지 않았습니다. 마지막 상태:", st)
    if st and st.get("emergency"):
        print("  -> 비상정지 신호가 계속 들어오고 있습니다. 비상정지 버튼·케이블·안전 I/O를 확인하세요.")
    elif st and st.get("collision"):
        print("  -> 충돌 상태입니다. 로봇 주변을 확인한 뒤 Conty에서 리셋하세요.")
    else:
        print("  -> Conty에서 상태를 확인하거나 컨트롤 박스 전원을 껐다 켜 주세요.")
    sys.exit(1)


if __name__ == "__main__":
    main()
