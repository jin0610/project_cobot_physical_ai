"""
    Indy7 DCP3 Digital I/O 
    실행 : python3 digital_io_dcp3.py
    사용 : "DO번호 값" 입력 (예: 0 1 -> DO0에 1 전달). q 입력 시 종료
           새 터미널 창에 DI 값이 0.5초마다 출력됨
"""
import os
import subprocess
import sys
import threading
import time
from neuromeka import IndyDCP3

ROBOT_IP = "192.168.10.240"
IO_COUNT = 20                       # DI, DO 각각 0~19번
DI_LOG = "/tmp/digital_input.log"   # DI 값을 적는 파일 (새 터미널 창이 이 파일을 보여줌)


### 0.5초마다 DI 값을 파일에 기록
def write_di():
    with open(DI_LOG, "w") as f:
        f.write("DI      " + "".join(f"{i:>3}" for i in range(IO_COUNT)) + "\n")
        while True:
            values = {s["address"]: s["state"] for s in indy.get_di()["signals"]}     # {번호: 값}
            f.write(time.strftime("%H:%M:%S") + "".join(f"{values.get(i, '-'):>3}" for i in range(IO_COUNT)) + "\n")
            f.flush()
            time.sleep(0.5)


# 1. 연결
indy = IndyDCP3(ROBOT_IP)
try:
    indy.get_di()
except Exception as e:
    sys.exit(f"[ERROR] 로봇에 연결할 수 없습니다: {e}")

try:
    # 2. DI 출력 (새 터미널 창)
    threading.Thread(target=write_di, daemon=True).start()
    time.sleep(0.5)
    command = ["tail", "-n", "+1", "-f", f"--pid={os.getpid()}", DI_LOG]
    try:
        subprocess.Popen(["gnome-terminal", "--"] + command)
    except FileNotFoundError:
        print("새 창을 열 수 없습니다. 다른 터미널에서 실행하세요:", " ".join(command))

    # 3. DO 신호 전달
    while True:
        text = input(f"\nDO번호(0~{IO_COUNT - 1}) 값(0/1), 종료 q: ").strip()
        if text.lower() == "q":
            break
        try:
            index, value = map(int, text.split())
        except ValueError:
            index = value = -1
        if not 0 <= index < IO_COUNT or value not in (0, 1):
            print("'번호 값' 형식으로 입력하세요. (예: 0 1)")
            continue
        result = indy.set_do([{"address": index, "state": value}])
        print(f"[전달] DO{index} = {value}, 로봇 응답: {result}")
except KeyboardInterrupt:
    print("\n[종료]")
