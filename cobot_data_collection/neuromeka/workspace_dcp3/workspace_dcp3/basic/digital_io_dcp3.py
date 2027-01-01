"""
    Indy7 DCP3 Digital I/O 
    실행 : python3 digital_io_dcp3.py
    사용 : "DO번호 값" 입력 (예: 0 1 -> DO0에 1 전달). q 입력 시 종료
           새 터미널 창에 DI, DO 값이 0.5초마다 출력됨
"""
import os
import shutil
import subprocess
import sys
import threading
import time
from neuromeka import IndyDCP3

ROBOT_IP = "192.168.10.240"
IO_COUNT = 20                       # DI, DO 각각 0~19번


### 0.5초마다 DI, DO 값을 새 창에 출력
def show_io(window):
    while True:
        print("\n번호       " + "".join(f"{i:>3}" for i in range(IO_COUNT)), file=window, flush=True)
        for name, data in (("DI", indy.get_di()), ("DO", indy.get_do())):
            values = {s["address"]: s["state"] for s in data["signals"]}     # {번호: 값}
            print(time.strftime("%H:%M:%S ") + name + "".join(f"{values.get(i, '-'):>3}" for i in range(IO_COUNT)), file=window, flush=True)
        time.sleep(0.5)


# 1. 연결
indy = IndyDCP3(ROBOT_IP)
try:
    indy.get_di()
except Exception as e:
    sys.exit(f"[ERROR] 로봇에 연결할 수 없습니다: {e}")

try:
    # 2. DI, DO 출력 (새 터미널 창)
    terminal = shutil.which("lxterminal") or shutil.which("gnome-terminal") or shutil.which("xterm")
    if terminal:
        read_fd, write_fd = os.pipe()           # 이 프로그램 -> 새 창으로 값을 보내는 통로
        subprocess.Popen([terminal, "-e", f"cat /proc/{os.getpid()}/fd/{read_fd}"])
        threading.Thread(target=show_io, args=(os.fdopen(write_fd, "w"),), daemon=True).start()
    else:
        print("[ERROR] 새 창을 열 수 있는 터미널 프로그램이 없습니다. DI, DO 값은 출력되지 않습니다.")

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
