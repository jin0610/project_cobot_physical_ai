"""
    시나리오 s3: Point1 <-> Point2 왕복하며 그리퍼로 집고 놓기

    이동만          : python3 scenarios/neuro_s3_dcp2.py <ROBOT_IP>
    위치 계산       : python3 scenarios/neuro_s3_dcp2.py <ROBOT_IP> --check   (로봇 이동 없음)
"""
import os
import sys
import time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from robot_utils_dcp2 import ScenarioBase, scenario_main


class Scenario(ScenarioBase):
    def run(self):
        # Gripper Open
        self.grip(9, 1)             # 지난번에 닫기 신호가 켜진 채 끝났을 경우를 대비
        time.sleep(0.2)
        self.grip(9, 0)

        self.go("initPos", "init")
#        self.go("p1Up", "init")
        self.go("p1", "down")
        while True:                 # Ctrl+C 또는 pkill 로 종료할 때까지 반복
            # Point1 에서 집어 Point2 에 놓기
            # Gripper Close
            self.grip(8, 1)             
            time.sleep(0.2)
            self.grip(8, 0)
            time.sleep(1)

            self.go("p1Up", "down")
            self.go("p2Up", "move")
            self.go("p2", "down")
            # Gripper Open 
            self.grip(9, 1)             
            time.sleep(0.2)
            self.grip(9, 0)
            time.sleep(1)

            # Point2 에서 다시 집어 Point1 에 놓기
            # Gripper Close
            self.grip(8, 1)             
            time.sleep(0.2)
            self.grip(8, 0)
            time.sleep(1)

            self.go("p2Up", "down")
            self.go("p1Up", "move")
            self.go("p1", "down")
            # Gripper Open 
            self.grip(9, 1)             
            time.sleep(0.2)
            self.grip(9, 0)
            time.sleep(1)


if __name__ == "__main__":
    scenario_main(Scenario)
