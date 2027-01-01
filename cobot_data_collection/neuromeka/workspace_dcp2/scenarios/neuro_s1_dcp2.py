"""
    시나리오 s1: Point1 <-> Point2 왕복

    이동         : python3 scenarios/neuro_s1_dcp2.py <ROBOT_IP>
    위치 계산     : python3 scenarios/neuro_s1_dcp2.py <ROBOT_IP> --check   (로봇 이동 없음)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from robot_utils_dcp2 import ScenarioBase, scenario_main


class Scenario(ScenarioBase):
    def run(self):
        self.go("initPos", "init")
        self.go("p1", "down")
        while True:                 # Ctrl+C 또는 pkill 로 종료할 때까지 반복
            self.go("p1Up", "down")
            self.go("p2Up", "move")
            self.go("p2", "down")
            self.go("p2Up", "down")
            self.go("p1Up", "move")
            self.go("p1", "down")


if __name__ == "__main__":
    scenario_main(Scenario)
