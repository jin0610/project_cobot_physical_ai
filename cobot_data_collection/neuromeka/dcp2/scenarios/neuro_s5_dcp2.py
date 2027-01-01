"""
    시나리오 s5: 상승 중 낙하. 왕복 후 p1 에서 다시 집어 반복

    이동만          : python3 scenarios/neuro_s5_dcp2.py <ROBOT_IP>
    위치 계산       : python3 scenarios/neuro_s5_dcp2.py <ROBOT_IP> --check   (로봇 이동 없음)
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from robot_utils_dcp2 import ScenarioBase, scenario_main, DO_CLOSE

DROP_AT = 50                        # 떨어뜨릴 위치. p1 -> p1Up 구간의 몇 % 지점 (0~100 %)


class Scenario(ScenarioBase):
    def run(self):
        self.grip(DO_CLOSE, 0)      # 지난번에 닫기 신호가 켜진 채 끝났을 경우를 대비
        self.grip_open()
        self.go("initPos", "init")
        self.go("p1Up", "init")
        self.go("p1", "down")
        while True:                 # Ctrl+C 또는 pkill 로 종료할 때까지 반복
            # p1 에서 집어 들어 올리는 중에 떨어뜨리기
            self.grip_close()
            self.go("p1Up", "down", at=DROP_AT, action=self.grip_open)

            # 빈 그리퍼로 왕복한 뒤 p1 으로 복귀
            self.go("p2Up", "move")
            self.go("p2", "down")
            self.go("p2Up", "down")
            self.go("p1Up", "move")
            self.go("p1", "down")


if __name__ == "__main__":
    scenario_main(Scenario)
