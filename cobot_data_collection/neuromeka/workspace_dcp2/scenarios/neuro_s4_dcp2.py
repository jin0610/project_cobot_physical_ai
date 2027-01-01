"""
    시나리오 s4: 이송 중 낙하. 떨어진 위치로 돌아가 다시 집어 p1 에 놓고 반복

    이동만          : python3 scenarios/neuro_s4_dcp2.py <ROBOT_IP>
    위치 계산       : python3 scenarios/neuro_s4_dcp2.py <ROBOT_IP> --check   (로봇 이동 없음)
"""
import os
import sys
import time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from robot_utils_dcp2 import ScenarioBase, scenario_main, DO_CLOSE

DROP_AT = 50                        # 떨어뜨릴 위치. p1Up -> p2Up 구간의 몇 % 지점 (0~100 %)
PICK_OFFSET = None                  # 놓은 각도에서 진행 방향으로 더 밀려간 각도 (deg). 재서 입력
                                    # None 이면 한 번 떨어뜨리고 놓은 각도 위에서 멈춤 (측정용)


class Scenario(ScenarioBase):
    def set_drop_point(self, j1, offset):
        """떨어진 위치를 drop, dropUp 지점으로 등록. offset: 놓은 각도에서 진행 방향(p1 -> p2)으로 더 밀려간 각도"""
        j1 += offset if self.c["joint1_move"] > 0 else -offset
        if abs(j1) > self.c["j1_limit"]:
            raise ValueError(f"J1 {j1:.1f} 이 허용 범위 ±{self.c['j1_limit']} 밖입니다.")
        self.points["drop"] = [j1] + self.points["p1"][1:]          # J1 만 다르므로 높이와 거리는 p1 과 같음
        self.points["dropUp"] = [j1] + self.points["p1Up"][1:]

    def run(self):
        self.grip(DO_CLOSE, 0)      # 지난번에 닫기 신호가 켜진 채 끝났을 경우를 대비
        self.grip_open()
        self.go("initPos", "init")
        self.go("p1Up", "init")
        self.go("p1", "down")
        while True:                 # Ctrl+C 또는 pkill 로 종료할 때까지 반복
            # p1 에서 집어 옮기는 중에 떨어뜨리고, 빈 그리퍼로 p2 까지 이동
            self.grip_close()
            self.go("p1Up", "down")
            q = self.go("p2Up", "move", at=DROP_AT, action=self.grip_open)
            self.go("p2", "down")
            self.go("p2Up", "down")

            # 떨어진 위치에서 다시 집어 p1 에 놓기
            self.set_drop_point(q[0], PICK_OFFSET or 0)
            self.go("dropUp", "move")
            if PICK_OFFSET is None:
                print(f"[측정] 놓은 각도 J1 {q[0]:.1f}° 위에서 멈췄습니다. 물건까지의 각도를 PICK_OFFSET 에 넣으세요.")
                return
            self.go("drop", "down")
            self.grip_close()
            self.go("dropUp", "down")
            self.go("p1Up", "move")
            self.go("p1", "down")
            self.grip_open()
            time.sleep(1)


if __name__ == "__main__":
    scenario_main(Scenario)
