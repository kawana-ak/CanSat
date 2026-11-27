from Fusion import Fusion
from motor import Motor
import time


class NewGoalApproach:

    TASK = {
        "SEARCH": 0,
        "ONE_BALL": 1,
        "TWO_BALL": 2,
        "AVOID": 3,
        "APPROACH": 4,
        "FINAL_RUN": 5,
        "GOAL": 6,
    }

    state = TASK["SEARCH"]

    # 中点を保持
    middle_x = None
    middle_y = None

    avoid_start = 0

    @classmethod
    def run(cls):

        targets = Fusion.get_targets()

        ############################################
        # SEARCH
        ############################################
        if cls.state == cls.TASK["SEARCH"]:

            if len(targets) == 0:
                Motor.drive(1.0, 20)
                return False

            elif len(targets) == 1:
                cls.state = cls.TASK["ONE_BALL"]

            else:
                cls.state = cls.TASK["TWO_BALL"]

        ############################################
        # ONE BALL
        ############################################
        if cls.state == cls.TASK["ONE_BALL"]:

            if len(targets) == 0:
                cls.state = cls.TASK["SEARCH"]
                return False

            if len(targets) >= 2:
                cls.state = cls.TASK["TWO_BALL"]
                return False

            front = Fusion.find_front_ball(targets)

            Motor.drive(front["angle"]/45, 20)

            return False

        ############################################
        # TWO BALL
        ############################################
        if cls.state == cls.TASK["TWO_BALL"]:

            if len(targets) < 2:
                cls.state = cls.TASK["ONE_BALL"]
                return False

            front = Fusion.find_front_ball(targets)
            neighbor = Fusion.find_neighbor(front, targets)

            ####################################
            # TODO
            # 重なり判定
            ####################################

            overlap = False

            if overlap:
                cls.state = cls.TASK["AVOID"]
                cls.avoid_start = time.time()
                return False

            ####################################
            # 中点計算
            ####################################

            cls.middle_x = (
                front["local_x"] + neighbor["local_x"]
            ) / 2

            cls.middle_y = (
                front["local_y"] + neighbor["local_y"]
            ) / 2

            cls.state = cls.TASK["APPROACH"]

            return False

        ############################################
        # AVOID
        ############################################
        if cls.state == cls.TASK["AVOID"]:

            Motor.drive(0.7, 20)

            if time.time() - cls.avoid_start > 0.8:
                Motor.stop()
                cls.state = cls.TASK["SEARCH"]

            return False

        ############################################
        # APPROACH
        ############################################
        if cls.state == cls.TASK["APPROACH"]:

            ####################################
            # TODO
            # middle_x middle_yへ走行
            ####################################

            print(cls.middle_x, cls.middle_y)

            # 仮
            Motor.drive(0,20)

            ####################################
            # TODO
            # 到着判定
            ####################################

            arrived = False

            if arrived:

                cls.state = cls.TASK["FINAL_RUN"]
                cls.final_start = time.time()

            return False

        ############################################
        # FINAL RUN
        ############################################
        if cls.state == cls.TASK["FINAL_RUN"]:

            Motor.drive(0,20)

            if time.time() - cls.final_start > 1.0:

                Motor.stop()

                cls.state = cls.TASK["GOAL"]

            return False

        ############################################
        # GOAL
        ############################################
        if cls.state == cls.TASK["GOAL"]:

            Motor.stop()

            return True

        return False

        