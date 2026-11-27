from demoCode.lidar import Lidar
from motor import Motor
import math
import time


class GoalCentering:

    DIST_THRESHOLD = 10.0
    MIN_POINTS = 6
    MAX_POINTS = 150

    MIN_RANGE = 15
    MAX_RANGE = 150

    IDEAL_DIST = 60
    DIST_TOLERANCE = 15
    REQUIRED_OBJECTS = 3

    TIMEOUT = 600      # 単体テスト中は30秒くらいがおすすめ

    @classmethod
    def init(cls):
        cls.start_time = time.time()
        Lidar.start()
        print("GoalCentering Start")

    @classmethod
    def update(cls):

        ##############################
        # LiDAR取得
        ##############################

        scan = Lidar.get_scan()

        if not scan:
            return None

        ##############################
        # scan_dataへ変換
        ##############################

        scan_data = [0] * 360

        for angle, dist in scan:

            dist *= 100

            angle = int(angle) % 360

            if 0 <= angle < 360:
                scan_data[angle] = dist

        ##############################
        # クラスタリング
        ##############################

        clusters = []
        current = []

        for a in range(360):

            d = scan_data[a]

            if d > 0:

                if len(current) == 0:

                    current.append((a, d))

                elif abs(d - current[-1][1]) < cls.DIST_THRESHOLD:

                    current.append((a, d))

                else:

                    clusters.append(current)
                    current = [(a, d)]

            elif len(current) > 0:

                clusters.append(current)
                current = []

        # 最後のクラスタを追加
        if len(current) > 0:
            clusters.append(current)

        ##############################
        # クラスタフィルタ
        ##############################

        valid = []

        objects_at_ideal = 0

        for c in clusters:

            if cls.MIN_POINTS <= len(c) <= cls.MAX_POINTS:

                avg = sum(x[1] for x in c) / len(c)

                if abs(avg - cls.IDEAL_DIST) <= cls.DIST_TOLERANCE:
                    objects_at_ideal += 1

                if cls.MIN_RANGE <= avg <= cls.MAX_RANGE:
                    valid.append((avg, c))

        valid.sort(key=lambda x: x[0])

        if len(valid) == 0:

            Motor.stop()
            return None

        ##############################
        # ベクトル合成
        ##############################

        sum_sin = 0.0
        sum_cos = 0.0

        rep_sin = 0.0
        rep_cos = 0.0

        for idx, (avg, c) in enumerate(valid):

            for ang, dist in c:

                rad = math.radians(ang)

                # 引力
                weight = dist / cls.MAX_RANGE

                sum_sin += math.sin(rad) * weight
                sum_cos += math.cos(rad) * weight

                # 近い2クラスタのみ反発
                if idx < 2:

                    rep = 1.0 / (dist + 0.3)

                    rep_sin += math.sin(rad) * rep
                    rep_cos += math.cos(rad) * rep

        final_sin = sum_sin - rep_sin * 15.0
        final_cos = sum_cos - rep_cos * 15.0

        goal_angle = math.degrees(
            math.atan2(final_sin, final_cos)
        ) % 360

        ##############################
        # 中央判定
        ##############################

        if objects_at_ideal >= 4:

            center = 2

        elif objects_at_ideal >= cls.REQUIRED_OBJECTS:

            center = 1

        else:

            center = 0

        ##############################
        # デバッグ表示
        ##############################

        print(
            f"GoalAngle:{goal_angle:.1f} "
            f"Center:{center} "
            f"Clusters:{len(valid)}"
        )

        ##############################
        # モータ制御
        ##############################

        steer, speed = cls.angle_to_motor(goal_angle)
        Motor.drive(steer, 55)

        ##############################
        # ゴール判定
        ##############################

        if center == 2:

            Motor.stop()
            Lidar.stop()

            print("Goal Centered!")

            return True

        ##############################
        # タイムアウト
        ##############################

        if time.time() - cls.start_time > cls.TIMEOUT:

            Motor.stop()
            Lidar.stop()

            print("GoalCenter Timeout")

            return False

        ##############################
        # 継続
        ##############################

        return None

    @classmethod
    def angle_to_motor(cls, goal_angle):

        # 0°を前方とした偏差角へ変換
        error = ((goal_angle + 180) % 360) - 180

        # 大きくズレたらその場旋回
        if abs(error) > 90:

            return (
                1.0 if error > 0 else -1.0,
                0
            )

        steer = error / 90.0

        steer = max(-1.0, min(1.0, steer))

        return steer, 40

if __name__ == "__main__":

    from demoCode.lidar import Lidar
    from soft_uart import SoftUART
    import time

    print("========== GoalCentering Test ==========")

    # 初期化
    SoftUART.init()
    Lidar.init()

    GoalCentering.init()

    scan = Lidar.get_scan()

    print(type(scan))

    print(scan)

    
    
    try:

        while True:

            result = GoalCentering.update()

            if result is True:
                print("### Goal Success ###")
                break

            elif result is False:
                print("### Timeout ###")
                break

            time.sleep(0.5)

    except KeyboardInterrupt:

        print("\nKeyboardInterrupt")

    finally:

        Motor.stop()

        try:
            Lidar.stop()
        except:
            pass

        try:
            SoftUART.close()
        except:
            pass

        print("========== Test End ==========")
