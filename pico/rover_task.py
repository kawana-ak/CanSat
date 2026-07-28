"""
Filename: rover_task.py

ローバのタスク実行を処理するクラス

Create: 2023/06/30
Author: Takuya Saito

"""
from param import Param
from motor import Motor
from im920 import IM920
import math
from PIO_uart import PIOUART
import time

class RoverTask:
    
    # タスク種類の定義
    TASK = {
        "STARTUP": 1,                    # スタートアップ
        "WAIT_FOR_SUN_SENSOR_DARK": 2,   # ロケットに入れられて暗くなるのを待つ
        "WAIT_FOR_SUN_SENSOR_BRIGHT": 3, # ロケットから放出されて明るくなるのを待つ
        "AFTER_SUN_TIMER":4,             # 明るくなった後待つとき
        "WAIT_FOR_BALOON_ALTITUDE":5,    # ロケットで上空に行くまで待つ
        "WAIT_FOR_DROP_ALTITUDE":6,      # 上空から放出されて地面に落ちるまで待つ
        "WAIT_BEFORE_HEATER":7,          # パラシュートカットヒーターをONにする前に待つ（ARLISSロスト対策用）
        "PARACHUTE_CUT_HEATER": 8,       # パラシュートカットヒーターをONの状態
        "ROVER_START":9,                 # ローバ走行開始（直進走行）
        "ROVER_CONTROL":10,              # ローバがGPSでゴールに向けて制御走行をしている
        "ROVER_STUCK_ESCAPE":11,         # スタック脱出動作時
        "ROVER_UPSIDE_DOWN":12,          # ひっくり返り直し時
        "ROVER_GOALED":13,               # ローバがゴール判定したとき
        "EXIT":14,                       # プログラムを終了する
        "HANDSHAKE":15,
        "START_MISSION":16,
        "ZERO2_CONTROL":17
    }
    
    counter = 0
    upside_down_counter = 0
    current_task = TASK["STARTUP"]
    
    gps_goal = False
    zero2_power = False
    zero2_piouart = False
    
    imu_counter =0
    startTime = 0
    
    @classmethod
    def task_execute(cls, light, alt280, heater, angle, goal_distance, move_distance, upside_deg ,imu):
        """
        ローバのどのタスクを行うのかを決めて、そのタスク処理のメソッドを実行する
        """
        # プログラムを終了するフラグ。Trueにするとプログラムを停止する
        program_exit_flag = False
        cls.imu = imu
        
        if cls.gps_goal:
            msg = ""
            packet = None
            
            if not cls.zero2_power:
                #電源を入れる処理
                cls.zero2_power = True
                
            try:
                msg = PIOUART.readline()
            
            
            
                if msg:
                    packet = msg.strip().split(",")
                    
                    
                    if cls.zero2_piouart:
                        if packet[0] == "REQ":
                            if packet[1] == "IMU":
                                yaw, roll, pitch = cls.imu.euler()
                                PIOUART.write(f"IMU,{yaw},{roll},{pitch}")
                
            except Exception as e:
                pass
                
            
        
        if cls.current_task == cls.TASK["STARTUP"]:
            # Startup
            strCurrentTask = cls.startup()
                
        elif cls.current_task == cls.TASK["WAIT_FOR_SUN_SENSOR_DARK"]:
            # ロケットに入れられて暗くなるまで待つ
            strCurrentTask = cls.wait_for_sun_sensor_dark( light )
            
        elif cls.current_task == cls.TASK["WAIT_FOR_SUN_SENSOR_BRIGHT"]:
            # ロケットから放出されて明るくなるまで待つ
            strCurrentTask = cls.wait_for_sun_sensor_bright( light )
            
        elif cls.current_task == cls.TASK["AFTER_SUN_TIMER"]:
            # ロケット放出後地上に落ちるまで待つ
            strCurrentTask = cls.after_sun_timer()
        
        elif cls.current_task == cls.TASK["WAIT_FOR_BALOON_ALTITUDE"]:
            # ロケットで上空に行く高度になるのを待つ
            strCurrentTask = cls.wait_for_baloon_altitude( alt280 )
        
        elif cls.current_task == cls.TASK["WAIT_FOR_DROP_ALTITUDE"]:
            # 地上へ落下する高度になるのを待つ
            strCurrentTask = cls.wait_for_drop_altitude( alt280 )
            
        elif cls.current_task == cls.TASK["WAIT_BEFORE_HEATER"]:
            # ヒーターON前に待つ
            strCurrentTask = cls.wait_before_heater()
            
        elif cls.current_task == cls.TASK["PARACHUTE_CUT_HEATER"]:
            # ヒーターをONにする
            strCurrentTask = cls.parachute_cut_heater( heater )
        
        elif cls.current_task == cls.TASK["ROVER_START"]:
            # ローバ走行開始（直進走行）
            strCurrentTask = cls.rover_start()
        
        elif cls.current_task == cls.TASK["ROVER_CONTROL"]:
            # ゴール方向へローバを走行させる
            strCurrentTask = cls.rover_control( angle, goal_distance, move_distance, upside_deg )
        
        elif cls.current_task == cls.TASK["ROVER_STUCK_ESCAPE"]:
            # スタック脱出動作をする
            strCurrentTask = cls.rover_stuck_escape()
        
        elif cls.current_task == cls.TASK["ROVER_UPSIDE_DOWN"]:
            # ひっくり返り直し動作をする
            strCurrentTask = cls.rover_upside_down()
            
        elif cls.current_task == cls.TASK["HANDSHAKE"]:
            strCurrentTask = cls.handshake(packet)
            
        elif cls.current_task == cls.TASK["START_MISSION"]:
            strCurrentTask = cls.start_mission(packet)
            
        elif cls.current_task == cls.TASK["ZERO2_CONTROL"]:
            strCurrentTask = cls.zero2_control(packet)

        
        elif cls.current_task == cls.TASK["ROVER_GOALED"]:
            # ゴール判定した後
            strCurrentTask = cls.rover_goaled()
            
        elif cls.current_task == cls.TASK["EXIT"]:
            # プログラムを終了する
            program_exit_flag = True
            strCurrentTask = "Exit Program"
        
        
            
        else:
            strCurrentTask = "ERROR: Unknown Task!!!"
        
        return strCurrentTask, program_exit_flag
    

    @classmethod
    def startup(cls):
        """
        スタートアップ時の処理
        """
        cls.counter = cls.counter + 1
        
        if cls.counter >= Param.STARTUP_TIME and Param.STARTUP_FOREVER == False:
            # スタートアップが終わったとき
            cls.counter = 0
            
            if Param.ENABLE_UP_DOWN == True:
            
                # スタートアップタイムが過ぎたとき、次のタスクを設定する
                if Param.USE_ALTITUDE == False:
                    # 高度センサを使わないとき（明るさセンサを使うとき）
                    cls.current_task = cls.TASK["WAIT_FOR_SUN_SENSOR_DARK"]
                else:
                    # 高度センサを使うとき
                    cls.current_task = cls.TASK["WAIT_FOR_BALOON_ALTITUDE"]
            else:
                cls.current_task = cls.TASK["WAIT_BEFORE_HEATER"]

            return "StartupEnd"
        
        else:
            strVal = "Startup"+str(cls.counter)+"/"+str(Param.STARTUP_TIME)
            if cls.counter == 2:
                strVal += " TargetLat=" + str(Param.GOAL_LATITUDE)
            elif cls.counter == 4:
                strVal += " TargetLon=" + str(Param.GOAL_LONGITUDE)
            return strVal

    @classmethod
    def wait_for_sun_sensor_dark( cls, light ):
        """
        ロケットに入れられて暗くなるのを待つ
        """
        
        cls.counter = cls.counter + 1
        
        if light >= Param.SUNSENSOR_DARK_VALUE:
            cls.counter = 0
        
        if cls.counter >= Param.SUNSENSOR_DARK_TIME:
            cls.counter = 0
            cls.current_task = cls.TASK["WAIT_FOR_SUN_SENSOR_BRIGHT"]
            return "Wait4DarkOK!"
        else:
            return "Wait4Dark"+str(light)+":"+str(cls.counter)+"/"+str(Param.SUNSENSOR_DARK_TIME)



    @classmethod
    def wait_for_sun_sensor_bright( cls, light ):
        """
        ロケットから放出されて明るくなるのを待つ
        """
        cls.counter = cls.counter + 1

        if light < Param.SUNSENSOR_BRIGHT_VALUE:
            cls.counter = 0

        if cls.counter >= Param.SUNSENSOR_BRIGHT_TIME:
            cls.counter = 0
            cls.current_task = cls.TASK["AFTER_SUN_TIMER"]
            return "Wiat4BrightOK!"
        else:
            return "Wait4Bright"+str(light)+":"+str(cls.counter)+"/"+str(Param.SUNSENSOR_BRIGHT_TIME)

    @classmethod
    def after_sun_timer( cls ):
        """
        ロケット放出後待つ
        """
        cls.counter = cls.counter + 1
        
        if cls.counter >= Param.AFTER_SUN_TIME:
            counter = 0
            
            # スタートアップタイムが過ぎたとき、次のタスクを設定する
            cls.current_task = cls.TASK["WAIT_BEFORE_HEATER"]
            return "AfterSunEnd"
        else:
            return "AfterSun"+str(cls.counter)+"/"+str(Param.AFTER_SUN_TIME)

    @classmethod
    def wait_for_baloon_altitude( cls, altitude ):
        """
        ロケットや気球で上空に行くのを待つ
        """
        cls.counter = cls.counter + 1
        
        if altitude < Param.BALOON_ALTITUDE:
            cls.counter = 0
        
        if cls.counter >= Param.BALOON_ALTITUDE_TIME:
            cls.counter = 0
            cls.current_task = cls.TASK["WAIT_FOR_DROP_ALTITUDE"]
            return "Wait4BalAltOK!"
        else:
            return "Wait4BalAlt"+f"{altitude:.1f}"+":"+str(cls.counter)+"/"+str(Param.BALOON_ALTITUDE_TIME)

    @classmethod
    def wait_for_drop_altitude( cls, altitude ):
        """
        ロケットから放出されて地上に落下する高度になるのを待つ
        """
        cls.counter = cls.counter + 1

        if altitude > Param.DROPPED_ALTITUDE:
            cls.counter = 0

        if cls.counter >= Param.DROPPED_ALTITUDE_TIME:
            cls.counter = 0
            cls.current_task = cls.TASK["WAIT_BEFORE_HEATER"]
            return "Wiat4DropAltOK!"
        else:
            return "Wait4DropAlt"+f"{altitude:.1f}"+":"+str(cls.counter)+"/"+str(Param.DROPPED_ALTITUDE_TIME)

    @classmethod
    def wait_before_heater( cls ):
        """
        ヒーターONの前に待つ
        """
        cls.counter = cls.counter + 1
        
        if Param.ENABLE_HEATER == False:
            # ヒーターを使わないとき
            cls.counter = 0
            cls.current_task = cls.TASK["ROVER_START"]
            
            return "No Heater"
        
        if cls.counter >= Param.BEFORE_HEATER_TIME:
            cls.counter = 0
            
            # WAIT_BEFORE_HEATERが過ぎたとき、次のタスクを設定する
            cls.current_task = cls.TASK["PARACHUTE_CUT_HEATER"]
            return "BeforeHeaterEnd"
        else:
            return "BeforeHeater"+str(cls.counter)+"/"+str(Param.BEFORE_HEATER_TIME)

    @classmethod
    def parachute_cut_heater( cls, heater ):
        """
        ヒーターON
        """
        cls.counter = cls.counter + 1
        
        if cls.counter >= Param.PARACHUTE_TIME:
            cls.counter = 0
            
            # ヒーターOFF
            heater.value(0)
            # PARACHUTE_TIMEが過ぎたとき、次のタスクを設定する
            cls.current_task = cls.TASK["ROVER_START"]
            return "HeaterEnd"
        else:
            # ヒーターON
            heater.value(1)
            return "Heater"+str(cls.counter)+"/"+str(Param.PARACHUTE_TIME)

    @classmethod
    def rover_start( cls ):
        """
        ローバ走行開始（一定時間直進走行）
        """
        cls.counter = cls.counter + 1
        
        if cls.counter == 1:
            # 走行開始した直後のとき
            IM920.set_power( Param.IM920_RUN_POW ) # 走行開始後送信電力を設定する
        
        if cls.counter >= Param.ROVER_START_TIME:
            cls.counter = 0
            
            # ROVER_START_TIMEが過ぎたとき、次のタスクを設定する
            cls.current_task = cls.TASK["ROVER_CONTROL"]
            return "RoverStartEnd"
        
            #2秒以下なら右に旋回
        elif cls.counter < 2:
            Motor.direct_motor_drive( angle=1.5, speed=Param.MOTOR_SPEED )
            return "RoverStart"+str(cls.counter)+"/"+str(Param.ROVER_START_TIME)
            
        else:
            # 直進走行
            Motor.direct_motor_drive( angle=0.0, speed=Param.MOTOR_SPEED )
            return "RoverStart"+str(cls.counter)+"/"+str(Param.ROVER_START_TIME)

    @classmethod
    def rover_control( cls, angle, goal_distance, move_distance, upside_deg ):
        """
        ローバ制御走行
        
        Parameters:
           angle: float ゴールの方向(rad), -π～+π
           goal_distance: ゴールまでの距離(m)
           upside_deg: ローバ上方向ベクトルとのなす角(度)
           
        """
        
        # スタック判定用カウンタ
        if move_distance <= Param.STUCK_MOVE_DIST:
            # 過去1秒間の移動距離がSTUCK_MOVE_DIST以下のときカウンタに+1する
            cls.counter = cls.counter + 1
        else:
            cls.counter = 0
        
        # ひっくり返り判定用カウンタ
        if upside_deg <= Param.UPSIDE_DOWN_DEG:
            # ひっくり返り角度判定内のとき＋１
            cls.upside_down_counter = cls.upside_down_counter + 1
        else:
            cls.upside_down_counter = 0
            
        
        steer_angle = angle/math.pi * Param.STEER_P
        if steer_angle > 1.0:
            steer_angle = 1.0
        elif steer_angle < -1.0:
            steer_angle = -1.0
            
        if goal_distance <= Param.GOAL_JUDGE_DIST:
            # ゴール判定距離に来たとき
            cls.current_task = cls.TASK["ROVER_GOALED"]
            cls.counter = 0
            
            Motor.direct_motor_drive( angle=steer_angle, speed=0 )
            
            return "GPS Goal judge!!!"
        else:
            # ゴール判定距離より遠いとき
            
            if cls.counter >= Param.STUCK_TIME:
                # スタックしたとき
                #
                # STUCK_TIMEの間連続して移動距離がSTUCK_MOVE_DIST以下のとき
                # スタックしたと判断する
                cls.counter = 0
                Motor.direct_motor_drive( angle=0.0, speed=0 )
                cls.current_task = cls.TASK["ROVER_STUCK_ESCAPE"]
                
                return "Rover Stucked!!!"
            
            elif cls.upside_down_counter >= Param.UPSIDE_DOWN_TIME:
                # ひっくり返ったとき
                cls.upside_down_counter = 0
                Motor.direct_motor_drive( angle=0.0, speed=0 )
                cls.current_task = cls.TASK["ROVER_UPSIDE_DOWN"]
                
                return "Rover Upside Down!!!"
            
            else:
                # スタックしていないとき
        
                # ゴール方向へハンドルを切ってモータを動かす
                Motor.direct_motor_drive( angle=steer_angle, speed=Param.MOTOR_SPEED )
                
                return f"Run{steer_angle:.1f}"

    @classmethod
    def rover_stuck_escape( cls ):
        """
        スタック脱出動作
        """
        cls.counter = cls.counter + 1
        
        if cls.counter < 2:
            Motor.direct_motor_drive( angle=-2.0, speed=Param.MOTOR_STUCK_ESCAPE_SPEED )
            return "Stuck Escape" + str(cls.counter)
        
        elif cls.counter < 4:
            Motor.direct_motor_drive( angle=+2.0, speed=Param.MOTOR_STUCK_ESCAPE_SPEED )
            return "Stuck Escape" + str(cls.counter)
        
        else:
            # スタック脱出動作終了
            Motor.direct_motor_drive( angle=0.0, speed=0 )
            cls.counter = 0
            cls.current_task = cls.TASK["ROVER_CONTROL"]
            return "Stuck Escape End"
    
    @classmethod
    def rover_upside_down( cls ):
        """
        ひっくり返り直し動作
        """
        # ひっくり返り直し動作
        Motor.direct_motor_drive( angle=0.0, speed=Param.MOTOR_UPSIDE_DOWN_SPEED )
        cls.upside_down_counter = 0
        cls.current_task = cls.TASK["ROVER_CONTROL"]
        
        return "Upside Down End"

    @classmethod
    def rover_goaled( cls ):
        """
        ローバゴール判定後
        """
        cls.counter = cls.counter + 1
        
        if cls.counter >= Param.GOAL_JUDGED_TIME:
            cls.counter = 0
            
            # GOAL_JUDGED_TIMEが過ぎたとき、次のタスクを設定する
            cls.current_task = cls.TASK["HANDSHAKE"]
            cls.gps_goal = True
            return "GPS GOAL!!"
        else:
            # ローバ停止
            Motor.direct_motor_drive( angle=0.0, speed=0 )
            
            return "Goal Judged"+str(cls.counter)+"/"+str(Param.GOAL_JUDGED_TIME)
        
        
    @classmethod
    def handshake( cls , packet ):
        cls.counter += 1
        if packet is not None and packet[0] == "MIS" and len(packet) >= 3:
            if packet[1] == "handshake":
                if packet[2] == "ready":
                    
                    PIOUART.write("MIS,handshake,ready_ok")
                    return f"zero2_ready:{cls.counter}/{Param.END_HANDSHAKE}"

                elif packet[2] == "handshake_ok":
                    cls.counter = 0
                    cls.current_task = cls.TASK["START_MISSION"]
                    cls.zero2_piouart = True
                    return "HandshakeEnd"

        # 再起動処理
        #if cls.count == Param.REBOOT_ZERO2:
        #電源off->lastTime=time.time -> time.time - lastTime > 放電時間 ->電源オン
        #↑フラグでも立ててcountの進みを調整する予定
        if cls.counter > Param.END_HANDSHAKE:
            cls.current_task = cls.TASK["EXIT"]
            return "handshakeFail"

    @classmethod
    def start_mission( cls , packet ):
        cls.counter += 1
        

        PIOUART.write("MIS,start_mission,start")
        print(f"send: MIS,mission_start,start (Count: {cls.counter})")
        

        if cls.counter >= 100:
            cls.counter = 0
            cls.current_task = cls.TASK["ZERO2_CONTROL"]
            print("タイムアウトのため強制的にミッション中に移行")
            
        if packet is None:
            return "No message"
        
        if  packet[0] == "MIS" and len(packet) >= 3:
            if packet[1] == "start_mission":    
                if packet[2] == "mission_start":
                    cls.counter = 0
                    cls.current_task = cls.TASK["ZERO2_CONTROL"]
                    return "start_mission_end"

    @classmethod
    def zero2_control(cls, packet):

        nowTime = time.time()

        # メッセージなし
        if packet is None:

        # 1秒以上通信がない場合停止
            if nowTime - cls.startTime >= 2:
                Motor.direct_motor_drive(0, 0)
                return "No message"

        # 1秒以内なら前回指令を維持
            return "Continue"


    # MOT制御
        if packet[0] == "MOT":

            if len(packet) < 3:
                return "Invalid MOT packet"

            try:
                angle = float(packet[1])
                speed = int(packet[2])

                Motor.direct_motor_drive(angle, speed)

            # 最終受信時間更新
                cls.startTime = nowTime

            except (ValueError, TypeError):
                return "Invalid Motor Value"

            return "Motor control"


        elif packet[0] == "MIS":

            if len(packet) < 2:
                return "Invalid MIS packet"

            if packet[1] == "GoalApproach":
                return "GoalApproach"

            elif packet[1] == "3DSCAN":
                return "3DSCAN"

            else:
                return "Unknown mission"


        else:
            return "Unknown message"            
