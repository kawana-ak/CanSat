"""
Potentia Main Program

Create: 2023/06/23
Author: Takuya Saito

"""
from basic_gps  import BasicGPS
from bno055     import *
from pot_bme280 import PotBME280
from h3lis331dl import H3LIS331DL
from im920      import IM920
from rover_calc import RoverCalc
from rover_task import RoverTask
from param      import Param
from motor      import Motor
from sd_card_writer import SdCardWriter
from machine import RTC, I2C, Pin
from machine import Timer
import time
import sys
import math
import uio

class PotentiaProgram:
    
    # クラス変数
    imu    = None # BNO055
    sdCard = None # SD Card
    rtc    = None # RTC
    timerG = None # 100Hz 最大G測定用タイマー
    
    heater = None # ヒーター
    battery_voltage  = None # ADCバッテリー 電圧
    photo_transistor = None # ADCフォトトランジスター
    
    # 前回のGPS座標
    prevLatitude  = 0.0
    prevLongitude = 0.0

    GLISMax = 0.0 # LIS331DLの過去1秒間の最大G
    GIMUMax = 0.0 # BNO055の過去1秒間の最大G
    
    
    @classmethod
    def getGMax( cls, timer ):
        """
        100Hzのタイマーで呼ばれる関数
        
        過去1秒間の最大加速度を求める
        """
        
        # lis331インスタンスから３軸の加速度データを取得する
        gx, gy, gz = H3LIS331DL.readAxis()
        
        # キャリブレーション
        gx = gx - (-1.45)
        gy = gy - (-1.5)
        gz = gz - 2.1
        
        g = math.sqrt( gx*gx + gy*gy + gz*gz )
        
        if cls.GLISMax < g:
            cls.GLISMax = g
        
        # 加速度を取得する
        accX, accY, accZ = cls.imu.accel()
        g16 = math.sqrt( accX*accX + accY*accY + accZ*accZ ) / 9.8
        if cls.GIMUMax < g16:
            cls.GIMUMax = g16


    @classmethod
    def initialize( cls ):
        """
        各種初期化を行う
        
        主にBME280, BNO055, GPS等のオブジェクトを初期設定する
        
        """
        
        ############################################
        # 最初にSDカードライブラリを生成する
        print("Initialize SD Card")
        cls.sdCard = SdCardWriter()

        # SDカードが使用可能かを調べる
        print( "Available SD Card = ", cls.sdCard.availableSDCard() )

        # Raspberry Pi Pico内蔵RTCの日時と時刻から
        # ファイル名を生成し、Logファイルを作る
        cls.sdCard.openFileByRTC()
        
        sdLog  = "year,month,day,hour,minute,second,"
        sdLog += "latitude,longitude,altitude,satellite,hdop,"
        sdLog += "goal distance,move distance,goal angle,"
        sdLog += "light,batt volt,"
        sdLog += "alt280,temp,pressure,humidity,"
        sdLog += "g200x,g200y,g200z,G200Max,"
        sdLog += "accX,accY,accZ,GIMUMax,"
        sdLog += "gyroX,gyroY,gyroZ,"
        sdLog += "magX,magY,magZ,"
        sdLog += "linAccX,linAccY,linAccZ,"
        sdLog += "gravX,gravY,gravZ,upside down deg,"
        sdLog += "heading,roll,pitch,"
        sdLog += "qW,qX,qY,qZ,"
        sdLog += "Description"
        
        # SDカードにログのヘッダを書き込む
        cls.sdCard.appendTextLine( sdLog )
        
        # Heater
        cls.heater = Pin(6, Pin.OUT)
        cls.heater.value(0)
        
        # ADC
        Pin(26, Pin.IN)
        Pin(28, Pin.IN)
        cls.battery_voltage  = machine.ADC(0)
        cls.photo_transistor = machine.ADC(2)
        
        # 前回のGPS座標
        cls.prevLatitude  = 0.0
        cls.prevLongitude = 0.0
        
        
        ############################################
        # IM920をUARTに接続
        print("Initialize IM920")
        IM920.connect( uartNum=1, baudrate=19200, txPin=Pin(8), rxPin=Pin(9), busyPin=7 )
        
        # 送信チャンネル 31〜39 (ARIB 24〜32)
        IM920.set_ch( Param.IM920_CH )
        
        # 送信電力を設定する 1:1mW / 2:10mW
        IM920.set_power( Param.IM920_POWER )
        
        # 動作モードを設定する 1:高速モード / 2:中距離モード / 3:長距離モード
        IM920.set_mode( Param.IM920_MODE )
        
        # 送信リトライ回数
        IM920.set_retry( Param.IM920_RETRY )
        
        # IM920で文字列を送信する
        IM920.send( "Program Start!" )
        
        if cls.sdCard.availableSDCard():
            IM920.send("sd=ok")
        else:
            IM920.send("sd=ng")


        ############################################
        # BME280を接続したRaspberry Pi picoのI2C接続に合わせて初期化する
        print("Initialize BME280")
        
        PotBME280.initialize( i2cNum=0, sdaPin=Pin(20), sclPin=Pin(21) )
       

        ############################################
        # モーターオブジェクトを作る
        print("Initialize Motor")
        Motor.init_motor( reverse=True, L1Pin=Pin(16), L2Pin=Pin(18), R1Pin=Pin(17), R2Pin=Pin(19) )
        
        # モータを止める
        Motor.direct_motor_drive( angle=0.0, speed=0 )
        
        
        ############################################
        # Potentiaでは、picoのI2C0 Pin20のSDA, Pin21のSCLに接続するので
        # 以下のようにして、BNO055用のI2Cオブジェクトを生成する
        print("Initialize BNO055")
        bno_i2c = I2C(0, sda=Pin(20), scl=Pin(21))  # EIO error almost immediately

        # BNO055オブジェクトをbno_i2cで生成する
        cls.imu = BNO055( bno_i2c )
        
        
        ############################################
        # h3lis331dlライブラリのインスタンスを生成する
        # データレートを100Hz
        # 加速度測定レンジを±200Gに設定する
        # H3LIS331DLのI2Cには、I2C 0, SDAはPin(20)に、SCLはPin(21)に接続する。
        print("Initialize H3LIS331DL")
        H3LIS331DL.initialize( i2cNum=0, sdaPin=Pin(20), sclPin=Pin(21) )

        # データレートを1000Hzに設定する
        H3LIS331DL.setDataRate(3)

        # 加速度測定レンジを±200Gに設定する
        H3LIS331DL.setFullScale( 200 )

        

        ############################################
        # GPSをUARTに接続
        print("Initialize GPS")
        IM920.send("Initialize GPS")
        BasicGPS.connect_uart_to_gps( 0, 9600, Pin(0), Pin(1) )

        # RTCオブジェクトを作る
        rtc = RTC()

        # GPSが有効なFixを取得するまで、ここで待ち続ける（Fixが取れるまでは先に進まない）
        print("Waiting for GPS Fix...")
        gotFix = False
        loopCount = 0

        while gotFix == False:
            valRtc = BasicGPS.get_gps_data()

            if valRtc == 0:
                _, _, _, fix, satellite, _ = BasicGPS.get_position()
                if fix != 0:
                    gotFix = True
                    print("GPS Fix OK! Satellite=", satellite)
                    break

            loopCount += 1
            if loopCount % 20 == 0:
                # 生きていることが分かるように定期的に状態を表示する
                print("Still waiting for GPS Fix... (", loopCount, ")")
                IM920.send("Waiting for GPS Fix...")

        # ここに来た時点でGPSは必ずFix済み
        try:
            BasicGPS.set_rtc_by_gps()
            print( "Set Pico RTC =", rtc.datetime() )
        except Exception as e:
            print("RTC set failed:", e)

        # GPSから位置情報等を取得する
        latitude, longitude, altitude, fix, satellite, hdop  = BasicGPS.get_position()

        # 前回のGPS座標
        cls.prevLatitude  = latitude
        cls.prevLongitude = longitude        
        
        ############################################
        # 現在高度での基準となる気圧を求める
        # ローバを地上に置いて、プログラム起動時に最初に1回だけやる
        # 実行に約1秒かかるenwr
        
        # BME280は起動に数秒かかるので、上でBME280のInitializeを
        # してから、時間を置いて基準気圧を測る必要がある
        IM920.send("Measuring Reference Pressure")
        
        PotBME280.measure_ref_press()
        
        # 測定結果をIM920で送る
        IM920.send( f"Reference Pressure = {PotBME280.p0:.1f} hPa")
        
        
                
        
        ############################################
        # 100Hzタイマー
        # 加速度の最大値を求めるためのタイマー
        cls.timerG = Timer()
        cls.timerG.init(period=10, callback=PotentiaProgram.getGMax )


    @classmethod
    def main( cls ):
        """
        メインルーチン

        """
        # 各種初期化を行う
        cls.initialize()
        
        while True:

            # GPSからデータを取得する
            # （取得するか、タイムアウトするまで戻ってこない）
            BasicGPS.get_gps_data()
                  
            # GPSの年月日、時分秒を取得する（int型の値が取得される）
            year, month, day, hour, minute, second = BasicGPS.get_datetime()
            
            # GPSから位置情報等を取得する
            latitude, longitude, altitude, fix, satellite, hdop  = BasicGPS.get_position()
            
            # BME280からデータを取り出す。
            # 温度、気圧、湿度、高度
            temp, press, hum, alt280 = PotBME280.get_values_with_alt()
            
            # H3LIS331DLから３軸の加速度データを取得する
            g200x, g200y, g200z = H3LIS331DL.readAxis()
            
            # BNO055からデータを取得する
            accX, accY, accZ          = cls.imu.accel()      # 加速度を取得する
            gyroX, gyroY, gyroZ       = cls.imu.gyro()       # ジャイロ値を取得する
            magX, magY, magZ          = cls.imu.mag()        # 磁気を取得する
            linAccX, linAccY, linAccZ = cls.imu.lin_acc()    # 線形加速度を取得する(m/(s**2))
            gravX, gravY, gravZ       = cls.imu.gravity()    # 重力加速度を取得する(m/(s**2))
            heading, roll, pitch      = cls.imu.euler()      # 絶対方向（オイラーベクトル）を取得する(degrees)
            qW, qX, qY, qZ            = cls.imu.quaternion() # クオータニオンを取得する
            
            # 光センサの値を取得する int (0 - 100)
            light = int(cls.photo_transistor.read_u16() / 65535.0 * 100.0)

            # バッテリー電圧を取得する float (V)
            # 計算式: volt = read_u16() / 65535 * 3.3 * (12 + 3.3)/3.3
            batt_volt = cls.battery_voltage.read_u16() / 65535.0 * 15.3
            
            # ゴールまでの距離を計算する(m)
            goal_distance = RoverCalc.calcDistance( latitude,            longitude,
                                                    Param.GOAL_LATITUDE, Param.GOAL_LONGITUDE )
            
            # 過去1秒間の移動距離を計算する(m)
            move_distance = RoverCalc.calcDistance( latitude,         longitude,
                                                    cls.prevLatitude, cls.prevLongitude )
            
            # ゴールの方向(rad)
            goal_angle = RoverCalc.calcDirectionGPS( Param.GOAL_LATITUDE, Param.GOAL_LONGITUDE,
                                                     latitude,            longitude,
                                                     cls.prevLatitude,    cls.prevLongitude )
            
            # 上方向ベクトルと重力ベクトルとのなす角を計算する
            _, upside_down_deg = RoverCalc.calculate_angle(gravX, gravY, gravZ, 0, 0, -1)
            
            # ローバの動作を行う
            # タスク動作結果を文字列で返してくる
            strCurrentTask, exit_flag = RoverTask.task_execute( light,
                                                                alt280,
                                                                cls.heater,
                                                                goal_angle,
                                                                goal_distance,
                                                                move_distance,
                                                                upside_down_deg,
                                                                cls.imu
                                                                )
            
            # IM920用ゴールまでの距離
            if goal_distance >= 9999:
                im_goal_dist = 9999
            else:
                im_goal_dist = goal_distance
            
            # IM920送信データ
            strIm1 = f"{latitude:.4f},{longitude:.4f},{alt280:.1f},{batt_volt:.1f}V" 
            #strIm2 = f"{cls.GLISMax:.1f}G,,{im_goal_dist:4.0f}m,{move_distance:.1f},"+strCurrentTask # 加速度測定時
            strIm2 = f"s{satellite},{im_goal_dist:4.1f}m,{move_distance:.1f},"+strCurrentTask # 通常動作時
            
            # IM920で送信する
            IM920.send_message( strIm1, strIm2 )
                
            
            # SD Card保存データ
            # センサデータを書き込む
            sdLog  = f"{year:04},{month:02},{day:02},"
            sdLog += f"{hour:02},{minute:02},{second:02},"
            sdLog += f"{latitude:.6f},{longitude:.6f},{altitude:.1f},{satellite},{hdop:.2f},"
            sdLog += f"{goal_distance:.1f},{move_distance:.1f},{goal_angle:.2f},"
            sdLog += f"{light:.0f},{batt_volt:.2f},"
            sdLog += f"{alt280:.1f},{temp:.1f},{press:.1f},{hum:.1f},"
            sdLog += f"{g200x:.1f},{g200y:.1f},{g200z:.1f},{cls.GLISMax:.1f},"
            sdLog += f"{accX:.1f},{accY:.1f},{accZ:.1f},{cls.GIMUMax:.1f},"
            sdLog += f"{gyroX:.0f},{gyroY:.0f},{gyroZ:.0f},"
            sdLog += f"{magX:.0f},{magY:.0f},{magZ:.0f},"
            sdLog += f"{linAccX:.1f},{linAccY:.1f},{linAccZ:.1f},"
            sdLog += f"{gravX:.1f},{gravY:.1f},{gravZ:.1f},{upside_down_deg:.1f},"
            sdLog += f"{heading:.0f},{roll:.0f},{pitch:.0f},"
            sdLog += f"{qW:.4f},{qX:.4f},{qY:.4f},{qZ:.4f},"
            sdLog += strCurrentTask # タスク実行結果をログの最後に追加する
            
            # ログを画面に表示する
            print( sdLog )

            # SDカードにログを書き込む
            cls.sdCard.appendTextLine( sdLog )

            
            # 200Gクリア
            cls.GLISMax = 0.0
            cls.GIMUMax = 0.0
            
            # 現在のGPS座標を保存
            cls.prevLatitude  = latitude
            cls.prevLongitude = longitude
            
            # プログラムを終了するか
            if exit_flag == True:
                # プログラム終了時はwhileループから抜ける
                break;
        
        # 100Hzタイマーを止める
        timerG.deinit()
        
        # モータを止める
        Motor.direct_motor_drive( angle=0.0, speed=0 )
        
            

# メイン関数を定義する
if __name__ == "__main__":
    
    try:
        #
        # mainメソッドを呼び出す
        #
        PotentiaProgram.main()
    
    except KeyboardInterrupt as e:
        #
        # Ctrl+Cが押されたとき
        #
        print( "Keyboard Interrupt!")
        sys.print_exception(e)
        
        # モータを止める
        Motor.direct_motor_drive( angle=0.0, speed=0 )
        
        # 100Hzタイマーを止める
        if PotentiaProgram.timerG != None:
            PotentiaProgram.timerG.deinit()
        
        # エラーメッセージをSDカードのログファイルに保存する
        error_stream = uio.StringIO()
        sys.print_exception(e, error_stream)
        error_message = error_stream.getvalue()
        PotentiaProgram.sdCard.appendTextLine( error_message )
        
        sys.exit()

    except Exception as e:
        #
        # 何らかのエラーが発生したとき
        #
        print("An exception occurred: ", e)
        sys.print_exception(e)
        
        # モータを止める
        Motor.direct_motor_drive( angle=0.0, speed=0 )
        
        # 100Hzタイマーを止める
        if PotentiaProgram.timerG != None:
            PotentiaProgram.timerG.deinit()
        
        # エラーメッセージをSDカードのログファイルに保存する
        error_stream = uio.StringIO()
        sys.print_exception(e, error_stream)
        error_message = error_stream.getvalue()
        PotentiaProgram.sdCard.appendTextLine( error_message )
        
        sys.exit()
    



