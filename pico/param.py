"""
FileName: param.py

Roverのパラメータ

description:
   ローバのセッティングパラメータをまとめたクラスです

Create: 2023/06/30
Author: Takuya Saito

"""
class Param:
    
    # ゴール座標
    GOAL_LATITUDE  =  40.142625
    GOAL_LONGITUDE =  39.987608

    # モーター
    MOTOR_SPEED              =  80 # 走行スピード (0-100)
    MOTOR_STUCK_ESCAPE_SPEED =  90 # スタック脱出時モータスピード(0-100)
    MOTOR_UPSIDE_DOWN_SPEED  = 100 # ひっくり返り直し時走行速度(0-100)

    # ステアリング比例パラメータ (0.0 - 1.0)
    STEER_P = 0.5000

    # ゴール判定して停止するゴールからの距離(m)
    GOAL_JUDGE_DIST = 2.0

    # ゴール判定後、プログラム停止するまでの時間(s)
    GOAL_JUDGED_TIME = 10

    # ローバの1秒間の移動距離が以下の距離(m)以下を
    STUCK_MOVE_DIST = 0.3

    # この時間以上連続したとき、スタックしたと判定する
    STUCK_TIME = 20

    # 各種設定
    STARTUP_TIME = 10
    
    # True: スタートアップ状態を永遠に保つ
    #       GPS位置測定等データ取得に使う
    # False: 通常動作時
    STARTUP_FOREVER = False

    # 明るさセンサ or 気圧センサで上昇・下降の判断をするか
    # True:  する。本番やE2EなどのテストではTrueにする
    # False: しないでスキップする。テスト時用
    ENABLE_UP_DOWN = True

    # パラシュートカットヒーターを動作させるか
    # True:  動作させる
    # False: 動作させない（テスト時用）
    ENABLE_HEATER = True

    # True:  高度センサで上昇落下判定する
    # False: 光センサで上昇落下判定する
    USE_ALTITUDE = False

    # Light Sensor
    SUNSENSOR_DARK_VALUE   = 60 # 明るさがこれ以下を (0 - 100)
    SUNSENSOR_DARK_TIME    = 15 # この秒数続いたら気球に入れられた
    SUNSENSOR_BRIGHT_VALUE = 40 # 明るさがこれ以上を (0 - 100)
    SUNSENSOR_BRIGHT_TIME  = 15 # この秒数続いたら気球から放出された 30
    AFTER_SUN_TIME         =  3 # 放出後の待ち時間 1200

    # Altitude
    BALOON_ALTITUDE       = 15  # 気球で上空に上げられたと判断する高度(m)
    BALOON_ALTITUDE_TIME  =  2  # 連続して指定秒BALOON_ALTITUDE以上なら上空に上げられたと判断する
    DROPPED_ALTITUDE      =  5  # 地上に落ちたと判断する高度(m)
    DROPPED_ALTITUDE_TIME = 2  # 連続して指定秒DROPPED_ALTITUDE以下なら落ちたと判断する

    # Heater
    # パラシュート焼き切り開始前に待つ時間（秒）<- ARLISSロスト対策用
    BEFORE_HEATER_TIME = 300

    # パラシュート焼き切り時間（秒） 40 #############################################
    PARACHUTE_TIME = 90

    # ローバ走行開始時に直進走行する時間（秒）
    ROVER_START_TIME = 10
    
    # ひっくり返り判定角度
    UPSIDE_DOWN_DEG  = 35  # 完全に上下反転したとき0度となり、そのベクトルとこの角度（度）以下が
    UPSIDE_DOWN_TIME =  7  # この秒数連続した場合、ひっくり返ったと判断して直す動作を行う
    
    # IM920
    IM920_CH      = 31  # 送信チャンネル 31〜45 (ARIB 24〜38) (STCH)
    IM920_POWER   =  2  # 走行前の送信電力 1:1mW / 2:10mW (STPO)
    IM920_RUN_POW =  1  # 走行時の送信電力 1:1mW / 2:10mW (STPO)
    IM920_MODE    =  2  # 無線通信モード 1:高速モード / 2:中距離モード / 3:長距離モード (STRT)
    IM920_RETRY   =  0  # 送信リトライ回数 0〜10 (default:0) (STTR)
    
    #picoとZeroをUART接続するようのパラメータ
    UART_NUM=0
    UART_TX_PIN_NUM=0
    UART_RX_PIN_NUM=1
    UART_MAX_BUFFER = 1024
    
    #demo
    END_HANDSHAKE = 500000
    REBOOT_ZERO2 = None
    ZERO2_SETUP = 1

