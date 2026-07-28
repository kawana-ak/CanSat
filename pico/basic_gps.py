"""

 Basic GPS Library for Raspberry Pi Pico
 
 Version 1.0.0

 Environment: Raspberry Pi Pico MicroPython
 
 File: basic_gps.py
 
 Description:
   Raspberry Pi picoでmicropythonでUARTに接続されたGPSから基本的なデータを取得する。
   緯度、経度、高度、Fix、衛星数、HDOP、年月日時分秒を取得する。
   
   最低限のデータ解析に抑えているため、Raspberry Pi picoのCPUパワーを極力使用しない。
   
   全てクラス変数、クラスメソッドで構成されているため、インスタンスを作らず
   クラスメソッドにアクセスするだけで使用可能である。

 Create 20230520
 Author Takuya Saito


 [Usage]
 
 # BasicGPSをインポートする
 from basic_gps import BasicGPS
 
 # GPSをUARTに接続
 BasicGPS.connect_uart_to_gps( 0, 9600, Pin(0), Pin(1) )
 
 while True:
 
     #GPSからデータを取得する（取得するまで戻ってこない）
     BasicGPS.get_gps_data()
 
     # GPSの年月日、時分秒を取得する（int型の値が取得される）
        year, month, day, hour, minute, second = BasicGPS.get_datetime()

     # GPSから取得した日付、時間を年は４桁、それ以外は２桁の文字列に変換する
     gpsDate = "Date:" + f"{year:04}" + "/" + f"{month:02}"  + "/" + f"{day:02}"
     gpsTime = "Time:" + f"{hour:02}" + ":" + f"{minute:02}" + ":" + f"{second:02}"
        
     # GPSの日付、時刻を表示する
     print( gpsDate, gpsTime )

 
"""
from machine import Pin, UART
from machine import RTC
import time
import sys

class BasicGPS:
    """
    Basic GPS Class for Data Retreve and NMEA Analyze
    """
    
    """
    クラス変数を初期化する
    """
    
    # 年月日（文字列）
    strYear  = "2000"
    strMonth = "00"
    strDay   = "00"
    
    # 時分秒（文字列）
    strHour   = "00"
    strMinute = "00"
    strSecond = "00"
    
    # 座標 (float)
    fLatitude  = 0.0 # 度
    fLongitude = 0.0 # 度
    fAltitude  = 0.0 # m
    
    # GPS Fix情報 (int)
    # 0:No Fix / 1:GNSS Fix / 2:DGPS Fix / 4:RTK Fix
    # 5:RTK Float / 6:Estimated or Dead reckoning Fix        
    iFix = 0
    
    # 使用衛星数 (int)
    iSatellite = 0
    
    # HDOP (水平方向精度劣化指標) (float)
    fHdop = 0.0

    # GPSから取得したNMEA文字列
    nmea = ""
    
    # GPSが接続されるUARTオブジェクトのインスタンス
    _gps_uart = None
    
    # この変数をTrueにすることにより
    # デバッグ用の文字列を画面に表示する
    debug_print = False
    
    @classmethod
    def get_datetime( cls ):
        """
        GPSで取得した日付と時刻を、int型の数値で返す
        ( year, month, day, hour, minute, second )の形で返す
        """
        year   = int( cls.strYear )
        month  = int( cls.strMonth )
        day    = int( cls.strDay )
        hour   = int( cls.strHour )
        minute = int( cls.strMinute )
        second = int( cls.strSecond )
        
        return ( year, month, day, hour, minute, second )

    @classmethod
    def get_position( cls ):
        """
        GPSから取得した座標等の測位結果を返す
        ( latitude, longitude, altitude, fix, satellite, hdop )
        の形で返す
        """
        latitude  = cls.fLatitude  # 緯度　(度)
        longitude = cls.fLongitude # 経度 (度)
        altitude  = cls.fAltitude  # 高度 (m)
        fix       = cls.iFix       # 測位情報
        satellite = cls.iSatellite # 衛星数
        hdop      = cls.fHdop      # 水平精度
        
        return ( latitude, longitude, altitude, fix, satellite, hdop )
        
    
    @classmethod
    def connect_uart_to_gps( cls, uartNum, baudRate, txPin, rxPin ):
        """
        UARTをGPSに接続する
        
        Parameters:
         uartNum:  GPSに接続するRaspberry Pi PicoのUARTが0か1かを指定する。
         baudRate: GPSとの通信速度を指定する。通常は9600bpsである。
         txPin:    GPSに接続するRaspberry Pi PicoのUARTのTX端子のGPの番号を、Pin(番号）で指定する。ex.Pin(0)
         rxPin:    GPSに接続するRaspberry Pi PicoのUARTのRX端子のGPの番号を、Pin(番号）で指定する。ex.Pin(1)
         
        """
        cls._gps_uart = UART( uartNum, baudrate=baudRate, timeout=50, tx=txPin, rx=rxPin )

    
    @classmethod
    def set_rtc_by_gps( cls ):
        """
        GPSの年月日、時分秒データからRaspberry Pi Pico内臓のRTCの
        年月日、時分秒を設定する
        """
        
        rtc = RTC()
        
        rtc.datetime((
            int(cls.strYear),
            int(cls.strMonth),
            int(cls.strDay),
            0,
            int(cls.strHour),
            int(cls.strMinute),
            int(cls.strSecond),
            0
        ))
        #rtc.datetime((int(cls.strYear), int(cls.strMonth), int(cls.strDay), 0, int(cls.strHour), int(cls.strMinute), int(cls.strSecond), 0 ))
        
   
    @classmethod
    def get_gps_data( cls ):
        """
        
         GPSからデータを取得する
        
         Description:
         ・GPSからデータを取得するまで戻らない。
         ・取得したデータはコンストラクタで定義されている
         　インスタンス変数に代入される。
         ・この関数を使用する場合は、connect_uart_to_gps()関数を使い
           UARTをGPSに接続をしておく必要がある。
         
        """
        #try:
        count = 0
        while True:
            
            if cls._gps_uart.any() > 5:
                
                # UARTからNMEA文字列を読み出す
                cls.nmea = str( cls._gps_uart.read() )
                
                # NMEA文字列を解析する
                val = cls.analyze_nmea( cls.nmea )                        

                # 関数を終わる
                return val
            
            # GPSから何もデータが来ない時のタイムアウト処理
            time.sleep_ms(50)
            count = count + 1
            if count > 30:
                return -1
                
        #except KeyboardInterrupt:
        #    print("GPS KeyInterrupt")
        #    sys.exit()
        #    #return -1
        
        #except Exception as e:
        #    print("An exception occurred: ", e)
        #    sys.exit()
        #    #return -1
 
    
    @classmethod
    def analyze_nmea( cls, nmea ):
        """
        
         NMEAを解析する
        
         解析結果はインスタンス変数に代入される
         
         Parameters:
            nmea : 解析するNMEA文字列
        
        """
        successAnalyze=False
        
        if nmea == "":
            return -1
        
        if cls.debug_print==True:
            print( "NMEA=", nmea )
            print("-------------------")
                
        #
        # ----- $GPGGAを解析する -----
        #
        GPGGA_start = nmea.find("$GPGGA")
        if GPGGA_start == -1:
            GPGGA_start = nmea.find("$GNGGA")
            
        if GPGGA_start == -1:
            GPGGA_start = nmea.find("$GLGGA")
        
        if GPGGA_start != -1:
            # $GPGGAが見つかったとき
            GPGGA_end = nmea.find('\\r', GPGGA_start+6)
            
            if GPGGA_end == -1:
                return -1
            
            # $GPGGAの部分の文字列を取り出す
            GPGGA = nmea[ GPGGA_start : GPGGA_end ]
            
            if cls.debug_print == True:
                print( GPGGA )
            
            # GPGGAの,で区切られたデータをリストに分解する
            gpggaParts  = GPGGA.split(',')
            
            # Latitude
            gpsLat = gpggaParts[2]
            gpsNS  = gpggaParts[3]
            
            if gpsLat != "":
                # Latitudeデータがあるとき
                latdd = gpsLat[0:2]
                latmm = gpsLat[2:9]
                cls.fLatitude = float( latdd ) + float( latmm )/60.0
                
                if gpsNS == 'S':
                    cls.fLatitude = -cls.fLatitude
            
            # Longitude
            gpsLon = gpggaParts[4]
            gpsEW  = gpggaParts[5]
            
            if gpsLon != "":
                # Longitudeデータがあるとき
                londd = gpsLon[1:3] ### 浮動小数点単精度対策で1からにしている。本来は0から ###
                lonmm = gpsLon[3:10]
                cls.fLongitude = float( londd ) + float( lonmm )/60.0
                
                if gpsEW == 'W':
                    cls.fLongitude = -cls.fLongitude
            
            if cls.debug_print==True:    
                print("Latitude=", cls.fLatitude, "Longitude=", cls.fLongitude)
            
            cls.iFix       = int( gpggaParts[6] )
            cls.iSatellite = int( gpggaParts[7] )
                       
            # HDOP
            gpggaHDOP = gpggaParts[8]
            if gpggaHDOP != "":
                cls.fHdop = float( gpggaHDOP )
            
            
            # Altitude
            gpggaMsl = gpggaParts[9] # Mean Sea Level Altitude
            gpggaAltref = gpggaParts[11] # Geoidal separation
            
            if gpggaMsl != "" and gpggaAltref != "":
                cls.fAltitude = float( gpggaMsl ) + float( gpggaAltref )
            
            
            if cls.debug_print==True:
                print("Fix=", cls.iFix, "Satellite=", cls.iSatellite, "HDOP=", cls.fHdop, "Altitude=", cls.fAltitude )
                print("-------------------")
            
            successAnalyze = True
            
        #      
        # ----- $GPRMCを解析する -----
        #
        GPRMC_start = nmea.find("$GPRMC")
        
        if GPRMC_start == -1:
            GPRMC_start = nmea.find("$GNRMC")
        if GPRMC_start == -1:
            GPRMC_start = nmea.find("$GLRMC")
        
        if GPRMC_start != -1:
            # $GPRMCが見つかった時
            GPRMC_end = nmea.find('\\r', GPRMC_start+6)
            
            if GPRMC_end == -1:
                return -1
        
            GPRMC = nmea[GPRMC_start:GPRMC_end]
        
            if cls.debug_print==True:
                print( GPRMC )
            
            gprmc_parts = GPRMC.split(',')
            gps_day  = gprmc_parts[9]
            gps_time = gprmc_parts[1]
            
            cls.strYear  = "20"+gps_day[4:6]
            cls.strMonth = gps_day[2:4]
            cls.strDay   = gps_day[0:2]
            
            cls.strHour   = gps_time[0:2]
            cls.strMinute = gps_time[2:4]
            cls.strSecond = gps_time[4:6]
            
            if cls.debug_print==True:
                gpsDayStr  = "Date: " + cls.strYear + '/' + cls.strMonth  + '/' + cls.strDay
                gpsTimeStr = 'Time: ' + cls.strHour + ':' + cls.strMinute + ':' + cls.strSecond
                print( gpsDayStr )
                print( gpsTimeStr )
            
                print("--------------------")
            
            successAnalyze = True
        
        if successAnalyze == True:
            return 0
        else:
            return -1


#
# このライブラリの使用例用main関数
#
from machine import Pin, UART
import time
import sys
from machine import RTC
#from basic_gps import BasicGPS

def main():

    # RTCオブジェクトを作る
    rtc = RTC()

    # GPSをUARTに接続
    BasicGPS.connect_uart_to_gps( 0, 9600, Pin(0), Pin(1) )

    # GPSライブラリのデバッグ用文字列(GPSから取得したNMEA文字列と解析結果)を表示する
    # 通常使用時はFalseにして表示しない
    BasicGPS.debug_print=True

    # 2回分のデータをGPSから取り出す
    # 1回目はうまく読めない時があるため、２回読んでいる
    # これで、年月日、時分秒データはGPSから取り出せている
    BasicGPS.get_gps_data()
    valRtc = BasicGPS.get_gps_data()

    if valRtc == 0:
        # GPSから正常にデータを解析できたら
        # GPS情報をRaspberry Pi Pico内臓RTCに日時時間を設定する
        BasicGPS.set_rtc_by_gps()
        
        # Raspberry Pi Picoの内臓RTC情報を表示
        print( "Set Pico RTC =", rtc.datetime() )

    #try:
    while True:

        # GPSからデータを取得する
        # （取得するか、タイムアウトするまで戻ってこない）
        val = BasicGPS.get_gps_data()
        
        if val == 0:
            # 正常にGPSからデータを取得できたとき
            
            # GPSの年月日、時分秒を取得する（int型の値が取得される）
            year, month, day, hour, minute, second = BasicGPS.get_datetime()
            
            # GPSから取得した日付、時間を年は４桁、それ以外は２桁の文字列に変換する
            gpsDate = "Date:" + f"{year:04}" + "/" + f"{month:02}"  + "/" + f"{day:02}"
            gpsTime = "Time:" + f"{hour:02}" + ":" + f"{minute:02}" + ":" + f"{second:02}"
            
            # GPSの日付、時刻を表示する
            print( gpsDate, gpsTime )
            
            # GPSから位置情報等を取得する
            latitude, longitude, altitude, fix, satellite, hdop  = BasicGPS.get_position()
            
            if fix == 0:
                # GPSが測位していないとき
                print( "No Fix!" )
            else:
                # GPSから取得した位置情報を表示する
                print( "Fix=", fix )
                print( "Lat=", latitude )
                print( "Lon=", longitude )
                print( "Alt=", altitude )
                print( "Sat=", satellite )
                print( "HDOP=", hdop )
            
            # Raspberry Pi Picoの内臓RTC情報を表示
            print("Pico RTC=", rtc.datetime())
            
        else:
            # GPSからデータを取得できなかったとき
            print( "get_gps_data() Error! val=", val )

        time.sleep_ms(100)


# メイン関数を実行する
if __name__ == "__main__":
    main()


