####
#picoからのUARTで受け取ったbno055の値を保存するためのプログラム
####

class IMU:
    yaw = None
    roll = None
    pitch = None
    
    @classmethod
    def update(cls,yaw,roll,pitch):
        cls.yaw = float(yaw)
        cls.roll = float(roll)
        cls.pitch = float(pitch)
    
    @classmethod
    def get(cls):
        return cls.yaw ,cls.roll ,cls.pitch
