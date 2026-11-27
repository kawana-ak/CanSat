from serial import Serial
import time
from param_zero import Param
class UART:
    
    #class variables
    data = bytearray()
    picoUart = None
    
    @classmethod
    def init (cls):
        cls.picoUart =Serial(
                Param.UART_port,
                Param.UART_baudrate,
                timeout=1
                )

    #return T or F
    @classmethod
    def send(cls,message):
        if cls.picoUart is None:
            return False
        try:
            cls.picoUart.write(f"{message}\n".encode("utf-8"))
        
        except Exception as e:
            print(e)
            return False
        return True
    
    #return String or None
    @classmethod
    def receive(cls):
        if cls.picoUart is None:
            return None
        
        if len(cls.data) > Param.UART_MAX_BUFFER:
            print("UART Buffer Overflow")
            cls.data.clear()

        if cls.picoUart.in_waiting > 0:
            cls.data.extend(cls.picoUart.read(cls.picoUart.in_waiting))
        
        #find line index
        index = cls.data.find(b"\n")
            
        if index != -1:
            line = cls.data[:index]
            del cls.data[:index+1]

            
            return line.decode("utf-8",errors="replace")
            
        return None

if __name__ == "__main__":
    UART.init()
    while True:
        msg = UART.receive()
        if msg is not None:
            print(msg)
            UART.send("hogege")



