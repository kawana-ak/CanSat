# soft_uart.py という名前で保存
import pigpio
import time
import threading
from param_zero import Param

class SoftUART:
    tx_pin = None
    rx_pin = None
    baudrate = None
    pi = None
    rx_buffer = ""
    # pigpio waveform operations are global to the pigpio connection. If two
    # callers build/send waves at the same time, bytes can be truncated or two
    # application frames can effectively run together. Serialize all TX.
    _tx_lock = threading.Lock()
    _tx_idle_gap_sec = 0.005

    @classmethod
    def init(cls):
        cls.tx_pin = Param.UART_pico_tx
        cls.rx_pin = Param.UART_pico_rx
        cls.baudrate = Param.UART_baudrate
        
        cls.pi = pigpio.pi()
        if not cls.pi.connected:
            raise RuntimeError("pigpioデーモンが起動していません。")
        
        cls.pi.set_mode(cls.tx_pin, pigpio.OUTPUT)
        cls.pi.write(cls.tx_pin, 1)
        
        try:
            cls.pi.bb_serial_read_open(cls.rx_pin, cls.baudrate, 8)
        except pigpio.error:
            cls.pi.bb_serial_read_close(cls.rx_pin)
            cls.pi.bb_serial_read_open(cls.rx_pin, cls.baudrate, 8)
    @classmethod
    def send(cls, text: str):
        data = (text + "\n").encode('utf-8')

        # One complete text frame per waveform, with an explicit idle gap.
        # The Pico log showed frames such as:
        #   MOT,1.00,MOT,0.00,90
        # which means adjacent commands were reaching the receiver as one
        # malformed line. Serializing wave construction/transmission also
        # protects against accidental TX calls from different threads.
        with cls._tx_lock:
            cls.pi.wave_clear()
            cls.pi.wave_add_serial(cls.tx_pin, cls.baudrate, data)
            wid = cls.pi.wave_create()
            if wid < 0:
                raise RuntimeError(f"pigpio wave_create failed: {wid}")

            try:
                cls.pi.wave_send_once(wid)
                while cls.pi.wave_tx_busy():
                    time.sleep(0.002)
            finally:
                cls.pi.wave_delete(wid)

            # Keep TX high/idle between application frames. 5 ms is tiny
            # compared with the 50-100 ms control cadence but gives the PIO
            # receiver a clear frame boundary at 38400 baud.
            time.sleep(cls._tx_idle_gap_sec)

    @classmethod
    def read(cls):

        count, data = cls.pi.bb_serial_read(cls.rx_pin)

        if count > 0:
            cls.rx_buffer += data.decode("utf-8", errors="ignore")

        if "\n" not in cls.rx_buffer:
            return None

        line, cls.rx_buffer = cls.rx_buffer.split("\n", 1)

        return line.strip()

    @classmethod
    def close(cls):
        try:
            cls.pi.bb_serial_read_close(cls.rx_pin)
        except:
            pass
        cls.pi.stop()

    @classmethod
    def __del__(cls):
        cls.close()
        
    @classmethod
    def clear_buffer(cls):
        # 自前の文字列バッファをクリア
        cls.rx_buffer = ""

        # pigpio側の受信バッファも空にする
        while True:
            count, _ = cls.pi.bb_serial_read(cls.rx_pin)
            if count == 0:
                break
