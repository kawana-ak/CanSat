from gpiozero import AngularServo
from gpiozero.pins.pigpio import PiGPIOFactory
from time import sleep

factory = PiGPIOFactory()

servo = AngularServo(
    17,
    pin_factory=factory,
    min_angle=0,
    max_angle=180,
    min_pulse_width=0.5/1000,
    max_pulse_width=2.5/1000
)

try:
    while True:
        servo.angle = 0
        print("0度")
        sleep(1)

        servo.angle = 90
        print("90度")
        sleep(1)

        servo.angle = 180
        print("180度")
        sleep(1)

        servo.angle = 90
        print("90度")
        sleep(1)

except KeyboardInterrupt:
    print("終了")

finally:
    servo.detach()
