import serial
import time
import math
import csv
import os
import datetime
import servo

servo.start()

os.makedirs("logs", exist_ok=True)

filename = (
    f"logs/lidar_log_"
    f"{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
)

csvfile = open(
    filename,
    "w",
    newline="",
    buffering=1024*1024
)

writer = csv.writer(csvfile)

writer.writerow([
    "timestamp",
    "servo_angle",
    "lidar_angle",
    "distance",
    "x",
    "y"
])

print("logging:", filename)

PORT = "/dev/serial0"
BAUD = 230400

ser = serial.Serial(
    PORT,
    BAUD,
    timeout=0.005
)

ser.write(b"\xA5\x60")
time.sleep(0.1)

buffer = bytearray()
rows = []
FLUSH = 3000

try:

    while True:

        chunk = ser.read(8192)

        if chunk:
            buffer.extend(chunk)

        if len(buffer) > 50000:
            buffer = buffer[-20000:]

        while True:
            idx = buffer.find(b"\xAA\x55")

            if idx < 0:
                buffer = buffer[-1:]
                break

            buffer = buffer[idx:]

            if len(buffer) < 10:
                break

            count = buffer[3]

            packet_len = 10 + count * 3

            if count < 2 or count > 100:
                buffer = buffer[2:]
                continue
            
            if len(buffer) < packet_len:
                break
            
            packet = buffer[:packet_len]
            buffer = buffer[packet_len:]

            fsa = (
                (
                    (packet[4] >> 1)
                    + (packet[5] << 7)
                ) / 64
            )

            lsa = (
                (
                    (packet[6] >> 1)
                    + (packet[7] << 7)
                ) / 64
            )

            diff = (lsa - fsa + 360) % 360

            step = diff / (count - 1)

            ts = time.perf_counter()

            servo_now = servo.get_angle()

            for i in range(count):

                off = 10 + i * 3

                dist = (
                    (packet[off + 1] >> 2)
                    |
                    (packet[off + 2] << 6)
                )

                if dist <= 0:
                    continue

                angle = (
                    fsa
                    + i * step
                ) % 360

                rad = math.radians(angle)

                x = dist * math.cos(rad)

                y = dist * math.sin(rad)

                rows.append([
                    ts,
                    servo_now,
                    angle,
                    dist,
                    x,
                    y
                ])

            if len(rows) >= FLUSH:

                writer.writerows(rows)

                rows.clear()

except KeyboardInterrupt:
    ser.write(b"\xA5\x65")
    

finally:

    if rows:
        writer.writerows(rows)

    csvfile.flush()

    csvfile.close()

    ser.close()

    print("saved:", filename)
