import serial
import time

PORT, BAUD = "/dev/ttyAMA0", 460800

ser = serial.Serial(PORT, BAUD, timeout=0.05)
ser.reset_input_buffer()

last_cnt = None
rx_lines = lost = bad = echo_ok = ping_n = 0

next_ping = last_report = time.time()

try:
    while True:
        now = time.time()

        if now >= next_ping:
            ser.write(f"PING{ping_n}\n".encode())
            ping_n += 1
            next_ping += 0.5

        line = ser.readline().decode("ascii", errors="ignore").strip()

        if line:
            if line.startswith("T,"):
                try:
                    cnt = int(line.split(",")[1])

                    if last_cnt is not None and cnt != last_cnt + 1:
                        lost += cnt - last_cnt - 1

                    last_cnt = cnt
                    rx_lines += 1

                except (ValueError, IndexError):
                    bad += 1

            elif line.startswith("ECHO:PING"):
                echo_ok += 1

            else:
                print("other:", line)

        if now - last_report >= 1.0:
            print(
                f"stream lines={rx_lines} lost={lost} bad={bad} "
                f"| pings sent={ping_n} echoed={echo_ok}"
            )
            last_report = now

except KeyboardInterrupt:
    pass

finally:
    ser.close()

