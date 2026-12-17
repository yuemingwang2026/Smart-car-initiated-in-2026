# -*- coding: utf-8 -*-
"""只读 COM4 车端串口，看 ESP-NOW 接收统计（不发任何命令）"""
import serial, time, sys

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM4"
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 10

ser = serial.Serial(PORT, 115200, timeout=0.5)
end = time.time() + SECS
while time.time() < end:
    line = ser.readline()
    if line:
        print(line.decode("utf-8", "replace").rstrip(), flush=True)
ser.close()
