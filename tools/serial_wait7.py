# -*- coding: utf-8 -*-
"""等待 COM7 枚举，然后读 20 秒遥控端串口输出"""
import serial
import serial.tools.list_ports as lp
import time
import sys

TARGET = "COM7"
WAIT = 180
SECS = 20

print("waiting for %s ..." % TARGET, flush=True)
end = time.time() + WAIT
found = False
while time.time() < end:
    if any(p.device == TARGET for p in lp.comports()):
        found = True
        break
    time.sleep(0.5)

if not found:
    print("timeout: %s not found" % TARGET)
    sys.exit(1)

print("found %s, opening..." % TARGET, flush=True)
time.sleep(0.3)
ser = serial.Serial(TARGET, 115200, timeout=0.5)
end = time.time() + SECS
while time.time() < end:
    line = ser.readline()
    if line:
        print(line.decode("utf-8", "replace").rstrip(), flush=True)
ser.close()
print("done", flush=True)
