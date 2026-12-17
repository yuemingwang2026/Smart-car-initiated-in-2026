# -*- coding: utf-8 -*-
"""进入 40 遥控驾驶模式并采集 RX 统计。
用法: python serial_mon.py 60
"""
import serial
import sys
import time

PORT = "COM4"
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0

ser = serial.Serial(PORT, 115200, timeout=0.5)
time.sleep(0.5)
ser.reset_input_buffer()
ser.write(b"\n")            # 冲掉残留半截命令
time.sleep(0.2)
ser.write(b"40\n")          # 主动进入遥控驾驶模式
print(">> 已发 40，进入遥控驾驶，采集 %.0f 秒" % secs, flush=True)
end = time.time() + secs
while time.time() < end:
    line = ser.readline()
    if line:
        print(line.decode("utf-8", "replace").rstrip(), flush=True)
ser.close()
print(">> 结束", flush=True)
