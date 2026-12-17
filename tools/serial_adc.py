# -*- coding: utf-8 -*-
"""读遥控端摇杆 ADC（发 23）。用法: python serial_adc.py [秒数]"""
import serial
import sys
import time

PORT = "COM7"
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0

ser = serial.Serial(PORT, 115200, timeout=0.5)
time.sleep(0.5)
ser.reset_input_buffer()
ser.write(b"\n")            # 冲掉残留半截命令
time.sleep(0.2)
ser.write(b"23\n")          # 摇杆 ADC 标定项
print(">> 已发 23，推杆看 VRx/VRy，采集 %.0f 秒" % secs, flush=True)
end = time.time() + secs
while time.time() < end:
    line = ser.readline()
    if line:
        print(line.decode("utf-8", "replace").rstrip(), flush=True)
ser.close()
print(">> 结束", flush=True)
