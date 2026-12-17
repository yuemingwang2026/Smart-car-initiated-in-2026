# -*- coding: utf-8 -*-
"""通用测试项触发：发两位命令并读回结果。
用法: python serial_test.py 09 7
参数1=命令(默认09)，参数2=读取秒数(默认7)
"""
import serial
import sys
import time

PORT = "COM4"
cmd = sys.argv[1] if len(sys.argv) > 1 else "09"
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 7.0

ser = serial.Serial(PORT, 115200, timeout=0.5)
time.sleep(1.5)          # 等 DTR 复位后自动进 40 完成
ser.reset_input_buffer()
ser.write(b"\n")            # 先冲掉上次残留的半截命令
time.sleep(0.2)
ser.write((cmd + "\n").encode())
print(">> 发送命令: %s  读取 %.0f 秒" % (cmd, secs), flush=True)
end = time.time() + secs
while time.time() < end:
    line = ser.readline()
    if line:
        print(line.decode("utf-8", "replace").rstrip(), flush=True)
ser.close()
print(">> 结束", flush=True)
