# -*- coding: utf-8 -*-
"""发 c 命令并读串口输出（软件蜂鸣档）"""
import serial, sys, time

PORT = "COM4"
ser = serial.Serial(PORT, 115200, timeout=0.5)
time.sleep(0.3)
ser.reset_input_buffer()
ser.write(b"c")
end = time.time() + 5
buf = []
while time.time() < end:
    line = ser.readline()
    if line:
        try:
            buf.append(line.decode("utf-8", "replace").rstrip())
        except Exception:
            pass
ser.close()
print("\n".join(buf))
