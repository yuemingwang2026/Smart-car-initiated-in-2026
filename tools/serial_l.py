# -*- coding: utf-8 -*-
"""发 l 命令启动 LED 测试，读串口确认"""
import serial, time

ser = serial.Serial("COM4", 115200, timeout=0.5)
time.sleep(0.3)
ser.reset_input_buffer()
ser.write(b"l")
time.sleep(1.0)
out = ser.read(300).decode("utf-8", "replace")
print(out)
ser.close()
