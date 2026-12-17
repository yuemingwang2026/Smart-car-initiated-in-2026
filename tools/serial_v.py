# -*- coding: utf-8 -*-
"""发 v 命令读电压判 5V 轨死活"""
import serial, time

ser = serial.Serial("COM4", 115200, timeout=0.5)
time.sleep(0.3)
ser.reset_input_buffer()
ser.write(b"v")
end = time.time() + 4
while time.time() < end:
    line = ser.readline()
    if line:
        print(line.decode("utf-8", "replace").rstrip())
ser.close()
