# -*- coding: utf-8 -*-
"""电机极性判定：依次发 08（四轮前进2s/后退2s）→ 06（左侧点动1s）→ 07（右侧点动1s）。
用法: python serial_dir.py
要求：车必须架空，四轮离地。
"""
import serial, time

PORT = "COM4"
ser = serial.Serial(PORT, 115200, timeout=0.3)
time.sleep(1.5)
ser.reset_input_buffer()
ser.write(b"\n")
time.sleep(0.2)


def run(cmd, secs):
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode())
    print("\n########## 发送 %s ##########" % cmd, flush=True)
    t0 = time.time()
    end = time.time() + secs
    while time.time() < end:
        line = ser.readline()
        if line:
            txt = line.decode("utf-8", "replace").rstrip()
            if txt.startswith("RX cnt"):
                continue
            print("[%4.1fs] %s" % (time.time() - t0, txt), flush=True)


run("08", 6.5)   # 前进2s → 停1s → 后退2s
run("06", 2.5)   # 左侧点动 1s
run("07", 2.5)   # 右侧点动 1s
ser.close()
print("\n>> 结束", flush=True)
