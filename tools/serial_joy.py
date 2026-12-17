# -*- coding: utf-8 -*-
"""读遥控端（COM7）23 模式，统计 VRx / VRy 的极值，判断哪个轴没信号。
用法: python serial_joy.py [端口] [秒数]
"""
import serial, sys, time, re

port = sys.argv[1] if len(sys.argv) > 1 else "COM7"
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 20

ser = serial.Serial(port, 115200, timeout=0.3)
time.sleep(0.5)
ser.reset_input_buffer()
ser.write(b"\n")
time.sleep(0.25)
ser.write(b"23\n")   # 进 23 摇杆读数模式
ser.reset_input_buffer()

print(">> 已发 23，采集 %.0f 秒，请反复慢推：前推→回中→后推→回中" % secs, flush=True)

pat = re.compile(r"VRx=\s*(-?\d+)\s+VRy=\s*(-?\d+)\s+SW=(\d+)\s+T=\s*([+-]?\d+)\s+S=\s*([+-]?\d+)")
vx, vy, tt, ss = [], [], [], []
end = time.time() + secs
while time.time() < end:
    line = ser.readline()
    if not line:
        continue
    txt = line.decode("utf-8", "replace").strip()
    m = pat.search(txt)
    if not m:
        continue
    # 命令行回显过滤
    if txt.startswith("23") or "无效" in txt:
        continue
    a, b = int(m.group(1)), int(m.group(2))
    vx.append(a); vy.append(b)
    tt.append(int(m.group(4))); ss.append(int(m.group(5)))
ser.close()

def stat(name, arr, center):
    if not arr:
        print("  %s: 无数据" % name)
        return
    lo, hi = min(arr), max(arr)
    print("  %s: n=%d  最小=%4d  最大=%4d  跨度=%4d  中位偏移=%+4d  (中心 %d)"
          % (name, len(arr), lo, hi, hi - lo, arr[-1] - center, center))

print("\n=== 汇总 ===")
stat("VRx/前后(GPIO34)", vx, 1843)
stat("VRy/左右(GPIO35)", vy, 1861)
if tt:
    print("  T: 最小=%+4d 最大=%+4d" % (min(tt), max(tt)))
if ss:
    print("  S: 最小=%+4d 最大=%+4d" % (min(ss), max(ss)))
