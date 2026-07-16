#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
小车速度指令测试工具 v3.0
通过串口向STM32 UART3发送 X=/Z= 速度指令

协议:
  X=vx!\r\nZ=wz!\r\n  合并发送
  vx = 纵向速度 m/s    wz = 角速度 rad/s

物理: r=0.25m d=1.6m  K_V=38.2  K_W=30.6
  rpm_l = 38.2*vx - 30.6*wz
  rpm_r = 38.2*vx + 30.6*wz
"""

import serial
import time
import sys
import threading

PORT = 'COM6'
BAUD = 115200

TEST_SEQUENCES = {
    "1": {
        "name": "慢速 0.5m/s (19rpm) 3秒",
        "steps": [("X=0.50!\r\nZ=0.00!\r\n", 3.0), ("X=0.00!\r\nZ=0.00!\r\n", 0.2)],
    },
    "2": {
        "name": "中速 1.5m/s (57rpm) 3秒",
        "steps": [("X=1.50!\r\nZ=0.00!\r\n", 3.0), ("X=0.00!\r\nZ=0.00!\r\n", 0.2)],
    },
    "3": {
        "name": "高速 3.0m/s (115rpm) 3秒",
        "steps": [("X=3.00!\r\nZ=0.00!\r\n", 3.0), ("X=0.00!\r\nZ=0.00!\r\n", 0.2)],
    },
    "4": {
        "name": "原地左转 wz=1.5 3秒",
        "steps": [("X=0.00!\r\nZ=1.50!\r\n", 3.0), ("X=0.00!\r\nZ=0.00!\r\n", 0.2)],
    },
    "5": {
        "name": "原地右转 wz=-1.5 3秒",
        "steps": [("X=0.00!\r\nZ=-1.50!\r\n", 3.0), ("X=0.00!\r\nZ=0.00!\r\n", 0.2)],
    },
    "6": {
        "name": "弧线 vx=1.0 wz=1.0 5秒",
        "steps": [("X=1.00!\r\nZ=1.00!\r\n", 5.0), ("X=0.00!\r\nZ=0.00!\r\n", 0.2)],
    },
    "0": {
        "name": "停车",
        "steps": [("X=0.00!\r\nZ=0.00!\r\n", 0.1)],
    },
}

SHORTCUTS = {
    "f":  "X=0.50!\r\nZ=0.00!\r\n",
    "F":  "X=3.00!\r\nZ=0.00!\r\n",
    "b":  "X=-1.00!\r\nZ=0.00!\r\n",
    "l":  "X=0.00!\r\nZ=1.50!\r\n",
    "r":  "X=0.00!\r\nZ=-1.50!\r\n",
    "fl": "X=1.00!\r\nZ=1.00!\r\n",
    "fr": "X=1.00!\r\nZ=-1.00!\r\n",
    "s":  "X=0.00!\r\nZ=0.00!\r\n",
}


def open_serial(port, baud):
    ser = serial.Serial(port, baud, timeout=0.1, write_timeout=1.0)
    time.sleep(0.3)
    print(f"[OK] {port} {baud}bps")
    return ser


def send(ser, cmd):
    ser.write(cmd.encode('ascii'))
    print(f"  >> {cmd.strip()}")

_echo_stop = threading.Event()

def echo_thread(ser):
    header = False
    while not _echo_stop.is_set():
        try:
            line = ser.readline()
        except Exception:
            break
        if line:
            line = line.decode('ascii', errors='replace').strip()
            if line and not header:
                print("\n idx vx   wz   tgt_L tgt_R | RF_act RR_act LF_act LR_act")
                print("-" * 65)
                header = True
            if not line or line.startswith('\x00'):
                continue
            print(f" {line}")


def run_seq(ser, seq):
    for cmd, delay in seq["steps"]:
        send(ser, cmd)
        if delay > 0.02:
            time.sleep(delay)


def interactive(ser):
    print("""
  快捷: f=慢速  F=快速  b=后退  l=左转  r=右转  s=停
         fl=弧线左  fr=弧线右
  自由: X=1.5!  Z=0.8!  K2=100!  L2=50!
  q=退出""")

    while True:
        try:
            raw = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not raw:
            continue

        low = raw.lower()
        if low == 'q':
            break

        if low in SHORTCUTS:
            send(ser, SHORTCUTS[low])
            continue

        for p in raw.split():
            p = p.rstrip('!')
            if '=' in p:
                send(ser, p + '!\r\n')

    send(ser, "X=0.00!\r\nZ=0.00!\r\n")
    print("[OK] 已停车")


def menu(ser):
    while True:
        print("\n  小车测试 v3.0  K_V=38.2  K_W=30.6")
        for k in "123456":
            print(f"  [{k}] {TEST_SEQUENCES[k]['name']}")
        print("  [0] 停车  [i] 交互  [q] 退出")

        try:
            c = input("> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            c = 'q'

        if c == 'q':
            send(ser, "X=0.00!\r\nZ=0.00!\r\n")
            print("[OK] 退出")
            break
        if c == 'i':
            interactive(ser)
            continue
        if c in TEST_SEQUENCES:
            seq = TEST_SEQUENCES[c]
            print(f"\n[RUN] {seq['name']}")
            run_seq(ser, seq)
            print("[DONE]")
        else:
            print("[ERR] ?")


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else PORT

    print(f"""
  小车测试 v3.0 | {port} {BAUD}bps
  r=0.25m d=1.6m  K_V=38.2  K_W=30.6
""")

    try:
        ser = open_serial(port, BAUD)
    except serial.SerialException as e:
        print(f"[ERR] {e}")
        sys.exit(1)

    t = threading.Thread(target=echo_thread, args=(ser,), daemon=True)
    t.start()

    try:
        menu(ser)
    finally:
        _echo_stop.set()
        ser.close()
        print("[OK] 串口关闭")


if __name__ == "__main__":
    main()
