#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RTK基站IMEI读取 & 移动站AT指令配置工具
=======================================

功能：
  1. 连接982基站4G评估板，通过 AT+GSN 读取IMEI
  2. 生成980移动站的完整MQTT上报配置指令
  3. 可选：自动连接980评估板并发送配置

前置要求：
  - 982/980评估板必须使用同一台电脑或两台电脑
  - 如果用一台电脑：先接982读IMEI，再换接980发配置
  - 如果用两台电脑：在连接982的电脑上运行本脚本获取IMEI，
    然后复制生成的AT指令到另一台连接980的电脑的串口工具中

依赖：
  pip install pyserial

使用：
  python RTK基站IMEI读取与配置工具.py
"""

import serial
import serial.tools.list_ports
import time
import re
import sys

# =============================================================================
# 配置区
# =============================================================================

BAUDRATE = 115200          # 4G评估板固定波特率
TIMEOUT = 2                # 串口读取超时

MQTT_BROKER = "broker.emqx.io"
MQTT_PORT = 1883

# 980移动站的IMEI（用于构造MQTT发布时间）
MOBILE_STATION_IMEI = "864865087039104"

# =============================================================================
# 工具函数
# =============================================================================


def list_available_ports():
    """列出系统所有可用串口"""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("\n❌ 未检测到任何串口设备")
        print("   请确认评估板已通过USB连接到电脑并上电")
        return None

    print("\n系统可用串口:")
    print("-" * 50)
    for i, p in enumerate(ports):
        print(f"  [{i}]  {p.device:<10}  {p.description}")
    print("-" * 50)
    return ports


def open_serial(port_name):
    """打开串口，返回 Serial 对象"""
    ser = serial.Serial()
    ser.port = port_name
    ser.baudrate = BAUDRATE
    ser.timeout = TIMEOUT
    ser.write_timeout = 1        # 写超时，避免卡死
    ser.bytesize = serial.EIGHTBITS
    ser.parity = serial.PARITY_NONE
    ser.stopbits = serial.STOPBITS_ONE
    ser.rtscts = False
    ser.dsrdtr = False
    try:
        ser.open()
    except Exception:
        raise
    ser.dtr = False
    ser.rts = False
    return ser


def send_at_command(ser, command, wait=0.8):
    """发送AT指令并读取全部响应（有限次读取，避免死循环）"""
    try:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
    except Exception:
        pass

    full_cmd = command + "\r\n"
    try:
        ser.write(full_cmd.encode("ascii"))
    except Exception:
        return ""

    time.sleep(wait)

    response_parts = []
    max_loops = 10   # 最多读10轮，防止设备持续输出导致死循环
    for _ in range(max_loops):
        try:
            available = ser.in_waiting
        except Exception:
            break
        if available <= 0:
            break
        try:
            chunk = ser.read(available).decode("ascii", errors="ignore")
            response_parts.append(chunk)
        except Exception:
            break
        time.sleep(0.05)

    return "".join(response_parts).strip()


def extract_imei(text):
    """从AT响应文本中提取15位IMEI码"""
    # IMEI 是15位纯数字
    match = re.search(r"\b(\d{15})\b", text)
    if match:
        return match.group(1)
    # 有些模块可能返回带引号的
    match = re.search(r'"(\d{15})"', text)
    if match:
        return match.group(1)
    return None


# =============================================================================
# 主流程
# =============================================================================


def scan_for_imei(ports=None):
    """
    扫描所有串口，尝试用 AT 指令读取 IMEI
    返回 (串口名, IMEI) 或 (None, None)
    """
    if ports is None:
        ports = serial.tools.list_ports.comports()

    at_queries = ["AT+GSN", "AT+CGSN", "AT+CGSN=1", "ATI"]

    print(f"\n  共有 {len(ports)} 个串口，逐个测试AT通信...")
    for i, port in enumerate(ports, 1):
        print(f"  [{i}/{len(ports)}] 正在测试 {port.device} ...", end=" ", flush=True)
        try:
            ser = open_serial(port.device)
        except Exception as e:
            print(f"❌ 无法打开 ({e})")
            continue

        # 发送 AT 测试指令确认通信正常
        resp = send_at_command(ser, "AT", wait=0.3)
        if not resp:
            print("无响应")
            ser.close()
            continue

        print(f"有响应: {resp[:50]}")

        # 只要能通信就尝试查询IMEI
        for cmd in at_queries:
            resp = send_at_command(ser, cmd, wait=0.5)
            if resp:
                print(f"    {cmd} → {resp[:80]}")
                imei = extract_imei(resp)
                if imei:
                    ser.close()
                    return port.device, imei

        ser.close()

    return None, None


def print_config_commands(base_imei):
    """打印980移动站完整的AT配置指令"""
    pub_topic = f"device/{MOBILE_STATION_IMEI}/upload"

    print()
    print("=" * 65)
    print("  980 移动站 MQTT 上报配置指令")
    print("=" * 65)
    print(f"  MQTT服务器: {MQTT_BROKER}:{MQTT_PORT}")
    print(f"  发布主题:   {pub_topic}")
    print(f"  订阅ID:     {base_imei}  ← 基站982 IMEI")
    print(f"  移动站IMEI: {MOBILE_STATION_IMEI}")
    print("=" * 65)
    print()
    print("将以下指令逐条发送给980评估板（用串口工具或上位机）：")
    print("-" * 65)
    print(f"AT+PUBEN=1")
    print(f"AT+MQTT_ADDR={MQTT_BROKER},{MQTT_PORT}")
    print(f"AT+MQTT_PUBTOPIC={pub_topic}")
    print(f"AT+SUBID={base_imei}")
    print("-" * 65)
    print()
    print("发送后可用 AT+CFG=? 查询当前配置确认是否生效。")
    print()


def auto_config_remote(ports, base_imei):
    """
    尝试在已连接的980评估板上自动发送AT配置指令
    """
    pub_topic = f"device/{MOBILE_STATION_IMEI}/upload"
    config_cmds = [
        ("AT+PUBEN=1",            "启用MQTT上传"),
        (f"AT+MQTT_ADDR={MQTT_BROKER},{MQTT_PORT}", "MQTT服务器地址"),
        (f"AT+MQTT_PUBTOPIC={pub_topic}",            "MQTT发布主题"),
        (f"AT+SUBID={base_imei}",                   "订阅基站ID"),
    ]

    for port in ports:
        try:
            ser = open_serial(port.device)
        except Exception:
            continue

        # 测试AT通信
        resp = send_at_command(ser, "AT", wait=0.3)
        if "OK" not in resp and "AT" not in resp:
            ser.close()
            continue

        print(f"\n在 {port.device} 发送配置指令...")
        all_ok = True
        for cmd, desc in config_cmds:
            resp = send_at_command(ser, cmd, wait=0.5)
            ok = "OK" in resp
            status = "✅" if ok else "❌"
            print(f"  {status} {desc}")
            if not ok:
                print(f"     指令: {cmd}")
                print(f"     响应: {resp[:80]}")
                all_ok = False

        ser.close()
        if all_ok:
            print("\n✅ 980评估板MQTT配置完成！")
        else:
            print("\n⚠️ 部分指令未成功，请检查或手动发送")
        return

    print("\n⚠️ 未找到能通信的980评估板串口")
    print("   请确认980已连接上电，或手动发送上面的AT指令")


# =============================================================================
# 入口
# =============================================================================


def main():
    print("=" * 65)
    print("  RTK基站IMEI读取 & 移动站MQTT配置工具")
    print("=" * 65)

    # --- 步骤1: 列出串口 ---
    ports = list_available_ports()
    if not ports:
        return

    # --- 步骤2: 选择模式 ---
    print()
    print("请选择操作模式：")
    print("  [1] 连接982基站评估板 → 自动读取IMEI → 生成980配置指令")
    print("  [2] 手动输入982基站IMEI → 直接生成980配置指令")
    print("  [3] 自动连接当前串口 → 发送980配置指令（需先知道基站IMEI）")

    mode = input("\n请输入 (1/2/3, 默认1): ").strip()
    if not mode:
        mode = "1"

    base_imei = None

    # --- 模式1: 自动扫描读取 ---
    if mode == "1":
        print("\n🔍 正在扫描串口，查找982基站评估板...")
        print("   (评估板有4个虚拟串口，自动尝试找到可通信的那个)")

        port_found, base_imei = scan_for_imei(ports)

        if not base_imei:
            print("\n❌ 未能自动读取IMEI，请检查：")
            print("   1. 982基站评估板是否已上电（PWR灯亮）")
            print("   2. USB数据线是否可靠连接")
            print("   3. 是否被其他程序（如上位机）占用")
            print("   4. 也可以选择模式2手动输入IMEI（标签上查看）")
            return

        print(f"\n✅ 找到基站评估板: {port_found}")
        print(f"   982基站IMEI: {base_imei}")

    # --- 模式2: 手动输入 ---
    elif mode == "2":
        base_imei = input("\n请输入982基站的IMEI（15位数字，在标签上）: ").strip()
        if not re.match(r"^\d{15}$", base_imei):
            print("❌ IMEI格式不正确，应为15位纯数字")
            return
        print(f"✅ 基站IMEI已录入: {base_imei}")

    # --- 模式3: 仅发送配置 ---
    elif mode == "3":
        base_imei = input("\n请输入982基站的IMEI: ").strip()
        if not re.match(r"^\d{15}$", base_imei):
            print("❌ IMEI格式不正确")
            return
        print(f"✅ 基站IMEI已录入: {base_imei}")
        print_config_commands(base_imei)
        auto_config_remote(ports, base_imei)
        return

    else:
        print("无效选择")
        return

    # --- 步骤3: 打印配置指令 ---
    print_config_commands(base_imei)

    # --- 步骤4: 询问是否自动发送 ---
    choice = input("是否将980评估板连接到电脑并自动发送配置? (y/n): ").strip().lower()
    if choice in ("y", "yes"):
        print("\n👉 请将980移动站评估板通过USB连接到电脑（可拔下982换接980）")
        input("连接好并上电后，按回车继续...")

        # 重新扫描串口
        new_ports = serial.tools.list_ports.comports()
        if not new_ports:
            print("❌ 未检测到串口")
            return
        auto_config_remote(new_ports, base_imei)

    print("\n🎉 完成。运行 mqtt_nmea_receiver.py 即可开始接收定位数据。")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n用户取消")
    except Exception as e:
        print(f"\n❌ 错误: {e}")
        import traceback
        traceback.print_exc()
