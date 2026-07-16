"""
UM982 航向输出配置工具
通过串口直接向 UM982 模块发送 ASCII 命令，开启 GNHPR / GPHDT / GPVTG 输出
COM 口: COM11, 波特率: 115200
"""
import serial
import time

COM_PORT = "COM11"
BAUDRATE = 115200
TIMEOUT = 2  # 秒

# 配置命令列表: (命令, 说明, 预期响应关键词)
COMMANDS = [
    ("GPHPR COM1 1", "开启 GNHPR 双天线航向角输出 (COM1, 1Hz)", "OK"),
    ("GPHPR COM2 1", "开启 GNHPR 双天线航向角输出 (COM2, 1Hz)", "OK"),
    ("GPHDT COM1 1", "开启 GPHDT 真北航向输出 (COM1, 1Hz)", "OK"),
    ("GPHDT COM2 1", "开启 GPHDT 真北航向输出 (COM2, 1Hz)", "OK"),
    ("GPVTG COM1 1", "开启 GPVTG 对地航向输出 (COM1, 1Hz)", "OK"),
    ("GPVTG COM2 1", "开启 GPVTG 对地航向输出 (COM2, 1Hz)", "OK"),
    ("SAVECONFIG",       "保存配置到 Flash", "OK"),
]


def send_command(ser: serial.Serial, cmd: str, desc: str, expect: str) -> bool:
    """发送单条命令并读取响应"""
    print(f"[发送] {cmd}  ← {desc}")
    ser.write((cmd + "\r\n").encode("ascii"))
    time.sleep(0.5)
    response = ser.read_all().decode("ascii", errors="ignore").strip()
    if response:
        print(f"[响应] {response[:120]}")
    success = expect in response
    status = "[OK]" if success else "[WARN] 未检测到 OK"
    print(f"[结果] {status}\n")
    return success


def main():
    print("=" * 60)
    print("  UM982 航向输出配置工具")
    print(f"  串口: {COM_PORT}  波特率: {BAUDRATE}")
    print("=" * 60)

    try:
        ser = serial.Serial(COM_PORT, BAUDRATE, timeout=TIMEOUT)
        print(f"\n[OK] 串口 {COM_PORT} 已打开\n")
    except serial.SerialException as e:
        print(f"\n[ERROR] 无法打开 {COM_PORT}: {e}")
        print("  请确认: 1) COM11 未被其他程序占用  2) 设备已正确连接")
        return 1

    # 先清空缓冲区
    time.sleep(0.3)
    ser.read_all()

    ok_count = 0
    for cmd, desc, expect in COMMANDS:
        if send_command(ser, cmd, desc, expect):
            ok_count += 1

    ser.close()
    print("=" * 60)
    print(f"  完成: {ok_count}/{len(COMMANDS)} 条命令执行成功")
    print("=" * 60)
    return 0 if ok_count == len(COMMANDS) else 1


if __name__ == "__main__":
    exit(main())
