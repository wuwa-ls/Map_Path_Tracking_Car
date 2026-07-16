#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RTK航向角（正方向）获取程序 — UM982双天线定向
==================================================
功能：从和芯星通 UM982/UM980 RTK 模块获取航向角（正方向），
      作为小车的方向参考输入。

核心依赖：
  - 硬件：UM982 + 双天线（主天线在前），基线长度 > 30cm
  - 状态：RTK固定解（质量=4）
  - 软件：um982-driver（首选）或 pyserial + pynmea2（备选）

支持的 NMEA 航向语句：
  - GNHPR：维特智能私有扩展，双天线航向角（含定向状态、基线长度）
  - GPHDT：标准 NMEA 真北航向
  - GPVTG：航迹向/对地航向（仅小车运动中有效，作为辅助参考）

两种工作模式：
  1. 有线模式：USB 串口直连 UM982 评估板
  2. 无线模式：通过 MQTT 订阅移动站上报的航向数据

航向角定义：
  - 0° = 真北，90° = 正东，顺时针增加
  - 此即小车的"正方向"＝小车当前前进方向相对于真北的角度

使用方式：
  # 有线模式（COM口直连）
  python RTK航向角获取.py

  # 无线模式（MQTT）
  python RTK航向角获取.py --mode mqtt

作者：AI助手
日期：2026-06-08
"""

import time
import sys
import os
import math
import threading
import argparse
from datetime import datetime

# ── 可选依赖导入 ──────────────────────────────────────────────
# 串口库
try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

try:
    import pynmea2
    HAS_PYNMEA2 = True
except ImportError:
    HAS_PYNMEA2 = False

try:
    import utm
    HAS_UTM = True
except ImportError:
    HAS_UTM = False

# MQTT 库
try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except ImportError:
    HAS_MQTT = False

# um982-driver（首选解析方式）
try:
    from um982.assic_driver import UM982Driver
    HAS_UM982_DRIVER = True
except ImportError:
    HAS_UM982_DRIVER = False

# 调试日志（与现有项目一致）
try:
    from debug_logger import start as debug_start
    debug_start()
except ImportError:
    pass

# ══════════════════════════════════════════════════════════════
# 用户配置区域
# ══════════════════════════════════════════════════════════════

# ── 工作模式 ──
# "serial" = 有线串口直连; "mqtt" = MQTT无线订阅
WORK_MODE = "mqtt"

# ── 有线模式：串口配置 ──
SERIAL_PORT = "COM30"           # UM982 评估板串口号
SERIAL_BAUDRATE = 115200        # 固定波特率 115200-8N1
SERIAL_TIMEOUT = 1.0            # 串口读取超时（秒）
# 备用串口列表（主串口不可用时自动尝试）
SERIAL_PORT_BACKUP = ["COM31", "COM21", "COM22", "COM5"]

# ── 无线模式：MQTT 配置 ──
MQTT_BROKER = "broker.emqx.io"
MQTT_PORT = 1883
MQTT_USERNAME = None
MQTT_PASSWORD = None
MQTT_KEEPALIVE = 60             # 心跳间隔（秒）
MOVING_STATION_IMEI = "864865086384832"
# 订阅主题列表（程序会依次尝试）
MQTT_TOPICS = [
    f"device/{MOVING_STATION_IMEI}/upload",
    f"/device/{MOVING_STATION_IMEI}/upload",
    f"wit/rtk/{MOVING_STATION_IMEI}",
    f"/wit/rtk/{MOVING_STATION_IMEI}",
]

# ── UM982 模块初始化指令（有线模式时发送） ──
# 格式：<语句名> <COM口> <频率(秒)>
# 注意：评估板通过 USB 虚拟串口连接时，通常映射为 COM1
UM982_INIT_COMMANDS = [
    "UNLOGALL THISPORT",                # 停止当前端口所有输出
    "LOG COM1 GPHDT ONTIME 1",          # 真北航向，1Hz
    "LOG COM1 GNHPR ONTIME 1",          # 双天线航向角，1Hz
    "LOG COM1 GPVTG ONTIME 1",          # 航迹向/对地航向，1Hz（辅助参考）
    "LOG COM1 GNGGA ONTIME 1",          # 定位数据，1Hz（辅助显示）
]

# ── 解析方式选择 ──
# "auto" = 优先 um982-driver，不可用时回退到 pynmea2
# "um982" = 强制使用 um982-driver
# "nmea" = 强制使用 pynmea2 手动解析
PARSER_MODE = "auto"

# ── 输出配置 ──
PRINT_RAW_LINES = False                 # 是否打印原始 NMEA 行（调试用）
ENABLE_SIMPLE_MODE = False              # 简洁模式（仅输出航向角数值）
LOG_TO_CSV = True                       # 是否记录 CSV 日志
LOG_FILENAME = "heading_log.csv"        # CSV 日志文件名
HEADING_UPDATE_INTERVAL = 0.5           # 终端刷新间隔（秒）

# ── 小车正方向配置 ──
# 航向角偏移量：如果双天线基线方向与小车前进方向有固定夹角，在此补偿
# 例如：天线基线指向小车右侧 → 设置为 -90
HEADING_OFFSET_DEG = 0.0                # 度，叠加到 raw heading 上

# ══════════════════════════════════════════════════════════════
# 航向角数据存储
# ══════════════════════════════════════════════════════════════

class HeadingData:
    """航向角数据结构"""
    def __init__(self):
        # GNHPR 数据（双天线定向，最可靠）
        self.gnhpr_heading = 0.0      # 航向角（度，0-360）
        self.gnhpr_pitch = 0.0        # 俯仰角（度）
        self.gnhpr_roll = 0.0         # 横滚角（度）
        self.gnhpr_status = 0         # 定向状态（4=RTK固定解）
        self.gnhpr_satellites = 0     # 定向使用的卫星数
        self.gnhpr_baseline = 0.0     # 基线长度（米）
        self.gnhpr_timestamp = 0.0    # 最后更新时间

        # GPHDT 数据（标准真北航向）
        self.hdt_heading = 0.0        # 航向角（度，0-360）
        self.hdt_timestamp = 0.0      # 最后更新时间

        # GPVTG 数据（对地航向，仅运动中有效）
        self.vtg_heading = 0.0        # 航迹向（度，0-360）
        self.vtg_speed_kmh = 0.0      # 对地速度（km/h）
        self.vtg_timestamp = 0.0      # 最后更新时间

        # ── 综合航向（融合多源数据的结果） ──
        self.heading = 0.0            # 综合航向角（度，0-360，已叠加偏移量）
        self.heading_source = "无"    # 数据来源："GNHPR"/"GPHDT"/"GPVTG"
        self.heading_valid = False    # 是否有效
        self.heading_quality = ""     # 质量描述
        self.heading_timestamp = 0.0  # 最后更新时间

        # 定位数据（辅助显示）
        self.latitude = 0.0
        self.longitude = 0.0
        self.altitude = 0.0
        self.gps_quality = 0          # GPS定位质量（4=RTK固定解）
        self.gps_satellites = 0

        # 线程安全锁
        self.lock = threading.Lock()

    def update_gnhpr(self, heading, pitch, roll, status, satellites, baseline):
        """更新 GNHPR 双天线航向数据"""
        with self.lock:
            self.gnhpr_heading = heading
            self.gnhpr_pitch = pitch
            self.gnhpr_roll = roll
            self.gnhpr_status = status
            self.gnhpr_satellites = satellites
            self.gnhpr_baseline = baseline
            self.gnhpr_timestamp = time.time()
            self._recompute_heading()

    def update_hdt(self, heading):
        """更新 GPHDT 真北航向数据"""
        with self.lock:
            self.hdt_heading = heading
            self.hdt_timestamp = time.time()
            self._recompute_heading()

    def update_vtg(self, heading, speed_kmh):
        """更新 GPVTG 对地航向数据"""
        with self.lock:
            self.vtg_heading = heading
            self.vtg_speed_kmh = speed_kmh
            self.vtg_timestamp = time.time()
            # GPVTG 不作为首选，仅在无其他来源时使用
            if not self.heading_valid:
                self._recompute_heading()

    def update_position(self, lat, lon, alt, quality, satellites):
        """更新 GPS 定位数据"""
        with self.lock:
            self.latitude = lat
            self.longitude = lon
            self.altitude = alt
            self.gps_quality = quality
            self.gps_satellites = satellites

    def _recompute_heading(self):
        """
        综合多源数据计算最终航向角
        优先级：GNHPR（双天线航向）> GPHDT（标准真北航向）> GPVTG（对地航向）
        """
        now = time.time()
        offset = HEADING_OFFSET_DEG

        # 第一优先级：GNHPR 双天线航向（数据 3 秒内有效）
        if now - self.gnhpr_timestamp < 3.0:
            if self.gnhpr_status == 4:  # RTK 固定解，航向最可靠
                self.heading = (self.gnhpr_heading + offset) % 360
                self.heading_source = "GNHPR"
                self.heading_valid = True
                self.heading_quality = "RTK固定解 ─ 厘米级航向"
            elif self.gnhpr_status == 5:  # RTK 浮点解
                self.heading = (self.gnhpr_heading + offset) % 360
                self.heading_source = "GNHPR"
                self.heading_valid = True
                self.heading_quality = "RTK浮点解 ─ 分米级航向"
            elif self.gnhpr_status in (1, 2):  # 单点/差分
                self.heading = (self.gnhpr_heading + offset) % 360
                self.heading_source = "GNHPR"
                self.heading_valid = False  # 航向精度不足，标记为不可靠
                self.heading_quality = "精度不足(需RTK固定解)"
            else:
                self.heading = (self.gnhpr_heading + offset) % 360
                self.heading_source = "GNHPR"
                self.heading_valid = False
                self.heading_quality = "无效"
            self.heading_timestamp = now
            return

        # 第二优先级：GPHDT 标准真北航向（数据 3 秒内有效）
        if now - self.hdt_timestamp < 3.0:
            self.heading = (self.hdt_heading + offset) % 360
            self.heading_source = "GPHDT"
            self.heading_valid = True
            self.heading_quality = "标准真北航向"
            self.heading_timestamp = now
            return

        # 第三优先级：GPVTG 对地航向（数据 5 秒内有效，仅运动中）
        if now - self.vtg_timestamp < 5.0 and self.vtg_speed_kmh > 0.5:
            self.heading = (self.vtg_heading + offset) % 360
            self.heading_source = "GPVTG"
            self.heading_valid = True
            self.heading_quality = f"对地航向(速度{self.vtg_speed_kmh:.1f}km/h)"
            self.heading_timestamp = now
            return

        # 无有效数据
        self.heading_valid = False
        self.heading_quality = "等待数据..."

    def get_heading(self):
        """线程安全地获取综合航向角"""
        with self.lock:
            return self.heading, self.heading_valid, self.heading_source, self.heading_quality

    def get_full_state(self):
        """线程安全地获取完整状态"""
        with self.lock:
            return {
                "heading": self.heading,
                "valid": self.heading_valid,
                "source": self.heading_source,
                "quality": self.heading_quality,
                "heading_age": time.time() - self.heading_timestamp if self.heading_timestamp > 0 else 99,
                # GNHPR
                "gnhpr_heading": self.gnhpr_heading,
                "gnhpr_status": self.gnhpr_status,
                "gnhpr_baseline": self.gnhpr_baseline,
                "gnhpr_satellites": self.gnhpr_satellites,
                "gnhpr_age": time.time() - self.gnhpr_timestamp if self.gnhpr_timestamp > 0 else 99,
                # GPHDT
                "hdt_heading": self.hdt_heading,
                "hdt_age": time.time() - self.hdt_timestamp if self.hdt_timestamp > 0 else 99,
                # GPVTG
                "vtg_heading": self.vtg_heading,
                "vtg_speed_kmh": self.vtg_speed_kmh,
                "vtg_age": time.time() - self.vtg_timestamp if self.vtg_timestamp > 0 else 99,
                # GPS
                "latitude": self.latitude,
                "longitude": self.longitude,
                "gps_quality": self.gps_quality,
                "gps_satellites": self.gps_satellites,
            }


# 全局航向数据实例
heading_data = HeadingData()

# ══════════════════════════════════════════════════════════════
# NMEA 手动解析函数（备选方案，不依赖 um982-driver）
# ══════════════════════════════════════════════════════════════

def parse_gnhpr_manual(line):
    """
    手动解析 GNHPR 语句（维特智能私有扩展）

    示例: $GNHPR,081212.00,341.48,-00.64,000.00,4,46,0.00,0999*4F
    字段: $GNHPR, UTC时间, 航向角, 俯仰角, 横滚角, 定向状态, 卫星数, 基线长度, 保留*校验

    返回: 解析成功返回 dict，失败返回 None
    """
    if not line.startswith("$GNHPR"):
        return None

    parts = line.split(",")
    if len(parts) < 8:
        return None

    try:
        heading = float(parts[2]) if parts[2] else 0.0
        pitch = float(parts[3]) if parts[3] else 0.0
        roll = float(parts[4]) if parts[4] else 0.0
        status = int(parts[5]) if parts[5] else 0
        satellites = int(parts[6]) if parts[6] else 0
        baseline = float(parts[7]) if parts[7] else 0.0

        heading_data.update_gnhpr(heading, pitch, roll, status, satellites, baseline)
        return {"type": "GNHPR", "heading": heading, "status": status}
    except (ValueError, IndexError):
        return None


def parse_gphdt_manual(line):
    """
    手动解析 GPHDT 语句（标准 NMEA 真北航向）

    示例: $GPHDT,341.48,T*XX
    字段: $GPHDT, 航向角, T(真北标识)*校验

    返回: 解析成功返回 dict，失败返回 None
    """
    if not line.startswith("$GPHDT"):
        return None

    parts = line.split(",")
    if len(parts) < 3:
        return None

    try:
        heading = float(parts[1]) if parts[1] else 0.0
        heading_data.update_hdt(heading)
        return {"type": "GPHDT", "heading": heading}
    except (ValueError, IndexError):
        return None


def parse_gpvtg_manual(line):
    """
    手动解析 GPVTG 语句（对地航向与速度）

    示例: $GPVTG,224.5,T,221.0,M,0.15,N,0.28,K*XX
    字段: $GPVTG, 真北航向, T, 磁北航向, M, 速度(节), N, 速度(km/h), K*校验

    返回: 解析成功返回 dict，失败返回 None
    """
    if not line.startswith("$GPVTG"):
        return None

    parts = line.split(",")
    if len(parts) < 8:
        return None

    try:
        heading_true = float(parts[1]) if parts[1] else 0.0
        speed_kmh = float(parts[7]) if parts[7] else 0.0
        heading_data.update_vtg(heading_true, speed_kmh)
        return {"type": "GPVTG", "heading": heading_true, "speed_kmh": speed_kmh}
    except (ValueError, IndexError):
        return None


def parse_gga_manual(line):
    """手动解析 GGA 语句，提取定位辅助信息"""
    if not ("$GNGGA" in line or "$GPGGA" in line or "$BDGGA" in line or "$GLGGA" in line):
        return None
    try:
        msg = pynmea2.parse(line)
        if hasattr(msg, "gps_qual"):
            quality = int(msg.gps_qual) if msg.gps_qual else 0
            sats = int(msg.num_sats) if hasattr(msg, "num_sats") and msg.num_sats else 0
            heading_data.update_position(
                msg.latitude if msg.latitude else 0,
                msg.longitude if msg.longitude else 0,
                msg.altitude if msg.altitude else 0,
                quality,
                sats,
            )
    except Exception:
        pass


def process_nmea_line(line):
    """处理单行 NMEA 数据（手动解析模式）"""
    line = line.strip()
    if not line or not line.startswith("$"):
        return

    if "$GNHPR" in line:
        return parse_gnhpr_manual(line)
    elif "$GPHDT" in line or "$GNHDT" in line:
        return parse_gphdt_manual(line)
    elif "$GPVTG" in line or "$GNVTG" in line:
        return parse_gpvtg_manual(line)
    elif "GGA" in line and line.startswith("$"):
        if HAS_PYNMEA2:
            parse_gga_manual(line)

# ══════════════════════════════════════════════════════════════
# um982-driver 解析封装
# ══════════════════════════════════════════════════════════════

class UM982DriverWrapper:
    """封装 um982-driver，使其与 HeadingData 对接"""

    def __init__(self):
        self.driver = UM982Driver()

    def feed(self, raw_bytes):
        """喂入原始字节数据，um982-driver 内部缓存并解析"""
        try:
            text = raw_bytes.decode("utf-8", errors="ignore")
        except Exception:
            return
        self.driver.decode(text)
        self._sync_to_heading_data()

    def _sync_to_heading_data(self):
        """将 um982-driver 的解析结果同步到 heading_data"""
        try:
            h = self.driver.heading   # 航向角（度）
            p = self.driver.pitch      # 俯仰角（度）
            r = self.driver.roll       # 横滚角（度）

            # GNHPR 定向状态：um982-driver 可能通过 bestpos 等提供质量信息
            # 如果无法获取定向状态，以 GPS 定位质量作为参考
            gps_quality = self._get_gps_quality()
            status = 4 if gps_quality >= 4 else gps_quality

            heading_data.update_gnhpr(
                heading=h if h else 0.0,
                pitch=p if p else 0.0,
                roll=r if r else 0.0,
                status=status,
                satellites=0,   # um982-driver 不暴露 GNHPR 卫星数
                baseline=0.0,   # um982-driver 不暴露基线长度
            )
        except Exception:
            pass

        # 同步定位数据
        try:
            heading_data.update_position(
                lat=self.driver.bestpos_lat if hasattr(self.driver, "bestpos_lat") else 0,
                lon=self.driver.bestpos_lon if hasattr(self.driver, "bestpos_lon") else 0,
                alt=self.driver.bestpos_hgt if hasattr(self.driver, "bestpos_hgt") else 0,
                quality=self._get_gps_quality(),
                satellites=0,
            )
        except Exception:
            pass

    def _get_gps_quality(self):
        """尝试从 um982-driver 获取定位质量"""
        # um982-driver 的 pos_type 或类似属性
        for attr in ["pos_type", "bestpos_type", "solution_type"]:
            if hasattr(self.driver, attr):
                val = getattr(self.driver, attr)
                if val is not None:
                    # 常见值：4=RTK Fixed, 5=RTK Float, 1=SPP
                    if isinstance(val, (int, float)):
                        return int(val)
        return 0


um982_wrapper = None  # 延迟初始化

# ══════════════════════════════════════════════════════════════
# 有线模式：串口读取
# ══════════════════════════════════════════════════════════════

def find_serial_port():
    """查找可用的串口"""
    import serial.tools.list_ports  # noqa: F811 — 函数内导入避免 UnboundLocalError

    primary = SERIAL_PORT

    # 如果指定了具体端口，直接检查
    try:
        ser = serial.Serial(primary, SERIAL_BAUDRATE, timeout=SERIAL_TIMEOUT)
        ser.close()
        return primary
    except (serial.SerialException, OSError):
        pass

    # 尝试备用端口
    for port in SERIAL_PORT_BACKUP:
        try:
            ser = serial.Serial(port, SERIAL_BAUDRATE, timeout=SERIAL_TIMEOUT)
            ser.close()
            return port
        except (serial.SerialException, OSError):
            continue

    # 自动扫描可用串口
    available = [p.device for p in serial.tools.list_ports.comports()]
    if available:
        print(f"可用串口: {available}")
        # 优先选择名称中包含 "COM3" 或类似评估板常见端口号的
        for port in available:
            try:
                ser = serial.Serial(port, SERIAL_BAUDRATE, timeout=SERIAL_TIMEOUT)
                ser.close()
                return port
            except Exception:
                continue

    return None


def send_um982_init_commands(ser):
    """发送 UM982 模块初始化指令"""
    print("\n[初始化] 发送 UM982 配置指令...")
    for cmd in UM982_INIT_COMMANDS:
        try:
            full_cmd = cmd + "\r\n"
            ser.write(full_cmd.encode("ascii", errors="ignore"))
            time.sleep(0.15)  # 模块处理间隔
            print(f"  ✓ {cmd}")
        except Exception as e:
            print(f"  ✗ {cmd} ─ 发送失败: {e}")
    print("[初始化] 配置指令发送完成\n")


def serial_reader_thread(ser):
    """串口读取线程（有线模式）"""
    global um982_wrapper

    use_driver = (PARSER_MODE in ("auto", "um982")) and HAS_UM982_DRIVER
    if use_driver:
        um982_wrapper = UM982DriverWrapper()
        print("[解析] 使用 um982-driver 自动解析")
    else:
        if PARSER_MODE == "um982":
            print("[错误] 指定了 um982-driver 但未安装，请执行: pip install um982-driver")
            print("[解析] 回退到 pynmea2 手动解析")
        elif not HAS_PYNMEA2:
            print("[错误] pynmea2 未安装，请执行: pip install pynmea2")
            return
        print("[解析] 使用 pynmea2 手动解析")

    buffer = b""
    print("\n[监听] 开始接收 UM982 串口数据...\n")

    while True:
        try:
            if ser.in_waiting > 0:
                chunk = ser.read(ser.in_waiting)
            else:
                chunk = ser.read(1)
                if not chunk:
                    continue

            if use_driver:
                # um982-driver 模式：直接喂入原始字节
                um982_wrapper.feed(chunk)
            else:
                # 手动解析模式：按行分割
                buffer += chunk
                while b"\n" in buffer:
                    line_bytes, buffer = buffer.split(b"\n", 1)
                    try:
                        line = line_bytes.decode("ascii", errors="ignore").strip()
                        if line:
                            if PRINT_RAW_LINES and ("GNHPR" in line or "GPHDT" in line or "GPVTG" in line):
                                print(f"  [RAW] {line}")
                            process_nmea_line(line)
                    except Exception:
                        continue

        except (serial.SerialException, OSError) as e:
            print(f"\n[串口错误] {e}")
            print("  尝试重新连接...")
            time.sleep(2)
            try:
                ser.close()
                ser.open()
                print("  ✓ 串口重新连接成功")
            except Exception:
                print("  ✗ 重连失败，3秒后重试...")
                time.sleep(3)
        except Exception as e:
            print(f"  [异常] {e}")
            time.sleep(0.5)


def run_serial_mode():
    """有线模式主流程"""
    if not HAS_SERIAL:
        print("[错误] pyserial 未安装，请执行: pip install pyserial")
        print("  有线模式需要串口通信库")
        return

    port = find_serial_port()
    if not port:
        print("[错误] 未找到可用串口")
        print("  请检查:")
        print("    1. UM982 评估板是否已通过 USB 连接")
        print("    2. 串口是否被其他程序占用（关闭串口助手、上位机等）")
        print("    3. 可在代码中手动指定 SERIAL_PORT")
        return

    print(f"\n✓ 使用串口: {port} @ {SERIAL_BAUDRATE} bps")

    try:
        ser = serial.Serial(port, SERIAL_BAUDRATE, timeout=SERIAL_TIMEOUT)
    except Exception as e:
        print(f"[错误] 无法打开串口 {port}: {e}")
        return

    # 发送初始化指令
    send_um982_init_commands(ser)

    # 启动读取线程
    reader = threading.Thread(target=serial_reader_thread, args=(ser,), daemon=True)
    reader.start()

    # 主线程：显示航向角
    try:
        display_heading_loop()
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        print("\n[退出] 串口已关闭")


# ══════════════════════════════════════════════════════════════
# 无线模式：MQTT 订阅
# ══════════════════════════════════════════════════════════════

# MQTT 连接状态
mqtt_connected = False
mqtt_message_count = 0
mqtt_last_message_time = 0.0
mqtt_stats_lock = threading.Lock()


def on_mqtt_connect(client, userdata, flags, reason_code, properties=None):
    """MQTT 连接回调"""
    global mqtt_connected
    rc = reason_code.value if hasattr(reason_code, "value") else reason_code
    if rc == 0:
        mqtt_connected = True
        print(f"\n✓ MQTT 连接成功 (broker.emqx.io:1883)")
        print("  订阅主题:")
        for topic in MQTT_TOPICS:
            client.subscribe(topic)
            print(f"    - {topic}")
    else:
        mqtt_connected = False
        print(f"\n✗ MQTT 连接失败 (rc={rc})，将自动重连...")


def on_mqtt_disconnect(client, userdata, flags, reason_code=0, properties=None):
    """MQTT 断连回调"""
    global mqtt_connected
    mqtt_connected = False
    rc = reason_code.value if hasattr(reason_code, "value") else reason_code
    if rc != 0:
        print(f"\n⚠ MQTT 连接断开 (rc={rc})，将自动重连...")


def on_mqtt_message(client, userdata, msg):
    """MQTT 消息接收回调"""
    global mqtt_message_count, mqtt_last_message_time

    with mqtt_stats_lock:
        mqtt_last_message_time = time.time()
        mqtt_message_count += 1

    try:
        payload = msg.payload.decode("utf-8", errors="ignore")
        if not payload or not payload.strip():
            return

        # 按行分割
        for line in payload.strip().split("\n"):
            line = line.strip()
            if not line:
                continue

            # 尝试 JSON 格式
            if line.startswith("{"):
                try:
                    import json
                    data = json.loads(line)
                    nmea = data.get("nmea") or data.get("data") or data.get("payload") or ""
                    if nmea and nmea.startswith("$"):
                        line = nmea
                    else:
                        continue
                except Exception:
                    continue

            # 处理 NMEA 语句
            if line.startswith("$"):
                process_nmea_line(line)

    except Exception as e:
        pass  # 静默处理


def mqtt_monitor_thread():
    """MQTT 状态监控线程"""
    global mqtt_last_message_time
    while True:
        time.sleep(30)
        if mqtt_connected and mqtt_last_message_time > 0:
            elapsed = time.time() - mqtt_last_message_time
            if elapsed > 60:
                print(f"\n⚠ 警告: {elapsed:.0f}秒未收到航向数据，请检查移动站")


def run_mqtt_mode():
    """无线模式主流程"""
    if not HAS_MQTT:
        print("[错误] paho-mqtt 未安装，请执行: pip install paho-mqtt")
        print("  无线模式需要 MQTT 通信库")
        return

    if not HAS_PYNMEA2:
        print("[错误] pynmea2 未安装，请执行: pip install pynmea2")
        print("  无线模式需要 NMEA 解析库")
        return

    print(f"MQTT 服务器: {MQTT_BROKER}:{MQTT_PORT}")
    print(f"移动站 IMEI: {MOVING_STATION_IMEI}")
    print(f"订阅主题前缀: device/{MOVING_STATION_IMEI}/upload")

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_connect = on_mqtt_connect
    client.on_disconnect = on_mqtt_disconnect
    client.on_message = on_mqtt_message

    # 自动重连配置
    client.reconnect_delay_set(min_delay=1, max_delay=30)

    try:
        print("\n[连接] 正在连接 MQTT Broker...")
        client.connect(MQTT_BROKER, MQTT_PORT, MQTT_KEEPALIVE)
    except Exception as e:
        print(f"[错误] MQTT 连接失败: {e}")
        return

    # 启动 MQTT 网络线程
    client.loop_start()

    # 启动监控线程
    monitor = threading.Thread(target=mqtt_monitor_thread, daemon=True)
    monitor.start()

    print("\n[监听] 开始接收航向数据...\n")

    # 主线程：显示航向角
    try:
        display_heading_loop()
    except KeyboardInterrupt:
        pass
    finally:
        client.loop_stop()
        client.disconnect()
        print("\n[退出] MQTT 已断开")


# ══════════════════════════════════════════════════════════════
# 公共：航向角显示与日志
# ══════════════════════════════════════════════════════════════

def get_compass_direction(degrees):
    """将角度（0-360）转换为罗盘方位字符串"""
    directions = [
        "北", "北东北", "东北", "东东北",
        "东", "东南东", "东南", "南东南",
        "南", "南西南", "西南", "西西南",
        "西", "西北西", "西北", "北西北",
    ]
    idx = round(degrees / 22.5) % 16
    return directions[idx]


def get_direction_arrow(degrees):
    """返回表示方向的箭头字符"""
    arrows = ["↑", "↗", "→", "↘", "↓", "↙", "←", "↖"]
    idx = round(degrees / 45) % 8
    return arrows[idx]


def display_heading_loop():
    """循环显示航向角信息"""
    stats_start = time.time()

    while True:
        time.sleep(HEADING_UPDATE_INTERVAL)

        state = heading_data.get_full_state()
        now = time.time()

        if ENABLE_SIMPLE_MODE:
            # 简洁模式：仅输出数值（便于其他程序读取）
            print(f"{state['heading']:.2f}")
            continue

        # 清除上一行
        print("\033[2J\033[H", end="")  # 清屏

        print("=" * 65)
        print("  RTK 航向角（正方向）获取程序 ─ UM982 双天线定向")
        print("=" * 65)

        # ── 综合航向状态行 ──
        h = state["heading"]
        valid = state["valid"]
        src = state["source"]
        quality = state["quality"]
        age = state["heading_age"]

        arrow = get_direction_arrow(h)
        compass = get_compass_direction(h)

        if valid:
            status_icon = "🟢" if src == "GNHPR" else "🟡"
        else:
            status_icon = "🔴"

        print(f"\n  {status_icon} 【综合航向】 {h:7.2f}°  {arrow}  {compass}")
        print(f"     数据来源: {src}  |  质量: {quality}")

        if age < 99:
            print(f"     数据年龄: {age:.1f}秒前")
        else:
            print(f"     数据年龄: 等待中...")

        # ── 各源详情 ──
        print(f"\n  {'─' * 50}")

        # GNHPR 详情
        gnhpr_age = state["gnhpr_age"]
        gnhpr_age_str = f"{gnhpr_age:.1f}秒前" if gnhpr_age < 99 else "无数据"

        status_map = {0: "无效", 1: "单点", 2: "差分", 4: "RTK固定", 5: "RTK浮点"}
        gnhpr_status_str = status_map.get(state["gnhpr_status"], f"未知({state['gnhpr_status']})")

        print(f"  [GNHPR 双天线定向]")
        print(f"    航向角: {state['gnhpr_heading']:7.2f}°  |  定向状态: {gnhpr_status_str}")
        print(f"    基线: {state['gnhpr_baseline']:.2f}m  |  卫星: {state['gnhpr_satellites']}  |  更新: {gnhpr_age_str}")

        # 基线长度检查
        if state["gnhpr_baseline"] > 0:
            if state["gnhpr_baseline"] < 0.30:
                print(f"    ⚠ 基线长度不足 ({state['gnhpr_baseline']:.2f}m < 0.30m)，航向精度可能下降")

        # GPHDT 详情
        hdt_age = state["hdt_age"]
        hdt_age_str = f"{hdt_age:.1f}秒前" if hdt_age < 99 else "无数据"

        print(f"  [GPHDT 标准真北航向]")
        if hdt_age < 99:
            print(f"    航向角: {state['hdt_heading']:7.2f}°  |  更新: {hdt_age_str}")
        else:
            print(f"    未配置 (备选，不影响综合航向)")

        # GPVTG 详情
        vtg_age = state["vtg_age"]
        vtg_age_str = f"{vtg_age:.1f}秒前" if vtg_age < 99 else "无数据"
        vtg_speed = state["vtg_speed_kmh"]

        print(f"  [GPVTG 对地航向]")
        if vtg_age < 99:
            print(f"    航向角: {state['vtg_heading']:7.2f}°  |  速度: {vtg_speed:.1f}km/h  |  更新: {vtg_age_str}")
            if vtg_speed < 0.5:
                print(f"    ⚠ 小车静止/低速，对地航向不可靠")
        else:
            print(f"    未配置 (备选，不影响综合航向)")

        # 定位状态
        quality_map = {0: "无效", 1: "单点", 2: "差分", 4: "RTK固定", 5: "RTK浮点"}
        gps_qual_str = quality_map.get(state["gps_quality"], f"未知({state['gps_quality']})")
        if state["gps_quality"] == 4:
            gps_icon = "🟢"
        elif state["gps_quality"] == 5:
            gps_icon = "🟡"
        else:
            gps_icon = "🔴"

        print(f"\n  {gps_icon} [GPS定位]  质量: {gps_qual_str}  |  卫星: {state['gps_satellites']}")
        if state["latitude"] != 0:
            print(f"    纬度: {state['latitude']:.8f}°  经度: {state['longitude']:.8f}°")

        # ── 硬件与状态检查 ──
        print(f"\n  {'─' * 50}")
        print(f"  [状态检查]")
        checks = []

        # 双天线检查
        if state["gnhpr_age"] < 99:
            if state["gnhpr_baseline"] > 0:
                checks.append(("双天线", "✓" if state["gnhpr_baseline"] >= 0.30 else "⚠基线<30cm"))
            else:
                checks.append(("双天线", "✓ (基线未上报,航向有效)"))
        else:
            checks.append(("双天线", "? 无GNHPR数据"))

        # RTK固定解检查
        if state["gnhpr_status"] == 4:
            checks.append(("RTK固定解", "✓ 已达标"))
        elif state["gnhpr_status"] in (1, 2):
            checks.append(("RTK固定解", "✗ 仅差分/单点"))
        elif state["gnhpr_status"] == 5:
            checks.append(("RTK固定解", "⚠ 浮点解"))
        else:
            checks.append(("RTK固定解", "? 等待中"))

        # 航向有效检查
        checks.append(("航向输出", "✓ 有效" if valid else "✗ 无效/等待"))

        for name, status in checks:
            print(f"    {name:12s}: {status}")

        # ── 运行统计 ──
        elapsed = now - stats_start
        print(f"\n  运行时间: {elapsed:.0f}秒")
        if WORK_MODE == "mqtt":
            print(f"  MQTT消息: {mqtt_message_count}  连接: {'✓' if mqtt_connected else '✗'}")

        print("\n" + "=" * 65)
        print("  按 Ctrl+C 退出")


def setup_csv_log():
    """初始化 CSV 日志文件"""
    if not LOG_TO_CSV:
        return
    if not os.path.isfile(LOG_FILENAME):
        with open(LOG_FILENAME, "w", encoding="utf-8") as f:
            f.write("本地时间,航向角,数据来源,有效性,质量描述,"
                    "GNHPR航向,GNHPR状态,GNHPR基线,GNHPR卫星,"
                    "GPHDT航向,GPVTG航向,GPVTG速度,"
                    "纬度,经度,GPS质量,GPS卫星\n")


def csv_log_writer():
    """定时将航向数据写入 CSV"""
    if not LOG_TO_CSV:
        return
    setup_csv_log()

    while True:
        time.sleep(1.0)  # 每秒记录一条
        state = heading_data.get_full_state()
        now_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

        with open(LOG_FILENAME, "a", encoding="utf-8") as f:
            f.write(f"{now_str},{state['heading']:.2f},"
                    f"{state['source']},{state['valid']},{state['quality']},"
                    f"{state['gnhpr_heading']:.2f},{state['gnhpr_status']},"
                    f"{state['gnhpr_baseline']:.2f},{state['gnhpr_satellites']},"
                    f"{state['hdt_heading']:.2f},"
                    f"{state['vtg_heading']:.2f},{state['vtg_speed_kmh']:.1f},"
                    f"{state['latitude']:.8f},{state['longitude']:.8f},"
                    f"{state['gps_quality']},{state['gps_satellites']}\n")


# ══════════════════════════════════════════════════════════════
# 主程序入口
# ══════════════════════════════════════════════════════════════

def print_header():
    """打印程序启动横幅"""
    print("""
╔═══════════════════════════════════════════════════════════════╗
║     RTK 航向角（正方向）获取程序                               ║
║     和芯星通 UM982 / UM980 ─ 双天线定向                        ║
╚═══════════════════════════════════════════════════════════════╝
""")
    print("硬件前提：")
    print("  1. 必须连接双天线（主天线在前，副天线在后）")
    print("  2. 基线长度 > 30cm（天线间距越大，定向精度越高）")
    print("  3. 模块需达到 RTK固定解 状态")
    print()
    print("航向角定义：")
    print("  0°=真北  90°=正东  180°=正南  270°=正西")
    print("  此即小车的「正方向」——小车当前前进方向相对于真北的角度")
    print()


def parse_args():
    """解析命令行参数"""
    global WORK_MODE, SERIAL_PORT, PARSER_MODE, PRINT_RAW_LINES, ENABLE_SIMPLE_MODE

    parser = argparse.ArgumentParser(
        description="RTK航向角（正方向）获取程序 ─ UM982双天线定向"
    )
    parser.add_argument(
        "--mode", "-m",
        choices=["serial", "mqtt"],
        default="mqtt",
        help='工作模式: "serial"=有线串口直连, "mqtt"=MQTT无线订阅 (默认: mqtt)',
    )
    parser.add_argument(
        "--port", "-p",
        default=None,
        help="串口号（有线模式），例如: COM30",
    )
    parser.add_argument(
        "--parser",
        choices=["auto", "um982", "nmea"],
        default="auto",
        help='解析方式: "auto"=自动选择, "um982"=强制um982-driver, "nmea"=强制pynmea2 (默认: auto)',
    )
    parser.add_argument(
        "--debug",
        action="store_true",
        help="打印原始NMEA数据（调试用）",
    )
    parser.add_argument(
        "--simple",
        action="store_true",
        help="简洁模式：仅输出航向角数值",
    )
    parser.add_argument(
        "--offset",
        type=float,
        default=0.0,
        help="航向角偏移量（度），用于补偿天线安装角度",
    )

    args = parser.parse_args()

    WORK_MODE = args.mode
    if args.port:
        SERIAL_PORT = args.port
    PARSER_MODE = args.parser
    PRINT_RAW_LINES = args.debug
    ENABLE_SIMPLE_MODE = args.simple
    if args.offset:
        global HEADING_OFFSET_DEG
        HEADING_OFFSET_DEG = args.offset

    return args


def main():
    """主函数"""
    args = parse_args()
    print_header()

    # 依赖检查
    print("[依赖检查]")
    dep_status = []
    dep_status.append(("pyserial", HAS_SERIAL, "有线模式必需"))
    dep_status.append(("pynmea2", HAS_PYNMEA2, "NMEA解析"))
    dep_status.append(("paho-mqtt", HAS_MQTT, "无线模式必需"))
    dep_status.append(("um982-driver", HAS_UM982_DRIVER, "优选解析"))

    for name, ok, note in dep_status:
        icon = "✓" if ok else "✗"
        print(f"  {icon} {name:16s}  ({note})")

    if WORK_MODE == "serial" and not HAS_SERIAL:
        print("\n[错误] 有线模式需要 pyserial，请执行: pip install pyserial")
        return
    if WORK_MODE == "mqtt" and not HAS_MQTT:
        print("\n[错误] 无线模式需要 paho-mqtt，请执行: pip install paho-mqtt")
        return
    if not HAS_PYNMEA2 and not HAS_UM982_DRIVER:
        print("\n[错误] 至少需要 pynmea2 或 um982-driver 之一")
        print("  安装 pynmea2:  pip install pynmea2")
        print("  安装 um982-driver:  pip install um982-driver")
        return

    print(f"\n[配置] 工作模式: {WORK_MODE}")
    print(f"[配置] 解析方式: {PARSER_MODE}")
    print(f"[配置] 航向角偏移: {HEADING_OFFSET_DEG}°")
    if WORK_MODE == "serial":
        print(f"[配置] 串口: {SERIAL_PORT} @ {SERIAL_BAUDRATE}")

    # 启动 CSV 日志线程
    if LOG_TO_CSV:
        csv_thread = threading.Thread(target=csv_log_writer, daemon=True)
        csv_thread.start()
        print(f"[配置] CSV日志: {LOG_FILENAME}")

    # 按模式启动
    if WORK_MODE == "serial":
        run_serial_mode()
    else:
        run_mqtt_mode()


if __name__ == "__main__":
    main()
