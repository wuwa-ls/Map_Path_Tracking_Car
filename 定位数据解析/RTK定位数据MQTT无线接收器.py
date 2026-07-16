from debug_logger import start
start()  # 所有 print 输出自动记录到 ./debug_logs/app.log
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RTK定位数据 MQTT 无线接收与解析程序
======================================
功能：通过4G网络接收移动站（WTRTK-980+4G评估板）上报的NMEA定位数据，
      实时解析经纬度、航向角、定位质量等信息，支持WGS84→局部平面坐标转换。

硬件架构：
  室外：基站(982) + 移动站(980) + 4G评估板 → MQTT服务器
  室内：本脚本订阅MQTT → 实时显示定位与航向数据

依赖安装：
  pip install paho-mqtt pynmea2 utm

使用方式：
  python RTK定位数据MQTT无线接收器.py

作者：AI助手
日期：2026-06-08
"""

import paho.mqtt.client as mqtt
import pynmea2
import utm
import time
import sys
import json
import threading
import math
from datetime import datetime

# =============================================================================
# 用户配置区域 - 请根据实际情况修改以下参数
# =============================================================================

# --- MQTT 服务器配置 ---
# ⚠️ 维特智能没有提供公共MQTT服务器，需要自己指定一个Broker
# 评估板需要通过 AT+MQTT_ADDR=IP,端口 指令配置为相同的地址
# 推荐免费公共Broker:
#   broker.emqx.io:1883       (EMQX，无需注册)
#   test.mosquitto.org:1883   (Eclipse Mosquitto)
#   broker.hivemq.com:1883    (HiveMQ)
MQTT_BROKER = "broker.emqx.io"             # MQTT服务器地址
MQTT_PORT = 1883                           # 默认端口（非加密）
MQTT_USERNAME = None                       # 如需认证，在此填写用户名
MQTT_PASSWORD = None                       # 如需认证，在此填写密码
MQTT_KEEPALIVE = 60                        # 心跳间隔（秒）

# --- 设备配置 ---
# 移动站（980）的IMEI码，用于构造订阅主题
MOVING_STATION_IMEI = "864865086384832"

# --- 订阅主题配置 ---
# WitMotion设备常见的MQTT主题格式，程序会依次尝试
# 如果都不对，可以启用下面的通配符扫描模式
MQTT_TOPICS = [
    f"/device/{MOVING_STATION_IMEI}/upload",
    f"device/{MOVING_STATION_IMEI}/upload",
    f"/wit/rtk/{MOVING_STATION_IMEI}",
    f"wit/rtk/{MOVING_STATION_IMEI}",
    f"/{MOVING_STATION_IMEI}/data",
    f"{MOVING_STATION_IMEI}/data",
]

# 如果不知道正确的主题格式，设为 True 订阅通配符 "#" 扫描所有消息
# 慎用：可能会收到大量无关消息，建议先用 MQTT Explorer 工具确认格式后关闭
SCAN_ALL_TOPICS = False                     # 已确定主题格式，关闭通配符

# --- 数据输出配置 ---
ENABLE_PRINT = True                        # 是否在终端显示解析结果
LOG_TO_FILE = True                         # 是否记录到日志文件
LOG_FILENAME = "mqtt_position_log.csv"     # 日志文件名
ENABLE_COORDINATE_CONVERSION = True        # 是否进行坐标转换（WGS84→局部平面）
PRINT_RAW_NMEA = False                     # 是否打印原始NMEA语句（调试用）

# =============================================================================
# 全局状态变量
# =============================================================================

# 连接状态
mqtt_connected = False
last_message_time = 0
message_count = 0

# 定位数据
latest_position = {
    "latitude": 0.0,
    "longitude": 0.0,
    "altitude": 0.0,
    "quality": 0,
    "quality_desc": "未知",
    "satellites": 0,
    "timestamp": None,
    "utc_time": "",
}

# 航向数据
latest_heading = {
    "heading": 0.0,
    "pitch": 0.0,
    "roll": 0.0,
    "status": 0,
    "status_desc": "未知",
    "satellites": 0,
    "baseline": 0.0,
    "valid": False,
}

# 坐标转换原点
origin_easting = None
origin_northing = None
origin_altitude = None
origin_set = False

# 性能统计
stats = {
    "gga_count": 0,
    "hpr_count": 0,
    "hdt_count": 0,
    "parse_errors": 0,
    "connection_drops": 0,
    "start_time": time.time(),
}

# 线程锁
data_lock = threading.Lock()

# =============================================================================
# NMEA 解析函数
# =============================================================================


def parse_gga(line):
    """解析 GGA 语句，提取定位信息"""
    try:
        msg = pynmea2.parse(line)

        if not isinstance(msg, pynmea2.types.talker.GGA):
            return None

        quality_desc = {
            0: "无效定位",
            1: "单点定位",
            2: "差分定位",
            4: "RTK固定解",
            5: "RTK浮点解",
        }

        quality = msg.gps_qual
        desc = quality_desc.get(quality, f"未知({quality})")

        return {
            "latitude": msg.latitude,
            "longitude": msg.longitude,
            "altitude": msg.altitude,
            "quality": quality,
            "quality_desc": desc,
            "satellites": msg.num_sats if hasattr(msg, "num_sats") else 0,
            "utc_time": str(msg.timestamp) if hasattr(msg, "timestamp") else "",
            "raw_line": line.strip(),
        }

    except pynmea2.ParseError as e:
        if ENABLE_PRINT:
            print(f"  ⚠️ GGA解析错误: {e}")
        return None
    except Exception as e:
        if ENABLE_PRINT:
            print(f"  ⚠️ GGA解析异常: {e}")
        return None


def parse_hpr(line):
    """
    解析 GNHPR 语句（维特智能私有扩展，双天线定向）
    示例: $GNHPR,081212.00,341.48,-00.64,000.00,4,46,0.00,0999*4F
    字段: 时间, 航向角, 俯仰角, 横滚角, 定向状态, 卫星数, 基线长度, 保留
    """
    try:
        if not line.startswith("$GNHPR"):
            return None

        parts = line.split(",")
        if len(parts) < 8:
            return None

        heading = float(parts[2]) if parts[2] else 0.0
        pitch = float(parts[3]) if parts[3] else 0.0
        roll = float(parts[4]) if parts[4] else 0.0
        status = int(parts[5]) if parts[5] else 0
        satellites = int(parts[6]) if parts[6] else 0
        baseline = float(parts[7]) if parts[7] else 0.0

        status_desc = {
            0: "无效",
            1: "单点定位",
            2: "差分定位",
            4: "RTK固定解",
            5: "RTK浮点解",
        }

        return {
            "heading": heading,
            "pitch": pitch,
            "roll": roll,
            "status": status,
            "status_desc": status_desc.get(status, f"未知({status})"),
            "satellites": satellites,
            "baseline": baseline,
            "valid": (status == 4),
            "raw_line": line.strip(),
        }

    except (ValueError, IndexError) as e:
        if ENABLE_PRINT:
            print(f"  ⚠️ GNHPR解析错误: {e}")
        return None


def parse_hdt(line):
    """
    解析 GPHDT 语句（标准NMEA真北航向）
    示例: $GPHDT,341.48,T*XX
    """
    try:
        if not line.startswith("$GPHDT"):
            return None

        parts = line.split(",")
        if len(parts) < 3:
            return None

        heading = float(parts[1]) if parts[1] else 0.0

        return {
            "heading": heading,
            "valid": True,
            "raw_line": line.strip(),
        }

    except (ValueError, IndexError) as e:
        if ENABLE_PRINT:
            print(f"  ⚠️ GPHDT解析错误: {e}")
        return None


# =============================================================================
# 坐标转换函数
# =============================================================================


def convert_to_local_coordinates(lat, lon, alt):
    """WGS84经纬度 → UTM → 局部平面坐标"""
    global origin_easting, origin_northing, origin_altitude, origin_set

    utm_coords = utm.from_latlon(lat, lon)
    easting = utm_coords[0]
    northing = utm_coords[1]

    if not origin_set:
        origin_easting = easting
        origin_northing = northing
        origin_altitude = alt
        origin_set = True
        print(f"\n📍 坐标原点已设置: Easting={origin_easting:.3f}m, "
              f"Northing={origin_northing:.3f}m, Alt={origin_altitude:.3f}m\n")

    x = easting - origin_easting
    y = northing - origin_northing
    z = alt - origin_altitude

    return x, y, z, easting, northing


# =============================================================================
# 显示输出函数
# =============================================================================


def print_header():
    """打印程序启动信息"""
    print("=" * 70)
    print("  RTK定位数据 MQTT 无线接收与解析程序")
    print("  移动站: WTRTK-980+4G评估板 (IMEI: {})".format(MOVING_STATION_IMEI))
    print("  MQTT服务器: {}:{}".format(MQTT_BROKER, MQTT_PORT))
    print("=" * 70)


def print_position_display(pos_data):
    """格式化显示定位信息"""
    lat = pos_data.get("latitude", 0)
    lon = pos_data.get("longitude", 0)
    alt = pos_data.get("altitude", 0)
    quality = pos_data.get("quality_desc", "N/A")
    sats = pos_data.get("satellites", 0)
    utc = pos_data.get("utc_time", "")

    # 定位状态颜色标记
    if pos_data.get("quality") == 4:
        status_icon = "🟢"  # RTK固定解
    elif pos_data.get("quality") == 5:
        status_icon = "🟡"  # RTK浮点解
    elif pos_data.get("quality") in [1, 2]:
        status_icon = "🟠"  # 单点/差分
    else:
        status_icon = "🔴"  # 无效

    print("-" * 70)
    print(f"  {status_icon} [{quality}]  卫星: {sats:>2}颗   UTC: {utc}")
    print(f"  纬度: {lat:.8f}°  经度: {lon:.8f}°  海拔: {alt:.3f}m")

    # 坐标转换
    if ENABLE_COORDINATE_CONVERSION and quality in ["RTK固定解", "RTK浮点解", "单点定位", "差分定位"]:
        try:
            x, y, z, easting, northing = convert_to_local_coordinates(lat, lon, alt)
            print(f"  UTM: E={easting:.3f}m  N={northing:.3f}m")
            if origin_set:
                print(f"  局部坐标: X={x:.3f}m  Y={y:.3f}m  Z={z:.3f}m")
        except Exception as e:
            pass  # 坐标转换失败时静默处理


def print_heading_display(hdg_data, source="GNHPR"):
    """格式化显示航向角信息"""
    heading = hdg_data.get("heading", 0)

    if source == "GNHPR":
        pitch = hdg_data.get("pitch", 0)
        status = hdg_data.get("status_desc", "N/A")
        sats = hdg_data.get("satellites", 0)
        baseline = hdg_data.get("baseline", 0)
        valid = hdg_data.get("valid", False)

        icon = "✅" if valid else "⚠️"
        print(f"  🧭 航向角: {heading:.2f}°  俯仰: {pitch:.2f}°  "
              f"状态: {icon}{status}  卫星: {sats}  基线: {baseline:.2f}m")
    else:
        print(f"  🧭 航向角(HDT): {heading:.2f}° (真北)")


def print_status_bar():
    """打印运行状态栏"""
    elapsed = time.time() - stats["start_time"]
    hours = int(elapsed // 3600)
    minutes = int((elapsed % 3600) // 60)
    seconds = int(elapsed % 60)

    print("-" * 70)
    print(f"  运行时间: {hours:02d}:{minutes:02d}:{seconds:02d}  |  "
          f"GGA: {stats['gga_count']}  |  HPR: {stats['hpr_count']}  |  "
          f"HDT: {stats['hdt_count']}  |  解析错误: {stats['parse_errors']}  |  "
          f"断连: {stats['connection_drops']}")
    print("=" * 70)


# =============================================================================
# 日志记录函数
# =============================================================================


def log_to_csv(pos_data, hdg_data=None):
    """将定位数据记录到CSV文件"""
    if not LOG_TO_FILE:
        return

    try:
        import os
        import csv

        file_exists = os.path.isfile(LOG_FILENAME)

        with open(LOG_FILENAME, "a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)

            if not file_exists:
                header = [
                    "本地时间", "UTC时间", "纬度", "经度", "海拔",
                    "U_Easting", "U_Northing", "局部X", "局部Y", "局部Z",
                    "定位质量", "卫星数",
                    "航向角", "俯仰角", "定向状态", "定向卫星数", "基线长度",
                ]
                writer.writerow(header)

            local_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            utc_time = pos_data.get("utc_time", "")

            # 计算局部坐标
            try:
                x, y, z, easting, northing = convert_to_local_coordinates(
                    pos_data.get("latitude", 0),
                    pos_data.get("longitude", 0),
                    pos_data.get("altitude", 0),
                )
            except Exception:
                x, y, z, easting, northing = 0, 0, 0, 0, 0

            row = [
                local_time, utc_time,
                f"{pos_data.get('latitude', 0):.8f}",
                f"{pos_data.get('longitude', 0):.8f}",
                f"{pos_data.get('altitude', 0):.3f}",
                f"{easting:.3f}", f"{northing:.3f}",
                f"{x:.3f}", f"{y:.3f}", f"{z:.3f}",
                pos_data.get("quality_desc", "N/A"),
                pos_data.get("satellites", 0),
            ]

            if hdg_data:
                row.extend([
                    f"{hdg_data.get('heading', 0):.2f}",
                    f"{hdg_data.get('pitch', 0):.2f}",
                    hdg_data.get("status_desc", "N/A"),
                    hdg_data.get("satellites", 0),
                    f"{hdg_data.get('baseline', 0):.2f}",
                ])
            else:
                row.extend(["", "", "", "", ""])

            writer.writerow(row)

    except Exception as e:
        if ENABLE_PRINT:
            print(f"  ⚠️ 日志记录失败: {e}")


# =============================================================================
# MQTT 回调函数
# =============================================================================


def on_connect(client, userdata, flags, reason_code, properties=None):
    """MQTT连接回调（paho-mqtt v2 API）"""
    global mqtt_connected

    # v2 API: reason_code 是 ReasonCode 对象，用 .value 获取整数值
    rc = reason_code.value if hasattr(reason_code, 'value') else reason_code

    rc_messages = {
        0: "连接成功",
        1: "连接失败 - 协议版本错误",
        2: "连接失败 - 客户端ID被拒绝",
        3: "连接失败 - 服务器不可用",
        4: "连接失败 - 用户名或密码错误",
        5: "连接失败 - 未授权",
    }

    try:
        msg = rc_messages.get(rc, str(reason_code))
    except Exception:
        msg = str(reason_code)

    mqtt_connected = (rc == 0)

    if rc == 0:
        print(f"\n✅ MQTT {msg}")
        # 订阅主题
        if SCAN_ALL_TOPICS:
            print("  订阅模式：通配符扫描 (监听所有消息)")
            client.subscribe("#")
        else:
            print("  订阅主题：")
            for topic in MQTT_TOPICS:
                client.subscribe(topic)
                print(f"    - {topic}")
    else:
        print(f"\n❌ MQTT {msg}")
        stats["connection_drops"] += 1


def on_disconnect(client, userdata, flags, reason_code=0, properties=None):
    """MQTT断连回调（paho-mqtt v2 API）"""
    global mqtt_connected
    mqtt_connected = False
    stats["connection_drops"] += 1

    rc = reason_code.value if hasattr(reason_code, 'value') else reason_code

    if rc != 0:
        print(f"\n⚠️ MQTT连接意外断开 (rc={rc})，将自动重连...")
    else:
        print(f"\n⚠️ MQTT连接已断开")


def on_message(client, userdata, msg):
    """MQTT消息接收回调 - 核心数据处理"""
    global last_message_time, message_count, latest_position, latest_heading

    with data_lock:
        try:
            payload = msg.payload.decode("utf-8", errors="ignore")
            last_message_time = time.time()
            message_count += 1

            # 跳过空消息
            if not payload or not payload.strip():
                return

            # 调试：打印原始消息
            if PRINT_RAW_NMEA:
                print(f"[RAW] Topic: {msg.topic}")
                print(f"[RAW] {payload[:200]}...")  # 截断长消息

            # 尝试按行分割（一条消息可能包含多个NMEA语句）
            lines = payload.strip().split("\n")

            position_updated = False
            heading_updated = False

            for line in lines:
                line = line.strip()
                if not line:
                    continue

                # ---- 处理 JSON 格式（部分设备会封装为JSON） ----
                if line.startswith("{"):
                    try:
                        data = json.loads(line)
                        # 如果JSON内嵌NMEA，提取之
                        nmea_field = data.get("nmea") or data.get("data") or data.get("payload") or ""
                        if nmea_field and nmea_field.startswith("$"):
                            line = nmea_field
                        else:
                            # JSON格式但不是NMEA，跳过
                            continue
                    except json.JSONDecodeError:
                        continue

                # 只处理以 $ 开头的NMEA语句
                if not line.startswith("$"):
                    continue

                # ---- 分类解析 ----
                if "$GNGGA" in line or "$GPGGA" in line or "$BDGGA" in line or "$GLGGA" in line:
                    result = parse_gga(line)
                    if result:
                        latest_position = result
                        stats["gga_count"] += 1
                        position_updated = True

                elif "$GNHPR" in line:
                    result = parse_hpr(line)
                    if result:
                        latest_heading = result
                        stats["hpr_count"] += 1
                        heading_updated = True
                        if not position_updated:
                            print_heading_display(result, "GNHPR")

                elif "$GPHDT" in line or "$GNHDT" in line:
                    result = parse_hdt(line)
                    if result:
                        latest_heading.update(result)
                        stats["hdt_count"] += 1
                        heading_updated = True
                        if not position_updated:
                            print_heading_display(result, "HDT")

            # ---- 输出显示 ----
            if position_updated:
                print_position_display(latest_position)
                # 记录到日志
                log_to_csv(latest_position, latest_heading)

        except Exception as e:
            stats["parse_errors"] += 1
            if ENABLE_PRINT:
                print(f"  ❌ 消息处理异常: {e}")


# =============================================================================
# 状态监控线程
# =============================================================================


def status_monitor():
    """定时打印连接状态和统计信息"""
    while True:
        time.sleep(30)  # 每30秒打印一次状态

        if mqtt_connected:
            elapsed = time.time() - last_message_time
            if last_message_time > 0 and elapsed > 60:
                print(f"\n⚠️ 警告: {elapsed:.0f}秒未收到新消息，检查移动站是否在正常工作")
            else:
                print_status_bar()


# =============================================================================
# 主程序入口
# =============================================================================


def main():
    """主函数"""
    print_header()

    # --- 检查依赖 ---
    try:
        import paho.mqtt.client
        import pynmea2
        import utm
    except ImportError as e:
        print(f"\n❌ 缺少依赖库: {e}")
        print("请运行: pip install paho-mqtt pynmea2 utm")
        sys.exit(1)

    # --- 创建MQTT客户端（paho-mqtt v2 API） ---
    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id=f"rtk_receiver_{MOVING_STATION_IMEI[-6:]}"
    )

    # 设置回调
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    # 设置认证（如果需要）
    if MQTT_USERNAME and MQTT_PASSWORD:
        client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)

    # 设置遗嘱消息
    client.will_set(
        f"device/{MOVING_STATION_IMEI}/status",
        payload="offline",
        qos=0,
        retain=False,
    )

    # 自动重连设置
    client.reconnect_delay_set(min_delay=1, max_delay=30)

    # --- 连接MQTT服务器 ---
    print(f"\n正在连接 MQTT 服务器 {MQTT_BROKER}:{MQTT_PORT} ...")
    print(f"移动站IMEI: {MOVING_STATION_IMEI}")
    if SCAN_ALL_TOPICS:
        print("⚠️  通配符扫描模式已启用，将接收所有主题的消息")

    try:
        client.connect(MQTT_BROKER, MQTT_PORT, MQTT_KEEPALIVE)
    except Exception as e:
        print(f"\n❌ 无法连接MQTT服务器: {e}")
        print("\n请检查：")
        print("  1. 网络连接是否正常（ping broker.emqx.io）")
        print("  2. 防火墙是否允许1883端口")
        print("  3. 移动站是否已配置MQTT上报（使用维特智能上位机）")
        sys.exit(1)

    # --- 启动状态监控线程 ---
    monitor_thread = threading.Thread(target=status_monitor, daemon=True)
    monitor_thread.start()

    # --- 启动MQTT消息循环 ---
    print("\n📡 开始监听定位数据... 按 Ctrl+C 退出\n")

    try:
        client.loop_forever()
    except KeyboardInterrupt:
        print("\n\n🛑 正在退出...")
        print(f"\n最终统计:")
        print(f"  运行时间: {time.time() - stats['start_time']:.0f}秒")
        print(f"  GGA消息: {stats['gga_count']} 条")
        print(f"  HPR消息: {stats['hpr_count']} 条")
        print(f"  HDT消息: {stats['hdt_count']} 条")
        print(f"  解析错误: {stats['parse_errors']} 次")
        print(f"  连接中断: {stats['connection_drops']} 次")
        client.disconnect()
        client.loop_stop()
        sys.exit(0)


if __name__ == "__main__":
    main()
