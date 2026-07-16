#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RTK——车  —  RTK定位导航与循迹控制一体化程序  v1.0
====================================================
综合：MQTT无线接收 + NMEA解析 + 坐标转换 + 轨迹加载 + RTK引导循迹 + 串口速度指令

数据链路：
  室外: RTK移动站(982) ──4G──→ MQTT Broker (broker.emqx.io:1883)
  室内: 本程序订阅MQTT → 解析定位+航向 → 循迹控制 → COM6 → STM32小车

参考原型（不修改）：
  - RTK定位数据MQTT无线接收器.py   (MQTT接收 + NMEA解析 + 坐标转换)
  - RTK定位数据解析器.py            (轨迹加载 + 循迹控制 + 串口发送)
  - RTK航向角获取.py                (GNHPR解析 + 航向融合)

使用方法：
  python RTK——车.py

作者：AI助手
日期：2026-06-21
"""

import sys
import os

# 将项目根目录加入 sys.path，以便导入 debug_logger
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from debug_logger import start
start()  # 所有 print 输出自动记录到 ./debug_logs/app.log

import paho.mqtt.client as mqtt
import pynmea2
import utm
import serial
import time
import csv
import threading
import math
import json
from collections import deque
from datetime import datetime

# --- 航向对齐 ---
ALIGN_HEADING = True              # ★ 车头方向→图上正前(Y+): 前进=图上↑, 右转=图上→
HEADING_OFFSET_DEG = 0.0          # RTK天线与车头同向, 无需偏移

# =============================================================================
# 用户配置区域
# =============================================================================

# --- MQTT 服务器配置 ---
MQTT_BROKER = "broker.emqx.io"
MQTT_PORT = 1883
MQTT_USERNAME = None
MQTT_PASSWORD = None
MQTT_KEEPALIVE = 60
MOVING_STATION_IMEI = "864865086384832"

# MQTT 订阅主题（程序依次尝试）
MQTT_TOPICS = [
    f"/device/{MOVING_STATION_IMEI}/upload",
    f"device/{MOVING_STATION_IMEI}/upload",
    f"/wit/rtk/{MOVING_STATION_IMEI}",
    f"wit/rtk/{MOVING_STATION_IMEI}",
]

# --- 小车串口配置 ---
ROBOT_PORT = "COM6"
ROBOT_BAUDRATE = 115200

# --- 轨迹文件配置 ---
TRAJECTORY_FILE = "trajectories/小车轨迹.csv"
CSV_COLUMN_MAPPING = {
    "x": ["X", "x", "Easting", "easting"],
    "y": ["Y", "y", "Northing", "northing"],
    "z": ["Z", "z", "Altitude", "altitude", "height"],
}

# --- 循迹控制参数 ---
TRAJECTORY_SPEED = 1.0               # 期望前进速度 (m/s)
TRAJECTORY_ARRIVAL_THRESHOLD = 0.3   # 到达目标路点的距离阈值 (m)
HEADING_KP = 5.0                     # 航向修正比例增益 (rad/s per rad)
USE_HEADING_ASSIST = True            # 是否使用航向角辅助转向
CONTROL_INTERVAL = 0.1               # 控制周期 (秒)

# --- 转弯自适应参数 ---
MIN_TURN_SPEED = 0.15              # 急转弯时最低速度 (m/s)
HEADING_DEADZONE_DEG = 3.0         # 航向死区 (度), |偏差|<此值不输出wz
WZ_MAX = 2.5                       # 最大角速度限制 (rad/s)
SPEED_RAMP_RATE = 1.5              # 速度渐变率 (m/s², 越大加减速越快)
LOOKAHEAD_COUNT = 3                # 前瞻路点数 (提前预判前方转弯)
CROSS_TRACK_KP = 0.3               # 横向偏差修正增益 (rad/s per m)

# --- 输出配置 ---
ENABLE_PRINT = True
LOG_TO_CSV = True
LOG_FILENAME = "rtk_car_log.csv"

# --- 实时轨迹可视化 ---
PLOT_ENABLE = True                # 是否弹出matplotlib实时轨迹图层
PLOT_UPDATE_INTERVAL = 0.1         # 绘图刷新间隔 (秒), 10Hz刷新

# =============================================================================
# 全局状态 (线程安全)
# =============================================================================

data_lock = threading.Lock()

# MQTT 连接状态
mqtt_connected = False
last_message_time = 0.0

# 最新定位数据
latest_position = {
    "latitude": 0.0, "longitude": 0.0, "altitude": 0.0,
    "quality": 0, "quality_desc": "未知", "satellites": 0,
    "utc_time": "",
}

# 最新航向数据 (GNHPR)
latest_heading = {
    "heading": 0.0, "pitch": 0.0, "roll": 0.0,
    "status": 0, "status_desc": "未知",
    "satellites": 0, "baseline": 0.0,
    "valid": False,
}

# 最新 HDT 航向
latest_hdt_heading = 0.0
hdt_received = False  # HDT 是否已收到过 (0.0 也是有效航向)

# 坐标转换
origin_easting = None
origin_northing = None
origin_altitude = None
origin_set = False

# GPS 局部坐标
current_position_x = 0.0
current_position_y = 0.0
position_valid = False

# 轨迹循迹: GPS起点 (自动启动时记录, 用于与相对化轨迹比对)
gps_start_x = 0.0
gps_start_y = 0.0
gps_start_set = False

# 速度渐变 (平滑加减速, 防止突变)
smooth_vx = 0.0                    # 当前平滑输出速度 (m/s)
smooth_wz = 0.0                    # 当前平滑输出角速度 (rad/s)

# 航向角
current_heading_deg = 0.0
heading_valid = False

# 航向对齐: 将RTK初始航向作为程序"正前"(0°)
heading_offset_deg = 0.0
heading_offset_set = False

# 轨迹
trajectory_queue = deque()  # 元素: (x, y, z)

# 循迹状态
trajectory_mode = False
trajectory_auto_started = False
current_target_index = 0
last_control_time = 0.0

# 统计
stats = {"gga": 0, "hpr": 0, "hdt": 0, "parse_err": 0, "conn_drop": 0}

# 串口
robot_ser = None

# 实时绘图 (matplotlib)
plot_fig = None                    # matplotlib Figure 对象
plot_ax = None                     # Axes 对象
plot_enabled = False               # True=绘图已成功初始化
plot_trajectory_line = None        # 轨迹线 Line2D
plot_vehicle_marker = None         # 车位置 scatter
plot_target_marker = None          # 目标路点 scatter
plot_traveled_line = None          # 已行驶轨迹 Line2D
plot_heading_arrow = None          # 航向箭头 FancyArrow
plot_last_update = 0.0             # 上次绘图刷新时间

# =============================================================================
# NMEA 解析函数 (参考 RTK定位数据MQTT无线接收器.py)
# =============================================================================

def parse_gga(line):
    """解析 GGA 语句 → 定位数据字典"""
    try:
        msg = pynmea2.parse(line)
        if not isinstance(msg, pynmea2.types.talker.GGA):
            return None

        quality_desc = {0: "无效", 1: "单点", 2: "差分", 4: "RTK固定", 5: "RTK浮点"}
        quality = msg.gps_qual
        return {
            "latitude": msg.latitude,
            "longitude": msg.longitude,
            "altitude": msg.altitude,
            "quality": quality,
            "quality_desc": quality_desc.get(quality, f"未知({quality})"),
            "satellites": msg.num_sats if hasattr(msg, "num_sats") else 0,
            "utc_time": str(msg.timestamp) if hasattr(msg, "timestamp") else "",
        }
    except Exception:
        return None


def parse_gnhpr(line):
    """
    解析 GNHPR 语句 (维特私有, 双天线定向)
    示例: $GNHPR,081212.00,341.48,-00.64,000.00,4,46,0.00,0999*4F
    字段: 时间, 航向角°, 俯仰角°, 横滚角°, 定向状态, 卫星数, 基线m, 保留
    """
    if not line.startswith("$GNHPR"):
        return None
    parts = line.split(",")
    if len(parts) < 8:
        return None
    try:
        status_desc = {0: "无效", 1: "单点", 2: "差分", 4: "RTK固定", 5: "RTK浮点"}
        status = int(parts[5]) if parts[5] else 0
        return {
            "heading": float(parts[2]) if parts[2] else 0.0,
            "pitch": float(parts[3]) if parts[3] else 0.0,
            "roll": float(parts[4]) if parts[4] else 0.0,
            "status": status,
            "status_desc": status_desc.get(status, f"未知({status})"),
            "satellites": int(parts[6]) if parts[6] else 0,
            "baseline": float(parts[7]) if parts[7] else 0.0,
            "valid": (status == 4),
        }
    except (ValueError, IndexError):
        return None


def parse_gphdt(line):
    """
    解析 GPHDT 语句 (标准 NMEA 真北航向)
    示例: $GPHDT,341.48,T*XX
    """
    if not line.startswith("$GPHDT"):
        return None
    parts = line.split(",")
    if len(parts) < 3:
        return None
    try:
        return float(parts[1]) if parts[1] else 0.0
    except ValueError:
        return None


# =============================================================================
# 坐标转换 (参考 RTK定位数据MQTT无线接收器.py)
# =============================================================================

def convert_to_local(lat, lon, alt):
    """WGS84经纬度 → UTM → 局部平面坐标 (米, 相对于原点)"""
    global origin_easting, origin_northing, origin_altitude, origin_set
    global current_position_x, current_position_y, position_valid

    utm_coords = utm.from_latlon(lat, lon)
    easting = utm_coords[0]
    northing = utm_coords[1]

    if not origin_set:
        origin_easting = easting
        origin_northing = northing
        origin_altitude = alt
        origin_set = True
        print(f"\n  坐标原点: E={origin_easting:.1f}  N={origin_northing:.1f}  Alt={origin_altitude:.1f}")

    x = easting - origin_easting
    y = northing - origin_northing
    z = alt - origin_altitude

    current_position_x = x
    current_position_y = y
    position_valid = True

    return x, y, z


# =============================================================================
# 轨迹加载 (参考 RTK定位数据解析器.py)
# =============================================================================

def load_trajectory(filepath):
    """加载 CSV 轨迹文件 (自动归一化为相对坐标系, 消除CRS依赖)"""
    global trajectory_queue

    try:
        with open(filepath, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            headers = reader.fieldnames
            if not headers:
                print("[错误] CSV 无表头")
                return False

            # 识别列名
            x_col = y_col = z_col = None
            for col in headers:
                cl = col.lower().strip()
                if not x_col:
                    for p in CSV_COLUMN_MAPPING["x"]:
                        if p.lower() in cl:
                            x_col = col; break
                if not y_col:
                    for p in CSV_COLUMN_MAPPING["y"]:
                        if p.lower() in cl:
                            y_col = col; break
                if not z_col:
                    for p in CSV_COLUMN_MAPPING["z"]:
                        if p.lower() in cl:
                            z_col = col; break

            if not x_col or not y_col:
                print(f"[错误] 无法识别 X/Y 列: {headers}")
                return False

            trajectory_queue.clear()
            count = 0
            for row in reader:
                try:
                    x = float(row[x_col])
                    y = float(row[y_col])
                    z = float(row[z_col]) if z_col and row.get(z_col) else 0.0
                    trajectory_queue.append((x, y, z))
                    count += 1
                except (ValueError, KeyError):
                    continue

            if count == 0:
                print("[错误] 无有效轨迹点")
                return False

            print(f"  轨迹加载: {count} 个路点")
            # ★ 归一化: 所有路点减去首点 → 变为相对偏移 (消除CRS依赖)
            pts = list(trajectory_queue)
            ox, oy, _ = pts[0]
            trajectory_queue.clear()
            for i, (x, y, z) in enumerate(pts):
                trajectory_queue.append((x - ox, y - oy, z))
            # 预览 (显示相对值)
            dl = list(trajectory_queue)
            for i in range(min(3, len(dl))):
                print(f"    点{i}: ({dl[i][0]:.1f}, {dl[i][1]:.1f})")
            if len(dl) > 3:
                print(f"    ...")
                for i in range(len(dl) - 2, len(dl)):
                    print(f"    点{i}: ({dl[i][0]:.1f}, {dl[i][1]:.1f})")
            return True

    except Exception as e:
        print(f"[错误] 加载轨迹失败: {e}")
        return False


# =============================================================================
# 控制算法
# =============================================================================

def get_target_bearing(pos_x, pos_y, tgt_x, tgt_y):
    """
    计算从当前位置指向目标的方向角
    返回: 弧度, 0=真北, pi/2=正东
    注意: X=东向, Y=北向, 因此 bearing = atan2(dx, dy)
    """
    dx = tgt_x - pos_x
    dy = tgt_y - pos_y
    return math.atan2(dx, dy)


def compute_wz(heading_deg, target_bearing_rad):
    """
    航向偏差 → 角速度指令 (含死区和限幅)
    heading_deg: 当前航向角 (度, 0=真北, 顺时针)
    target_bearing_rad: 目标方向 (弧度, 0=真北)
    返回: wz (rad/s, 正值 → STM32 rpm_l<rpm_r → 左轮慢右轮快 → 车左转)
    """
    heading_rad = math.radians(heading_deg)
    error = target_bearing_rad - heading_rad
    # Wrap to [-pi, pi]
    while error > math.pi:
        error -= 2.0 * math.pi
    while error < -math.pi:
        error += 2.0 * math.pi
    # 死区检查
    if abs(error) < math.radians(HEADING_DEADZONE_DEG):
        return 0.0
    wz = -HEADING_KP * error   # 目标在右(正error) → 负wz → 右转
    # 限幅
    wz = max(-WZ_MAX, min(WZ_MAX, wz))
    return wz


def rotate_point(x, y, angle_deg):
    """旋转坐标点 (CCW, 使车的"正前"与图上"正Y"对齐).
    
    车初始航向 angle_deg → 旋转后该方向指向图上方(Y+).
    对于 GPS 坐标和轨迹点, 用同一旋转保持相对关系不变.
    
    angle_deg: 旋转角 (度)
    返回: (x', y')
    """
    rad = math.radians(angle_deg)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    # CCW旋转矩阵: [ cos  -sin ]
    #               [ sin   cos ]
    xr = x * cos_a - y * sin_a
    yr = x * sin_a + y * cos_a
    return xr, yr


def compute_turn_factor(heading_error_deg):
    """
    根据航向偏差计算转弯速度系数 (0~1)
    heading_error_deg: 航向偏差的绝对值 (度)
    返回: 速度倍率, 1.0=全速直行, MIN_TURN_SPEED/TRAJECTORY_SPEED=急转弯
    """
    if abs(heading_error_deg) <= HEADING_DEADZONE_DEG:
        return 1.0
    # cos映射: 偏差0°→1.0, 偏差90°→0.0
    factor = math.cos(math.radians(min(abs(heading_error_deg), 90.0)))
    # 不低于最小转弯速度比例
    min_factor = MIN_TURN_SPEED / max(TRAJECTORY_SPEED, 0.01)
    return max(min_factor, factor)


def compute_lookahead_turn_angle(current_idx, target_bearing_rad):
    """
    前瞻预判: 检查前方LOOKAHEAD_COUNT个路点的最大转弯角度
    用于提前减速
    返回: 前方最大航向变化 (度), 0=前方为直路
    """
    if current_idx + 1 >= len(trajectory_queue):
        return 0.0
    max_turn = 0.0
    prev_bearing = target_bearing_rad
    pts = list(trajectory_queue)
    for i in range(current_idx + 1, min(current_idx + LOOKAHEAD_COUNT + 1, len(pts))):
        dx = pts[i][0] - pts[i - 1][0]
        dy = pts[i][1] - pts[i - 1][1]
        if abs(dx) < 0.001 and abs(dy) < 0.001:
            continue
        brg = math.atan2(dx, dy)
        delta = abs(brg - prev_bearing)
        while delta > math.pi:
            delta -= 2.0 * math.pi
        while delta < -math.pi:
            delta += 2.0 * math.pi
        max_turn = max(max_turn, abs(math.degrees(delta)))
        prev_bearing = brg
    return max_turn


def ramp_value(current, target, max_rate, dt):
    """
    平滑渐变: 以最大变化率 max_rate 将 current 趋向 target
    """
    if dt <= 0:
        return target
    max_change = max_rate * dt
    diff = target - current
    if abs(diff) <= max_change:
        return target
    return current + max_change * (1.0 if diff > 0 else -1.0)


# =============================================================================
# 路点追踪 — 智能搜索 + 横向偏差校正
# =============================================================================

def find_nearest_unpassed_waypoint(pos_x, pos_y, start_idx, max_search=10):
    """
    从 start_idx 往后搜索，找到汽车前方最近的路点。
    自动跳过已通过的路点（用点积判断）。
    
    返回: (target_index, segment_start_x, segment_start_y) 或 (start_idx, 上一个路点坐标)
    如果搜索范围内无有效路点，返回 (start_idx, 不变)
    """
    pts = list(trajectory_queue)
    if start_idx >= len(pts):
        return start_idx, pos_x, pos_y  # 已到达终点
    
    # 从当前索引往后搜索，跳过已通过的点
    for i in range(start_idx, min(start_idx + max_search, len(pts))):
        wx, wy = pts[i][0], pts[i][1]
        dx = wx - pos_x
        dy = wy - pos_y
        dist = math.hypot(dx, dy)
        
        # 如果已经非常接近这个路点（到达阈值内），继续找下一个
        if dist < TRAJECTORY_ARRIVAL_THRESHOLD:
            continue
        
        # 如果这个路点在车的前方（或距离较近），选它
        if i > start_idx:
            # 检查车是否已经越过这个路点
            prev = pts[i - 1]
            seg_dx = wx - prev[0]
            seg_dy = wy - prev[1]
            # 点积 = (车-前点) · (当前-前点), 负 = 未到, 正 = 已超过
            proj = (pos_x - prev[0]) * seg_dx + (pos_y - prev[1]) * seg_dy
            if proj < 0:
                # 车还没有到达前一点的投影位置 → 当前路点可能有点远
                # 检查距离：如果车到当前路点 > 车到前一点*2，用前一点
                prev_dist = math.hypot(pos_x - prev[0], pos_y - prev[1])
                if dist > prev_dist * 1.5:
                    return i - 1, prev[0], prev[1]
        
        return i, pts[max(0, i - 1)][0], pts[max(0, i - 1)][1]
    
    # 搜索范围内全已通过 → 跳到最后一个搜索点
    last = min(start_idx + max_search - 1, len(pts) - 1)
    return last, pts[last][0], pts[last][1]


def compute_cross_track(pos_x, pos_y, ax, ay, bx, by):
    """
    计算车(p)到线段 A→B 的正交横向偏差（带符号）。
    
    返回: (cross_track_m, nearest_x, nearest_y)
      cross_track > 0: 车在线段右侧
      cross_track < 0: 车在线段左侧
    """
    seg_dx = bx - ax
    seg_dy = by - ay
    seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy
    
    if seg_len2 < 0.0001:
        # 重合点 → 直接用距离
        return math.hypot(pos_x - ax, pos_y - ay), ax, ay
    
    # 投影参数 t, 钳位到 [0,1]
    t = ((pos_x - ax) * seg_dx + (pos_y - ay) * seg_dy) / seg_len2
    t = max(0.0, min(1.0, t))
    
    nearest_x = ax + t * seg_dx
    nearest_y = ay + t * seg_dy
    
    # 横向偏差 = p到最近点的带符号距离
    # 符号: 在线段右侧为正 (seg方向右转90° = (dy, -dx))
    dx_to = pos_x - nearest_x
    dy_to = pos_y - nearest_y
    # 右法向量点积: (dx_to, dy_to) · (dy, -dx) / |seg|
    seg_len = math.sqrt(seg_len2)
    if seg_len < 0.001:
        return math.hypot(dx_to, dy_to), nearest_x, nearest_y
    signed = (dx_to * seg_dy - dy_to * seg_dx) / seg_len
    
    return signed, nearest_x, nearest_y


def is_waypoint_passed(pos_x, pos_y, prev_x, prev_y, next_x, next_y):
    """
    判断车是否已经越过"前一路点"。
    原理: 投影到线段上前一点的方向上，如果投影 < 0 表示车在前一点的后面（未到），
           投影 > 线段长度 表示已超过后一点。
    
    返回: (passed, projection_t)
      passed=True: 车已经越过前一点
      t: 投影比例 (0~1=在线段内)
    """
    seg_dx = next_x - prev_x
    seg_dy = next_y - prev_y
    seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy
    
    if seg_len2 < 0.0001:
        return False, 0.0
    
    t = ((pos_x - prev_x) * seg_dx + (pos_y - prev_y) * seg_dy) / seg_len2
    return t > 1.0, t


# =============================================================================
# 串口发送 (参考 RTK定位数据解析器.py + 小车测试控制工具.py)
# =============================================================================

def init_robot_serial():
    """打开小车串口"""
    global robot_ser
    try:
        robot_ser = serial.Serial(ROBOT_PORT, ROBOT_BAUDRATE, timeout=0.1, write_timeout=1.0)
        time.sleep(0.3)
        print(f"  小车串口: {ROBOT_PORT} {ROBOT_BAUDRATE}bps ✓")
        return True
    except serial.SerialException as e:
        print(f"  小车串口失败: {e}")
        print(f"  (将仅显示速度指令, 不实际发送)")
        robot_ser = None
        return False


def send_speed(vx, wz):
    """
    发送速度指令: X=vx!\r\nZ=wz!\r\n (合并单次写入, 消除指令间延迟)
    返回: True=发送成功, False=仅显示
    """
    global robot_ser

    # ★ 合并为单次写入: X= + Z= 同时到达STM32, 避免X=先执行而Z=未到
    cmd = f"X={vx:.3f}!\r\nZ={wz:.3f}!\r\n"

    if robot_ser and robot_ser.is_open:
        try:
            robot_ser.write(cmd.encode("ascii"))
            return True
        except Exception:
            return False
    return False


# =============================================================================
# MQTT 回调 (参考 RTK定位数据MQTT无线接收器.py)
# =============================================================================

def on_connect(client, userdata, flags, reason_code, properties=None):
    global mqtt_connected
    rc = reason_code.value if hasattr(reason_code, "value") else reason_code
    mqtt_connected = (rc == 0)
    if rc == 0:
        print(f"  MQTT 已连接")
        for topic in MQTT_TOPICS:
            client.subscribe(topic)
            print(f"    订阅: {topic}")
    else:
        print(f"  MQTT 连接失败 (rc={rc})")
        stats["conn_drop"] += 1


def on_disconnect(client, userdata, flags, reason_code=0, properties=None):
    global mqtt_connected
    mqtt_connected = False
    stats["conn_drop"] += 1
    print(f"  MQTT 断开, 自动重连中...")


def on_message(client, userdata, msg):
    """MQTT消息接收 — 解析 NMEA 更新全局状态"""
    global last_message_time, latest_position, latest_heading, latest_hdt_heading, hdt_received
    global current_heading_deg, heading_valid
    global gps_start_set

    with data_lock:
        try:
            payload = msg.payload.decode("utf-8", errors="ignore")
            last_message_time = time.time()

            if not payload or not payload.strip():
                return

            lines = payload.strip().split("\n")

            for line in lines:
                line = line.strip()
                if not line:
                    continue

                # JSON 封装 → 提取 NMEA
                if line.startswith("{"):
                    try:
                        data = json.loads(line)
                        nmea = data.get("nmea") or data.get("data") or data.get("payload") or ""
                        if nmea and nmea.startswith("$"):
                            line = nmea
                        else:
                            continue
                    except Exception:
                        continue

                if not line.startswith("$"):
                    continue

                # --- GGA 定位 ---
                if "$GNGGA" in line or "$GPGGA" in line or "$BDGGA" in line or "$GLGGA" in line:
                    result = parse_gga(line)
                    if result:
                        latest_position = result
                        stats["gga"] += 1
                        # 坐标转换
                        if result["quality"] in [1, 2, 4, 5]:
                            convert_to_local(
                                result["latitude"],
                                result["longitude"],
                                result["altitude"],
                            )

                # --- GNHPR 双天线航向 ---
                elif "$GNHPR" in line:
                    result = parse_gnhpr(line)
                    if result:
                        latest_heading = result
                        stats["hpr"] += 1
                        if result["valid"]:
                            current_heading_deg = result["heading"]
                            heading_valid = True

                # --- GPHDT 真北航向 (备用) ---
                elif "$GPHDT" in line or "$GNHDT" in line:
                    h = parse_gphdt(line)
                    if h is not None:
                        latest_hdt_heading = h
                        hdt_received = True
                        stats["hdt"] += 1
                        if not heading_valid:
                            current_heading_deg = h
                            heading_valid = True

        except Exception as e:
            stats["parse_err"] += 1
            if ENABLE_PRINT:
                print(f"  [解析异常] {e}")


# =============================================================================
# 实时轨迹可视化 (matplotlib)
# =============================================================================

def init_live_plot():
    """Init matplotlib live trajectory overlay — all English labels to avoid
       CJK font warnings that spam stderr (60+ lines per frame)."""
    global plot_fig, plot_ax, plot_enabled
    global plot_trajectory_line, plot_vehicle_marker, plot_target_marker
    global plot_traveled_line, plot_heading_arrow

    if not PLOT_ENABLE:
        return

    try:
        import matplotlib
        matplotlib.use('TkAgg')
        import matplotlib.pyplot as plt
        # suppress CJK font warnings — we use ASCII labels only
        import warnings
        warnings.filterwarnings('ignore', category=UserWarning, module='matplotlib')
    except ImportError:
        print("  [plot] matplotlib not installed, skip live map")
        plot_enabled = False
        return

    plt.ion()
    plot_fig, plot_ax = plt.subplots(figsize=(10, 8))
    plot_ax.set_aspect('equal')
    plot_ax.set_xlabel("X East (m)")
    plot_ax.set_ylabel("Y North (m)")
    plot_ax.set_title("RTK Path Tracking — Live Position")
    plot_ax.grid(True, alpha=0.3)

    # planned trajectory (blue line)
    pts = list(trajectory_queue)
    if pts:
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        (plot_trajectory_line,) = plot_ax.plot(xs, ys, 'b-', linewidth=1.5,
                                                alpha=0.6, label='Path')
        plot_ax.scatter(xs[0], ys[0], c='green', marker='o', s=80, zorder=5,
                        label='Start')
        plot_ax.scatter(xs[-1], ys[-1], c='red', marker='x', s=80, zorder=5,
                        label='End')
        margin = max(5.0, (max(xs) - min(xs)) * 0.15, (max(ys) - min(ys)) * 0.15)
        plot_ax.set_xlim(min(xs) - margin, max(xs) + margin)
        plot_ax.set_ylim(min(ys) - margin, max(ys) + margin)

    # vehicle position (big red dot, top zorder)
    (plot_vehicle_marker,) = plot_ax.plot([], [], 'ro', markersize=12,
                                           zorder=10, label='Vehicle')

    # target waypoint (gold star)
    (plot_target_marker,) = plot_ax.plot([], [], 'y*', markersize=15,
                                          zorder=9, label='Target')

    # traveled path (thick green line)
    (plot_traveled_line,) = plot_ax.plot([], [], 'g-', linewidth=2.5,
                                          alpha=0.8, label='Traveled')

    # heading arrow — use quiver (update-in-place, no create/destroy per frame)
    plot_heading_arrow = plot_ax.quiver([], [], [], [],
                                         angles='xy', scale_units='xy',
                                         scale=1, color='orange',
                                         width=0.004, headwidth=6,
                                         headlength=8, zorder=11,
                                         label='Heading')

    plot_ax.legend(loc='upper right', fontsize=8)
    plot_fig.canvas.manager.set_window_title('RTK Path Tracking')
    plot_fig.canvas.draw_idle()
    plot_fig.canvas.flush_events()

    plot_enabled = True
    print("  [plot] live map ready")


traveled_xs = []
traveled_ys = []


def update_live_plot(pos_x, pos_y, heading_deg, tgt_x, tgt_y, tgt_idx):
    """Update live plot (called every 0.5s).
       Uses draw_idle + flush_events for minimal overhead — no plt.pause()."""
    global plot_fig, plot_ax, plot_enabled
    global plot_vehicle_marker, plot_target_marker
    global plot_traveled_line, plot_heading_arrow
    global traveled_xs, traveled_ys

    if not plot_enabled or plot_fig is None:
        return

    try:
        # vehicle position
        plot_vehicle_marker.set_xdata([pos_x])
        plot_vehicle_marker.set_ydata([pos_y])

        # target waypoint
        plot_target_marker.set_xdata([tgt_x])
        plot_target_marker.set_ydata([tgt_y])

        # traveled path
        traveled_xs.append(pos_x)
        traveled_ys.append(pos_y)
        if len(traveled_xs) > 500:
            traveled_xs = traveled_xs[-300:]
            traveled_ys = traveled_ys[-300:]
        plot_traveled_line.set_xdata(traveled_xs)
        plot_traveled_line.set_ydata(traveled_ys)

        # heading arrow — update quiver U,V vectors (reuse object, no delete)
        xlim = plot_ax.get_xlim()
        ylim = plot_ax.get_ylim()
        arrow_len = max(xlim[1] - xlim[0], ylim[1] - ylim[0]) * 0.035
        hdg_rad = math.radians(90.0 - heading_deg)
        plot_heading_arrow.set_offsets([[pos_x, pos_y]])
        plot_heading_arrow.set_UVC(
            arrow_len * math.cos(hdg_rad),
            arrow_len * math.sin(hdg_rad)
        )

        # title — ASCII only, no CJK
        plot_ax.set_title(
            f"RTK Path Tracking — WP {tgt_idx+1}/{len(trajectory_queue)}  "
            f"Pos({pos_x:.1f}, {pos_y:.1f})m"
        )

        # low-overhead refresh (no plt.pause)
        plot_fig.canvas.draw_idle()
        plot_fig.canvas.flush_events()

    except Exception:
        pass


# =============================================================================
# 主循环
# =============================================================================

def main():
    global trajectory_mode, trajectory_auto_started, current_target_index
    global last_control_time, gps_start_x, gps_start_y, gps_start_set
    global mqtt_connected
    global smooth_vx, smooth_wz
    global plot_enabled, plot_fig
    global heading_offset_deg, heading_offset_set

    print("=" * 60)
    print("  RTK——车  v1.0  —  RTK定位导航与循迹控制")
    print("=" * 60)
    print(f"  MQTT: {MQTT_BROKER}:{MQTT_PORT}")
    print(f"  移动站 IMEI: {MOVING_STATION_IMEI}")
    print(f"  小车串口: {ROBOT_PORT} {ROBOT_BAUDRATE}bps")
    print(f"  期望速度: {TRAJECTORY_SPEED} m/s")
    print(f"  航向辅助: {'启用 Kp=' + str(HEADING_KP) if USE_HEADING_ASSIST else '禁用'}")
    print(f"  控制周期: {CONTROL_INTERVAL}s")
    print("=" * 60)

    # --- Step 1: 检查依赖 ---
    for lib_name in ["paho.mqtt.client", "pynmea2", "utm", "serial"]:
        try:
            __import__(lib_name)
        except ImportError:
            print(f"\n[错误] 缺少 {lib_name}")
            print("安装: pip install paho-mqtt pynmea2 utm pyserial")
            return

    # --- Step 2: 初始化小车串口 ---
    init_robot_serial()

    # --- Step 3: 加载轨迹 ---
    traj_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), TRAJECTORY_FILE)
    traj_path = os.path.normpath(traj_path)
    print(f"\n加载轨迹: {traj_path}")
    if not os.path.exists(traj_path):
        print(f"  [错误] 轨迹文件不存在: {traj_path}")
        return
    if not load_trajectory(traj_path):
        print("  [错误] 轨迹加载失败")
        return

    # --- Step 3b: 启动实时轨迹图层 ---
    init_live_plot()

    # --- Step 4: 创建 MQTT 客户端并连接 ---
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                         client_id=f"rtk_car_{MOVING_STATION_IMEI[-6:]}")
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    if MQTT_USERNAME and MQTT_PASSWORD:
        client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)
    client.reconnect_delay_set(min_delay=1, max_delay=30)

    print(f"\n连接 MQTT: {MQTT_BROKER}:{MQTT_PORT} ...")
    try:
        client.connect(MQTT_BROKER, MQTT_PORT, MQTT_KEEPALIVE)
    except Exception as e:
        print(f"  [错误] MQTT 连接失败: {e}")
        return

    # loop_start() = 后台线程处理 MQTT, 主线程跑控制循环
    client.loop_start()

    # --- Step 5: 启动日志 ---
    log_file = None
    log_writer = None
    if LOG_TO_CSV:
        try:
            log_exists = os.path.isfile(LOG_FILENAME)
            log_file = open(LOG_FILENAME, "a", newline="", encoding="utf-8")
            log_writer = csv.writer(log_file)
            if not log_exists:
                log_writer.writerow([
                    "时间", "UTC", "Lat", "Lon", "Alt",
                    "局部X", "局部Y", "对齐X", "对齐Y",
                    "定位质量", "卫星数",
                    "航向°", "定向状态", "目标路点", "vx", "wz",
                ])
        except Exception as e:
            print(f"  日志创建失败: {e}")
            log_writer = None

    # --- Step 6: 等待首次有效数据 ---
    print("\n等待 RTK 数据...")
    wait_start = time.time()
    while not origin_set:
        time.sleep(0.1)
        if time.time() - wait_start > 120:
            print("  超时: 2分钟内未收到 RTK 数据")
            print("  请检查: 移动站是否上电 / 4G是否正常 / MQTT上报是否已配置")
            break

    if not origin_set:
        client.loop_stop()
        if log_file:
            log_file.close()
        return

    print("\n  RTK 定位已就绪，等待航向...")

    # --- Step 7: 主控制循环 ---
    print("\n" + "=" * 60)
    print("  进入主循环 — 获得 RTK 固定解后自动启动循迹")
    print("  按 Ctrl+C 退出")
    print("=" * 60 + "\n")

    last_status_time = time.time()
    last_control_time = time.time()

    try:
        while True:
            now = time.time()

            # ---- 定期状态打印 (每10秒) ----
            if now - last_status_time >= 10.0:
                last_status_time = now
                with data_lock:
                    q = latest_position["quality"]
                    qd = latest_position["quality_desc"]
                    sats = latest_position["satellites"]
                    hdg = current_heading_deg
                    hv = heading_valid
                    hsrc = "GNHPR" if latest_heading["valid"] else ("HDT" if hdt_received else "无")
                    tm = "循迹" if trajectory_mode else "待命"
                print(f"[状态] {tm} | 定位:{qd}(Q={q}) 卫星:{sats} | "
                      f"航向:{hdg:.1f}° {'✓' if hv else '✗'}({hsrc}) | "
                      f"MQTT:{'✓' if mqtt_connected else '✗'}")

            # ---- 自动启动循迹 ----
            if (not trajectory_auto_started
                    and not trajectory_mode
                    and len(trajectory_queue) > 0
                    and origin_set
                    and position_valid
                    and heading_valid):        # ★ 必须航向就绪, 消除两次运行不一致
                print("\n" + "=" * 50)
                print("  自动启动循迹模式 (相对坐标系)")
                print("=" * 50)
                trajectory_mode = True
                trajectory_auto_started = True
                current_target_index = 0
                last_control_time = now
                # 记录GPS起点 (后续 pos = gps当前 - gps起点 与相对化轨迹比对)
                with data_lock:
                    gps_start_x = current_position_x
                    gps_start_y = current_position_y
                    start_hdg = current_heading_deg
                    start_hv = heading_valid
                gps_start_set = True
                print(f"  GPS起点: ({gps_start_x:.2f}, {gps_start_y:.2f})m (局部)")
                print(f"  首路点: ({trajectory_queue[0][0]:.1f}, {trajectory_queue[0][1]:.1f}) (相对, 即起点)")

                # ★ 航向对齐: 轨迹保持图纸原样, GPS位置旋转到轨迹坐标系
                # 世界坐标→轨迹帧: rotate_point(pos, +H) CCW = bearing -H
                # 车头世界航向 H → 轨迹帧航向 0° → eff_hdg = hdg - H
                if ALIGN_HEADING and start_hv:
                    corrected_start_hdg = (start_hdg + HEADING_OFFSET_DEG) % 360
                    heading_offset_deg = corrected_start_hdg
                    heading_offset_set = True
                    # ★ 不旋转轨迹 — 保持图纸原样
                    # ★ 不清空 traveled_xs/ys — 轨迹帧内旧点仍有效
                    print(f"  航向对齐: 车头世界航向 {corrected_start_hdg:.0f}° → 轨迹帧正前(0°)")

            # ---- 循迹控制 ----
            if trajectory_mode and now - last_control_time >= CONTROL_INTERVAL:
                dt_elapsed = now - last_control_time
                last_control_time = now

                if current_target_index >= len(trajectory_queue):
                    # 到达终点
                    print("\n  轨迹终点到达，停车")
                    send_speed(0.0, 0.0)
                    trajectory_mode = False
                elif position_valid and origin_set and gps_start_set:
                    # 获取当前位置 (相对GPS起点)
                    with data_lock:
                        pos_x = current_position_x - gps_start_x
                        pos_y = current_position_y - gps_start_y
                        hdg = current_heading_deg
                        hv = heading_valid

                    # GPS 位置旋转到轨迹坐标系 (轨迹保持图纸原样)
                    # 轨迹帧: 车初始航向 = Y+ (图上正前)
                    # 世界坐标→轨迹帧: CCW +H (bearing -H)
                    if heading_offset_set:
                        pos_x, pos_y = rotate_point(pos_x, pos_y, heading_offset_deg)
                        eff_hdg = hdg - heading_offset_deg  # 原始差值(可为负), compute_wz内部做wrap
                    else:
                        eff_hdg = hdg

                    # ★ 智能路点搜索: 找到前方最近的未通过路点, 自动跳过已越过的
                    new_idx, seg_start_x, seg_start_y = find_nearest_unpassed_waypoint(
                        pos_x, pos_y, current_target_index)

                    if new_idx != current_target_index:
                        skipped = new_idx - current_target_index
                        if skipped > 1:
                            print(f"  ⚡ 跳过 {skipped} 个路点 → 当前追踪 路点{new_idx}")
                        current_target_index = new_idx

                    # 当前目标路点
                    tgt_x, tgt_y, _ = trajectory_queue[current_target_index]
                    dx = tgt_x - pos_x
                    dy = tgt_y - pos_y
                    dist = math.hypot(dx, dy)

                    # ★ 横向偏差: 车到轨迹线段的垂直距离
                    cross_track, nearest_x, nearest_y = compute_cross_track(
                        pos_x, pos_y, seg_start_x, seg_start_y, tgt_x, tgt_y)

                    if dist < TRAJECTORY_ARRIVAL_THRESHOLD:
                        # 到达当前路点 → 下一路点
                        print(f"  ✓ 到达路点 {current_target_index} "
                              f"({tgt_x:.1f}, {tgt_y:.1f}) 距={dist:.2f}m "
                              f"横偏={cross_track:+.2f}m")
                        current_target_index += 1
                        if current_target_index >= len(trajectory_queue):
                            smooth_vx = 0.0
                            smooth_wz = 0.0
                            send_speed(0.0, 0.0)
                            print("  ★ 终点!")
                        else:
                            nx, ny, _ = trajectory_queue[current_target_index]
                            print(f"  → 路点 {current_target_index}: ({nx:.1f}, {ny:.1f})")
                    else:
                        dt = dt_elapsed

                        # 1) 目标方向 + 航向偏差
                        target_bearing = get_target_bearing(pos_x, pos_y, tgt_x, tgt_y)
                        heading_error_deg = 0.0
                        wz = 0.0

                        if USE_HEADING_ASSIST and hv:
                            heading_error_rad = target_bearing - math.radians(eff_hdg)
                            while heading_error_rad > math.pi:
                                heading_error_rad -= 2.0 * math.pi
                            while heading_error_rad < -math.pi:
                                heading_error_rad += 2.0 * math.pi
                            heading_error_deg = math.degrees(heading_error_rad)
                            wz = compute_wz(eff_hdg, target_bearing)

                        # 2) ★ 横向偏差校正: 偏离轨迹线越远, 修正力越大
                        if abs(cross_track) > TRAJECTORY_ARRIVAL_THRESHOLD:
                            wz_cross = CROSS_TRACK_KP * cross_track  # 车在轨迹右侧 → 左转 → 正wz
                            wz += wz_cross

                        # 3) 自适应转弯速度: 弯越急速度越慢
                        turn_factor = compute_turn_factor(heading_error_deg)
                        lookahead_angle = compute_lookahead_turn_angle(
                            current_target_index, target_bearing)
                        lookahead_factor = compute_turn_factor(lookahead_angle)
                        combined_factor = min(turn_factor, lookahead_factor)
                        # 横向偏差过大时也稍微减速
                        if abs(cross_track) > 1.0:
                            combined_factor = min(combined_factor, 0.5)
                        target_vx = TRAJECTORY_SPEED * combined_factor

                        # 4) 速度渐变: 平滑加减速
                        smooth_vx = ramp_value(smooth_vx, target_vx,
                                               SPEED_RAMP_RATE, dt)
                        smooth_wz = ramp_value(smooth_wz, wz,
                                               WZ_MAX * 2.0, dt)

                        # 5) 发送 & 显示
                        sent = send_speed(smooth_vx, smooth_wz)
                        status = "已发送" if sent else "仅显示"

                        if ENABLE_PRINT:
                            speed_pct = int(combined_factor * 100)
                            extra = ""
                            if combined_factor < 0.95:
                                extra = f" 减速→{speed_pct}%"
                                if lookahead_angle > HEADING_DEADZONE_DEG:
                                    extra += f" (前方{lookahead_angle:.0f}°弯)"
                            cross_info = ""
                            if abs(cross_track) > TRAJECTORY_ARRIVAL_THRESHOLD:
                                cross_info = f" 横偏={cross_track:+.2f}m"
                            print(f"  [循迹] 路点{current_target_index}/{len(trajectory_queue)-1}"
                                  f" 距={dist:.1f}m{cross_info}"
                                  f" 航向={eff_hdg:.0f}°→{math.degrees(target_bearing):.0f}°"
                                  f" err={heading_error_deg:+.0f}°{extra}"
                                  f" vx={smooth_vx:.2f} wz={smooth_wz:+.2f}"
                                  f" [{status}]")

                        # 6) 日志
                        if log_writer:
                            with data_lock:
                                lp = latest_position
                                lh = latest_heading
                            log_writer.writerow([
                                datetime.now().strftime("%H:%M:%S"),
                                lp.get("utc_time", ""),
                                f"{lp.get('latitude', 0):.8f}",
                                f"{lp.get('longitude', 0):.8f}",
                                f"{lp.get('altitude', 0):.3f}",
                                f"{current_position_x:.3f}",
                                f"{current_position_y:.3f}",
                                f"{pos_x:.3f}",
                                f"{pos_y:.3f}",
                                lp.get("quality_desc", ""),
                                lp.get("satellites", 0),
                                f"{eff_hdg:.2f}",
                                lh.get("status_desc", ""),
                                current_target_index,
                                f"{smooth_vx:.3f}",
                                f"{smooth_wz:.3f}",
                            ])
                            log_file.flush()

                        # ★ 更新实时轨迹图层
                        global plot_last_update
                        if plot_enabled and now - plot_last_update >= PLOT_UPDATE_INTERVAL:
                            plot_last_update = now
                            update_live_plot(pos_x, pos_y, eff_hdg,
                                             tgt_x, tgt_y, current_target_index)

                else:
                    # 无有效定位 → 零速
                    send_speed(0.0, 0.0)

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n\n  用户中断...")
    finally:
        # 停车
        send_speed(0.0, 0.0)
        # 清理
        client.loop_stop()
        client.disconnect()
        if robot_ser and robot_ser.is_open:
            robot_ser.close()
        if log_file:
            log_file.close()
        # 关闭 matplotlib 窗口
        if plot_enabled and plot_fig is not None:
            try:
                import matplotlib.pyplot as _plt
                _plt.close('all')
            except Exception:
                pass
        print(f"\n最终统计: GGA={stats['gga']} HPR={stats['hpr']} HDT={stats['hdt']} 错误={stats['parse_err']}")
        print("程序已退出")


if __name__ == "__main__":
    main()
