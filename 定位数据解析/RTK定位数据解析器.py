#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RTK定位数据解析与发送程序（支持和芯星通UM982/UM980模块）
功能：读取RTK评估板的NMEA数据，解析厘米级精度的定位信息，转换为局部平面坐标后发送给小车控制板
新增功能：轨迹文件监控与循迹模式，支持自动加载CSV轨迹文件并发送给小车
协议格式：统一使用小车协议 X=值!、Y=值!、Z=值! 格式（
 结尾）

作者：AI助手
日期：2026-04-20
"""

import serial
import pynmea2
import utm
import time
import sys
import os
import csv
import threading
import math
import select
from collections import deque

# 尝试导入watchdog，如果失败则提供降级功能
try:
    from watchdog.observers import Observer
    from watchdog.events import FileSystemEventHandler
    WATCHDOG_AVAILABLE = True
except ImportError:
    WATCHDOG_AVAILABLE = False
    print("警告：watchdog模块未安装，轨迹文件监控功能不可用")
    print("请使用命令安装：pip install watchdog")
    print("程序将继续运行，但无法自动检测新轨迹文件")

# =============================================================================
# 用户配置区域 - 请根据实际情况修改以下参数
# =============================================================================

# GPS评估板串口配置
GPS_PORT = 'COM30'              # RTK评估板连接的串口号（Windows示例：COM5；Linux示例：/dev/ttyUSB0）
# 备用串口列表（如果COM30无法使用，程序会自动尝试这些串口）
GPS_PORT_BACKUP = ['COM31', 'COM21', 'COM22']
GPS_BAUDRATE = 115200          # RTK评估板固定波特率

# 小车控制板串口配置
ROBOT_PORT = 'COM6'            # 小车控制板连接的串口号
ROBOT_BAUDRATE = 115200          # 小车控制板波特率（常见为9600或115200）

# 数据输出配置
USE_RELATIVE_ALTITUDE = True   # True=相对原点高度变化，False=绝对海拔高度
ENABLE_PRINT = True            # 是否在终端打印解析后的坐标信息
LOG_TO_FILE = False            # 是否将数据记录到日志文件
LOG_FILENAME = 'position_log.csv'  # 日志文件名
SEND_Z_VALUE = False           # 是否发送实际高度值给小车（False=发送0.0，True=发送实际高度）

# =============================================================================
# 轨迹文件监控与循迹配置
# =============================================================================

# 轨迹文件监控配置
WATCH_FOLDER = r'E:\tare\Trae_project\Map_Path_Tracking_Car\定位数据解析\trajectories'  # 监控的文件夹路径（绝对路径）
TRAJECTORY_FILE_EXT = '.csv'             # 监控的文件扩展名
AUTO_START_TRAJECTORY = True             # 是否在检测到新文件后自动开始循迹

# 循迹控制配置
TRAJECTORY_SPEED = 0.3                   # 期望行驶速度（m/s）
TRAJECTORY_ARRIVAL_THRESHOLD = 0.3       # 到达目标点的距离阈值（米）
USE_CLOSED_LOOP = False                  # 是否使用闭环控制（需RTK位置反馈）
# 闭环控制PID参数（仅当 USE_CLOSED_LOOP=True 时有效）
KP_POSITION = 1.0                        # 位置偏差比例系数
MAX_SPEED = 1.0                          # 最大速度限制（m/s）
TRAJECTORY_CONTROL_INTERVAL = 0.1        # 循迹控制周期（秒）

# 航向角辅助循迹控制配置（双天线模式下使用）
USE_HEADING_ASSIST = True                # 是否使用航向角辅助循迹控制
# 当启用航向角辅助时，速度指令会根据小车当前朝向计算
# 需要硬件前提：双天线连接，基线长度>30cm，RTK固定解状态

# 航向修正控制配置
HEADING_KP = 2.0                         # 航向修正比例增益（rad/s per rad of heading error）

# 转弯自适应参数
MIN_TURN_SPEED = 0.10              # 急转弯时最低速度 (m/s)
HEADING_DEADZONE_DEG = 2.0         # 航向死区 (度), |偏差|<此值不输出wz
WZ_MAX = 2.0                       # 最大角速度限制 (rad/s)
SPEED_RAMP_RATE = 1.0              # 速度渐变率 (m/s², 越大加减速越快)
LOOKAHEAD_COUNT = 3                # 前瞻路点数 (提前预判前方转弯)
CROSS_TRACK_KP = 0.4               # 横向偏差修正增益 (rad/s per m)

# 轨迹文件列名映射（支持QGIS导出的X,Y列名）
CSV_COLUMN_MAPPING = {
    'x': ['X', 'x', 'Easting', 'easting'],
    'y': ['Y', 'y', 'Northing', 'northing'], 
    'z': ['Z', 'z', 'Altitude', 'altitude', 'height']
}

# ★ 轨迹使用相对坐标系 (加载时自动归一化), 与GPS局部坐标直接比对, 无需CRS假设

# =============================================================================
# 和芯星通 UM982/UM980 模块配置区域
# =============================================================================

# 是否启用 KSXT 语句（直接输出 ENU 坐标，省去 UTM 转换）
USE_KSXT = False

# GPS 模块初始化指令（和芯星通模块专用）
GPS_INIT_COMMANDS = [
    'UNLOGALL THISPORT',        # 停止当前端口所有输出（和芯星通专用格式）
    'LOG COM1 GGA ONTIME 1',    # 在 COM1 上以 1Hz 输出 GGA 语句（和芯星通格式）
    # RTK差分配置（根据实际连接方式取消注释一行）
    # 'CONFIG RTKSOURCE COM2',       # 从COM2接收电台差分数据（电台方式）
    # 'CONFIG RTKSOURCE NETRTK1',    # 使用网络RTK作为差分源（4G网络）
    # 'CONFIG RTKSOURCE LAN1',       # 使用局域网作为差分源（局域网）
    # RTK状态查询指令（用于诊断）
    'LOG COM1 GPGSA ONTIME 1',     # 输出卫星状态信息（显示RTK状态）
    'LOG COM1 GPGSV ONTIME 1',     # 输出卫星视图信息（显示卫星数量）
    # 航向角输出配置（双天线模式下获取航向角）
    'LOG COM1 GPHDT ONTIME 1',     # 输出真北航向（标准NMEA语句）
    'LOG COM1 GNHPR ONTIME 1',     # 输出航向角/俯仰角（维特智能私有扩展）
    # 'LOG COM1 KSXT ONTIME 1'       # 可选：输出包含 ENU 坐标的定位定向数据
]

# 数据接收超时设置（秒）
GPS_INIT_TIMEOUT = 3           # 初始化后等待数据的超时时间
GPS_READ_TIMEOUT = 5           # 读取数据的超时时间

# =============================================================================
# 全局变量定义
# =============================================================================

# 原点坐标（程序首次接收到有效定位时自动设置）
origin_easting = None
origin_northing = None
origin_altitude = None
origin_set = False

# 串口对象
gps_ser = None
robot_ser = None

# =============================================================================
# 轨迹循迹相关全局变量
# =============================================================================

# 轨迹点队列（线程安全）
trajectory_queue = deque()

# 循迹模式状态标志
is_trajectory_mode = False

# 循迹发送计时器
last_trajectory_send_time = 0
trajectory_sent_count = 0

# 循迹控制状态变量
current_target_index = 0             # 当前目标点索引
current_target_x = 0.0               # 当前目标点X坐标
current_target_y = 0.0               # 当前目标点Y坐标
current_segment_start_time = 0.0     # 当前线段开始时间
current_segment_travel_time = 0.0    # 当前线段预计行驶时间
current_segment_vx = 0.0             # 当前线段X方向速度
current_segment_vy = 0.0             # 当前线段Y方向速度
last_control_time = 0.0              # 上次控制时间

# 实时位置数据（用于闭环控制）
current_position_x = 0.0             # 当前X坐标
current_position_y = 0.0              # 当前Y坐标
current_position_valid = False        # 当前位置是否有效

# 航向角数据（双天线模式下获取）
current_heading = 0.0                 # 当前航向角（度，0-360，真北为0）
current_pitch = 0.0                   # 当前俯仰角（度）
current_roll = 0.0                    # 当前横滚角（度）
heading_valid = False                 # 航向角是否有效
heading_status = 0                    # 定向状态（4=RTK固定解）

# 文件监控相关
observer = None

# 自动启动标志
trajectory_auto_started = False       # 是否已自动启动过轨迹模式

# GPS起点 (自动启动时记录, 用于相对轨迹比对)
gps_start_x = 0.0
gps_start_y = 0.0
gps_start_set = False

# 速度渐变 (平滑加减速, 防止突变)
smooth_vx = 0.0                    # 当前平滑输出速度 (m/s)
smooth_wz = 0.0                    # 当前平滑输出角速度 (rad/s)

# =============================================================================
# 函数定义
# =============================================================================

class TrajectoryFileHandler(FileSystemEventHandler):
    """
    轨迹文件监控事件处理类
    """
    def __init__(self, callback):
        self.callback = callback
    
    def on_created(self, event):
        """
        当检测到新文件创建时调用
        """
        if not event.is_directory and event.src_path.lower().endswith(TRAJECTORY_FILE_EXT):
            print(f"检测到新的轨迹文件: {event.src_path}")
            self.callback(event.src_path)


def load_trajectory_from_csv(filepath):
    """
    从CSV文件加载轨迹点 (自动归一化为相对坐标系)
    所有路点减去首点 → 消除CRS依赖, 与GPS局部坐标直接比对
    """
    global trajectory_queue, origin_set
    
    if not origin_set:
        print("提示：原点尚未设置，但相对坐标模式不依赖原点，继续加载轨迹")
    
    try:
        print(f"正在加载轨迹文件: {filepath}")
        print("坐标模式：相对坐标系 (已自动归一化)")
        
        with open(filepath, 'r', encoding='utf-8') as f:
            reader = csv.DictReader(f)
            
            headers = reader.fieldnames
            if not headers:
                print("错误：CSV文件没有表头")
                return False
            
            x_col = None
            y_col = None
            z_col = None
            
            for col in headers:
                col_lower = col.lower().strip()
                if not x_col:
                    for pattern in CSV_COLUMN_MAPPING['x']:
                        if pattern.lower() in col_lower:
                            x_col = col
                            break
                if not y_col:
                    for pattern in CSV_COLUMN_MAPPING['y']:
                        if pattern.lower() in col_lower:
                            y_col = col
                            break
                if not z_col:
                    for pattern in CSV_COLUMN_MAPPING['z']:
                        if pattern.lower() in col_lower:
                            z_col = col
                            break
            
            if not x_col or not y_col:
                print(f"错误：无法识别X,Y坐标列，请检查表头: {headers}")
                return False
            
            print(f"列映射: X->{x_col}, Y->{y_col}, 高度->{z_col if z_col else '无'}")
            
            trajectory_queue.clear()
            point_count = 0
            for row in reader:
                try:
                    x_val = float(row[x_col])
                    y_val = float(row[y_col])
                    if z_col and z_col in row and row[z_col]:
                        z_val = float(row[z_col])
                    else:
                        z_val = 0.0
                    trajectory_queue.append((x_val, y_val, z_val))
                    point_count += 1
                except (ValueError, KeyError) as e:
                    print(f"警告：跳过无效数据行: {row}, 错误: {e}")
                    continue
            
            if point_count == 0:
                print("错误：没有有效的轨迹点")
                return False
            
            # ★ 归一化: 所有路点减去首点 → 相对偏移
            pts = list(trajectory_queue)
            ox, oy, _ = pts[0]
            trajectory_queue.clear()
            for x, y, z in pts:
                trajectory_queue.append((x - ox, y - oy, z))
            
            print(f"轨迹加载完成，共 {point_count} 个点 (已归一化)")
            
            if point_count > 0:
                print("前5个点预览:")
                for i, (x, y, z) in enumerate(list(trajectory_queue)[:5]):
                    print(f"  点{i}: ({x:.1f}, {y:.1f})")
                if point_count > 10:
                    print("后5个点预览:")
                    for i, (x, y, z) in enumerate(list(trajectory_queue)[-5:], point_count-4):
                        print(f"  点{i}: ({x:.1f}, {y:.1f})")
            
            return True
            
    except Exception as e:
        print(f"加载轨迹文件失败: {e}")
        return False


def compute_distance_and_bearing(x1, y1, x2, y2):
    """
    计算两点间距离和方向角
    参数：x1, y1 - 起点坐标；x2, y2 - 终点坐标
    返回：距离（米）和方向角（弧度，从X轴正向逆时针）
    """
    import math
    dx = x2 - x1
    dy = y2 - y1
    distance = math.hypot(dx, dy)
    bearing = math.atan2(dy, dx)   # 范围 -pi 到 pi
    return distance, bearing


def compute_velocity_with_heading(target_bearing, current_heading_deg, speed):
    """
    根据目标方向角和当前航向角计算速度指令
    用于循迹控制，使小车朝向目标点移动
    
    参数：
    - target_bearing: 目标方向角（弧度，从真北顺时针）
    - current_heading_deg: 当前航向角（度，从真北顺时针，0-360）
    - speed: 期望行驶速度（m/s）
    
    返回：
    - vx: 纵向速度（m/s，小车前进方向）
    - vy: 横向速度（m/s，小车右侧方向）
    
    说明：
    - 航向角定义：0度指向真北，90度指向正东，顺时针增加
    - 小车坐标系：X轴为前进方向，Y轴为右侧方向
    - 目标方向角：从当前位置指向目标点的方向（真北为0）
    """
    import math
    
    # 将航向角转换为弧度
    heading_rad = math.radians(current_heading_deg)
    
    # 计算相对方向角（目标方向相对于小车前进方向）
    # target_bearing是从真北顺时针的角度
    # heading_rad是小车前进方向相对于真北的角度
    # relative_angle是目标相对于小车前进方向的角度
    relative_angle = target_bearing - heading_rad
    
    # 计算速度指令
    # vx为前进速度（沿小车前进方向）
    # vy为横向速度（沿小车右侧方向）
    vx = speed * math.cos(relative_angle)
    vy = speed * math.sin(relative_angle)
    
    return vx, vy


def get_target_bearing_from_trajectory(current_x, current_y, target_x, target_y):
    """
    从轨迹计算目标方向角（真北坐标系）
    
    参数：
    - current_x, current_y: 当前位置坐标（局部平面坐标，东向为X，北向为Y）
    - target_x, target_y: 目标位置坐标
    
    返回：
    - target_bearing: 目标方向角（弧度，从真北顺时针，0指向北，pi/2指向东）
    
    注意：
    - 局部平面坐标系中，X轴为东向，Y轴为北向
    - 真北坐标系中，航向角0度指向北，90度指向东
    - 因此目标方向角 = atan2(dx, dy)，而不是atan2(dy, dx)
    """
    import math
    
    dx = target_x - current_x  # 东向位移
    dy = target_y - current_y  # 北向位移
    
    # 从真北顺时针的角度：atan2(dx, dy)
    # 北向为0度，东向为90度
    target_bearing = math.atan2(dx, dy)
    
    return target_bearing


def compute_wz_from_heading_error(heading_deg, target_bearing_rad, k=2.0):
    """
    根据航向偏差计算角速度指令（差速驱动模型, 含死区和限幅）
    
    参数：
    - heading_deg: 当前航向角（度，0=真北，顺时针增加）
    - target_bearing_rad: 目标方向角（弧度，atan2(dx,dy)结果）
    - k: 比例增益（rad/s per rad of heading error）
    
    返回：
    - wz: 角速度（rad/s，正值=逆时针=左转）
    """
    import math
    heading_rad = math.radians(heading_deg)
    error = target_bearing_rad - heading_rad
    while error > math.pi:
        error -= 2.0 * math.pi
    while error < -math.pi:
        error += 2.0 * math.pi
    # 死区
    if abs(error) < math.radians(HEADING_DEADZONE_DEG):
        return 0.0
    wz = -k * error
    # 限幅
    wz = max(-WZ_MAX, min(WZ_MAX, wz))
    return wz


def compute_turn_factor(heading_error_deg):
    """根据航向偏差计算转弯速度系数 (0~1, cos映射)"""
    if abs(heading_error_deg) <= HEADING_DEADZONE_DEG:
        return 1.0
    factor = math.cos(math.radians(min(abs(heading_error_deg), 90.0)))
    min_factor = MIN_TURN_SPEED / max(TRAJECTORY_SPEED, 0.01)
    return max(min_factor, factor)


def compute_lookahead_turn_angle(current_idx, target_bearing_rad):
    """前瞻预判: 检查前方LOOKAHEAD_COUNT个路点的最大转弯角度(度)"""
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
    """平滑渐变: 以最大变化率将 current 趋向 target"""
    if dt <= 0:
        return target
    max_change = max_rate * dt
    diff = target - current
    if abs(diff) <= max_change:
        return target
    return current + max_change * (1.0 if diff > 0 else -1.0)


def find_nearest_unpassed_waypoint(pos_x, pos_y, start_idx, max_search=10):
    """从 start_idx 往后搜索前方最近的未通过路点, 自动跳过已通过的"""
    pts = list(trajectory_queue)
    if start_idx >= len(pts):
        return start_idx, pos_x, pos_y
    for i in range(start_idx, min(start_idx + max_search, len(pts))):
        wx, wy = pts[i][0], pts[i][1]
        dist = math.hypot(wx - pos_x, wy - pos_y)
        if dist < TRAJECTORY_ARRIVAL_THRESHOLD:
            continue
        if i > start_idx:
            prev = pts[i - 1]
            proj = (pos_x - prev[0]) * (wx - prev[0]) + (pos_y - prev[1]) * (wy - prev[1])
            if proj < 0:
                prev_dist = math.hypot(pos_x - prev[0], pos_y - prev[1])
                if dist > prev_dist * 1.5:
                    return i - 1, prev[0], prev[1]
        return i, pts[max(0, i - 1)][0], pts[max(0, i - 1)][1]
    last = min(start_idx + max_search - 1, len(pts) - 1)
    return last, pts[last][0], pts[last][1]


def compute_cross_track(pos_x, pos_y, ax, ay, bx, by):
    """计算车到线段A→B的正交横向偏差(带符号), >0=右, <0=左"""
    seg_dx = bx - ax
    seg_dy = by - ay
    seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy
    if seg_len2 < 0.0001:
        return math.hypot(pos_x - ax, pos_y - ay), ax, ay
    t = ((pos_x - ax) * seg_dx + (pos_y - ay) * seg_dy) / seg_len2
    t = max(0.0, min(1.0, t))
    nx = ax + t * seg_dx
    ny = ay + t * seg_dy
    seg_len = math.sqrt(seg_len2)
    if seg_len < 0.001:
        return math.hypot(pos_x - nx, pos_y - ny), nx, ny
    signed = ((pos_x - nx) * seg_dy - (pos_y - ny) * seg_dx) / seg_len
    return signed, nx, ny


def send_speed_command(vx, vy, wz=0.0):
    """
    发送速度指令给小车 (合并X=/Z=为单次写入)
    参数：vx - 纵向速度（m/s），vy - 横向速度（m/s），wz - 自转角速度（rad/s）
    返回：发送成功返回True，失败返回False
    """
    global robot_ser
    
    if ENABLE_PRINT:
        print(f"📤 发送速度指令: X={vx:.3f}! Z={wz:.3f}!")
    
    if robot_ser is None or not robot_ser.is_open:
        if ENABLE_PRINT:
            print("  提示：小车串口未连接，仅显示速度值")
        return False
    
    try:
        # ★ 合并单次写入: X= + Z= 同时到达STM32
        cmd = f"X={vx:.3f}!\r\nZ={wz:.3f}!\r\n"
        robot_ser.write(cmd.encode('ascii'))
        return True
            
    except serial.SerialException as e:
        print(f"发送速度指令失败：{e}")
        return False
    except Exception as e:
        print(f"发送速度指令异常：{e}")
        return False


def send_command_to_robot(x, y, z, send_z=False):
    """
    通用发送函数，使用小车协议格式（实时定位模式使用）
    参数：x, y, z - 坐标值
          send_z - 是否发送实际高度值（False=发送0.0，True=发送实际高度）
    返回：发送成功返回True，失败返回False
    """
    # 实时定位模式下发送零速度，避免干扰
    # 同时显示位置坐标信息（仅用于显示，不发送）
    if ENABLE_PRINT:
        print(f"🚗 实时定位坐标: X={x:.3f}! Y={y:.3f}! Z={z:.3f}!")
    
    # 实际发送零速度指令
    return send_speed_command(0.0, 0.0, 0.0)


def start_trajectory_mode():
    """
    启动循迹模式，初始化控制参数
    """
    global is_trajectory_mode, last_trajectory_send_time, trajectory_sent_count
    global current_target_index, current_target_x, current_target_y
    global current_segment_start_time, current_segment_travel_time
    global current_segment_vx, current_segment_vy, last_control_time
    
    if len(trajectory_queue) == 0:
        print("错误：轨迹队列为空，无法启动循迹模式")
        return False
    
    # 初始化循迹控制参数
    is_trajectory_mode = True
    last_trajectory_send_time = time.time()
    trajectory_sent_count = 0
    current_target_index = 0
    current_segment_start_time = time.time()
    last_control_time = time.time()
    
    # 设置第一个目标点
    if len(trajectory_queue) > 0:
        current_target_x, current_target_y, _ = trajectory_queue[0]
        current_target_index = 0
    
    print("循迹模式已启动")
    print(f"轨迹点数: {len(trajectory_queue)}")
    print(f"控制模式: {'闭环控制' if USE_CLOSED_LOOP else '开环定时控制'}")
    print(f"期望速度: {TRAJECTORY_SPEED} m/s")
    
    return True


def stop_trajectory_mode():
    """
    停止循迹模式，发送零速度指令
    """
    global is_trajectory_mode, trajectory_queue, trajectory_sent_count
    global current_target_index
    
    # 发送零速度指令，停止小车运动
    send_speed_command(0.0, 0.0, 0.0)
    
    is_trajectory_mode = False
    trajectory_queue.clear()
    trajectory_sent_count = 0
    current_target_index = 0
    
    print("循迹模式已停止，发送零速度指令，恢复实时定位模式")


def send_gps_init_commands():
    """
    发送初始化指令给和芯星通GPS模块
    返回：成功发送所有指令返回True，失败返回False
    """
    global gps_ser
    
    if gps_ser is None or not gps_ser.is_open:
        return False
    
    print("正在发送初始化指令给GPS模块...")
    
    try:
        for command in GPS_INIT_COMMANDS:
            # 添加回车换行符
            full_command = command + '\r\n'
            gps_ser.write(full_command.encode('ascii'))
            print(f"发送指令: {command}")
            time.sleep(0.1)  # 等待模块处理指令
        
        print("初始化指令发送完成，等待模块响应...")
        
        # 等待模块开始输出数据
        start_time = time.time()
        data_received = False
        
        print("正在监听模块数据输出...")
        
        while time.time() - start_time < GPS_INIT_TIMEOUT:
            if gps_ser.in_waiting > 0:
                # 读取并显示所有初始响应（用于调试）
                while gps_ser.in_waiting > 0:
                    response = gps_ser.readline().decode('ascii', errors='ignore').strip()
                    if response:
                        print(f"模块输出: {response}")
                        # 检查是否包含定位数据
                        if '$GNGGA' in response or '$GPGGA' in response:
                            data_received = True
                        elif 'OK' in response or 'INVALID' in response:
                            # 这是命令响应，继续等待数据
                            continue
                if data_received:
                    break
            time.sleep(0.1)
        
        if not data_received:
            print(f"警告：{GPS_INIT_TIMEOUT}秒内未收到定位数据")
            print("可能的原因：")
            print("1. 模块未进入RTK定位状态（检查基站连接和RTK状态）")
            print("2. 天线信号弱或无信号")
            print("3. 需要更长时间等待RTK固定解")
            print("4. 尝试手动发送指令测试：在串口助手中发送 'LOG COM1 GGA ONTIME 1'")
            print("5. 检查模块是否已正确连接到CORS基站或自建基站")
        else:
            print("GPS模块初始化成功，开始接收定位数据")
        
        return data_received
        
    except Exception as e:
        print(f"发送初始化指令失败：{e}")
        return False


def parse_ksxt_data(line):
    """
    解析KSXT语句，提取ENU坐标
    参数：line - KSXT格式的字符串
    返回：解析成功的ENU坐标字典，解析失败返回None
    """
    try:
        # 检查是否为KSXT语句
        if not line.startswith('$KSXT'):
            return None
        
        # 分割字段
        fields = line.split(',')
        
        # 检查字段数量（KSXT语句通常有20+个字段）
        if len(fields) < 18:
            return None
        
        # 提取关键字段（参考和芯星通手册表7-132）
        try:
            # 字段11：定位质量（3=RTK固定解）
            quality = int(fields[10]) if fields[10] else 0
            
            # 只处理RTK固定解
            if quality != 3:
                return None
            
            # 字段15：East（东向位置，米）
            east = float(fields[14]) if fields[14] else 0.0
            # 字段16：North（北向位置，米）
            north = float(fields[15]) if fields[15] else 0.0
            # 字段17：Up（天向位置，米）
            up = float(fields[16]) if fields[16] else 0.0
            
            # 字段4：UTC时间
            utc_time = fields[3] if len(fields) > 3 else ""
            
            return {
                'east': east,
                'north': north,
                'up': up,
                'quality': quality,
                'quality_desc': 'RTK固定解',
                'timestamp': utc_time,
                'raw_line': line.strip()
            }
            
        except (ValueError, IndexError) as e:
            if ENABLE_PRINT:
                print(f"KSXT字段解析错误：{e}")
            return None
        
    except Exception as e:
        if ENABLE_PRINT:
            print(f"KSXT解析异常：{e}")
        return None


def parse_hpr_data(line):
    """
    解析GNHPR语句，提取航向角、俯仰角、横滚角
    GNHPR是维特智能私有扩展语句，用于双天线定向
    
    示例：$GNHPR,081212.00,341.48,-00.64,000.00,4,46,0.00,0999*4F
    
    字段说明：
    - 字段1: $GNHPR（语句标识）
    - 字段2: UTC时间（081212.00）
    - 字段3: 航向角（341.48度，0-360，真北为0）
    - 字段4: 俯仰角（-00.64度）
    - 字段5: 横滚角（000.00度，UM982无横滚角输出）
    - 字段6: 定向状态（4=RTK固定解）
    - 字段7: 使用的卫星数
    - 字段8: 基线长度（米）
    
    参数：line - GNHPR格式的字符串
    返回：解析成功的航向数据字典，解析失败返回None
    """
    global current_heading, current_pitch, current_roll, heading_valid, heading_status
    
    try:
        # 检查是否为GNHPR语句
        if not line.startswith('$GNHPR'):
            return None
        
        # 分割字段
        fields = line.split(',')
        
        # 检查字段数量（GNHPR语句至少需要8个字段）
        if len(fields) < 8:
            return None
        
        try:
            # 字段3：航向角（度）
            heading = float(fields[2]) if fields[2] else 0.0
            
            # 字段4：俯仰角（度）
            pitch = float(fields[3]) if fields[3] else 0.0
            
            # 字段5：横滚角（度，UM982无横滚角输出）
            roll = float(fields[4]) if fields[4] else 0.0
            
            # 字段6：定向状态
            # 0=无效, 1=单点, 2=差分, 4=RTK固定解, 5=RTK浮点解
            status = int(fields[5]) if fields[5] else 0
            
            # 字段7：使用的卫星数
            satellites = int(fields[6]) if fields[6] else 0
            
            # 字段8：基线长度（米）
            baseline = float(fields[7]) if fields[7] else 0.0
            
            # 更新全局变量
            current_heading = heading
            current_pitch = pitch
            current_roll = roll
            heading_status = status
            heading_valid = (status == 4)  # 只有RTK固定解时航向角才有效
            
            # 定向状态描述
            status_desc = {
                0: "无效",
                1: "单点定位",
                2: "差分定位",
                4: "RTK固定解",
                5: "RTK浮点解"
            }
            
            return {
                'heading': heading,
                'pitch': pitch,
                'roll': roll,
                'status': status,
                'status_desc': status_desc.get(status, f"未知({status})"),
                'satellites': satellites,
                'baseline': baseline,
                'valid': (status == 4),
                'raw_line': line.strip()
            }
            
        except (ValueError, IndexError) as e:
            if ENABLE_PRINT:
                print(f"GNHPR字段解析错误：{e}")
            return None
        
    except Exception as e:
        if ENABLE_PRINT:
            print(f"GNHPR解析异常：{e}")
        return None


def parse_hdt_data(line):
    """
    解析GPHDT语句，提取真北航向角
    GPHDT是标准NMEA语句，包含真北航向
    
    示例：$GPHDT,341.48,T*XX
    
    字段说明：
    - 字段1: $GPHDT（语句标识）
    - 字段2: 航向角（度，0-360，真北为0）
    - 字段3: T（True，表示真北）
    
    参数：line - GPHDT格式的字符串
    返回：解析成功的航向数据字典，解析失败返回None
    """
    global current_heading, heading_valid
    
    try:
        # 检查是否为GPHDT语句
        if not line.startswith('$GPHDT'):
            return None
        
        # 分割字段
        fields = line.split(',')
        
        # 检查字段数量
        if len(fields) < 3:
            return None
        
        try:
            # 字段2：航向角（度）
            heading = float(fields[1]) if fields[1] else 0.0
            
            # 更新全局变量
            current_heading = heading
            heading_valid = True  # GPHDT输出时认为航向有效
            
            return {
                'heading': heading,
                'type': 'True North',
                'valid': True,
                'raw_line': line.strip()
            }
            
        except (ValueError, IndexError) as e:
            if ENABLE_PRINT:
                print(f"GPHDT字段解析错误：{e}")
            return None
        
    except Exception as e:
        if ENABLE_PRINT:
            print(f"GPHDT解析异常：{e}")
        return None


def init_serial_ports():
    """
    初始化GPS和小车串口
    自动尝试主串口和备用串口
    返回：GPS串口初始化成功返回True，失败返回False
    小车串口初始化失败不影响程序继续运行
    """
    global gps_ser, robot_ser
    
    gps_success = False
    robot_success = False
    
    # 尝试的串口列表（主串口 + 备用串口）
    ports_to_try = [GPS_PORT] + GPS_PORT_BACKUP
    
    for port in ports_to_try:
        try:
            # 初始化GPS串口（和芯星通模块需要禁用硬件流控）
            gps_ser = serial.Serial(
                port=port,
                baudrate=GPS_BAUDRATE,
                timeout=GPS_READ_TIMEOUT,  # 读取超时
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                rtscts=False,              # 禁用RTS/CTS硬件流控
                dsrdtr=False               # 禁用DSR/DTR硬件流控
            )
            
            # 设置流控信号线状态（避免模块因流控信号而阻塞输出）
            gps_ser.dtr = False
            gps_ser.rts = False
            
            print(f"GPS串口 {port} 初始化成功，波特率：{GPS_BAUDRATE}")
            
            # 发送初始化指令给和芯星通模块
            if not send_gps_init_commands():
                print("警告：GPS模块初始化指令发送失败")
            
            gps_success = True
            break  # 成功则退出循环
            
        except Exception as e:
            print(f"串口 {port} 初始化失败：{e}")
            # 确保清理已创建的串口对象
            if gps_ser:
                try:
                    gps_ser.close()
                except:
                    pass
                gps_ser = None
            
            # 如果是最后一个串口，显示详细错误信息
            if port == ports_to_try[-1]:
                print("所有串口尝试失败，请检查：")
                print("1. GPS模块是否正确连接（确认连接的是移动站UM980）")
                print("2. GPS串口是否被其他程序占用")
                print("3. GPS驱动程序是否安装正确")
                print("4. 模块是否已上电")
                print("5. 尝试以管理员权限运行程序")
                
                # 检查可用串口
                try:
                    from serial.tools import list_ports
                    ports = list(list_ports.comports())
                    print("\n系统可用串口：")
                    for p in ports:
                        print(f"  {p.device} - {p.description}")
                except Exception as port_error:
                    print(f"串口检测失败：{port_error}")
                
                return False
            else:
                print(f"尝试下一个备用串口...")
    
    if not gps_success:
        return False
    
    try:
        # 初始化小车串口（可选，失败时程序继续运行）
        robot_ser = serial.Serial(
            port=ROBOT_PORT,
            baudrate=ROBOT_BAUDRATE,
            timeout=1,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE
        )
        print(f"小车串口 {ROBOT_PORT} 初始化成功，波特率：{ROBOT_BAUDRATE}")
        robot_success = True
        
    except serial.SerialException as e:
        print(f"小车串口初始化失败：{e}")
        print("注意：小车串口连接失败，程序将继续运行但不会发送数据给小车")
        print("仅显示GPS定位数据在终端上")
        robot_ser = None
    
    return gps_success


def parse_nmea_data(line, debug_mode=False):
    """
    解析NMEA数据，提取定位信息
    参数：line - NMEA格式的字符串
          debug_mode - 调试模式，接受所有定位质量数据
    返回：解析成功的定位数据字典，解析失败返回None
    """
    try:
        # 首先检查是否为KSXT语句（如果启用）
        if USE_KSXT and line.startswith('$KSXT'):
            return parse_ksxt_data(line)
        
        # 解析NMEA语句
        msg = pynmea2.parse(line)
        
        # 处理GSA语句（显示RTK状态）
        if isinstance(msg, pynmea2.types.talker.GSA):
            if ENABLE_PRINT:
                mode = '自动' if msg.mode == 'A' else '手动' if msg.mode == 'M' else '未知'
                fix_type = '无定位' if msg.mode_val == '1' else '2D定位' if msg.mode_val == '2' else '3D定位'
                print(f"[RTK状态] 模式:{mode} 定位类型:{fix_type} PDOP:{msg.pdop} HDOP:{msg.hdop} VDOP:{msg.vdop}")
            return None
            
        # 处理GSV语句（显示卫星信息）
        elif isinstance(msg, pynmea2.types.talker.GSV):
            if ENABLE_PRINT and hasattr(msg, 'total_msgs') and hasattr(msg, 'msg_num'):
                if msg.msg_num == 1:  # 只在第一条消息时显示
                    print(f"[卫星视图] 可见卫星:{msg.num_sv_in_view}")
            return None
        
        # 只处理GGA语句
        if hasattr(msg, 'gps_qual'):
            # 定位质量描述字典
            quality_desc = {
                0: "无效定位",
                1: "单点定位",
                2: "差分定位",
                4: "RTK固定解",
                5: "RTK浮点解"
            }
            
            quality = msg.gps_qual
            desc = quality_desc.get(quality, f"未知({quality})")
            
            # 调试模式：接受所有定位质量数据
            if debug_mode:
                # 提取定位信息
                latitude = msg.latitude
                longitude = msg.longitude
                altitude = msg.altitude
                
                # 获取UTC时间
                timestamp = msg.timestamp if hasattr(msg, 'timestamp') else None
                
                # 获取卫星数量
                num_sats = msg.num_sats if hasattr(msg, 'num_sats') else 0
                
                return {
                    'latitude': latitude,
                    'longitude': longitude,
                    'altitude': altitude,
                    'timestamp': timestamp,
                    'quality': quality,
                    'quality_desc': desc,
                    'satellites': num_sats,
                    'raw_line': line.strip(),
                    'debug_mode': True  # 标记为调试数据
                }
            
            # 正常模式：接受所有有效定位质量数据（单点、差分、RTK）
            elif quality in [1, 2, 4, 5]:  # 单点定位、差分定位、RTK固定解、RTK浮点解
                # 提取定位信息
                latitude = msg.latitude
                longitude = msg.longitude
                altitude = msg.altitude
                
                # 获取UTC时间
                timestamp = msg.timestamp if hasattr(msg, 'timestamp') else None
                
                # 获取卫星数量
                num_sats = msg.num_sats if hasattr(msg, 'num_sats') else 0
                
                return {
                    'latitude': latitude,
                    'longitude': longitude,
                    'altitude': altitude,
                    'timestamp': timestamp,
                    'quality': quality,
                    'quality_desc': desc,
                    'satellites': num_sats,
                    'raw_line': line.strip()
                }
        
        return None
        
    except pynmea2.ParseError as e:
        # NMEA解析错误，跳过该行
        if ENABLE_PRINT:
            print(f"NMEA解析错误：{e}")
        return None
    except Exception as e:
        # 其他异常
        if ENABLE_PRINT:
            print(f"解析异常：{e}")
        return None


def convert_to_local_coordinates(lat, lon, alt):
    """
    将WGS84经纬度转换为局部平面坐标
    参数：lat-纬度，lon-经度，alt-海拔高度
    返回：局部坐标(x, y, z)
    """
    global origin_easting, origin_northing, origin_altitude, origin_set
    
    # 转换为UTM坐标
    utm_coords = utm.from_latlon(lat, lon)
    easting = utm_coords[0]  # 东向坐标
    northing = utm_coords[1] # 北向坐标
    
    # 如果是第一次有效定位，设置为原点
    if not origin_set:
        origin_easting = easting
        origin_northing = northing
        origin_altitude = alt
        origin_set = True
        
        print(f"原点已设置：Easting={origin_easting:.3f}, "
              f"Northing={origin_northing:.3f}, Altitude={origin_altitude:.3f}")
    
    # 计算相对坐标
    x = easting - origin_easting
    y = northing - origin_northing
    
    # 更新实时位置数据（用于闭环控制）
    global current_position_x, current_position_y, current_position_valid
    current_position_x = x
    current_position_y = y
    current_position_valid = True
    
    # 根据配置选择高度模式
    if USE_RELATIVE_ALTITUDE:
        z = alt - origin_altitude
    else:
        z = alt
    
    return x, y, z, easting, northing





def print_heading_info(heading_data):
    """
    打印航向角信息到终端
    参数：heading_data - 航向数据字典（来自GNHPR或GPHDT）
    """
    if not ENABLE_PRINT:
        return
    
    # 判断数据来源
    if 'status' in heading_data:  # GNHPR数据
        heading = heading_data.get('heading', 0)
        pitch = heading_data.get('pitch', 0)
        roll = heading_data.get('roll', 0)
        status = heading_data.get('status', 0)
        status_desc = heading_data.get('status_desc', '未知')
        satellites = heading_data.get('satellites', 0)
        baseline = heading_data.get('baseline', 0)
        valid = heading_data.get('valid', False)
        
        print("=" * 70)
        print(f"🧭 航向角信息 (GNHPR)")
        print(f"   航向角: {heading:.2f}° (真北为0，顺时针增加)")
        print(f"   俯仰角: {pitch:.2f}°")
        print(f"   横滚角: {roll:.2f}° (UM982无横滚角输出)")
        print(f"   定向状态: {status_desc} (状态码={status})")
        print(f"   使用卫星数: {satellites}")
        print(f"   基线长度: {baseline:.2f}m")
        
        if valid:
            print(f"   ✅ 航向角有效 (RTK固定解)")
        else:
            print(f"   ⚠️ 航向角可能不准确 (需RTK固定解)")
        
        # 显示小车正方向（航向角0度指向真北）
        print(f"   🚗 小车正方向: 指向真北偏东{heading:.2f}°")
        print("=" * 70)
        
    else:  # GPHDT数据
        heading = heading_data.get('heading', 0)
        valid = heading_data.get('valid', False)
        
        print("=" * 70)
        print(f"🧭 航向角信息 (GPHDT)")
        print(f"   航向角: {heading:.2f}° (真北为0，顺时针增加)")
        print(f"   类型: 真北航向")
        
        if valid:
            print(f"   ✅ 航向角有效")
        else:
            print(f"   ⚠️ 航向角无效")
        
        print(f"   🚗 小车正方向: 指向真北偏东{heading:.2f}°")
        print("=" * 70)


def print_position_info(gps_data, x, y, z, easting=None, northing=None):
    """
    打印定位信息到终端，突出显示发送给小车的XYZ值
    """
    if not ENABLE_PRINT:
        return
    
    # 构建显示字符串
    lat = gps_data.get('latitude', 0)
    lon = gps_data.get('longitude', 0)
    alt = gps_data.get('altitude', 0)
    satellites = gps_data.get('satellites', 'N/A')
    quality_desc = gps_data.get('quality_desc', 'N/A')
    
    # 显示格式：突出显示XYZ值
    print("=" * 70)
    print(f"📡 定位质量: {quality_desc} | 卫星数: {satellites}")
    print(f"🌐 原始坐标: Lat:{lat:.8f} Lon:{lon:.8f} Alt:{alt:.3f}m")
    print(f"🚗 发送给小车的坐标:")
    print(f"   X: {x:>8.3f} m (纵向)")
    print(f"   Y: {y:>8.3f} m (横向)")
    print(f"   Z: {z:>8.3f} m (高度)")
    
    # 显示小车协议格式
    print(f"📤 小车协议: X={x:.3f}! Y={y:.3f}! Z={z:.3f}!")
    print("=" * 70)


def log_to_file(gps_data, x, y, z):
    """
    将定位数据记录到日志文件
    """
    if LOG_TO_FILE:
        try:
            import csv
            import os
            from datetime import datetime
            
            # 检查文件是否存在，不存在则创建并写入表头
            file_exists = os.path.isfile(LOG_FILENAME)
            
            with open(LOG_FILENAME, 'a', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                
                if not file_exists:
                    # 写入表头
                    writer.writerow(['时间戳', 'UTC时间', '纬度', '经度', '海拔', 
                                   'X坐标', 'Y坐标', 'Z坐标', '定位质量', '卫星数量'])
                
                # 写入数据
                current_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                utc_time = gps_data['timestamp'].strftime('%H:%M:%S') if gps_data.get('timestamp') else 'N/A'
                
                writer.writerow([
                    current_time,
                    utc_time,
                    f"{gps_data.get('latitude', 'N/A'):.8f}",
                    f"{gps_data.get('longitude', 'N/A'):.8f}",
                    f"{gps_data.get('altitude', 'N/A'):.3f}",
                    f"{x:.3f}",
                    f"{y:.3f}",
                    f"{z:.3f}",
                    gps_data.get('quality_desc', 'N/A'),
                    gps_data.get('satellites', 'N/A')
                ])
                
        except Exception as e:
            print(f"日志记录失败：{e}")


def cleanup():
    """
    清理资源，关闭串口
    确保串口资源被完全释放，避免占用问题
    """
    global gps_ser, robot_ser
    
    print("\n正在关闭串口...")
    
    # 强制释放串口资源（Windows系统需要特殊处理）
    try:
        # 关闭GPS串口（强制释放）
        if gps_ser is not None:
            try:
                # 先刷新缓冲区
                gps_ser.flush()
                # 然后关闭串口
                if gps_ser.is_open:
                    gps_ser.close()
                    print("GPS串口已关闭")
                else:
                    print("GPS串口已处于关闭状态")
            except Exception as e:
                print(f"关闭GPS串口时出错：{e}")
            finally:
                # 强制设置为None，确保垃圾回收
                gps_ser = None
                # Windows系统需要额外延迟确保资源释放
                time.sleep(0.5)
        
        # 关闭小车串口（强制释放）
        if robot_ser is not None:
            try:
                # 先刷新缓冲区
                robot_ser.flush()
                # 然后关闭串口
                if robot_ser.is_open:
                    robot_ser.close()
                    print("小车串口已关闭")
                else:
                    print("小车串口已处于关闭状态")
            except Exception as e:
                print(f"关闭小车串口时出错：{e}")
            finally:
                # 强制设置为None，确保垃圾回收
                robot_ser = None
                # Windows系统需要额外延迟确保资源释放
                time.sleep(0.5)
        
        # 强制垃圾回收（确保串口对象被完全释放）
        import gc
        gc.collect()
        
    except Exception as e:
        print(f"清理资源时发生异常：{e}")
    
    print("程序已终止，串口资源已释放")


def main():
    """
    主函数
    """
    global origin_set, observer, last_trajectory_send_time, trajectory_sent_count
    global smooth_vx, smooth_wz
    
    print("=" * 60)
    print("RTK定位数据解析与循迹控制程序（支持和芯星通UM982/UM980模块）")
    print("控制模式：RTK引导循迹 — 基于实时位置+双天线航向")
    print("协议格式：X=vx! Z=wz! (STM32差速运动学解算)")
    print("=" * 60)
    print("配置信息：")
    print(f"  GPS串口: {GPS_PORT} ({GPS_BAUDRATE} bps)")
    print(f"  小车串口: {ROBOT_PORT} ({ROBOT_BAUDRATE} bps)")
    print(f"  期望速度: {TRAJECTORY_SPEED} m/s (到达阈值={TRAJECTORY_ARRIVAL_THRESHOLD}m)")
    print(f"  航向辅助: {'启用 (Kp=' + str(HEADING_KP) + ')' if USE_HEADING_ASSIST else '禁用'}")
    if USE_HEADING_ASSIST:
        print(f"    ⚠️ 需要双天线+RTK固定解 (定向状态=4)")
    print(f"  轨迹监控: {WATCH_FOLDER}")
    print(f"  控制周期: {TRAJECTORY_CONTROL_INTERVAL}秒")
    print("=" * 60)
    
    # 检查依赖库
    try:
        import pynmea2
        import utm
    except ImportError as e:
        print(f"缺少依赖库：{e}")
        print("请使用以下命令安装：")
        print("pip install pyserial pynmea2 utm")
        return
    
    # 初始化串口
    if not init_serial_ports():
        return
    
    # 创建监控文件夹（如果不存在）
    os.makedirs(WATCH_FOLDER, exist_ok=True)
    print(f"轨迹监控文件夹: {WATCH_FOLDER}")
    
    # 启动时直接加载小车轨迹.csv文件
    trajectory_file_path = os.path.join(WATCH_FOLDER, "小车轨迹.csv")
    if os.path.exists(trajectory_file_path):
        print(f"检测到轨迹文件: {trajectory_file_path}")
        if load_trajectory_from_csv(trajectory_file_path):
            print("轨迹文件加载成功，等待RTK固定解后开始循迹")
        else:
            print("轨迹文件加载失败")
    else:
        print(f"未找到轨迹文件: {trajectory_file_path}")
    
    # 启动文件监控（如果watchdog可用）
    def on_new_trajectory_file(filepath):
        """新轨迹文件回调函数"""
        if AUTO_START_TRAJECTORY:
            if load_trajectory_from_csv(filepath):
                start_trajectory_mode()
        else:
            print(f"检测到新轨迹文件: {filepath}")
            print("AUTO_START_TRAJECTORY=False，需要手动启动循迹模式")
    
    if WATCHDOG_AVAILABLE:
        try:
            event_handler = TrajectoryFileHandler(on_new_trajectory_file)
            observer = Observer()
            observer.schedule(event_handler, WATCH_FOLDER, recursive=False)
            observer.start()
            print("文件监控已启动，可监控新文件")
        except Exception as e:
            print(f"文件监控启动失败: {e}")
            observer = None
    else:
        print("文件监控未启用（watchdog模块不可用）")
        print("如需轨迹监控功能，请安装：pip install watchdog")
        print("当前程序仅支持实时定位模式")
    
    print("\n等待RTK定位数据...")
    print("程序将自动：")
    print("  1. 接收RTK位置 + 双天线航向角")
    print("  2. 获得首次RTK固定解后 → 自动启动循迹")
    print("  3. 发送 X=vx! Z=wz! 速度指令给小车")
    print("手动操作：输入 'start' 强制启动 / 'stop' 停止")
    print("按 Ctrl+C 终止程序")
    print("-" * 60)
    
    # 统计变量
    data_count = 0
    last_data_time = time.time()
    last_trajectory_send_time = time.time()
    trajectory_sent_count = 0
    last_control_time = time.time()  # 初始化控制时间
    
    try:
        while True:
            # ============================================================
            # Step 1: 用户输入检测
            # ============================================================
            try:
                import msvcrt
                if msvcrt.kbhit():
                    user_input = input().strip()
                    if user_input.lower() == 'start' and len(trajectory_queue) > 0:
                        print("手动启动循迹模式...")
                        start_trajectory_mode()
                    elif user_input.lower() == 'stop':
                        print("手动停止循迹模式...")
                        stop_trajectory_mode()
            except:
                try:
                    if select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], []):
                        user_input = sys.stdin.readline().strip()
                        if user_input.lower() == 'start' and len(trajectory_queue) > 0:
                            print("手动启动循迹模式...")
                            start_trajectory_mode()
                        elif user_input.lower() == 'stop':
                            print("手动停止循迹模式...")
                            stop_trajectory_mode()
                except:
                    pass

            # ============================================================
            # Step 2: GPS 数据读取（始终执行，不受模式影响）
            # ============================================================
            gps_data_updated = False
            if gps_ser and gps_ser.is_open:
                try:
                    line = gps_ser.readline().decode('ascii', errors='ignore').strip()

                    if not line:
                        current_time = time.time()
                        if current_time - last_data_time > 10 and data_count == 0:
                            print("长时间未收到数据，检查模块状态...")
                            last_data_time = current_time
                    elif line.startswith('$GNHPR'):
                        hpr_data = parse_hpr_data(line)
                        if hpr_data and ENABLE_PRINT:
                            print_heading_info(hpr_data)
                    elif line.startswith('$GPHDT'):
                        hdt_data = parse_hdt_data(line)
                        if hdt_data and ENABLE_PRINT:
                            print_heading_info(hdt_data)
                    elif line.startswith('$GNGGA') or line.startswith('$GPGGA') or (USE_KSXT and line.startswith('$KSXT')):
                        gps_data = parse_nmea_data(line)
                        if gps_data:
                            data_count += 1
                            last_data_time = time.time()
                            gps_data_updated = True

                            # 坐标处理
                            if 'east' in gps_data:
                                x = gps_data['east']
                                y = gps_data['north']
                                z = gps_data['up']
                            else:
                                x, y, z, easting, northing = convert_to_local_coordinates(
                                    gps_data['latitude'],
                                    gps_data['longitude'],
                                    gps_data['altitude']
                                )

                            # 记录日志
                            log_to_file(gps_data, x, y, z)

                except UnicodeDecodeError:
                    pass
                except Exception as e:
                    if ENABLE_PRINT:
                        print(f"数据处理异常：{e}")

            # ============================================================
            # Step 3: 自动启动循迹模式
            # ============================================================
            global trajectory_auto_started, gps_start_x, gps_start_y, gps_start_set
            if (not trajectory_auto_started
                    and not is_trajectory_mode
                    and len(trajectory_queue) > 0
                    and origin_set
                    and current_position_valid):
                print("=" * 60)
                print("初次获得有效定位 + 轨迹已加载 → 自动启动循迹模式")
                print("=" * 60)
                # 记录GPS起点 (后续用相对位置比对)
                gps_start_x = current_position_x
                gps_start_y = current_position_y
                gps_start_set = True
                print(f"  GPS起点: ({gps_start_x:.2f}, {gps_start_y:.2f})m (局部)")
                start_trajectory_mode()
                trajectory_auto_started = True

            # ============================================================
            # Step 4: 循迹控制（RTK引导模式）
            # ============================================================
            if is_trajectory_mode and len(trajectory_queue) > 0:
                current_time = time.time()
                if current_time - last_control_time >= TRAJECTORY_CONTROL_INTERVAL:
                    dt_elapsed = current_time - last_control_time
                    last_control_time = current_time

                    # 检查是否完成所有路点
                    if current_target_index >= len(trajectory_queue):
                        print("轨迹已全部执行完毕")
                        stop_trajectory_mode()
                    elif gps_data_updated and current_position_valid and gps_start_set:
                        # --- RTK引导：基于相对位置 (消除CRS依赖) ---
                        # 当前位置 (相对GPS起点, 与归一化轨迹直接可比)
                        pos_x = current_position_x - gps_start_x
                        pos_y = current_position_y - gps_start_y

                        # ★ 智能路点搜索: 找到前方最近的未通过路点
                        new_idx, seg_start_x, seg_start_y = find_nearest_unpassed_waypoint(
                            pos_x, pos_y, current_target_index)
                        if new_idx != current_target_index:
                            skipped = new_idx - current_target_index
                            if skipped > 1:
                                print(f"[循迹] ⚡ 跳过 {skipped} 个路点 → 追踪 路点{new_idx}")
                            current_target_index = new_idx

                        target_x, target_y, _ = trajectory_queue[current_target_index]
                        dx = target_x - pos_x
                        dy = target_y - pos_y
                        dist = math.hypot(dx, dy)

                        # ★ 横向偏差: 车到轨迹线段的垂直距离
                        cross_track, nearest_x, nearest_y = compute_cross_track(
                            pos_x, pos_y, seg_start_x, seg_start_y, target_x, target_y)

                        # 检查到达
                        if dist < TRAJECTORY_ARRIVAL_THRESHOLD:
                            print(f"[循迹] ✓ 到达路点 {current_target_index} "
                                  f"({target_x:.1f}, {target_y:.1f}) 距离={dist:.2f}m "
                                  f"横偏={cross_track:+.2f}m")
                            current_target_index += 1
                            if current_target_index >= len(trajectory_queue):
                                smooth_vx = 0.0
                                smooth_wz = 0.0
                                send_speed_command(0.0, 0.0, 0.0)
                                print("[循迹] 终点到达，停车")
                            else:
                                tx, ty, _ = trajectory_queue[current_target_index]
                                print(f"[循迹] → 下一路点 {current_target_index}: ({tx:.1f}, {ty:.1f})")
                        else:
                            dt = dt_elapsed

                            # 1) 目标方向 + 航向偏差
                            target_bearing = get_target_bearing_from_trajectory(
                                pos_x, pos_y, target_x, target_y
                            )
                            heading_error_deg = 0.0
                            wz = 0.0

                            if USE_HEADING_ASSIST and heading_valid:
                                heading_error_rad = target_bearing - math.radians(current_heading)
                                while heading_error_rad > math.pi:
                                    heading_error_rad -= 2.0 * math.pi
                                while heading_error_rad < -math.pi:
                                    heading_error_rad += 2.0 * math.pi
                                heading_error_deg = math.degrees(heading_error_rad)
                                wz = compute_wz_from_heading_error(
                                    current_heading, target_bearing, HEADING_KP
                                )

                            # 2) ★ 横向偏差校正: 偏离轨迹线越远, 修正力越大
                            if abs(cross_track) > TRAJECTORY_ARRIVAL_THRESHOLD:
                                wz_cross = -CROSS_TRACK_KP * cross_track
                                wz += wz_cross

                            # 3) 自适应转弯速度
                            turn_factor = compute_turn_factor(heading_error_deg)
                            lookahead_angle = compute_lookahead_turn_angle(
                                current_target_index, target_bearing)
                            lookahead_factor = compute_turn_factor(lookahead_angle)
                            combined_factor = min(turn_factor, lookahead_factor)
                            if abs(cross_track) > 1.0:
                                combined_factor = min(combined_factor, 0.5)
                            target_vx = TRAJECTORY_SPEED * combined_factor

                            # 4) 速度渐变
                            smooth_vx = ramp_value(smooth_vx, target_vx,
                                                   SPEED_RAMP_RATE, dt)
                            smooth_wz = ramp_value(smooth_wz, wz,
                                                   WZ_MAX * 2.0, dt)

                            # 5) 发送
                            actual_sent = send_speed_command(smooth_vx, 0.0, smooth_wz)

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
                                print(f"[循迹] 路点{current_target_index} "
                                      f"距={dist:.1f}m{cross_info} "
                                      f"航向={current_heading:.0f}°→{math.degrees(target_bearing):.0f}° "
                                      f"偏差={heading_error_deg:+.0f}°{extra} "
                                      f"vx={smooth_vx:.2f} wz={smooth_wz:+.2f}" + (
                                      f"   📤 X={smooth_vx:.3f}! Z={smooth_wz:.3f}!" if actual_sent
                                      else f"   ⚠ 串口未连接，仅显示"))
                    elif not gps_data_updated:
                        # 无新GPS数据时保持零速
                        send_speed_command(0.0, 0.0, 0.0)
                        if current_target_index == 0 and ENABLE_PRINT:
                            print("[循迹] 等待RTK位置更新...")
            # ============================================================
            # Step 5: 实时定位模式（非循迹时显示定位信息）
            # ============================================================
            elif gps_data_updated and not is_trajectory_mode:
                if ENABLE_PRINT and data_count <= 5:
                    print(f"[RTK] 定位已就绪，轨迹已加载 {len(trajectory_queue)} 个路点")

            # 短暂延时
            time.sleep(0.01)
            
    except KeyboardInterrupt:
        print("\n接收到中断信号...")
    except Exception as e:
        print(f"程序运行异常：{e}")
    finally:
        # 清理资源
        if WATCHDOG_AVAILABLE and observer:
            observer.stop()
            observer.join()
            print("文件监控已停止")
        cleanup()


if __name__ == "__main__":
    main()