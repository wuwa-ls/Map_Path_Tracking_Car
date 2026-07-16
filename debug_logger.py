#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
debug_logger.py — 通用调试日志模块
====================================
零依赖 | 一键启动 | 线程安全 | 复制即用

可复制到任意 Python 工程，一行代码启动全量终端日志记录。

功能清单:
  ✅ 捕获 stdout / stderr 所有终端输出，同步写入日志文件
  ✅ 毫秒级精确时间戳  [2026-06-08 14:30:25.123]
  ✅ 自动附加调用位置（文件名:行号:函数名）
  ✅ 日志文件按大小自动轮转（RotatingFileHandler）
  ✅ 未捕获异常自动记录完整堆栈
  ✅ 程序运行统计：启动时间、运行时长、内存峰值
  ✅ 线程安全，支持多线程环境
  ✅ 零外部依赖，纯 Python 标准库

使用方法:
  ── 方式一：最小侵入（推荐） ──
  from debug_logger import start
  start()                          # 放在程序开头即可

  ── 方式二：自定义参数 ──
  from debug_logger import start
  start(log_dir="./logs", max_size_mb=20, show_caller=True)

  ── 方式三：手动控制生命周期 ──
  from debug_logger import DebugLogger
  dlog = DebugLogger(log_dir="./mylogs")
  dlog.start()
  # ... 你的代码 ...
  dlog.stop()

  ── 额外：手动写日志（带级别标记） ──
  from debug_logger import log
  log.info("这是一条信息")
  log.warning("这是一条警告")
  log.error("这是一条错误")

  ── 日志查看工具（不需要 start 即可使用） ──
  from debug_logger import tail, grep, summary
  tail(50)                    # 查看最近 50 行日志
  grep("ERROR")               # 搜索包含 ERROR 的行
  summary()                   # 日志统计摘要（行数、时间范围、各级别数量）
"""

import sys
import os
import time
import logging
import logging.handlers
import threading
import traceback
import atexit
import tracemalloc
from datetime import datetime

# =============================================================================
# 模块级默认配置 —— 复制到新工程后可按需修改
# =============================================================================

LOG_DIR = "./debug_logs"             # 日志文件存放目录
LOG_FILENAME = None                  # None=自动生成 程序名_时间戳.log；填字符串=固定文件名
MAX_SIZE_MB = 10                     # 单个日志文件最大体积（MB），超出自动轮转
BACKUP_COUNT = 5                     # 保留的历史日志文件数量
SHOW_CALLER = True                   # 是否在日志中显示调用位置（文件名:行号:函数名）
ENABLE_STDOUT = True                 # 是否捕获标准输出（print 等）
ENABLE_STDERR = True                 # 是否捕获标准错误
ENABLE_EXCEPTHOOK = True             # 是否捕获未处理异常
ENABLE_RUNTIME_STATS = True          # 是否在程序结束时输出运行统计

# 自动命名 —— 程序名来自调用 start() 的脚本文件
# 格式: 脚本名_20260608_143025.log（多次运行自动区分）

# =============================================================================
# 内部实现
# =============================================================================

class _MillisecondFormatter(logging.Formatter):
    """自定义格式化器：提供毫秒级时间戳"""

    def formatTime(self, record, datefmt=None):
        ct = datetime.fromtimestamp(record.created)
        return ct.strftime("%Y-%m-%d %H:%M:%S") + f".{int(record.msecs):03d}"

    def format(self, record):
        # 构造日志前缀: [时间戳] [级别]
        ts = self.formatTime(record)
        level = record.levelname
        prefix = f"[{ts}] [{level}] "
        msg = record.getMessage()
        return prefix + msg


def _detect_caller_script():
    """
    检测调用 start() 的脚本文件名（不含 .py 扩展名）

    从调用栈中向上遍历，跳过 debug_logger.py 自身的帧，
    找到第一个用户脚本帧，返回其 basename。

    Returns:
        str: 脚本名（如 "RTK航向角获取"），找不到则返回 "unknown"
    """
    try:
        stack = traceback.extract_stack()
        # 从栈底往栈顶找第一个不在 debug_logger.py 中的帧
        for fi in stack:
            fname = os.path.basename(fi.filename)
            if fname == 'debug_logger.py':
                continue
            if fname in ('<string>', '<stdin>', '<frozen ',):
                continue
            # 去掉 .py 扩展名
            if fname.endswith('.py'):
                return fname[:-3]
            return fname
    except Exception:
        pass
    return "unknown"


class _TeeStream:
    """
    分流输出流 —— 将 write() 内容同时写入原始终端和日志文件。
    按行缓冲，线程安全。
    """

    # 生成日志时需跳过的内部模块文件名（精确匹配 basename）
    _SKIP_FILENAMES = {'debug_logger.py', 'logging', '__init__.py'}

    def __init__(self, original_stream, stream_tag, logger, show_caller=True):
        """
        Args:
            original_stream: 原始流（sys.__stdout__ 或 sys.__stderr__）
            stream_tag: 流标签，如 'STDOUT' / 'STDERR'
            logger: logging.Logger 实例
            show_caller: 是否显示调用位置
        """
        self._original = original_stream
        self._tag = stream_tag
        self._logger = logger
        self._show_caller = show_caller
        self._lock = threading.Lock()
        self._buffer = ""

        # 透传流属性
        self.encoding = getattr(original_stream, 'encoding', 'utf-8')
        self.errors = getattr(original_stream, 'errors', 'replace')

    def write(self, text):
        if not text:
            return

        with self._lock:
            # 写入原始终端（保持实时性）
            try:
                self._original.write(text)
                self._original.flush()
            except Exception:
                pass

            # 缓冲并按完整行写入日志
            self._buffer += text
            while '\n' in self._buffer:
                line, self._buffer = self._buffer.split('\n', 1)
                line = line.rstrip('\r')
                if line:  # 跳过空行
                    self._write_to_log(line)

    def _write_to_log(self, line):
        """将单行内容写入日志"""
        if self._show_caller:
            where = self._find_caller()
            msg = f"[{self._tag}] [{where}] {line}"
        else:
            msg = f"[{self._tag}] {line}"

        # 按流类型选择日志级别
        if self._tag == 'STDERR':
            self._logger.error(msg)
        else:
            self._logger.info(msg)

    def _find_caller(self):
        """在调用栈中定位最初触发 write() 的用户代码位置

        使用 traceback.extract_stack() 而非 inspect.currentframe()，
        因为前者能正确跨越 print() 等 C 内置函数的栈帧边界。
        """
        try:
            stack = traceback.extract_stack()
            # 从栈底往栈顶遍历，找到第一个非内部模块的帧
            for frame_info in reversed(stack):
                fname = os.path.basename(frame_info.filename)
                if fname in self._SKIP_FILENAMES:
                    continue
                return "{}:{} {}()".format(
                    fname,
                    frame_info.lineno,
                    frame_info.name,
                )
        except Exception:
            pass
        return "?:? ?()"

    def flush(self):
        with self._lock:
            if self._buffer.rstrip('\r\n'):
                self._write_to_log(self._buffer.rstrip('\r\n'))
                self._buffer = ""
        try:
            self._original.flush()
        except Exception:
            pass

    def isatty(self):
        return getattr(self._original, 'isatty', lambda: False)()

    def fileno(self):
        return self._original.fileno()

    def close(self):
        self.flush()


# ——————————————————————————————————————————
# 公开 API: 快捷日志函数（带级别）
# ——————————————————————————————————————————

class _LogProxy:
    """提供给用户直接调用的日志代理，带级别标记"""
    def info(self, msg, *args):
        _get_module_logger().info(str(msg), *args)

    def warning(self, msg, *args):
        _get_module_logger().warning(str(msg), *args)

    def error(self, msg, *args):
        _get_module_logger().error(str(msg), *args)

    def debug(self, msg, *args):
        _get_module_logger().debug(str(msg), *args)

    def critical(self, msg, *args):
        _get_module_logger().critical(str(msg), *args)

    def exception(self, msg, *args):
        _get_module_logger().exception(str(msg), *args)

log = _LogProxy()


# =============================================================================
# DebugLogger 主类（单例）
# =============================================================================

class DebugLogger:
    """
    通用调试日志管理器

    * 单例模式 —— 多次实例化返回同一对象，避免重复初始化。
    * 调用 start() 开始捕获，调用 stop() 恢复原状。
    """

    _instance = None
    _initialized = False

    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
        return cls._instance

    def __init__(self,
                 log_dir=None,
                 log_filename=None,
                 max_size_mb=None,
                 backup_count=None,
                 show_caller=None,
                 enable_stdout=None,
                 enable_stderr=None,
                 enable_excepthook=None,
                 enable_runtime_stats=None):

        if DebugLogger._initialized:
            return

        # 使用传入值或模块级默认值
        self._log_dir = log_dir if log_dir is not None else LOG_DIR
        self._log_filename = log_filename if log_filename is not None else LOG_FILENAME
        self._max_bytes = (max_size_mb if max_size_mb is not None else MAX_SIZE_MB) * 1024 * 1024
        self._backup_count = backup_count if backup_count is not None else BACKUP_COUNT
        self._show_caller = show_caller if show_caller is not None else SHOW_CALLER
        self._enable_stdout = enable_stdout if enable_stdout is not None else ENABLE_STDOUT
        self._enable_stderr = enable_stderr if enable_stderr is not None else ENABLE_STDERR
        self._enable_excepthook = enable_excepthook if enable_excepthook is not None else ENABLE_EXCEPTHOOK
        self._enable_runtime_stats = enable_runtime_stats if enable_runtime_stats is not None else ENABLE_RUNTIME_STATS

        self._start_time = None
        self._active = False
        self._original_stdout = None
        self._original_stderr = None
        self._original_excepthook = None
        self._tee_stdout = None
        self._tee_stderr = None
        self._module_logger = None
        self._handler = None

        DebugLogger._initialized = True

    # ——— 公开属性只读访问 ———
    @property
    def active(self):
        return self._active

    @property
    def log_dir(self):
        return self._log_dir

    @property
    def log_file_path(self):
        return os.path.join(self._log_dir, self._log_filename)

    # ——— 启动 ———

    def start(self):
        """启动日志捕获。可安全重复调用。"""
        if self._active:
            return

        # 1. 自动生成文件名（如果未指定）
        if self._log_filename is None:
            caller = _detect_caller_script()
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            base = f"{caller}_{ts}"
            name = f"{base}.log"
            # 碰撞避免：如已存在则加数字后缀 _2, _3 ...
            counter = 1
            while os.path.exists(os.path.join(self._log_dir, name)):
                counter += 1
                name = f"{base}_{counter}.log"
            self._log_filename = name

        # 2. 创建日志目录
        os.makedirs(self._log_dir, exist_ok=True)

        # 3. 创建模块专用 logger（带 RotatingFileHandler）
        self._module_logger = logging.getLogger('debug_logger')
        self._module_logger.setLevel(logging.DEBUG)
        self._module_logger.propagate = False  # 不向 root logger 传播

        log_path = os.path.join(self._log_dir, self._log_filename)
        self._handler = logging.handlers.RotatingFileHandler(
            log_path,
            maxBytes=self._max_bytes,
            backupCount=self._backup_count,
            encoding='utf-8',
        )
        self._handler.setLevel(logging.DEBUG)
        self._handler.setFormatter(_MillisecondFormatter())
        self._module_logger.addHandler(self._handler)

        # 3. 重定向 stdout / stderr
        self._original_stdout = sys.stdout
        self._original_stderr = sys.stderr

        if self._enable_stdout:
            self._tee_stdout = _TeeStream(
                sys.__stdout__, 'STDOUT', self._module_logger, self._show_caller
            )
            sys.stdout = self._tee_stdout

        if self._enable_stderr:
            self._tee_stderr = _TeeStream(
                sys.__stderr__, 'STDERR', self._module_logger, self._show_caller
            )
            sys.stderr = self._tee_stderr

        # 4. 安装异常捕获钩子
        if self._enable_excepthook:
            self._original_excepthook = sys.excepthook
            sys.excepthook = self._excepthook

        # 5. 启动性能追踪
        if self._enable_runtime_stats:
            tracemalloc.start()
        self._start_time = time.time()

        # 6. 注册退出清理
        atexit.register(self._on_exit)

        self._active = True

        # 写入启动标记
        self._module_logger.info(
            f"[SYSTEM] ═══════════════════════════════════════"
        )
        self._module_logger.info(
            f"[SYSTEM] 程序启动 — {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}"
        )
        self._module_logger.info(
            f"[SYSTEM] 日志文件: {os.path.abspath(log_path)}"
        )

    # ——— 停止 ———

    def stop(self):
        """停止日志捕获，恢复原始 stdout/stderr/excepthook。"""
        if not self._active:
            return

        # 写出运行统计
        if self._enable_runtime_stats:
            self._write_runtime_stats()

        # 恢复 stdout
        if self._enable_stdout and self._tee_stdout is not None:
            self._tee_stdout.flush()
            self._tee_stdout.close()
            sys.stdout = self._original_stdout

        # 恢复 stderr
        if self._enable_stderr and self._tee_stderr is not None:
            self._tee_stderr.flush()
            self._tee_stderr.close()
            sys.stderr = self._original_stderr

        # 恢复 excepthook
        if self._enable_excepthook and self._original_excepthook is not None:
            sys.excepthook = self._original_excepthook

        # 关闭 handler
        if self._handler is not None:
            self._handler.close()
            self._module_logger.removeHandler(self._handler)
            self._handler = None

        # 停止内存追踪
        if self._enable_runtime_stats:
            tracemalloc.stop()

        # 移除 atexit
        atexit.unregister(self._on_exit)

        self._active = False

    # ——— 异常钩子 ———

    def _excepthook(self, exc_type, exc_value, exc_tb):
        """捕获未处理异常并写入日志"""
        tb_lines = traceback.format_exception(exc_type, exc_value, exc_tb)
        tb_text = ''.join(tb_lines).rstrip()
        self._module_logger.critical(
            f"[SYSTEM] 未捕获异常 —\n{tb_text}"
        )
        # 同时输出到原始终端
        sys.__stderr__.write(tb_text + '\n')
        sys.__stderr__.flush()

    # ——— 退出回调 ———

    def _on_exit(self):
        """atexit 回调：写出结束标记和运行统计"""
        if not self._active:
            return
        try:
            if self._enable_runtime_stats:
                self._write_runtime_stats()
            elapsed = time.time() - self._start_time if self._start_time else 0
            self._module_logger.info(
                f"[SYSTEM] 程序结束 — 运行时长: {elapsed:.3f} 秒"
            )
            self._module_logger.info(
                f"[SYSTEM] ═══════════════════════════════════════"
            )
            # 强制刷新
            if self._handler:
                self._handler.flush()
        except Exception:
            pass

    # ——— 运行统计 ———

    def _write_runtime_stats(self):
        """输出运行统计信息到日志"""
        elapsed = time.time() - self._start_time if self._start_time else 0

        self._module_logger.info(
            f"[SYSTEM] ----- 运行统计 -----"
        )
        self._module_logger.info(
            f"[SYSTEM] 启动时间: {datetime.fromtimestamp(self._start_time).strftime('%Y-%m-%d %H:%M:%S')}"
            if self._start_time else "[SYSTEM] 启动时间: 未知"
        )
        self._module_logger.info(
            f"[SYSTEM] 运行时长: {elapsed:.3f} 秒"
        )

        # 内存统计（tracemalloc）
        try:
            current, peak = tracemalloc.get_traced_memory()
            self._module_logger.info(
                f"[SYSTEM] 当前内存: {current / 1024:.1f} KB"
            )
            self._module_logger.info(
                f"[SYSTEM] 内存峰值: {peak / 1024:.1f} KB"
            )
        except Exception:
            pass

    # ——— 上下文管理器支持 ———

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *args):
        self.stop()


# =============================================================================
# 模块级便捷函数
# =============================================================================

_module_instance = None
_module_lock = threading.Lock()

def _get_module_instance():
    """获取或创建模块级单例（线程安全）"""
    global _module_instance
    if _module_instance is None:
        with _module_lock:
            if _module_instance is None:
                _module_instance = DebugLogger()
    return _module_instance

def _get_module_logger():
    """获取模块级 logger"""
    inst = _get_module_instance()
    if inst._module_logger is None:
        # 如果未 start 就调用 log.xxx，先初始化 logger
        inst.start()
    return inst._module_logger


def start(log_dir=None, log_filename=None, max_size_mb=None,
          backup_count=None, show_caller=None,
          enable_stdout=None, enable_stderr=None,
          enable_excepthook=None, enable_runtime_stats=None):
    """
    一键启动调试日志（推荐入口）

    放在程序开头调用即可，例如:
        from debug_logger import start
        start()

    Args:
        log_dir: 日志目录路径，默认 "./debug_logs"
        log_filename: 日志文件名，默认 "app.log"
        max_size_mb: 单文件最大 MB，超出自动轮转，默认 10
        backup_count: 保留的历史日志文件数，默认 5
        show_caller: 是否显示调用位置，默认 True
        enable_stdout: 是否捕获 stdout，默认 True
        enable_stderr: 是否捕获 stderr，默认 True
        enable_excepthook: 是否捕获异常，默认 True
        enable_runtime_stats: 是否输出运行统计，默认 True
    """
    inst = _get_module_instance()
    # 如有传入参数，更新实例属性
    if log_dir is not None:
        inst._log_dir = log_dir
    if log_filename is not None:
        inst._log_filename = log_filename
    if max_size_mb is not None:
        inst._max_bytes = max_size_mb * 1024 * 1024
    if backup_count is not None:
        inst._backup_count = backup_count
    if show_caller is not None:
        inst._show_caller = show_caller
    if enable_stdout is not None:
        inst._enable_stdout = enable_stdout
    if enable_stderr is not None:
        inst._enable_stderr = enable_stderr
    if enable_excepthook is not None:
        inst._enable_excepthook = enable_excepthook
    if enable_runtime_stats is not None:
        inst._enable_runtime_stats = enable_runtime_stats
    inst.start()


def stop():
    """停止日志捕获，恢复原始输出"""
    inst = _get_module_instance()
    inst.stop()


# =============================================================================
# 日志查看工具函数 —— 不依赖 start()，可直接调用
# =============================================================================

def _get_log_file_path():
    """
    获取日志文件路径。
    如果正在运行（有 _log_filename），返回当前日志文件；
    否则返回日志目录中最新的 .log 文件。
    """
    inst = _get_module_instance()
    if inst._log_filename is not None:
        return os.path.join(inst._log_dir, inst._log_filename)
    # 未启动时，找目录中最新的 .log 文件
    log_dir = inst._log_dir
    if not os.path.isdir(log_dir):
        return os.path.join(log_dir, "none.log")
    log_files = [
        f for f in os.listdir(log_dir)
        if f.endswith('.log') and os.path.isfile(os.path.join(log_dir, f))
    ]
    if not log_files:
        return os.path.join(log_dir, "none.log")
    # 按修改时间排，取最新
    log_files.sort(key=lambda f: os.path.getmtime(os.path.join(log_dir, f)), reverse=True)
    return os.path.join(log_dir, log_files[0])


def tail(n=50, log_file=None):
    """
    读取日志文件末尾 N 行

    Args:
        n: 读取行数，默认 50
        log_file: 日志文件路径，默认使用当前 debug_logger 的日志文件

    Returns:
        str: 末尾 N 行内容，或错误提示
    """
    path = log_file or _get_log_file_path()
    if not os.path.exists(path):
        return f"[tail] 日志文件不存在: {path}"

    try:
        # 使用 seek 从文件末尾反向读取，O(1) 复杂度，不占内存
        with open(path, 'rb') as f:
            f.seek(0, 2)  # 到文件末尾
            file_size = f.tell()
            if file_size == 0:
                return ""

            block_size = 4096
            blocks = []
            lines_found = 0
            pos = file_size

            while pos > 0 and lines_found <= n:
                read_size = min(block_size, pos)
                pos -= read_size
                f.seek(pos)
                block = f.read(read_size)
                blocks.append(block)
                lines_found += block.count(b'\n')

            content = b''.join(reversed(blocks))
            lines = content.decode('utf-8', errors='replace').split('\n')
            # 去掉因分块导致的开头不完整行
            result = lines[-n - 1:] if len(lines) > n else lines
            return '\n'.join(result).strip('\n')

    except Exception as e:
        return f"[tail] 读取失败: {e}"


def grep(pattern, log_file=None, ignore_case=True, context=0):
    """
    在日志文件中搜索匹配行

    Args:
        pattern: 搜索模式（纯文本子串匹配，非正则）
        log_file: 日志文件路径，默认使用当前 debug_logger 的日志文件
        ignore_case: 是否忽略大小写，默认 True
        context: 显示匹配行前后各 N 行上下文，默认 0

    Returns:
        str: 匹配结果，含行号
    """
    path = log_file or _get_log_file_path()
    if not os.path.exists(path):
        return f"[grep] 日志文件不存在: {path}"

    try:
        with open(path, 'r', encoding='utf-8', errors='replace') as f:
            all_lines = f.readlines()

        search = pattern.lower() if ignore_case else pattern
        matched_indices = []

        for i, line in enumerate(all_lines):
            target = line.lower() if ignore_case else line
            if search in target:
                matched_indices.append(i)

        if not matched_indices:
            return f"[grep] 未找到匹配 '{pattern}' 的行"

        # 收集结果（含上下文）
        shown = set()
        for idx in matched_indices:
            for ctx in range(idx - context, idx + context + 1):
                if 0 <= ctx < len(all_lines):
                    shown.add(ctx)

        result_lines = []
        for idx in sorted(shown):
            result_lines.append(f"  L{idx + 1}: {all_lines[idx].rstrip()}")

        header = f"--- grep '{pattern}' ({len(matched_indices)} hits) ---"
        return header + '\n' + '\n'.join(result_lines)

    except Exception as e:
        return f"[grep] 读取失败: {e}"


def summary(log_file=None):
    """
    日志文件统计摘要

    Args:
        log_file: 日志文件路径，默认使用当前 debug_logger 的日志文件

    Returns:
        str: 统计摘要（行数、时间范围、各级别计数、异常数等）
    """
    path = log_file or _get_log_file_path()
    if not os.path.exists(path):
        return f"[summary] 日志文件不存在: {path}"

    try:
        with open(path, 'r', encoding='utf-8', errors='replace') as f:
            all_lines = f.readlines()

        total_lines = len(all_lines)
        if total_lines == 0:
            return "[summary] 日志文件为空"

        level_count = {"INFO": 0, "WARNING": 0, "ERROR": 0, "CRITICAL": 0, "DEBUG": 0}
        exception_count = 0
        first_ts = None
        last_ts = None

        for line in all_lines:
            # 统计级别
            for lv in level_count:
                if f"] [{lv}] " in line:
                    level_count[lv] += 1
                    break

            # 统计异常
            if "未捕获异常" in line:
                exception_count += 1

            # 提取时间戳
            if line.startswith('[') and len(line) > 24:
                ts_str = line[1:24]  # 2026-06-08 14:30:25.123
                if first_ts is None:
                    first_ts = ts_str
                last_ts = ts_str

        # 构建摘要
        parts = [
            "=" * 50,
            f"  日志文件: {os.path.abspath(path)}",
            f"  文件大小: {os.path.getsize(path) / 1024:.1f} KB",
            f"  总行数:   {total_lines}",
        ]
        if first_ts:
            parts.append(f"  起始时间: {first_ts}")
        if last_ts:
            parts.append(f"  结束时间: {last_ts}")

        parts.append("  --- 级别分布 ---")
        for lv, cnt in level_count.items():
            if cnt > 0:
                bar = '█' * min(cnt * 50 // max(total_lines, 1), 50)
                parts.append(f"  {lv:<8}: {cnt:>6}  {bar}")

        parts.append(f"  --- 异常: {exception_count} 次 ---")
        parts.append("=" * 50)
        return '\n'.join(parts)

    except Exception as e:
        return f"[summary] 读取失败: {e}"
