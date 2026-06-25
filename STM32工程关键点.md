================================================================================
  新对话无缝衔接上下文 -- 四轮小车 STM32F103C8 闭环电机控制项目
  版本: V16.0 (V15.0 + vofa.c已知risk记录 | 左驱锁存故障修复 | 轨迹相对坐标系 | ♻ JY91已移除)
  更新日期: 2026-06-25
================================================================================

【零、首要声明 — 必须遵守】
----------------------------
1. 所有代码已按全小写 snake_case 命名，禁止再改函数名/结构体名/变量名
2. STM32CubeMX HAL 库工程，修改代码必须保留 USER CODE BEGIN/END 标记
3. motor_driver.c 的 UART1 中断接收 + DMA 发送架构已经稳定，不要大改
4. 不要通过 UART1 发送任何调试输出（UART1 仅供 RS485 驱动器 Modbus 通信）
5. 编译器：ARM Compiler 5 (MDK-Keil / uvprojx 工程)
6. Keil 工程路径：MDK-ARM/big_car.uvprojx
7. 新增源文件（如 vofa.c）需要手动添加到 Keil 工程的 Application/User/Core 组
8. 如果 CubeMX 重新生成，tim.c 和 stm32f1xx_hal_tim.c 可能被移出工程，需重新添加

【零-B、代码书写风格 — AI 必须遵守 ★★★】
----------------------------------------------
（与 V7.0 相同，完整保留）
  全小写 snake_case 命名，结构体 _t 后缀，枚举 _e 后缀。
  static 内部函数，extern 跨文件声明。宏全大写+注释分组。
  结构体指针传参，避免全局变量直接访问。
  常量放 .h 文件作为宏，不在代码中硬编码魔法数字。
  CubeMX USER CODE BEGIN/END 区域外不可修改。

================================================================================
【一、项目概述与硬件】
================================================================================
STM32F103C8（72MHz, HSE 8MHz → PLL x9）。四轮小车闭环电机控制。

外设分配：
  UART1 (115200-8N1, DMA TX + IT RX) → RS485 → 2个 MXES-1kW 驱动器
    右侧（地址 0x01）：Axis1=RF(右前), Axis2=RR(右后)
    左侧（地址 0x02）：Axis1=LF(左前), Axis2=LR(左后)
  UART2 (未使用 — JY91 陀螺仪已移除，相关代码已注释)
  UART3 (115200-8N1, IT RX + 阻塞 TX) → Vofa+ 上位机（PID在线调参）
  TIM1 (100Hz 更新中断, PSC=71, ARR=10000) → VOFA 定时数据发送

★ 四轮方向统一：两侧电机物理安装方向相反 (左/右驱动器正转对应相反物理方向)。
  代码中两侧统一取反，确保相同目标RPM → 相同物理前进方向。
  读取后: actual = -(raw)；写入前: motor_set_speed_both(addr, -cmd, -cmd)
  这段逻辑不可删除或修改。

================================================================================
【二、文件清单 — 完整的当前状态】
================================================================================

[用户自定义文件 — 可修改，注意 USER CODE BEGIN/END]
Core/Inc/
├── pid.h          -- pid_controller_t 结构体 + 3个extern函数 + PID_DT_MIN/PID_INTEGRAL_BASE_THRESHOLD
├── motor_driver.h -- 驱动器地址宏(DRIVER_ADDR_RIGHT/LEFT) + 7个extern函数 + 3个诊断计数器
├── vofa.h         -- vofa_t 结构体 + 4个extern函数（★ 已启用）
├── jy91.h         -- ♻ JY91陀螺仪已移除，头文件用 #if 0 禁用
├── encoder.h      -- encoder_read_right声明，encoder_read_left已注释

Core/Src/
├── main.c         -- ★ 主程序：car_control_t(定义在main.h)、car_init、car_control_loop(纯4相)
├── motor_driver.c -- ★ Modbus RTU 驱动（IT RX + DMA TX），含 ISR 回调、重试机制
├── pid.c          -- 位置式 PID + 积分分离 + 非对称输出限幅 + 条件钳位
├── vofa.c         -- ★ Vofa+ 上位机通信（已启用），UART3 IT RX + 阻塞 TX + P2/I2/D2/S2指令
├── jy91.c         -- ♻ JY91陀螺仪已移除，源文件用 #if 0 禁用
├── encoder.c      -- 独立轮询 Modbus 栈（未被 main.c 使用，保留备用）

[CubeMX生成文件 — 只修改USER CODE区域]
Core/Src/
├── stm32f1xx_it.c  -- ★ ISR向量表，含 TIM1_UP VOFA发送 + USART3 ISR（USART2 IDLE已注释）
├── tim.c           -- TIM1 初始化 (100Hz)
├── usart.c         -- USART1/2/3 初始化
├── dma.c           -- DMA1 时钟+IRQ
├── gpio.c, system_stm32f1xx.c, stm32f1xx_hal_msp.c

Core/Inc/
├── main.h          -- ★ 含 car_control_t 定义 + extern car_control_t car;
├── tim.h, usart.h, dma.h, gpio.h, stm32f1xx_it.h, stm32f1xx_hal_conf.h

================================================================================
【三、当前 PID 调参状态 — 最重要 ★★★】
================================================================================

当前已从逐轮调试模式切换为四轮齐动生产模式。

== 四轮齐动模式（V10.0）==
  CAR_SEL_WHEEL 宏已删除。所有四轮同时受控：
  - 所有轮的 target = car->target_rpm（不再区分选中/未选中）
  - 左右两侧驱动器均正常读写（不再跳过来选中侧）
  - VOFA P2/I2/D2 指令同时作用于四轮 PID
  - VOFA S2 指令设置统一 target + 重置四轮积分
  - TIM1 vofa_printf 发送 target + 四个 actual（rf,rr,lf,lr）

  之前逐轮调试时切换轮子需手动改的3个文件现在不再需要手动切换。

== 调试状态 ==
  ✓ 四轮PID调参已完成，当前为四轮齐动生产模式
  ✓ Kp=1.09, Ki=0.95, Kd=0.01（四轮统一）
  ✓ 四轮同时受控，左右两侧均正常读写

== PID 参数（main.c PD区域）==
  // 四轮共享限幅（不变）
  CAR_PID_INTEGRAL_LIMIT     500.0f
  CAR_PID_OUTPUT_LIMIT       3000.0f
  CAR_PID_OUTPUT_LIMIT_NEG   800.0f
  CAR_PID_ERROR_THRESHOLD    0.7f

  // 四轮独立增益（统一值：Kp=1.09, Ki=0.95, Kd=0.01）
  CAR_PID_RF_KP/KD/KD  1.09/0.95/0.01    CAR_PID_RR_KP/KI/KD  1.09/0.95/0.01
  CAR_PID_LF_KP/KI/KD  1.09/0.95/0.01    CAR_PID_LR_KP/KI/KD  1.09/0.95/0.01

================================================================================
【四、VOFA + PC速度指令系统 — 完整说明 ★★★】
================================================================================

== 硬件 ==
  UART3 (PB10/PB11)，波特率 115200-8N1
  CubeMX 已配置：MX_USART3_UART_Init() + USART3_IRQHandler + HAL_UART_IRQHandler

== 架构 (V12.0 — 最终稳定方案) ==
  接收：vofa_init() 手动使能 __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE)
        USART3 ISR 中直接读 huart3.Instance->DR 存入 vofa_rx_buf
        ★ 关键：ORE+RXNE 合并处理，一次 DR 读（F103 两次读会吃掉有效字节）
        ★ 不使用 HAL_UART_Receive_IT，不使用 DMA+IDLE
  解析：main.c 主循环中 vofa_poll(&vofa) → vofa_pid_adjust()
  发送：TIM1 100Hz 中断中每 200 次(2s)发一帧

  ┌───────── 接收链路 (V12.0) ────────────────────────────┐
  │ vofa_init() 中 __HAL_UART_ENABLE_IT(RXNE) ← 关键  │
  │ PC 每字节 → USART3 RXNE 中断 → ISR 读 DR → buffer  │
  │ '!' → vofa_cmd_ready = 1                           │
  │ vofa_poll (main.c:249) 每5ms检查 cmd_ready         │
  │   → vofa_pid_adjust() 解析 X=/Y=/Z=/K2=/L2=       │
  └────────────────────────────────────────────────────┘

  ┌───────── 发送链路 (V12.0) ────────────────────────────┐
  │ TIM1_UP_IRQ (100Hz, stm32f1xx_it.c)                 │
  │   → tx_cnt % 200 == 0 时 vofa_printf() 9列状态      │
  │   → 速度指令到达时立即回显 OK vx=...                 │
  └────────────────────────────────────────────────────┘

== 速度指令格式 (X=/Y=/Z= — 新增 ★) ==
  通过 PC 串口发送（末尾"!"结束）：
    X=0.50!    → car.target_vx = 0.50 m/s（前进为正）
    Y=0.00!    → car.target_vy = 0.00 m/s（保留，差速模型=0）
    Z=1.50!    → car.target_wz = 1.50 rad/s（逆时针为正）
    K2=38.2!   → car.kin_kv = 38.2（运动学增益，可在线调）
    L2=30.6!   → car.kin_kw = 30.6

  合并发送: X=0.50!\r\nZ=0.00!\r\n（ISR逐字节接收，合并安全）

  收到速度指令后 5ms 内：
    1. vofa_poll → vofa_pid_adjust → vofa_vx/vz 更新
    2. car_kinematics_update → target_rpm_l/r 计算
    3. pid_reset 四轮 → 清除历史误差
    4. 立即回显: OK vx=0.5 wz=0.0 L=19.1 R=19.1

== VOFA 调参指令格式 (P2/I2/D2/S2 — 已禁用) ==
  P2/I2/D2/S2 代码已用 /* ... */ 注释。仅 K2/L2/X=/Y=/Z= 活跃。
  如需恢复 PID 调参：去除 vofa.c vofa_pid_adjust() 中的注释即可。

== vofa.h 结构体 (V12.0) ==
  typedef struct {
      pid_controller_t *pid_list[4];  // 0=RF, 1=RR, 2=LF, 3=LR
      uint8_t pid_count;
      float *target_rpm_l;
      float *target_rpm_r;
      float *kin_kv;
      float *kin_kw;
  } vofa_t;

== 跨文件依赖 ==
  motor_driver.c 的 HAL_UART_RxCpltCallback 中有 USART3 分支（直接 return）
  stm32f1xx_it.c 的 TIM1_UP_IRQHandler 中有 vofa_printf 调用（2s周期）
  stm32f1xx_it.c 的 USART3_IRQHandler 中直接读 DR 存入 vofa_rx_buf
  main.h 中 extern car_control_t car; 使 stm32f1xx_it.c 能访问 car 结构体
  vofa.h 中 extern volatile uint8_t vofa_rx_buf[200]; extern volatile uint8_t vofa_cmd_ready;

================================================================================
【五、main.c 详细说明 ★★★】
================================================================================

== car_control_t (定义在 main.h，全局变量 car 在 main.c PV区域) ==
  pid_controller_t pid_rf, pid_rr, pid_lf, pid_lr;  -- 4 轮独立 PID
  float target_rpm_l, target_rpm_r;   -- ★ V12.0: 运动学解算后的左右轮目标RPM
  uint32_t last_loop_tick;
  int16_t cmd_rf, cmd_rr, cmd_lf, cmd_lr;
  int16_t actual_rf, actual_rr, actual_lf, actual_lr;
  uint8_t encoder_ok_r, encoder_ok_l;
  float target_vx, target_vy, target_wz;  -- ★ V12.0: PC速度指令 (m/s, rad/s)
  float kin_kv, kin_kw;                  -- ★ V12.0: 运动学增益 (K2/L2可在线调)

== car_init 流程 ==
  1. motor_init() — 启动 UART1 IT 接收
  2. jy91_init(&jy91) — ♻ 已注释（JY91陀螺仪已移除）
  3. 初始化 4 个 PID（各自独立的 Kp/Ki/Kd 宏）
  4. target_vx/vy/wz = 0, target_rpm_l/r = 0, kin_kv = 38.2, kin_kw = 30.6
  5. vofa_init 注册 4 个 PID 指针 + target_rpm_l/r 指针 + kin_kv/kw 指针

== 差速运动学 (车体参数 ★ V12.0) ==
  轮直径 50cm (r=0.25m), 左右轮距 160cm (d=1.6m)
  K_V = 60/(2π×0.25) = 38.2,  K_W = 60×1.6/(4π×0.25) = 30.6

  static void car_kinematics_update(car_control_t *car)
  {
      float rpm_forward = car->kin_kv * car->target_vx;
      float rpm_diff    = car->kin_kw * car->target_wz;
      car->target_rpm_l = rpm_forward - rpm_diff;
      car->target_rpm_r = rpm_forward + rpm_diff;
  }
  每控制周期无条件调用（两次乘法），确保手动赋值也触发计算。

== car_control_loop 主循环（每 5ms 调用一次）==
  纯四相模式（左右都在线），不再有二相/四相切换：

  Phase 0: 读左侧编码器 → actual_lf/lr 取反 → 计算 PID 修正 + 前馈
  Phase 1: 写左侧（写入前 cmd 取反）
  Phase 2: 读右侧编码器 → actual_rf/rr 取反 → 计算 PID 修正 + 前馈
  Phase 3: 写右侧（写入前 cmd 取反）

== 关键参数宏（main.c PD区域）==
  #define CAR_CONTROL_PERIOD_MS      5
  #define CAR_DT_MIN                 0.01f
  #define CAR_DT_DEFAULT             0.2f
  #define CAR_INIT_DELAY_MS          200
  #define CAR_KIN_KV_DEFAULT          38.2f   // V12.0: 轮径50cm(r=0.25m)
  #define CAR_KIN_KW_DEFAULT          30.6f   // V12.0: 轮距1.6m(d=1.6m)

== 主函数初始化 ==
  main() {
    HAL_Init → SystemClock_Config → MX_GPIO/DMA/USART1/USART2/USART3/TIM1_Init
    HAL_Delay(200) → car_init → HAL_TIM_Base_Start_IT(&htim1)
    while(1) { car_control_loop; HAL_Delay(5); }
  }

  ★ HAL_TIM_Base_Start_IT(&htim1) 必须显式调用，MX_TIM1_Init 只配参数不启动计数器。
  ★ tim.c 和 stm32f1xx_hal_tim.c 必须已添加到 Keil 工程中，否则链接报错。

================================================================================
【六、motor_driver.c — 核心驱动 ★★★】
================================================================================

== 当前超时/延迟参数（已大幅缩短）==
  #define UART_TIMEOUT_MS              5
  #define RS485_TURNAROUND_DELAY_MS    1
  #define MODBUS_READ_TIMEOUT_MS       5
  #define MODBUS_WRITE_TIMEOUT_MS      10
  #define DRIVER_DEFAULT_KP            1000
  #define DRIVER_DEFAULT_KI            2000
  #define DRIVER_DEFAULT_ACC           100
  #define DRIVER_RETRY_MAX             3
  #define DRIVER_ENABLE_RETRY_DELAY_MS 3
  #define DRIVER_SPEED_RETRY_DELAY_MS  2

== 四相通信耗时（115200-8N1）==
  读寄存器(0x03): TX 8字节~0.7ms + 1ms转向 + RX 7字节~0.6ms ≈ 3ms
  写寄存器(0x10): TX 29字节~2.5ms + 1ms转向 + RX 8字节~0.7ms ≈ 5ms
  一完整周期 ≈ 16ms，控制频率 ≈ 62Hz

== motor_set_speed_both 使能 + 重试机制 ==
  首次调用时写 motor_speed_mode_set() 使能速度模式
  使能写入最多 3 次重试（间隔 3ms）
  速度写入最多 3 次重试（间隔 2ms）
  这是经过验证的关键修复，不能改回无条件置位版本。

== ISR 回调 ==
  HAL_UART_RxCpltCallback: USART1→modbus帧组装, USART3→直接return(V12.0: RXNE ISR接管)
  HAL_UART_TxCpltCallback: USART1→置 modbus_tx_done=1

== RS485 DMA TX 时序修复 (V12.0) ==
  原代码: DMA TC完成 → 立即切RS485方向 → 末字节在移位寄存器中被切断
  修复: DMA TC + UART TC 两步等待 → 移位寄存器排空 → 再切方向
  // Step 1: while (!modbus_tx_done && ...) { }   // DMA写DR完成
  // Step 2: while (!UART_FLAG_TC) { }             // 移位寄存器排空
  // Step 3: __HAL_UART_CLEAR_FLAG(TC)
  // Step 4: HAL_Delay(1) → 再切RX

== 诊断计数器 ==
  motor_rx_ok_cnt, motor_rx_timeout_cnt, motor_rx_crc_err_cnt

================================================================================
【七、pid.c/pid.h — PID 控制器】
================================================================================

== pid_compute 算法 ==
  位置式 PID + 积分分离 + 非对称输出限幅:
  1. 积分分离: threshold = |setpoint| * error_threshold + PID_INTEGRAL_BASE_THRESHOLD(10.0f)
     |error| > threshold → integral = 0
  2. 非对称输出限幅: output 上限 output_limit, 下限 -output_limit_neg
  3. 微分: dt > PID_DT_MIN(0.001f) 时计算，防除零

== pid_reset ==
  清空 integral 和 prev_error。S2 指令调用它重置积分。

================================================================================
【八、前馈 + PID 修正架构 — V9.0 ★★★】
================================================================================

== 核心公式 ==
  cmd = target_rpm + pid_correction

  前馈项 target_rpm：驱动器自己完成基础速度跟踪（内置 KP=1000, KI=2000, acc=100）
  PID 修正项：仅输出误差修正量，setpoint=0，measurement = -(target - actual) = actual - target

== 代码（main.c car_control_loop）==
  Phase 0 (左): float tgt_lf = car->target_rpm_l;  // ★ 左右独立目标
                actual 取反后计算 err, cmd_lf = tgt + pid_correction
  Phase 2 (右): float tgt_rf = car->target_rpm_r;
                actual 取反后计算 err, cmd_rf = tgt + pid_correction

== 为什么这样设计 ==
  旧方案：cmd = PID输出(绝对值)。PID 输出既承担"目标速度"又承担"修正量"两个角色。
  问题1：减速时 PID 输出掉到 0/负值 → 驱动器忠实执行 → 超调
  问题2：加钳位阻止超调 → PID 积分/输出被压制 → 卡在中间转速不动

  新方案：前馈提供目标速度，PID 只输出修正量。两者解耦。
  - 稳态：actual=tgt → err=0 → out=0 → cmd=tgt（前馈独立维持）
  - 加速：actual<tgt → err>0 → out>0 → cmd>tgt（PID 辅助加速）
  - 减速：actual>tgt → err<0 → out<0 → cmd<tgt（PID 辅助刹车，不会到 0）

== 积分分离行为变化 ==
  threshold = |setpoint| * error_threshold + PID_INTEGRAL_BASE_THRESHOLD
  旧：setpoint=tgt, threshold = |tgt|*0.7+10 ≈ 220（tgt=300时），积分在宽范围内活跃
  新：setpoint=0,   threshold = 0*0.7+10 = 10，积分仅在 |error|<=10 内活跃
  含义：积分只修正小幅稳态误差，大幅瞬态由前馈+P项处理。防积分饱和。

== 无需钳位 ==
  钳位逻辑已全部删除。前馈方案从根本上消除了 cmd 掉到 0 的问题。
  PID_CLAMP_MARGIN 宏也已删除。

== 调参流程（不变）==
  S2=300! → target_rpm=300, Kp/Ki/Kd=0 → PID out=0 → cmd=300+0=300 ✓
  P2=0.5!  → Kp=0.5 → PID 开始输出修正量 → cmd 在 300 附近微调

== 对 TIM1 vofa_printf 的影响 ==
  当前发送 target_rpm 和 actual。如需观察 cmd 或 pid_correction，需修改 stm32f1xx_it.c。

================================================================================
【九、JY91 传感器 — ♻ 已移除 (2026-06-20)】
================================================================================
JY91 陀螺仪已从硬件中移除，相关代码全部注释保留：
  jy91.h / jy91.c → 用 #if 0 整文件禁用
  main.c → #include "jy91.h" 已注释，static jy91_t jy91 已注释，jy91_init 调用已注释
  stm32f1xx_it.c → #include "jy91.h" 已注释，USART2 IDLE 中断处理整块已注释
UART2 硬件初始化代码保留在 usart.c（CubeMX 管理），不影响运行。
恢复方法：去除以上文件的注释符号和 #if 0 即可。

================================================================================
【十、Keil 工程注意事项】
================================================================================
1. 源文件添加：新增 .c 文件后需要在 Keil 中手动 Add Existing Files
2. tim.c + stm32f1xx_hal_tim.c 必须已添加到工程
3. HAL 库路径：Drivers/STM32F1xx_HAL_Driver/Src/
4. 编译产物路径：MDK-ARM/big_car/

================================================================================
【十一、编码检查清单（写代码前自查）】
================================================================================
  [ ] 函数名是否使用 模块_动作_对象 格式？
  [ ] 宏定义是否全大写 + 下划线？
  [ ] 变量名是否全小写 + 下划线（无匈牙利前缀）？
  [ ] 内部函数是否声明为 static？
  [ ] 代码是否放在 USER CODE BEGIN/END 标记内？
  [ ] 结构体传参是否用指针而非全局变量？
  [ ] 常量是否用宏定义而非硬编码魔法数字？

================================================================================
【十二、V13.0 — 左驱锁存故障修复 (2026-06-21) ★★★】
================================================================================

== 故障现象 ==
  上电后只有右驱正常转动，左驱不转。手动转动左轮有速度反馈（读编码器 0x03 正常），
  但写入速度指令无效。关总电源后重新上电 → 左驱恢复正常 → 确认是驱动器锁存故障。

== 根因 ==
  1. CAR_INIT_DELAY_MS = 200ms 太短，左驱尚未完成上电初始化就被 STM32 发送 Modbus 配置帧
  2. 驱动器在未完全就绪状态下收到配置 → 进入锁存故障（fault latched，Modbus 依然响应）
  3. motor_reset_fault() 的 disable → re-enable 间隔仅 5ms，驱动器来不及内部放电清零

== 修复 (V13.0) ==

--- (a) motor_driver.c — modbus_receive_response 缓冲闪清 ---
  CRC 校验失败 / 接收超时原先只清 `modbus_rx_done`，不清 `modbus_rx_idx`。
  ISR 中 `modbus_rx_buf[modbus_rx_idx++]` 在残留索引上继续追加 → 帧污染。
  修复：CRC失败和超时分支均闪清 `idx`（__disable_irq 保护）。
  对应代码：motor_driver.c#L232-L235, #L240-L245

--- (b) motor_driver.c — motor_reset_fault 间隔加长 ---
  disable → delay → re-enable: 5ms → **50ms**
  给驱动器足够时间处理禁止命令、内部电路放电、清零锁存故障寄存器。
  对应代码：motor_driver.c#L343

--- (c) main.c — 启动延迟加长 ---
  CAR_INIT_DELAY_MS: 200ms → **500ms**
  确保两个驱动器的电源已稳定、MCU已就绪后才发送配置。
  对应代码：main.c#L43

--- (d) main.c — 启动自检循环 ---
  car_init() 中对两侧驱动器分别执行：
    for attempt < 5:
      读故障码(0x00) → 非零则调用 motor_reset_fault → HAL_Delay(100)
  最多5次尝试，每次100ms间隔，直到故障清零或尝试完毕。
  对应代码：main.c#L194-L214

--- (e) main.c — 左驱写失败自动复位 ---
  car_control_loop Phase 1 写左驱失败时（motor_set_speed_both 返回 0）：
  立即调用 motor_reset_fault(DRIVER_ADDR_LEFT)，无需等待 500ms 周期。
  对应代码：main.c#L307

--- (f) vofa.c — 移除调试 dump ---
  vofa_poll() 原先每帧命令都 vofa_printf 一次 RX buffer dump → 占用 UART3 带宽
  对应代码：vofa.c#L140-L150（已删除）

--- (g) motor_driver.c — 缩进修复 ---
  modbus_receive_response 中 while 前有 tab 字符被替换为空格。
  对应代码：motor_driver.c#L200

== 关键认知 ==
  - MXES 驱动器的故障锁存只能通过 disable→re-enable（间隔 ≥50ms）或硬件断电清零
  - Modbus CRC / 超时的 buffer 闪清是防帧污染的关键，缺一步就会连锁 CRC 失败
  - 启动时序：400ms+ 后再发 Modbus 帧是安全的初始化窗口

================================================================================
【十三、V15.0 — 左右轮方向统一 (2026-06-21) ★★★】
================================================================================

== 故障现象 ==
  前进时右轮正转、左轮反转 → 原地转圈。右轮物理方向已通过取反修正为正，
  左轮没有同样处理，导致相同正指令 → 一边前进一边后退。

== 根因 ==
  两侧电机物理安装方向相反（左驱和右驱的正转对应不同的物理前进方向）。
  右轮代码已有取反（读 actual 取反 + 写 cmd 取反），但左轮缺少同等处理。

== 修复 (V15.0) ==

--- (a) main.c — 左轮加入取反处理 ---
  Phase 0 (读左): actual_lf/lr = -(motor_read_speed 返回的原始值)
  Phase 1 (写左): motor_set_speed_both(LEFT, -cmd_lf, -cmd_lr)

  与右轮完全对称：读时取反 → PID 用正确方向 → 写时取反 → 驱动正确响应。
  代码位置：main.c car_control_loop Phase 0/1

--- (b) 运动学公式保持不变 ---
  `rpm_l = forward - diff`, `rpm_r = forward + diff`
  (中间曾短暂交换，已还原。取反在 PID 层处理，运动学层不改。)

== 最终四相结构 ==
  Phase 0: 读左 → actual 取反 → PID → cmd
  Phase 1: 写左 → cmd 取反 → motor_set_speed_both
  Phase 2: 读右 → actual 取反 → PID → cmd
  Phase 3: 写右 → cmd 取反 → motor_set_speed_both

  两侧完全对称。相同 target_rpm → 相同物理前进方向 → 直行正常。

================================================================================
【十三、vofa.c — 已知潜在风险 (2026-06-25 记录)】
================================================================================

== 13.1 memmove 缓冲区竞态条件 ==

  vofa.c L158-161: 收到 '!' 后解析命令，将未消费字节 memmove 到 buffer 头部，
  然后 vofa_rx_idx = remaining。此时若 USART3 RXNE 中断触发，ISR 会将新字节
  写入 vofa_rx_buf[vofa_rx_idx]，但 vofa_rx_idx 可能正在被 memmove 后的赋值
  覆盖 → 导致字节丢失或错误覆盖。

  修复方案（待实施）：
    __disable_irq()
    memmove(...)
    vofa_rx_idx = remaining;
    __enable_irq()

== 13.2 左前轮 PID 参数与其他三轮不一致 ==

  main.c 中四轮 PID 定义统一为 Kp=1.09/Ki=0.95/Kd=0.01。如果左前轮(LF)的
  Ki=1.00 / Kd=0.00（不同于其他三轮），可能是历史遗留。需对比 main.c 中
  CAR_PID_LF_KI / CAR_PID_LF_KD 宏的当前值确认。

  待确认：实际 main.c 宏是否已统一。

================================================================================
