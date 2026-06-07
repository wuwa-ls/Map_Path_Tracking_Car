================================================================================
  新对话无缝衔接上下文 -- 四轮小车 STM32F103C8 闭环电机控制项目
  更新日期: 2026-06-07
  版本: V10.0 (四轮正常 | PID四轮独立 | VOFA在线调参 | TIM1定时发送 | 前馈+PID修正 | 四轮齐动)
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
  UART2 (9600-8N1, DMA RX + IDLE中断) → 维特智能 JY91 九轴传感器
  UART3 (115200-8N1, IT RX + 阻塞 TX) → Vofa+ 上位机（PID在线调参）
  TIM1 (100Hz 更新中断, PSC=71, ARR=10000) → VOFA 定时数据发送

★ 右轮方向修正：右轮电机物理安装与左轮相反。
  读取后: actual_rf/rr = -(actual_rf/rr)
  写入前: motor_set_speed_both(RIGHT, -cmd_rf, -cmd_rr)
  这段逻辑不可删除或修改。

================================================================================
【二、文件清单 — 完整的当前状态】
================================================================================

[用户自定义文件 — 可修改，注意 USER CODE BEGIN/END]
Core/Inc/
├── pid.h          -- pid_controller_t 结构体 + 3个extern函数 + PID_DT_MIN/PID_INTEGRAL_BASE_THRESHOLD
├── motor_driver.h -- 驱动器地址宏(DRIVER_ADDR_RIGHT/LEFT) + 7个extern函数 + 3个诊断计数器
├── jy91.h         -- jy91_t 结构体 + JY91协议常量宏(10个) + 2个extern函数
├── vofa.h         -- vofa_t 结构体 + 4个extern函数（★ 已启用）
├── encoder.h      -- encoder_read_right声明，encoder_read_left已注释

Core/Src/
├── main.c         -- ★ 主程序：car_control_t(定义在main.h)、car_init、car_control_loop(纯4相)
├── motor_driver.c -- ★ Modbus RTU 驱动（IT RX + DMA TX），含 ISR 回调、重试机制
├── pid.c          -- 位置式 PID + 积分分离 + 非对称输出限幅 + 条件钳位
├── jy91.c         -- JY91 DMA + IDLE ISR 解析，零延迟刷新三轴角度
├── vofa.c         -- ★ Vofa+ 上位机通信（已启用），UART3 IT RX + 阻塞 TX + P2/I2/D2/S2指令
├── encoder.c      -- 独立轮询 Modbus 栈（未被 main.c 使用，保留备用）

[CubeMX生成文件 — 只修改USER CODE区域]
Core/Src/
├── stm32f1xx_it.c  -- ★ ISR向量表，含 USART2 IDLE解析 + TIM1_UP VOFA发送 + USART3 ISR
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
【四、VOFA 在线调参系统 — 完整说明 ★★★】
================================================================================

== 硬件 ==
  UART3 (PA3/PA2)，波特率 115200-8N1
  CubeMX 已配置：MX_USART3_UART_Init() + USART3_IRQHandler + HAL_UART_IRQHandler

== 架构 ==
  接收：UART3 IT 中断逐字节接收 → vofa_rx_isr() → 遇'!'置 vofa_cmd_ready
  解析：main.c 主循环中 vofa_poll(&vofa) → vofa_pid_adjust()
  发送：TIM1 100Hz 中断中每 5 次(50ms)发一帧

  ┌───────── 接收链路 ──────────────────────────────────┐
  │ HAL_UART_RxCpltCallback (motor_driver.c:81)          │
  │   → USART3 ? vofa_rx_isr() 解析 + 置 ready          │
  │   → USART1 ? modbus 帧组装                            │
  │ vofa_poll (main.c:225) 每5ms检查 cmd_ready           │
  │   → vofa_pid_adjust() 解析 P2/I2/D2/S2 指令          │
  └────────────────────────────────────────────────────┘

  ┌───────── 发送链路 ──────────────────────────────────┐
  │ TIM1_UP_IRQ (100Hz, stm32f1xx_it.c:260)             │
  │   → tx_cnt % 5 == 0 时 vofa_printf()                │
  │   → 发 target + 四个 actual (rf,rr,lf,lr)            │
  └────────────────────────────────────────────────────┘

== VOFA 调参指令格式 ==
  通过 Vofa+ 串口助手发送（末尾"!"结束）：
    P2=0.5!   → 当前选中轮子 Kp = 0.5
    I2=1.0!   → 当前选中轮子 Ki = 1.0
    D2=0.01!  → 当前选中轮子 Kd = 0.01
    S2=300!   → car->target_rpm = 300 + 重置当前轮子 PID 积分

  协议解析（vofa.c vofa_get_data）：
    在 '=' 和 '!' 之间取数字字符串 → atof() 转换

== vofa.h 结构体 ==
  typedef struct {
      pid_controller_t *pid_list[4];  // 0=RF, 1=RR, 2=LF, 3=LR
      uint8_t pid_count;
      float *target_rpm;
  } vofa_t;

== 跨文件依赖 ==
  motor_driver.c 的 HAL_UART_RxCpltCallback 中有 USART3 分支
  stm32f1xx_it.c 的 TIM1_UP_IRQHandler 中有 vofa_printf 调用
  main.h 中 extern car_control_t car; 使 stm32f1xx_it.c 能访问 car 结构体

================================================================================
【五、main.c 详细说明 ★★★】
================================================================================

== car_control_t (定义在 main.h，全局变量 car 在 main.c PV区域) ==
  pid_controller_t pid_rf, pid_rr, pid_lf, pid_lr;  -- 4 轮独立 PID
  float target_rpm;
  uint32_t last_loop_tick;
  int16_t cmd_rf, cmd_rr, cmd_lf, cmd_lr;
  int16_t actual_rf, actual_rr, actual_lf, actual_lr;
  uint8_t encoder_ok_r, encoder_ok_l;

== car_init 流程 ==
  1. motor_init() — 启动 UART1 IT 接收
  2. jy91_init(&jy91) — 启动 UART2 DMA+IDLE 接收
  3. 初始化 4 个 PID（各自独立的 Kp/Ki/Kd 宏）
  4. target_rpm = CAR_TARGET_RPM (0.0f)
  5. vofa_init 注册 4 个 PID 指针

== car_control_loop 主循环（每 5ms 调用一次）==
  纯四相模式（左右都在线），不再有二相/四相切换：

  Phase 0: 读左侧编码器 → 计算 PID 修正（setpoint=0, pv=actual-tgt）
           前馈：cmd = tgt + pid_correction
           读失败时立即重试一次（无延迟）
  Phase 1: 写左侧（仅当 CAR_SEL_WHEEL 为 2 或 3 时写入）
  Phase 2: 读右侧编码器 → actual_rf/rr 取反 → 计算 PID 修正 + 前馈
  Phase 3: 写右侧（仅当 CAR_SEL_WHEEL 为 0 或 1 时写入，写入前 cmd 取反）

== 关键参数宏（main.c PD区域）==
  #define CAR_TARGET_RPM             0.0f
  #define CAR_CONTROL_PERIOD_MS      5
  #define CAR_DT_MIN                 0.01f
  #define CAR_DT_DEFAULT             0.2f
  #define CAR_INIT_DELAY_MS          200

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
  HAL_UART_RxCpltCallback: USART1→modbus帧组装, USART3→vofa_rx_isr
  HAL_UART_TxCpltCallback: USART1→置 modbus_tx_done=1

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
  float err = tgt - (float)car->actual;
  float out = pid_compute(&pid, 0.0f, -err, dt);  // sp=0, pv=actual-tgt
  car->cmd = (int16_t)(tgt + out);                  // 前馈 + 修正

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
【九、JY91 传感器】
================================================================================
UART2 9600-8N1, DMA1_Channel6 RX + IDLE 中断。
jy91_idle_callback 由 USART2_IRQHandler 在 IDLE 中断时调用。
数据实时刷新到 jy91_t 结构体（roll/pitch/yaw/rel_yaw）。
当前在 main.c 中定义全局 jy91，在 car_init 中初始化，实际控制闭环未使用角度数据。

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
