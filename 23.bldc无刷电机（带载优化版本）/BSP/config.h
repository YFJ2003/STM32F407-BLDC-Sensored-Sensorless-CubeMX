/**
 * @file    config.h
 * @brief   STM32F407 / ATK-PD6010B 六步无感 BLDC 控制参数配置（UTF-8）
 * @note    调参只需关注【第一部分：核心调参区】，其余部分保持默认即可稳定工作。
 */
#ifndef BLDC_CONFIG_H
#define BLDC_CONFIG_H

/* ============================================================================
 * 一、核心调参区：电机规格、负载等级与双环增益（日常调参仅需修改此区）
 * ============================================================================ */

/* 1.1 电机与转速基础配置 */
#define SL_POLE_PAIRS                     2U      /* 电机极对数（每机械转电周期数 = 极对数） */
#define BLDC_SPEED_STEP_RPM               500U    /* 按键单次加减速步进值 [RPM] */
#define SPEED_LOOP_DEFAULT_MAX_RPM        8000U   /* 允许设定的最高目标转速 [RPM] */

/* 1.2 一键负载预设（0: 空载/轻载, 1: 中等负载, 2: 重载/大惯量） */
#define BLDC_LOAD_LEVEL                   1U

#if (BLDC_LOAD_LEVEL == 0U)
    #define CURR_LOOP_DEFAULT_MAX_TARGET_MA   3000U   /* 闭环最大输出电流（决定最大转矩）[mA] */
    #define SL_ALIGN_MA                       800U    /* 预定位吸合电流 [mA] */
    #define SL_OPEN_MA                        1300U   /* 强拖起步基础电流 [mA] */
    #define SL_OPEN_MAX_MA                    2000U   /* 强拖缺边自动补流上限 [mA] */
    #define SL_OPEN_DUTY_PCT                  18U     /* 强拖允许的最大占空比上限 [%] */
    #define SL_OPEN_INIT_STEP_US              24000U  /* 强拖第一步换相周期 [us]（越大起步越慢） */
    #define SL_OPEN_ACCEL_DIV                 12U     /* 强拖加速分母（越大加速越平缓） */
#elif (BLDC_LOAD_LEVEL == 1U)
    #define CURR_LOOP_DEFAULT_MAX_TARGET_MA   4500U   /* 闭环最大输出电流 [mA] */
    #define SL_ALIGN_MA                       1000U   /* 预定位吸合电流 [mA] */
    #define SL_OPEN_MA                        1800U   /* 强拖起步基础电流 [mA] */
    #define SL_OPEN_MAX_MA                    2800U   /* 强拖缺边自动补流上限 [mA] */
    #define SL_OPEN_DUTY_PCT                  25U     /* 强拖允许的最大占空比上限 [%] */
    #define SL_OPEN_INIT_STEP_US              30000U  /* 强拖第一步换相周期 [us] */
    #define SL_OPEN_ACCEL_DIV                 16U     /* 强拖加速分母 */
#else
    #define CURR_LOOP_DEFAULT_MAX_TARGET_MA   6000U   /* 闭环最大输出电流 [mA] */
    #define SL_ALIGN_MA                       1200U   /* 预定位吸合电流 [mA] */
    #define SL_OPEN_MA                        2200U   /* 强拖起步基础电流 [mA] */
    #define SL_OPEN_MAX_MA                    3800U   /* 强拖缺边自动补流上限 [mA] */
    #define SL_OPEN_DUTY_PCT                  32U     /* 强拖允许的最大占空比上限 [%] */
    #define SL_OPEN_INIT_STEP_US              36000U  /* 强拖第一步换相周期 [us] */
    #define SL_OPEN_ACCEL_DIV                 22U     /* 强拖加速分母 */
#endif

/* 1.3 起步与切闭环平滑过渡参数 */
#define SL_ALIGN_STEP                     5U      /* 定位矢量编号 (1..6)，5 为 U+ V- */
#define SL_ALIGN_TIME_MS                  120U    /* 预定位总时长 [ms] */
#define SL_ALIGN_RAMP_MS                  80U     /* 定位电流/占空比软爬升时间 [ms] */
#define SL_ALIGN_START_PCT                6U      /* 定位起始占空比上限 [%] */
#define SL_ALIGN_DUTY_PCT                 12U     /* 定位最大占空比上限 [%] */
#define SL_OPEN_BASE_PCT                  16U     /* 强拖基础占空比上限 [%] */
#define SL_OPEN_RAMP_MS                   20U     /* 定位到强拖的平滑过渡时间 [ms] */
#define SL_OPEN_BOOST_MA                  120U    /* 检测到滞后/缺边时每步补流量 [mA] */
#define SL_OPEN_MIN_STEP_US               8500U   /* 强拖最短换相周期限幅 [us] */
#define SL_OPEN_MAX_LOCK_STEP_US          11500U  /* 允许切入闭环的最大换相周期 [us]（2对极约435 RPM） */
#define SL_OPEN_LOCK_EDGES                5U      /* 连续合格过零边沿数达到此值即切入闭环 */
#define SL_OPEN_TIMEOUT_MS                2500U   /* 强拖总超时保护 [ms]（统一单一超时，防重载误判） */
#define SL_HANDOFF_RAMP_MS                80U     /* 切入闭环后释放占空比上限的过渡时间 [ms] */
#define BLDC_RUN_DUTY_PCT                 95U     /* 闭环最大占空比 [%]（留 5% 给自举电容充电） */

/* 1.4 速度外环 PI 参数（增量式 I-P 控制，输出单位 mA） */
#define SPEED_LOOP_HIGH_SPD_THRESHOLD_RPM 2000U   /* 高/低速增益切换阈值 [RPM] */
#define SPEED_LOOP_DEFAULT_KP             2.20f   /* 低速比例增益 [mA/RPM] */
#define SPEED_LOOP_DEFAULT_KI             6.50f   /* 低速积分增益 [mA/(RPM·s)] */
#define SPEED_LOOP_HIGH_SPD_KP            3.60f   /* 高速比例增益 [mA/RPM] */
#define SPEED_LOOP_HIGH_SPD_KI            16.0f   /* 高速积分增益 [mA/(RPM·s)] */
#define SPEED_LOOP_DEFAULT_RAMP_RPM_TICK  0.50f   /* 低速斜坡加速度（约 2500 RPM/s） */
#define SPEED_LOOP_HIGH_SPD_RAMP_RPM_TICK 1.00f   /* 高速斜坡加速度（约 5000 RPM/s） */
#define SPEED_LOOP_LPF_ALPHA              0.28f   /* 测速反馈低通滤波系数 (0,1]，抑制 6 次谐波抖动 */
#define SPEED_LOOP_INT_SEP_RPM            0.0f    /* 积分分离阈值（0 表示关闭） */

/* 1.5 电流内环 PI 参数（位置式 PI 控制，输出单位 CCR） */
#define CURR_LOOP_DEFAULT_KP              0.045f  /* 低速比例增益 [CCR/mA] */
#define CURR_LOOP_DEFAULT_KI              42.0f   /* 低速积分增益 [CCR/(mA·s)] */
#define CURR_LOOP_HIGH_SPD_KP             0.060f  /* 高速比例增益 [CCR/mA] */
#define CURR_LOOP_HIGH_SPD_KI             58.0f   /* 高速积分增益 [CCR/(mA·s)] */
#define CURR_LOOP_HIGH_SPD_ENTER_RPM      2000U   /* 进入高速电流环增益的转速 [RPM] */
#define CURR_LOOP_HIGH_SPD_EXIT_RPM       1800U   /* 退出高速电流环增益的转速（迟滞防抖）[RPM] */
#define CURR_LOOP_DEFAULT_RAMP_MA_TICK    30.0f   /* 电流指令每拍最大变化量 [mA/50us] */
#define CURR_LOOP_DEFAULT_LPF_ALPHA       1.0f    /* 内环直通（ADC 侧已完成低延迟滤波） */

/* ============================================================================
 * 二、反电势过零检测与抗干扰参数（已针对强 PWM 噪声优化）
 * ============================================================================ */
#define SL_HW_FILTER_LAG_US               80U     /* 硬件 RC 滤波与比较器传播延迟补偿 [us] */
#define SL_BLANK_MIN_US                   140U    /* 闭环换相后最短消隐时间 [us]，屏蔽续流尖峰 */
#define SL_BLANK_MAX_US                   500U    /* 闭环换相后最长消隐时间 [us] */
#define SL_BLANK_DIV                      6U      /* 动态消隐比例（扇区周期 / 6 ≈ 16.7%） */
#define SL_OPEN_BLANK_US                  240U    /* 强拖阶段换相消隐时间 [us] */

#define SL_DEBOUNCE_TICKS_NORMAL          7U      /* 低速数字滤波滑窗长度（5/7 多数表决） */
#define SL_DEBOUNCE_TICKS_HIGH            4U      /* 高速数字滤波滑窗长度（3/4 多数表决） */
#define SL_HIGH_SPEED_STEP_US             1200U   /* 换相周期低于此值切换为高速滑窗 [us] */

#define SL_PHASE_MIN_PCT                  15U     /* 闭环有效过零最早相位 [%] */
#define SL_PHASE_MAX_PCT                  88U     /* 闭环有效过零最晚相位 [%] */
#define SL_RUN_PERIOD_TOL_PCT             55U     /* 闭环换相周期容差 [%]，宽容度抗突加负载冲击 */
#define SL_PERIOD_FILTER_DIV              4U      /* 换相周期一阶滤波系数 1/N，平滑测速波动 */
#define SL_MAX_PREDICTED_STEPS            3U      /* 强干扰缺边时允许连续惯性预测换相步数（半电周期） */

/* 强拖辅助相位搜索与容差参数 */
#define SL_OPEN_OBSERVE_STEP              5U      /* 强拖第 N 步后开始监测反电势（跳过初始机械摆动） */
#define SL_OPEN_BOOST_MISSES              3U      /* 连续缺边步数达到此值触发自动补流 */
#define SL_OPEN_PHASE_DEADBAND_PCT        6U      /* 过零相位 50%±死区 内视为同步良好 */
#define SL_OPEN_PHASE_TOL_PCT             24U     /* 强拖锁相窗口 50% ± 容差 [%] */
#define SL_OPEN_PERIOD_TOL_PCT            35U     /* 强拖连续过零周期偏差上限 [%] */
#define SL_OPEN_TRIM_PCT                  20U     /* 单步换相时刻向理想 30° 靠拢的最大修正比例 [%] */
#define SL_OPEN_CURRENT_TOL_PCT           25U     /* 强拖电流缺口超过此比例时减缓加速 [%] */
#define SL_OPEN_PHASE_MIN_PCT             5U      /* 强拖最早有效过零相位 [%] */
#define SL_OPEN_PHASE_MAX_PCT             94U     /* 强拖最晚有效过零相位 [%] */
#define SL_PULL_VERIFY_STEPS              3U      /* 开环相位提前搜索连续确认步数 */
#define SL_PULL_ADVANCE_PCT               25U     /* 开环相位搜索单次提前比例 [%] */
#define SL_PULL_MAX_STEPS                 3U      /* 单次启动最多允许提前搜索次数 */
#define SL_PULL_MATCH_PCT                 80U     /* 过零后码型匹配度阈值 [%] */

/* 启停、换向与死区时序 */
#define SL_START_SETTLE_MS                20U     /* 冷启动前全桥关断静置时间 [ms] */
#define SL_REVERSE_UNLOAD_MS              25U     /* 运行中换向线性卸荷时间 [ms] */
#define SL_COAST_MIN_MS                   350U    /* 换向滑行最短等待时间 [ms] */
#define SL_COAST_QUIET_MS                 150U    /* 滑行末期比较器静稳确认时间 [ms] */
#define SL_COAST_TIMEOUT_MS               3000U   /* 滑行最长等待时间（超时直接平滑切入预充） */
#define SL_COAST_EDGE_SAMPLES             5U      /* 滑行中确认有效反电势跳变的连续样本数 */
#define SL_BOOT_CHARGE_US                 2000U   /* 下管导通自举电容预充电时间 [us] */
#define SL_BOOT_GAP_US                    100U    /* 预充结束至定位之间的全桥关断间隔 [us] */
#define BLDC_DEADTIME_US                  15U     /* 换相软件死区时间 [us] */

/* ============================================================================
 * 三、硬件标定与底线安全保护（去除冗余限制，仅保留硬件底线防护）
 * ============================================================================ */
#define ADC_VREF_MV                       3300UL  /* MCU ADC 参考电压 [mV] */
#define ADC_SHUNT_MOHM                    20UL    /* 下桥分流采样电阻 [mΩ] */
#define ADC_AMP_GAIN                      6UL     /* 电流运放差分放大倍数 */
#define ADC_VBUS_DIV_RATIO                25UL    /* 母线电压分压比 */
#define ADC_DEFAULT_OFFSET_LSB            1551U   /* 1.25V 静态零偏理论 ADC 码值 */
#define ADC_OFFSET_MIN_VALID              1300U   /* 上电零偏校验下限 */
#define ADC_OFFSET_MAX_VALID              1800U   /* 上电零偏校验上限 */
#define ADC_CALIB_SAMPLES                 256U    /* 上电零偏校准采样点数 */
#define ADC_WARMUP_SAMPLES                32U     /* 校准前丢弃的预热采样点数 */
#define ADC_ZERO_DEADBAND_LSB             2U      /* 零电流死区 [LSB] */

/* 抗凹坑方波重构与多级低延迟滤波参数 */
#define ADC_THREE_PHASE_BIPOLAR_MODE      0U      /* 0: 仅显示当前下管采样相 (+Ic/0/0); 1: 重构正负三相反波 */
#define ADC_BLANK_MIN_CYCLES              4U      /* 电流采样换相消隐最短 PWM 周期数 (200us) */
#define ADC_BLANK_MAX_CYCLES              8U      /* 电流采样换相消隐最长 PWM 周期数 (400us) */
#define ADC_INACTIVE_DEBOUNCE_CYCLES      2U      /* 换相死区期间保持包络的消抖周期数 */
#define ADC_AVG_WINDOW_SIZE               8U      /* 8 点 O(1) 滑动平均窗口长度 */
#define ADC_ENV_PHASE_TOL_MA              6       /* 相间增益微差死区 [mA] */
#define ADC_ENV_FAST_SLEW_ERR_MA          60      /* 大阶跃快速跟踪阈值 [mA] */
#define ADC_ENV_MED_SLEW_ERR_MA           20      /* 中幅过渡跟踪阈值 [mA] */
#define ADC_STALL_SPEED_THRESH_RPM        50.0f   /* 定位/低速子窗口刷新阈值 [RPM] */
#define ADC_STALL_PEAK_REFRESH_CYCLES     40U     /* 低速子窗口刷新周期 (2.0ms) */
#define ADC_IIR_SHIFT_TRANSIENT           1U      /* 瞬态大阶跃 IIR 右移位数 (alpha=1/2) */
#define ADC_IIR_SHIFT_MEDIUM              2U      /* 过渡区 IIR 右移位数 (alpha=1/4) */
#define ADC_IIR_SHIFT_STEADY              4U      /* 稳态平顶区 IIR 右移位数 (alpha=1/16) */
#define BLDC_ADC_TRIG_SYMMETRIC_CCR4      60U     /* 单通道波谷对称采样触发点 CCR4 */
#define BLDC_ADC_TRIG_SAFE_MIN_CCR        80U     /* 窄脉冲动态下调 CCR4 阈值 */
#define BLDC_ADC_TRIG_SCAN3_CCR4          180U    /* 空闲三通道扫描触发点 CCR4 */

/* 底线硬件安全保护阈值 */
#define CURR_LOOP_DEFAULT_OC_FAULT_MA     8500U   /* 过流保护阈值 [mA] */
#define CURR_LOOP_OC_DEBOUNCE_TICKS       20U     /* 滤波电流连续过流确认拍数 (1ms) */
#define ADC_PEAK_TRIP_SAMPLES             4U      /* 原始峰值连续超限保护拍数 (200us) */
#define ADC_RAIL_TRIP_SAMPLES             4U      /* ADC 满量程/零码连续异常保护拍数（防单拍毛刺误报） */
#define ADC_STALE_US                      3000U   /* ADC 采样中断停更超时阈值 [us] */
#define SPEED_LOOP_DEFAULT_OS_FAULT_RPM   9800U   /* 飞车超速保护阈值 [RPM] */
#define SPEED_LOOP_OS_DEBOUNCE_TICKS      25U     /* 超速连续确认拍数 (5ms) */
#define CTRL_WATCHDOG_MS                  3U      /* TIM6 独立看门狗超时阈值 [ms] */

/* ============================================================================
 * 四、调试遥测、人机交互与底层固定时基
 * ============================================================================ */
#define BSP_KEY_DEBOUNCE_MS               20U     /* 按键消抖时间 [ms] */
#define LED_HALF_PERIOD_MS                200U    /* 状态灯闪烁半周期 [ms] */

#define VOFA_FAST_WAVEFORM_MODE           1U      /* 1: 正常发 I0..I8 高速波形; 0: 始终发 33 通道 */
#define VOFA_FIREWATER_TX_US              1000U   /* 兼容保留参数 [us] */
#define VOFA_FULL_FRAME_TX_US             20000U  /* 33 通道完整诊断帧间隔 [us]（50Hz 防串口拥塞） */

/* 定时器周期与派生常量（TIM5/TIM7 挂载于 84MHz APB1） */
#define SL_CTRL_TICK_US                   20UL    /* TIM5 换相与过零检测周期 [us] (50kHz) */
#define BLDC_CURRENT_TICK_US              50UL    /* TIM7 电流内环执行周期 [us] (20kHz) */
#define BLDC_SPEED_DIV                    4U      /* 速度外环分频比（每 4 拍电流环执行 1 次，5kHz） */
#define BLDC_CURR_LOOP_DT_SEC             (BLDC_CURRENT_TICK_US * 1.0e-6f)
#define BLDC_SPEED_LOOP_DT_SEC            (BLDC_CURR_LOOP_DT_SEC * BLDC_SPEED_DIV)
#define SL_STEPS_PER_REV                  (6UL * SL_POLE_PAIRS)
#define SL_RPM_NUMERATOR                  (60000000UL / SL_STEPS_PER_REV)
#define ADC_FULL_SCALE_MAX                4095UL
#define ADC_MA_Q10                        ((ADC_VREF_MV * 1024000UL) / (4096UL * ADC_SHUNT_MOHM * ADC_AMP_GAIN))

/* 仅保留防止除零与硬件损坏的最基本编译检查 */
#if (SL_POLE_PAIRS == 0U) || (SL_CTRL_TICK_US == 0UL) || (BLDC_CURRENT_TICK_US == 0UL) || (BLDC_SPEED_DIV == 0U)
#error "Pole pairs and timer ticks must be greater than zero"
#endif
#if (ADC_SHUNT_MOHM == 0UL) || (ADC_AMP_GAIN == 0UL) || (ADC_CALIB_SAMPLES == 0U)
#error "ADC shunt, gain and calib samples must be greater than zero"
#endif
#if (CURR_LOOP_DEFAULT_MAX_TARGET_MA >= CURR_LOOP_DEFAULT_OC_FAULT_MA) || (BLDC_RUN_DUTY_PCT >= 100U)
#error "Max target current must be below OC fault limit and duty < 100%"
#endif

#endif /* BLDC_CONFIG_H */

