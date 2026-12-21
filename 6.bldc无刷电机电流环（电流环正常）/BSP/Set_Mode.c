// /**
//  ******************************************************************************
//  * @file    Set_Mode.c
//  * @author  猴子爱编程
//  * @version V1.1.0 (Dual-Mode Edition)
//  * @date    2026-11-17
//  * @brief   BLDC双模式(开环CCR/电流单闭环)切换与按键调参管理源文件
//  * @details 本模块负责协调无刷直流电机(BLDC)的两种基础运行模式及人机交互逻辑：
//  *          1. 模式1（CTRL_MODE_OPEN_LOOP）：开环占空比(CCR)直接调速，LED0灭 / LED1亮；
//  *          2. 模式2（CTRL_MODE_CURRENT_LOOP）：50us周期母线电流单闭环PI控制，LED0亮 / LED1灭；
//  *          3. 双向四象限设定：通过有符号给定值（>0正转CW，<0反转CCW，==0停机）统一管理启停与换向；
//  *          4. 安全联锁机制：包含切换模式停机延时、IR2110自举电容预充电、跨零死区换向及过流故障联动切断。
//  ******************************************************************************
//  */

// #include "Set_Mode.h"

// /* ============================ 内部运行上下文结构体定义 ==================== */

// /**
//  * @brief 双模式控制运行上下文结构体
//  * @note  集中封装模式状态、电机转向及双模式下的有符号给定值，避免全局散落变量
//  */
// typedef struct
// {
//     CurrentLoop_Ctx_t *ptCurrLoop;       /*!< 指向外部电流环控制器上下文实例的指针 */
//     CtrlMode_e         eCtrlMode;        /*!< 当前系统激活的控制模式（开环模式 / 电流单闭环模式） */
//     BldcDir_e          eMotorDir;        /*!< 电机当前实际执行的目标旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW) */
//     int32_t            i32OpenLoopCcr;   /*!< 模式1：开环有符号目标CCR (-4200 ~ +4200，符号代表方向，0代表停机) */
//     bool               bOpenLoopRunning; /*!< 模式1：开环功率桥臂运行状态标志（true-已启动输出，false-已关断停机） */
//     float              fTargetCurrMa;    /*!< 模式2：电流环有符号目标电流 (-1500.0f ~ +1500.0f mA，符号代表方向) */
// } SetMode_Ctx_t;

// /* 模块私有全局上下文实例（静态存储区，仅限本文件内部访问） */
// static SetMode_Ctx_t s_tModeCtx;

// /* ============================ 内部静态辅助函数 ============================ */

// /**
//  * @brief  根据指定控制模式同步更新板载 LED0 / LED1 状态指示
//  * @note   通过双灯互斥亮灭直观区分当前运行模式，方便现场调试观察
//  * @param  eMode: 目标控制模式
//  * @retval 无
//  */
// static void SetMode_PrvUpdateModeLeds(CtrlMode_e eMode)
// {
//     switch (eMode)
//     {
//     case CTRL_MODE_OPEN_LOOP:
//         /* 模式1（开环CCR控制模式）：LED0(红灯)灭，LED1(绿灯)亮 */
//         BSP_Led01_Set(false, true);
//         break;

//     case CTRL_MODE_CURRENT_LOOP:
//         /* 模式2（电流单闭环模式）：LED0(红灯)亮，LED1(绿灯)灭 */
//         BSP_Led01_Set(true, false);
//         break;

//     default:
//         /* 异常或未定义模式：双灯全灭 */
//         BSP_Led01_Set(false, false);
//         break;
//     }
// }

// /**
//  * @brief  安全切断电流环及功率桥臂，并清零所有模式设定值
//  * @note   严格遵循"先关闭环计算 -> 再清故障标志 -> 最后关断硬件MOS管 -> 清零软件状态"的顺序，
//  *         防止定时器中断在停机瞬间重新写入非零CCR导致意外输出
//  * @param  无
//  * @retval 无
//  */
// static void SetMode_PrvSafeStopAndResetAll(void)
// {
//     /* 空指针防御性检查 */
//     if (s_tModeCtx.ptCurrLoop == NULL)
//     {
//         return;
//     }

//     CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false); /* 1. 关闭电流闭环，防止TIM7中断继续更新PWM占空比 */
//     CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);       /* 2. 清除历史软件过流故障锁存标志 */
//     BLDC_CtrlStop();                                     /* 3. 立即关断三相全桥MOS管并拉低栅极驱动使能脚 */

//     /* 4. 复位双模式运行标志与有符号设定值 */
//     s_tModeCtx.bOpenLoopRunning = false;
//     s_tModeCtx.i32OpenLoopCcr   = 0L;
//     s_tModeCtx.fTargetCurrMa    = 0.0f;
// }

// /**
//  * @brief  软件过流故障安全联动检测
//  * @note   周期轮询电流闭环控制器的过流故障锁存状态；一旦触发过流保护，
//  *         立即同步切断功率级并清零目标电流给定，防止故障解除后电机自动飞车重启
//  * @param  无
//  * @retval 无
//  */
// static void SetMode_PrvCheckFaultInterlock(void)
// {
//     if (s_tModeCtx.ptCurrLoop == NULL)
//     {
//         return;
//     }

//     /* 检测电流环是否已触发软件过流保护锁存 */
//     if (CurrentLoop_IsFault(s_tModeCtx.ptCurrLoop))
//     {
//         /* 仅在当前仍有非零给定值时执行一次联动关断动作，避免重复调用停机接口 */
//         if (s_tModeCtx.fTargetCurrMa != 0.0f)
//         {
//             CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false); /* 失能电流环PI调节器 */
//             s_tModeCtx.fTargetCurrMa = 0.0f;                     /* 强制清零目标电流给定 */
//             BLDC_CtrlStop();                                     /* 硬件关断全桥输出 */
//         }
//     }
// }

// /**
//  * @brief  开环模式下应用有符号目标 CCR（>0正转，<0反转，==0停机）
//  * @note   自动处理停机冷启动的自举电容预充电，以及运行中跨零反向的安全换向逻辑
//  * @param  i32SignedCcr: 有符号目标CCR (-4200 ~ +4200)
//  * @retval 无
//  */
// static void SetMode_PrvApplyOpenLoopCcr(int32_t i32SignedCcr)
// {
//     /* 1. 目标CCR归零：立即关断功率桥臂并置位停机状态 */
//     if (i32SignedCcr == 0L)
//     {
//         BLDC_CtrlStop();
//         s_tModeCtx.bOpenLoopRunning = false;
//         return;
//     }

//     /* 2. 提取目标转向与无符号PWM占空比计数值 */
//     BldcDir_e eTargetDir = (i32SignedCcr > 0L) ? BLDC_DIR_CW : BLDC_DIR_CCW;
//     uint16_t  u16AbsCcr  = (uint16_t)((i32SignedCcr > 0L) ? i32SignedCcr : -i32SignedCcr);

//     if (!s_tModeCtx.bOpenLoopRunning)
//     {
//         /* 3A. 从停机状态首次冷启动：先以0占空比使能IR2110并完成2ms自举电容预充电，再写入目标CCR */
//         s_tModeCtx.eMotorDir = eTargetDir;
//         BLDC_CtrlStart(eTargetDir, 0U);
//         BLDC_CtrlSetCcr(u16AbsCcr);
//         s_tModeCtx.bOpenLoopRunning = true;
//     }
//     else
//     {
//         /* 3B. 已处于运行状态：若目标方向发生跨零翻转，需先执行带死区保护的安全换向，再更新占空比 */
//         if (s_tModeCtx.eMotorDir != eTargetDir)
//         {
//             s_tModeCtx.eMotorDir = eTargetDir;
//             BLDC_CtrlSetDirection(eTargetDir);
//         }
//         BLDC_CtrlSetCcr(u16AbsCcr);
//     }
// }

// /**
//  * @brief  电流单闭环模式下应用有符号目标电流（>0正转，<0反转，==0停机）
//  * @note   由于母线电流采样为单向无符号量，底层电流环始终按绝对值闭环调节，
//  *         方向切换通过外层换向接口实现；跨零换向时先复位电流环积分防止电流过冲
//  * @param  fSignedTargetMa: 有符号目标母线回路电流 (-1500.0f ~ +1500.0f mA)
//  * @retval 无
//  */
// static void SetMode_PrvApplyCurrentLoopTarget(float fSignedTargetMa)
// {
//     if (s_tModeCtx.ptCurrLoop == NULL)
//     {
//         return;
//     }

//     /* 1. 零点死区判断（绝对值小于1mA视为归零，规避浮点数多次加减后的微小精度残差） */
//     if ((fSignedTargetMa > -1.0f) && (fSignedTargetMa < 1.0f))
//     {
//         CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false); /* 先失能电流环，防止TIM7继续写入CCR */
//         CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);       /* 清除故障标志 */
//         BLDC_CtrlStop();                                     /* 关断三相全桥 */
//         return;
//     }

//     /* 2. 提取目标转向与无符号电流幅值(mA) */
//     BldcDir_e eTargetDir   = (fSignedTargetMa > 0.0f) ? BLDC_DIR_CW : BLDC_DIR_CCW;
//     float     fAbsTargetMa = (fSignedTargetMa > 0.0f) ? fSignedTargetMa : -fSignedTargetMa;

//     if (!CurrentLoop_IsEnabled(s_tModeCtx.ptCurrLoop))
//     {
//         /* 3A. 从停机状态首次启动：清除历史故障 -> 硬件自举预充电 -> 设定目标电流 -> 使能50us电流环 */
//         s_tModeCtx.eMotorDir = eTargetDir;
//         CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);
//         BLDC_CtrlStart(eTargetDir, 0U);
//         CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, fAbsTargetMa);
//         CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, true);
//     }
//     else
//     {
//         /* 3B. 已在电流闭环运行中：若发生跨零换向，需先失能电流环复位PI积分项，完成死区换向后再重新使能 */
//         if (s_tModeCtx.eMotorDir != eTargetDir)
//         {
//             CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false);
//             s_tModeCtx.eMotorDir = eTargetDir;
//             BLDC_CtrlSetDirection(eTargetDir);
//             CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, fAbsTargetMa);
//             CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, true);
//         }
//         else
//         {
//             /* 同向调流：直接平滑更新目标电流值，由电流环内部斜坡发生器平稳过渡 */
//             CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, fAbsTargetMa);
//         }
//     }
// }

// /**
//  * @brief  根据当前激活模式对给定值执行正向递增或负向递减并立即生效
//  * @note   内置双向对称限幅保护，确保设定值始终处于安全额定范围内
//  * @param  i8DirectionSign: 步进方向符号（+1 表示 KEY1 正向递增，-1 表示 KEY2 负向递减）
//  * @retval 无
//  */
// static void SetMode_PrvStepTarget(int8_t i8DirectionSign)
// {
//     if (s_tModeCtx.eCtrlMode == CTRL_MODE_OPEN_LOOP)
//     {
//         /* 模式1：按步长增减开环CCR，并限制在 [-OPEN_LOOP_MAX_CCR, +OPEN_LOOP_MAX_CCR] 区间 */
//         s_tModeCtx.i32OpenLoopCcr += (int32_t)i8DirectionSign * OPEN_LOOP_CCR_STEP;
//         if (s_tModeCtx.i32OpenLoopCcr > OPEN_LOOP_MAX_CCR)
//         {
//             s_tModeCtx.i32OpenLoopCcr = OPEN_LOOP_MAX_CCR;
//         }
//         else if (s_tModeCtx.i32OpenLoopCcr < -OPEN_LOOP_MAX_CCR)
//         {
//             s_tModeCtx.i32OpenLoopCcr = -OPEN_LOOP_MAX_CCR;
//         }

//         /* 将更新后的有符号CCR下发至硬件执行 */
//         SetMode_PrvApplyOpenLoopCcr(s_tModeCtx.i32OpenLoopCcr);
//     }
//     else if (s_tModeCtx.eCtrlMode == CTRL_MODE_CURRENT_LOOP)
//     {
//         /* 模式2：按步长增减目标电流(mA)，并限制在 [-CURR_LOOP_MAX_TARGET_MA, +CURR_LOOP_MAX_TARGET_MA] 区间 */
//         s_tModeCtx.fTargetCurrMa += (float)i8DirectionSign * CURR_LOOP_KEY_STEP_MA;
//         if (s_tModeCtx.fTargetCurrMa > CURR_LOOP_MAX_TARGET_MA)
//         {
//             s_tModeCtx.fTargetCurrMa = CURR_LOOP_MAX_TARGET_MA;
//         }
//         else if (s_tModeCtx.fTargetCurrMa < -CURR_LOOP_MAX_TARGET_MA)
//         {
//             s_tModeCtx.fTargetCurrMa = -CURR_LOOP_MAX_TARGET_MA;
//         }

//         /* 将更新后的有符号目标电流下发至电流闭环控制器 */
//         SetMode_PrvApplyCurrentLoopTarget(s_tModeCtx.fTargetCurrMa);
//     }
// }

// /* ============================ 工业规范化对外接口实现 ====================== */

// /**
//  * @brief  初始化双模式上下文并配置电流闭环控制器参数
//  * @note   必须在 BLDC_CtrlInit() 启动 TIM7 50us中断之前调用，确保电流环上下文已就绪，
//  *         默认上电进入开环模式（CTRL_MODE_OPEN_LOOP）且电机处于停机状态
//  * @param  ptCurrLoop: 指向 main.c 中分配的电流环控制器上下文结构体指针
//  * @retval 无
//  */
// void SetMode_Init(CurrentLoop_Ctx_t *ptCurrLoop)
// {
//     if (ptCurrLoop == NULL)
//     {
//         return;
//     }

//     /* 1. 绑定外部电流环实例并初始化模块私有上下文 */
//     s_tModeCtx.ptCurrLoop       = ptCurrLoop;
//     s_tModeCtx.eCtrlMode        = CTRL_MODE_OPEN_LOOP;
//     s_tModeCtx.eMotorDir        = BLDC_DIR_CW;
//     s_tModeCtx.i32OpenLoopCcr   = 0L;
//     s_tModeCtx.bOpenLoopRunning = false;
//     s_tModeCtx.fTargetCurrMa    = 0.0f;

//     /* 2. 初始化电流闭环PI控制器核心参数（采样周期50us、PWM满量程CCR=4200、最大电流限幅1500mA） */
//     CurrentLoop_Init(s_tModeCtx.ptCurrLoop,
//                      CURR_LOOP_PERIOD_SEC,
//                      (uint16_t)BLDC_PWM_PERIOD_TICKS,
//                      CURR_LOOP_MAX_TARGET_MA);

//     /* 3. 配置电流给定斜坡速率与电流采样一阶低通滤波系数（1.0f表示直通无额外滞后） */
//     CurrentLoop_ConfigFilterAndRamp(s_tModeCtx.ptCurrLoop, CURR_LOOP_RAMP_50US_MA, 1.0f);
// }

// /**
//  * @brief  安全切换到指定的运行控制模式并同步更新LED状态指示
//  * @note   运行中切换模式时，强制先关断功率桥臂并等待电机惯性停稳，避免带载带速切换引起母线反电动势冲击
//  * @param  eNewMode:       目标控制模式 (CTRL_MODE_OPEN_LOOP / CTRL_MODE_CURRENT_LOOP)
//  * @param  bWaitMotorStop: true-切断功率级后阻塞等待设定延时使电机完全静止；false-立即切入（仅用于上电初始化）
//  * @retval 无
//  */
// void SetMode_SwitchTo(CtrlMode_e eNewMode, bool bWaitMotorStop)
// {
//     /* 非法枚举值越界保护，默认回退至开环模式 */
//     if (eNewMode >= CTRL_MODE_MAX)
//     {
//         eNewMode = CTRL_MODE_OPEN_LOOP;
//     }

//     /* 1. 立即安全停机并清零所有历史给定值 */
//     SetMode_PrvSafeStopAndResetAll();

//     /* 2. 若需等待电机机械惯性停转，执行延时缓冲（如300ms） */
//     if (bWaitMotorStop)
//     {
//         HAL_Delay(MODE_SWITCH_STOP_DELAY_MS);
//     }

//     /* 3. 更新当前激活模式并刷新对应LED指示灯 */
//     s_tModeCtx.eCtrlMode = eNewMode;
//     SetMode_PrvUpdateModeLeds(eNewMode);
// }

// /**
//  * @brief  按顺序循环切换下一个控制模式（开环模式 -> 电流闭环模式 -> 开环模式）
//  * @note   内部自动启用停机等待保护（bWaitMotorStop = true）
//  * @param  无
//  * @retval 无
//  */
// void SetMode_SwitchNext(void)
// {
//     CtrlMode_e eNextMode = (CtrlMode_e)(((uint8_t)s_tModeCtx.eCtrlMode + 1U) % (uint8_t)CTRL_MODE_MAX);
//     SetMode_SwitchTo(eNextMode, true);
// }

// /**
//  * @brief  模式管理主循环任务（处理软件过流联锁与KEY0/KEY1/KEY2按键事件）
//  * @note   放置于 main() 的 while(1) 主循环中周期调用
//  * @param  无
//  * @retval 无
//  */
// void SetMode_TaskProcess(void)
// {
//     /* 1. 优先执行软件过流故障安全联动检查，确保异常第一时间切断输出 */
//     SetMode_PrvCheckFaultInterlock();

//     /* 2. 独立按键单次扫描（不支持连按，每按一次仅触发一步调节）与事件分发 */
//     BspKeyVal_e eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

//     switch (eKeyVal)
//     {
//     case BSP_KEY0_PRES:
//         /* KEY0按下：安全停机 -> 延迟等待停稳 -> 循环切换模式1/模式2 */
//         SetMode_SwitchNext();
//         break;

//     case BSP_KEY1_PRES:
//         /* KEY1按下：当前模式给定值正向递增（>0正转加速，<0反转减速） */
//         SetMode_PrvStepTarget(1);
//         break;

//     case BSP_KEY2_PRES:
//         /* KEY2按下：当前模式给定值负向递减（<0反转加速，>0正转减速） */
//         SetMode_PrvStepTarget(-1);
//         break;

//     default:
//         /* 无有效按键事件 */
//         break;
//     }
// }

// /**
//  * @brief  获取当前系统运行控制模式
//  * @param  无
//  * @retval CtrlMode_e 当前激活的控制模式 (CTRL_MODE_OPEN_LOOP / CTRL_MODE_CURRENT_LOOP)
//  */
// CtrlMode_e SetMode_GetCurrentMode(void)
// {
//     return s_tModeCtx.eCtrlMode;
// }

// /**
//  * @brief  获取当前电机目标旋转方向
//  * @param  无
//  * @retval BldcDir_e 电机方向 (BLDC_DIR_CW / BLDC_DIR_CCW)
//  */
// BldcDir_e SetMode_GetMotorDir(void)
// {
//     return s_tModeCtx.eMotorDir;
// }

// /**
//  * @brief  获取供 VOFA+ 上位机遥测发送的目标转速与有符号目标电流
//  * @note   当前工程仅包含开环与电流单闭环（无速度外环），故目标转速固定输出 0
//  * @param  pi32TargetRpm:  输出参数，指向目标转速 (RPM) 接收变量的指针（允许传NULL）
//  * @param  pfTargetCurrMa: 输出参数，指向有符号目标电流 (mA) 接收变量的指针（允许传NULL）
//  * @retval 无
//  */
// void SetMode_GetVofaTargets(int32_t *pi32TargetRpm, float *pfTargetCurrMa)
// {
//     if (pi32TargetRpm != NULL)
//     {
//         *pi32TargetRpm = 0L;
//     }

//     if (pfTargetCurrMa != NULL)
//     {
//         *pfTargetCurrMa = s_tModeCtx.fTargetCurrMa;
//     }
// }


