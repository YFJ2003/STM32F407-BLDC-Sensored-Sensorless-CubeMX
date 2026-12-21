/**
 * @file    PID.c
 * @brief   通用数字 PID 控制器实现文件（支持位置式与增量式双模式）
 * @author  
 * @date    2026-11-16
 * @version V1.2
 *
 * @details
 * ============================================================================
 * 【数字 PID 算法特性与双模式说明】
 * ============================================================================
 * 1. 参数量纲一致性：
 *    - 支持位置式（PID_MODE_POSITIONAL）与增量式（PID_MODE_INCREMENTAL）两种模式，
 *      可通过 PID_SetMode() 切换（切换时自动调用 PID_Reset() 清空历史状态）。
 *    - 两种模式的 Kp、Ki、Kd 物理含义完全一致（Ki、Kd 计算时已按控制周期 dt 折算），
 *      切换模式无需重新整定参数。
 * 2. 微分先行（D-on-Measurement）：
 *    - 两种模式的 D 项均仅作用于反馈测量值 y(k)，目标设定值突变时不会产生微分冲击尖峰。
 * 3. 前馈补偿通道（Feedforward）：
 *    - 两种模式共用独立前馈项 u_ff(k) = Kff × target，直接叠加至输出端以提升动态响应，
 *      不参与误差积分累积，且增量式累加器会自动扣除前馈量进行动态钳位。
 * 4. 位置式 PID 算法（PID_MODE_POSITIONAL）：
 *    - 控制律公式：
 *        u(k) = Kp×e(k) + Ki×Σ[e(k)×dt] - Kd×[y(k)-y(k-1)]/dt + Kff×target
 *    - 抗饱和策略：积分独立限幅（integral_limit） + 输出饱和且误差同向时冻结积分
 *                  （遇限削弱 Clamping） + 可选积分分离（integral_sep）。
 *    - 适用场景  ：【电流内环】等需要直接建立稳态输出基准（如反电势+压降占空比）、
 *                  且要求零给定时能够立即清零积分关断的快速内环。
 * 5. 增量式 PID 算法（PID_MODE_INCREMENTAL）：
 *    - 控制律公式：
 *        Δu(k)    = Kp×[e(k)-e(k-1)] + Ki×e(k)×dt - Kd×[y(k)-2y(k-1)+y(k-2)]/dt
 *        u_acc(k) = Clamp(u_acc(k-1) + Δu(k), output_min - u_ff, output_max - u_ff)
 *        u(k)     = Clamp(u_acc(k) + u_ff, output_min, output_max)
 *    - 抗饱和策略：反馈输出累加器（accumulated）动态钳位在扣除前馈后的有效输出区间内；
 *                  增量模式下不启用积分分离，避免强扰动掉速且 Δe=0 时发生 Δu=0 死锁。
 *    - 适用场景  ：【速度外环】、位置单环等需要无扰动在线调参、输出平滑累加且天然防
 *                  积分深度饱和的闭环环节。
 * ============================================================================
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 */

#include "PID.h"    // 引入 PID 控制器头文件（包含 PID_Controller 结构体、模式枚举及接口声明）
#include <string.h> // 引入标准字符串内存库（提供 memset 清零函数及 NULL 空指针宏定义）

/**
 * @brief   数值限幅辅助函数（内部静态函数）
 * @param   value   待限幅的原始浮点数
 * @param   min     允许的最小下限值
 * @param   max     允许的最大上限值
 * @return  限幅后处于 [min, max] 区间内的浮点数
 */
static float PID_Clamp(float value, float min, float max) // 定义静态限幅函数，仅限本源文件内部调用
{                                                         // PID_Clamp 函数体开始
    // 【步骤 1】上限截断检查
    if (value > max)                                      // 判断当前输入值是否超过最大允许上限 max
        return max;                                       // 若超过上限，则直接返回上限值 max

    // 【步骤 2】下限截断检查
    if (value < min)                                      // 判断当前输入值是否低于最小允许下限 min
        return min;                                       // 若低于下限，则直接返回下限值 min

    // 【步骤 3】合法范围返回
    return value;                                         // 若未超出上下限范围，则原样返回原始值 value
}                                                         // PID_Clamp 函数体结束

/**
 * @brief   初始化 PID 控制器（默认配置为位置式模式）
 * @param   pid         PID 控制器结构体指针
 * @param   Kp          比例增益系数
 * @param   Ki          积分增益系数
 * @param   Kd          微分增益系数
 * @param   out_max     控制器输出上限
 * @param   out_min     控制器输出下限
 * @param   int_limit   积分项绝对值限幅阈值（仅位置式积分器使用）
 * @note    默认控制周期 dt = 1.0 s，积分分离默认关闭；如需修改可调用 PID_SetSampleTime / PID_SetIntegralSeparation
 * @return  无
 */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd, // 初始化函数签名第1行：传入实例指针与 P/I/D 系数
              float out_max, float out_min, float int_limit)     // 初始化函数签名第2行：传入输出上下限与积分限幅值
{                                                                // PID_Init 函数体开始
    // 【步骤 1】空指针安全校验
    if (pid == NULL)                                             // 检查传入的 PID 结构体指针是否为空指针
        return;                                                  // 若为空指针则立即返回，防止非法内存访问

    // 【步骤 2】清零结构体所有状态与历史数据
    memset(pid, 0, sizeof(PID_Controller));                      // 将整个 PID_Controller 结构体内存按字节清零（清空历史误差、积分等）

    // 【步骤 3】写入核心 PID 三项增益参数
    pid->Kp = Kp;                                                // 设置比例系数 Kp（决定对当前偏差的即时响应力度）
    pid->Ki = Ki;                                                // 设置积分系数 Ki（决定消除系统稳态误差的累积快慢）
    pid->Kd = Kd;                                                // 设置微分系数 Kd（决定抑制超调与振荡的阻尼力度）

    // 【步骤 4】设置默认工作模式与限幅边界
    pid->mode = PID_MODE_POSITIONAL;                             // 设置默认控制算法为位置式 PID 模式
    pid->output_max = out_max;                                   // 设置控制器最终输出的最大上限值
    pid->output_min = out_min;                                   // 设置控制器最终输出的最小下限值
    pid->integral_limit = int_limit;                             // 设置位置式积分项的独立限幅阈值（防止积分深度饱和）

    // 【步骤 5】设置辅助控制功能的默认值
    pid->integral_sep = 0.0f;                                    // 将积分分离阈值初始化为 0.0f（默认关闭积分分离）
    pid->dt = 1.0f;                                              // 将采样控制周期初始化为 1.0 秒（实际工程中需按定时器周期重写）
}                                                                // PID_Init 函数体结束

/**
 * @brief   执行一次 PID 核心计算（根据当前 mode 自动选择位置式或增量式算法）
 * @param   pid     PID 控制器结构体指针
 * @param   target  当前周期的设定目标值
 * @param   actual  当前周期的传感器实际反馈值
 * @note    输出始终被限幅在 [output_min, output_max] 范围内
 * @return  本周期计算得到的最终 PID 控制输出值
 */
float PID_Compute(PID_Controller *pid, float target, float actual) // PID 核心计算函数定义：接收目标值与反馈值并返回控制量
{                                                                  // PID_Compute 函数体开始
    // 【步骤 1】指针有效性检查
    if (pid == NULL)                                               // 检查控制器结构体指针是否为空
        return 0.0f;                                               // 若为空则安全返回 0.0f，避免程序崩溃

    // 【步骤 2】计算当前误差并保存采样快照
    float error = target - actual;                                 // 计算本拍控制误差：误差 = 设定目标值 - 实际反馈值
    pid->target = target;                                          // 记录当前目标值到结构体中，供调试或外部查询
    pid->actual = actual;                                          // 记录当前反馈值到结构体中，供调试或外部查询
    pid->error = error;                                            // 记录当前误差值到结构体中，便于监控系统收敛状态

    // 【步骤 3】冷启动或复位后的首拍历史状态预装
    if (!pid->initialized)                                         // 判断控制器是否处于复位后的第一次计算（未初始化历史状态）
    {                                                              // 首拍预装代码块开始
        pid->error_prev = error;                                   // 将上一拍误差预装为当前误差，消除增量式首拍比例项突变
        pid->error_prev2 = error;                                  // 将上两拍误差预装为当前误差，保持历史队列一致性
        pid->feedback_prev = actual;                               // 将上一拍反馈值预装为当前反馈值，防止首次微分项出现巨大尖峰
        pid->feedback_prev2 = actual;                              // 将上两拍反馈值预装为当前反馈值，防止增量式二阶差分产生冲击
        pid->initialized = 1U;                                     // 将初始化标志置为 1，确保后续采样周期不再触发预装
    }                                                              // 首拍预装代码块结束

    // 【步骤 4】计算前馈控制量（位置式与增量式共用）
    float ff_term = pid->Kff * target;                             // 计算前馈分量 = 前馈系数 × 目标值（直接叠加到输出，不参与积分）

    // 【步骤 5】根据配置的工作模式分支执行对应 PID 算法
    if (pid->mode == PID_MODE_INCREMENTAL)                         // 判断当前是否处于增量式 PID 模式
    {                                                              // 增量式 PID 算法分支开始
        // 【步骤 5.1 - 增量式】计算积分增量并执行积分分离判断
        float ki_delta = pid->Ki * error * pid->dt;                // 计算标准积分增量：Ki × 当前误差 × 控制周期 dt
        if ((pid->integral_sep > 0.0f) &&                          // 条件1：已开启积分分离功能（阈值大于 0）
            (error > pid->integral_sep || error < -pid->integral_sep) && // 条件2：当前误差的绝对值超过了设定的积分分离阈值
            ((error * pid->accumulated) >= 0.0f))                  // 条件3：当前误差与已累加输出同号（继续累加会加剧超调）
        {                                                          // 增量式积分分离屏蔽代码块开始
            ki_delta = 0.0f;                                       // 大误差且同向时清零本拍积分增量，仅由 P 和 D 快速响应；若反向则允许积分帮助回调
        }                                                          // 增量式积分分离屏蔽代码块结束

        // 【步骤 5.2 - 增量式】计算本周期控制输出增量 Δu(k)
        float delta = pid->Kp * (error - pid->error_prev) +        // 比例增量项：Kp × [e(k) - e(k-1)]
                      ki_delta -                                   // 加上经过分离处理的积分增量项：Ki × e(k) × dt
                      pid->Kd * (actual - 2.0f * pid->feedback_prev + pid->feedback_prev2) / pid->dt; // 减去反馈二阶差分微分项：Kd × [y(k) - 2y(k-1) + y(k-2)] / dt

        // 【步骤 5.3 - 增量式】累加增量并执行扣除前馈后的动态抗饱和钳位
        pid->accumulated = PID_Clamp(pid->accumulated + delta,     // 将本拍增量累加到历史反馈输出累加器上
                                     pid->output_min - ff_term,    // 累加器下限设为“总输出下限 - 前馈项”，防止输出饱和时继续向负方向无效累加
                                     pid->output_max - ff_term);   // 累加器上限设为“总输出上限 - 前馈项”，防止输出饱和时继续向正方向无效累加

        // 【步骤 5.4 - 增量式】合成前馈分量并对总输出进行最终限幅
        pid->output = PID_Clamp(pid->accumulated + ff_term, pid->output_min, pid->output_max); // 叠加前馈分量后限制最终输出在 [output_min, output_max] 内
    }                                                              // 增量式 PID 算法分支结束
    else                                                           // 否则执行位置式 PID 算法分支（PID_MODE_POSITIONAL）
    {                                                              // 位置式 PID 算法分支开始
        // 【步骤 5.1 - 位置式】计算比例项 P 与微分项 D（D 项仅对反馈值微分）
        float p_term = pid->Kp * error;                            // 计算比例项输出：Kp × 当前误差 e(k)
        float d_term = -pid->Kd * (actual - pid->feedback_prev) / pid->dt; // 计算微分项输出：-Kd × [y(k) - y(k-1)] / dt（抑制反馈变化过快）

        // 【步骤 5.2 - 位置式】执行积分分离判断与积分项累加
        float integral = pid->integral;                            // 取出上一拍保存的积分累加值到局部变量
        if ((pid->integral_sep <= 0.0f) ||                         // 条件1：未启用积分分离（阈值小于等于 0）
            (error <= pid->integral_sep && error >= -pid->integral_sep) || // 条件2：当前误差处于积分分离阈值区间内
            ((error * integral) < 0.0f))                           // 条件3：当前误差与已有积分值异号（累加能消除旧积分、抑制超调）
        {                                                          // 位置式允许积分代码块开始
            integral += error * pid->dt;                           // 执行矩形积分累加：integral = integral + e(k) × dt
        }                                                          // 位置式允许积分代码块结束
        integral = PID_Clamp(integral, -pid->integral_limit, pid->integral_limit); // 将积分累加值限制在 [-integral_limit, +integral_limit] 之间

        // 【步骤 5.3 - 位置式】试算未限幅前的总控制输出
        float output = p_term + pid->Ki * integral + d_term + ff_term; // 将比例项、积分项、微分项与前馈项相加，得到预计算输出

        // 【步骤 5.4 - 位置式】遇限削弱抗积分饱和（输出已饱和且误差仍推向饱和侧时冻结积分）
        if ((output > pid->output_max && error > 0.0f) ||          // 判断是否正向超出输出上限且误差仍为正（继续积分会恶化正向饱和）
            (output < pid->output_min && error < 0.0f))            // 或判断是否负向低于输出下限且误差仍为负（继续积分会恶化负向饱和）
        {                                                          // 位置式抗饱和冻结积分代码块开始
            integral = pid->integral;                              // 丢弃本拍新增的积分量，恢复为上一拍的旧积分值
            output = p_term + pid->Ki * integral + d_term + ff_term; // 使用冻结后的旧积分值重新计算当前控制输出
        }                                                          // 位置式抗饱和冻结积分代码块结束

        // 【步骤 5.5 - 位置式】保存本拍最终积分状态并执行输出限幅
        pid->integral = integral;                                  // 将确认后的积分累加值写回结构体中持久保存
        pid->output = PID_Clamp(output, pid->output_min, pid->output_max); // 将最终控制输出限幅在 [output_min, output_max] 区间内
    }                                                              // 位置式 PID 算法分支结束

    // 【步骤 6】滚动更新历史误差与历史反馈队列
    pid->feedback_prev2 = pid->feedback_prev;                      // 将上一拍反馈值滚动保存为上两拍反馈值 y(k-2)
    pid->feedback_prev = actual;                                   // 将当前反馈值保存为上一拍反馈值 y(k-1)
    pid->error_prev2 = pid->error_prev;                            // 将上一拍误差滚动保存为上两拍误差 e(k-2)
    pid->error_prev = error;                                       // 将当前误差保存为上一拍误差 e(k-1)

    // 【步骤 7】返回最终控制量
    return pid->output;                                            // 返回本周期计算完成的最终 PID 输出值
}                                                                  // PID_Compute 函数体结束

/**
 * @brief   重置 PID 控制器内部动态状态
 * @param   pid     PID 控制器结构体指针
 * @note    仅清除输出、积分累加器及历史采样队列，保留 Kp/Ki/Kd、工作模式、限幅和 dt 等配置参数
 * @return  无
 */
void PID_Reset(PID_Controller *pid)                                // 定义状态重置函数，用于模式切换或停机重启时清空历史包袱
{                                                                  // PID_Reset 函数体开始
    // 【步骤 1】空指针安全检查
    if (pid == NULL)                                               // 检查控制器指针是否为空
        return;                                                  // 指针为空则直接返回

    // 【步骤 2】清零输出与各类积分/增量累加器
    pid->output = 0.0f;                                            // 将当前控制输出清零
    pid->integral = 0.0f;                                          // 将位置式 PID 的积分累加器清零
    pid->accumulated = 0.0f;                                       // 将增量式 PID 的输出累加器清零

    // 【步骤 3】清零历史误差与历史反馈记录
    pid->error = 0.0f;                                             // 将当前误差清零
    pid->error_prev = 0.0f;                                        // 将上一拍误差历史清零
    pid->error_prev2 = 0.0f;                                       // 将上两拍误差历史清零
    pid->feedback_prev = 0.0f;                                     // 将上一拍反馈历史清零
    pid->feedback_prev2 = 0.0f;                                    // 将上两拍反馈历史清零

    // 【步骤 4】复位首拍预装标志
    pid->initialized = 0U;                                         // 将初始化标志置 0，确保下次调用 PID_Compute 时重新预装首拍历史
}                                                                  // PID_Reset 函数体结束

/**
 * @brief   切换 PID 控制模式（位置式 <-> 增量式）
 * @param   pid     PID 控制器结构体指针
 * @param   mode    目标工作模式（PID_MODE_POSITIONAL 或 PID_MODE_INCREMENTAL）
 * @note    切换模式会自动调用 PID_Reset() 清空内部历史状态，但保留增益与限幅配置
 * @return  无
 */
void PID_SetMode(PID_Controller *pid, PID_Mode_t mode)             // 定义工作模式切换函数
{                                                                  // PID_SetMode 函数体开始
    // 【步骤 1】空指针安全检查
    if (pid == NULL)                                               // 检查控制器指针是否为空
        return;                                                  // 指针为空则直接返回

    // 【步骤 2】写入新模式并重置内部动态状态
    pid->mode = mode;                                              // 更新控制器工作模式枚举值
    PID_Reset(pid);                                                // 重置内部积分与历史队列，防止旧模式的状态残留引起切换冲击
}                                                                  // PID_SetMode 函数体结束

/**
 * @brief   在运行状态下动态修改 PID 比例、积分、微分增益参数
 * @param   pid     PID 控制器结构体指针
 * @param   Kp      新的比例系数
 * @param   Ki      新的积分系数
 * @param   Kd      新的微分系数
 * @return  无
 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd) // 定义在线整定调参函数
{                                                                  // PID_SetTunings 函数体开始
    // 【步骤 1】空指针检查
    if (pid == NULL)                                               // 检查控制器指针是否为空
        return;                                                  // 指针为空则直接退出

    // 【步骤 2】更新三项核心增益系数
    pid->Kp = Kp;                                                  // 更新比例系数 Kp
    pid->Ki = Ki;                                                  // 更新积分系数 Ki
    pid->Kd = Kd;                                                  // 更新微分系数 Kd
}                                                                  // PID_SetTunings 函数体结束

/**
 * @brief   在运行状态下动态修改控制器的输出上下限
 * @param   pid     PID 控制器结构体指针
 * @param   out_max 新的输出上限值
 * @param   out_min 新的输出下限值
 * @note    位置式和增量式的最终输出均会受此区间钳位限制
 * @return  无
 */
void PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min) // 定义输出限幅修改函数
{                                                                  // PID_SetOutputLimits 函数体开始
    // 【步骤 1】空指针检查
    if (pid == NULL)                                               // 检查控制器指针是否为空
        return;                                                  // 指针为空则直接返回

    // 【步骤 2】更新输出上下限边界
    pid->output_max = out_max;                                     // 更新允许的最大输出上限
    pid->output_min = out_min;                                     // 更新允许的最小输出下限
}                                                                  // PID_SetOutputLimits 函数体结束

/**
 * @brief   设置前馈控制系数
 * @param   pid     PID 控制器结构体指针
 * @param   Kff     前馈增益系数（输出额外叠加 Kff × target，设为 0.0f 表示关闭前馈）
 * @return  无
 */
void PID_SetFeedforward(PID_Controller *pid, float Kff)            // 定义前馈系数配置函数
{                                                                  // PID_SetFeedforward 函数体开始
    // 【步骤 1】空指针检查
    if (pid == NULL)                                               // 检查控制器指针是否为空
        return;                                                  // 指针为空则直接返回

    // 【步骤 2】更新前馈增益
    pid->Kff = Kff;                                                // 设置前馈系数 Kff
}                                                                  // PID_SetFeedforward 函数体结束

/**
 * @brief   设置 PID 控制采样周期（单位：秒）
 * @param   pid     PID 控制器结构体指针
 * @param   dt_s    控制周期（秒），必须大于 0；若小于等于 0 则忽略本次设置
 * @note    Ki 和 Kd 的离散化计算均依赖该采样周期 dt
 * @return  无
 */
void PID_SetSampleTime(PID_Controller *pid, float dt_s)            // 定义控制周期配置函数
{                                                                  // PID_SetSampleTime 函数体开始
    // 【步骤 1】参数合法性校验（防止空指针或非正数周期导致除零错误）
    if (pid == NULL || dt_s <= 0.0f)                               // 检查指针是否为空或采样周期是否小于等于 0
        return;                                                  // 参数非法时直接忽略，保持原有周期不变

    // 【步骤 2】更新采样周期
    pid->dt = dt_s;                                                // 更新控制周期 dt（单位：秒）
}                                                                  // PID_SetSampleTime 函数体结束

/**
 * @brief   设置积分分离误差阈值
 * @param   pid         PID 控制器结构体指针
 * @param   threshold   积分分离阈值（误差绝对值大于该值时暂停同向积分；设为 <= 0 则关闭此功能）
 * @return  无
 */
void PID_SetIntegralSeparation(PID_Controller *pid, float threshold) // 定义积分分离阈值配置函数
{                                                                  // PID_SetIntegralSeparation 函数体开始
    // 【步骤 1】空指针检查
    if (pid == NULL)                                               // 检查控制器指针是否为空
        return;                                                  // 指针为空则直接返回

    // 【步骤 2】更新积分分离阈值
    pid->integral_sep = threshold;                                 // 设置积分分离触发阈值
}                                                                  // PID_SetIntegralSeparation 函数体结束

/**
 * @brief   读取控制器最近一次计算得到的输出值（不触发新的计算）
 * @param   pid     只读 PID 控制器结构体指针
 * @return  当前保存的控制输出值；若指针为空则返回 0.0f
 */
float PID_GetOutput(const PID_Controller *pid)                     // 定义输出值查询函数（const 修饰保证不修改内部状态）
{                                                                  // PID_GetOutput 函数体开始
    return pid ? pid->output : 0.0f;                               // 使用三目运算符安全返回当前输出值，若指针为空则返回 0.0f
}                                                                  // PID_GetOutput 函数体结束

/**
 * @brief   读取控制器最近一次计算得到的控制误差（不触发新的计算）
 * @param   pid     只读 PID 控制器结构体指针
 * @return  当前保存的偏差值（target - actual）；若指针为空则返回 0.0f
 */
float PID_GetError(const PID_Controller *pid)                      // 定义当前误差查询函数（const 修饰保证不修改内部状态）
{                                                                  // PID_GetError 函数体开始
    return pid ? pid->error : 0.0f;                                // 使用三目运算符安全返回当前误差值，若指针为空则返回 0.0f
}                                                                  // PID_GetError 函数体结束


