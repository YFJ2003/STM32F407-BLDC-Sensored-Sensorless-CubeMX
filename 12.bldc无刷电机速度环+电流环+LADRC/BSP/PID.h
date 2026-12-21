/**
 * @file    PID.h
 * @brief   数字 PID 控制器头文件（支持位置式与增量式双模式、微分先行、前馈与抗饱和）
 * @author  
 * @date    2026-09-22
 * @version V1.1
 *
 * @note    使用流程说明：
 *          1. 定义 PID_Controller 结构体实例；
 *          2. 调用 PID_Init() 初始化基础增益与输出限幅；
 *          3. 按实际需求调用 PID_SetSampleTime()、PID_SetMode()、PID_SetFeedforward() 等可选配置接口；
 *          4. 在固定周期定时器中断或控制任务中周期性调用 PID_Compute() 获取控制量。
 */

#ifndef __PID_H                     // 头文件保护宏判断：若尚未定义 __PID_H，则编译以下内容（防止重复包含）
#define __PID_H                     // 定义头文件保护宏 __PID_H

#ifdef __cplusplus                  // 判断当前是否为 C++ 编译器环境
extern "C" {                        // 若在 C++ 中引用本头文件，强制按 C 语言规则进行符号链接，避免函数名修饰不匹配
#endif                              // 结束 __cplusplus 条件编译块

/* ========================================== 1. 枚举与结构体定义 ========================================== */

/**
 * @brief   PID 控制算法工作模式枚举
 * @note    两种模式的 Kp/Ki/Kd 物理含义一致，调用 PID_SetMode() 切换时无需重新整定参数
 */
typedef enum {                                                                      // 定义 PID 工作模式枚举类型开始
    PID_MODE_POSITIONAL  = 0,   /**< 位置式 PID：u(k) = Kp×e(k) + Ki×Σ[e×dt] - Kd×[y(k)-y(k-1)]/dt + Kff×target */
    PID_MODE_INCREMENTAL = 1    /**< 增量式 PID：Δu(k) = Kp×[e(k)-e(k-1)] + Ki×e(k)×dt - Kd×[y(k)-2y(k-1)+y(k-2)]/dt */
} PID_Mode_t;                                                                       // 定义 PID 工作模式枚举类型结束，命名为 PID_Mode_t

/**
 * @brief   PID 控制器核心实例结构体
 * @note    包含用户配置参数、实时输入输出变量以及内部历史状态队列；多路控制时每路独立实例化一个结构体即可
 */
typedef struct                                                                      // 定义 PID 控制器结构体开始
{                                                                                   // 结构体成员定义体开始
    /* ---- 第一部分：用户可调核心参数与限幅配置 ---- */
    float Kp;                   /**< 比例系数：决定对当前偏差 e(k) 的即时响应力度（无量纲或 输出/误差） */
    float Ki;                   /**< 积分系数：决定消除稳态误差的速度（单位：输出/(误差·秒)，计算时已乘以 dt） */
    float Kd;                   /**< 微分系数：决定抑制超调与振荡的阻尼力度（单位：输出/(反馈变化率/秒)，计算时已除以 dt） */
    float Kff;                  /**< 前馈系数：输出直接叠加 Kff×target，目标值变化时输出立即响应，不经过积分器（默认 0 关闭） */

    PID_Mode_t mode;            /**< 当前控制模式：PID_MODE_POSITIONAL（位置式）或 PID_MODE_INCREMENTAL（增量式） */

    float output_max;           /**< 控制器总输出上限：位置式与增量式的最终输出均会被钳位不超过此值 */
    float output_min;           /**< 控制器总输出下限：位置式与增量式的最终输出均会被钳位不低于此值 */
    float integral_limit;       /**< 积分项限幅阈值：限制位置式积分累加值 Σ(e×dt) 的最大幅值，防止积分深度饱和 */
    float integral_sep;         /**< 积分分离阈值：当 |e(k)| > integral_sep 时暂停同向积分增长；设为 <= 0 表示关闭此功能 */
    float dt;                   /**< 控制采样周期（单位：秒）：默认 1.0f，实际使用必须通过 PID_SetSampleTime() 设为真实周期 */

    /* ---- 第二部分：实时目标值与反馈值快照 ---- */
    float target;               /**< 当前拍设定的目标期望值（Setpoint） */
    float actual;               /**< 当前拍传感器采集的实际反馈值（Process Variable / Measurement） */

    /* ---- 第三部分：控制器内部动态状态与历史队列（由算法自动维护，勿手动随意篡改） ---- */
    float error;                /**< 当前拍控制偏差：e(k) = target - actual */
    float error_prev;           /**< 上一拍控制偏差：e(k-1)，供增量式 PID 计算比例增量 [e(k) - e(k-1)] 使用 */
    float error_prev2;          /**< 上两拍控制偏差：e(k-2)，用于保留完整历史状态队列 */
    float feedback_prev;        /**< 上一拍实际反馈值：y(k-1)，供位置式微分先行项 [y(k) - y(k-1)] 使用 */
    float feedback_prev2;       /**< 上两拍实际反馈值：y(k-2)，供增量式微分先行二阶差分项 [y(k) - 2y(k-1) + y(k-2)] 使用 */
    float output;               /**< 当前拍最终计算并限幅后的控制器输出值 */
    float integral;             /**< 位置式专用：带限幅的积分累加值 Σ[e(k)×dt] */
    float accumulated;          /**< 增量式专用：反馈控制部分的历史输出累加值（钳位在 [output_min - ff, output_max - ff]） */
    unsigned char initialized;  /**< 首拍初始化标志：0 表示刚上电或刚复位，下次计算将预装历史值以消除首拍微分/比例冲击；1 表示已正常运行 */
} PID_Controller;                                                                   // 结构体定义体结束，类型别名为 PID_Controller

/* ========================================== 2. 对外接口函数声明 ========================================== */

/**
 * @brief   初始化 PID 控制器实例
 * @param   pid         指向待初始化的 PID_Controller 结构体指针
 * @param   Kp          比例增益系数
 * @param   Ki          积分增益系数
 * @param   Kd          微分增益系数
 * @param   out_max     控制器输出上限
 * @param   out_min     控制器输出下限
 * @param   int_limit   积分累加幅值上限（位置式有效）
 * @note    初始化默认采用位置式模式（PID_MODE_POSITIONAL）、采样周期 dt = 1.0s、前馈与积分分离均关闭
 * @return  无
 */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,                    // 初始化函数声明第1行：传入实例指针与 P/I/D 三项参数
              float out_max, float out_min, float int_limit);                       // 初始化函数声明第2行：传入输出上下限与积分限幅阈值

/**
 * @brief   执行单拍 PID 控制律计算
 * @param   pid         指向 PID_Controller 结构体指针
 * @param   target      当前周期目标设定值
 * @param   actual      当前周期实际反馈值
 * @note    根据 pid->mode 自动切换位置式或增量式算法，输出严格限制在 [output_min, output_max] 内
 * @return  本周期计算得到的最终控制输出值（若 pid 为 NULL 则返回 0.0f）
 */
float PID_Compute(PID_Controller *pid, float target, float actual);                 // 核心计算函数声明：输入目标与反馈，返回控制输出

/**
 * @brief   重置 PID 控制器内部动态状态
 * @param   pid         指向 PID_Controller 结构体指针
 * @note    清空输出、积分累加器及所有历史误差/反馈记录，并将 initialized 置 0；保留 Kp/Ki/Kd、模式、限幅和 dt 配置
 * @return  无
 */
void PID_Reset(PID_Controller *pid);                                                // 状态复位函数声明：清除历史累计包袱

/**
 * @brief   切换 PID 控制算法模式（位置式 <-> 增量式）
 * @param   pid         指向 PID_Controller 结构体指针
 * @param   mode        目标工作模式（PID_MODE_POSITIONAL 或 PID_MODE_INCREMENTAL）
 * @note    切换模式内部会自动调用 PID_Reset() 清空历史状态，防止模式跳变引起输出冲击
 * @return  无
 */
void PID_SetMode(PID_Controller *pid, PID_Mode_t mode);                             // 模式切换函数声明：动态切换控制算法

/**
 * @brief   在运行状态下在线修改 PID 三项增益参数
 * @param   pid         指向 PID_Controller 结构体指针
 * @param   Kp          新的比例系数
 * @param   Ki          新的积分系数
 * @param   Kd          新的微分系数
 * @note    修改立即在下一拍 PID_Compute() 中生效，不会清零已有积分状态（适合在线调参）
 * @return  无
 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd);             // 在线调参函数声明：动态更新 Kp、Ki、Kd

/**
 * @brief   在运行状态下动态修改控制器输出上下限
 * @param   pid         指向 PID_Controller 结构体指针
 * @param   out_max     新的输出上限值
 * @param   out_min     新的输出下限值
 * @note    位置式和增量式的输出限幅及抗饱和边界均会同步更新
 * @return  无
 */
void PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min);        // 输出限幅设置函数声明：动态调整输出安全边界

/**
 * @brief   设置目标值前馈控制系数
 * @param   pid         指向 PID_Controller 结构体指针
 * @param   Kff         前馈增益系数（最终输出额外叠加 Kff × target，设为 0.0f 表示关闭前馈）
 * @note    前馈通道独立于误差积分，可显著提升动态跟踪响应速度并减轻积分器负担
 * @return  无
 */
void PID_SetFeedforward(PID_Controller *pid, float Kff);                            // 前馈系数设置函数声明：配置前馈补偿增益

/**
 * @brief   设置 PID 控制器的实际采样控制周期
 * @param   pid         指向 PID_Controller 结构体指针
 * @param   dt_s        控制周期（单位：秒），必须大于 0.0f；若 dt_s <= 0.0f 则直接忽略
 * @note    必须与实际定时器中断周期保持一致，否则积分与微分的时间尺度将出现偏差
 * @return  无
 */
void PID_SetSampleTime(PID_Controller *pid, float dt_s);                            // 采样周期设置函数声明：配置离散化时间步长 dt

/**
 * @brief   设置积分分离误差阈值
 * @param   pid         指向 PID_Controller 结构体指针
 * @param   threshold   积分分离阈值（当 |error| > threshold 且同向时暂停积分；设为 <= 0.0f 则关闭此功能）
 * @note    适用于大阶跃设定值场景，可有效抑制启动阶段的积分过度累积与大幅超调
 * @return  无
 */
void PID_SetIntegralSeparation(PID_Controller *pid, float threshold);               // 积分分离阈值设置函数声明：配置大误差积分屏蔽门限

/**
 * @brief   获取控制器最近一次计算得到的控制输出值
 * @param   pid         指向只读 PID_Controller 结构体指针
 * @note    仅读取缓存值，不会触发新的 PID 运算或修改内部状态
 * @return  当前保存的控制输出值；若 pid 为 NULL 则返回 0.0f
 */
float PID_GetOutput(const PID_Controller *pid);                                     // 输出查询函数声明：只读获取当前控制量

/**
 * @brief   获取控制器最近一次计算得到的控制偏差
 * @param   pid         指向只读 PID_Controller 结构体指针
 * @note    仅读取缓存值，偏差定义为 target - actual
 * @return  当前保存的控制误差值；若 pid 为 NULL 则返回 0.0f
 */
float PID_GetError(const PID_Controller *pid);                                      // 误差查询函数声明：只读获取当前偏差值

#ifdef __cplusplus                  // 判断是否开启了 C++ extern "C" 块
}                                   // 结束 extern "C" 作用域大括号
#endif                              // 结束 __cplusplus 条件编译块

#endif /* __PID_H */                // 结束头文件重复包含保护宏 #ifndef __PID_H


