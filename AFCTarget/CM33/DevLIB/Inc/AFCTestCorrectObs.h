/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCTestCorrectObs.h
 * 描    述 ： AFC-7 M33 速率稳定层函数正确性观察值基础设施（轻量、常开、GDB 直读）
 *           —— 仅增加观测逻辑，不修改任何业务数据流。
 * 版    本 ： V1.00.261030
 *
 * 【使用契约】
 *   1. 总开关 AFC7_DIAG_CORRECTNESS_OBS：不定义即整体被预处理器移除，零开销。
 *   2. obs_corr[] 为 volatile 全局数组，防编译器优化删除；稳定运行后经 GDB 读取，
 *      把「enum 编号 + 物理含义」交给 AI 即可判定函数正确性。
 *   3. 索引用「自然数组编号」enum：0 起为各观察点编号，末尾 OBS_IDX_COUNT 为数组大小，
 *      后续新增观察点只需在 OBS_IDX_COUNT 之前追加一行，obs_corr[] 自动扩容。
 *****************************************************************************/
#ifndef __AFC_TEST_CORRECT_OBS_H__
#define __AFC_TEST_CORRECT_OBS_H__

#include <stdint.h>

/* =========================================================================
 * 正确性观察总开关：定义 AFC7_DIAG_CORRECTNESS_OBS 启用速率稳定层正确性观测。
 * 稳定飞行版本注释掉下面一行即可整体零足迹（obs_corr 符号随之消失）。
 * ========================================================================= */
#define AFC7_DIAG_CORRECTNESS_OBS

#ifdef AFC7_DIAG_CORRECTNESS_OBS

/* ======================= 正确性观察值索引（自然数组编号） ======================= */
typedef enum {
    OBS_IDX_LOOP_CNT = 0,       /* 速率稳定层循环计数        : 验证 2kHz 调度频率 */
    OBS_IDX_42688_READ_OK,      /* ICM42688 读成功计数 : 应随环数递增 */
    OBS_IDX_42688_READ_FAIL,    /* ICM42688 读失败计数 : 应恒为 0 */
    OBS_IDX_20602_READ_OK,      /* ICM20602 读成功计数 */
    OBS_IDX_20602_READ_FAIL,    /* ICM20602 读失败计数 : 应恒为 0 */
    OBS_IDX_ARB_RESULT,         /* 仲裁结果            : 期望 FUSED=0 */
    OBS_IDX_ARB_HOLD_CNT,       /* 仲裁 HOLD 累计      : 应小，>10 触发硬件错误 */
    OBS_IDX_CALIB_PHASE,        /* 标校阶段            : 期望 ARMED */
    OBS_IDX_IMU_FAULT_MASK,     /* 惯组故障掩码        : 应恒为 0 */
    OBS_IDX_42688_STALL_CNT,    /* 42688 原始数据停滞  : 相邻帧 SPI 字节全同，应≈0 */
    OBS_IDX_20602_STALL_CNT,    /* 20602 原始数据停滞  : 应≈0 */
    OBS_IDX_ARB_GYRO_DIV,       /* 仲裁双路陀螺分歧平方距离 (rad/s)²（IEEE-754 float 位模式） */
    OBS_IDX_ARB_ACC_DIV,        /* 仲裁双路加计分歧平方距离 (m/s²)²（IEEE-754 float 位模式） */
    OBS_IDX_ARB_SELECTED_SRC,   /* 仲裁锁定源 0/1/2（0=融合 1=主42688 2=备20602） */
    OBS_IDX_ARB_FAULT_CNT,      /* 仲裁连续分歧帧计数（达 faultConfirmCount 进入锁定） */
    OBS_IDX_ARB_STABLE_CNT,     /* 仲裁连续一致帧计数（达 faultReentryCount 重融合） */
    OBS_IDX_42688_FILTER_NAN_CNT, /* 42688 滤波输出 NaN/Inf 计数 : 应恒为 0 (滤波系数发散) */
    OBS_IDX_20602_FILTER_NAN_CNT, /* 20602 滤波输出 NaN/Inf 计数 : 应恒为 0 */
    /* -- 角速度闭环（AfcRateStabLayerRun）正确性观察点：float 值按 IEEE-754 位模式存 uint32 -- */
    OBS_IDX_RATE_RUN_CNT,       /* 速率环调用计数        : 应随 2kHz 环数递增（= s_rateCtrlObs[4]） */
    OBS_IDX_RATE_GATED_CNT,     /* 速率环门控分支计数    : 解锁前持续增长，解锁后停止（= s_rateCtrlObs[6]） */
    OBS_IDX_RATE_PTERM_R,       /* P 项 Roll  (float 位模式) */
    OBS_IDX_RATE_PTERM_P,       /* P 项 Pitch */
    OBS_IDX_RATE_PTERM_Y,       /* P 项 Yaw */
    OBS_IDX_RATE_ITERM_R,       /* I 项 Roll */
    OBS_IDX_RATE_ITERM_P,
    OBS_IDX_RATE_ITERM_Y,
    OBS_IDX_RATE_DTERM_R,       /* D 项 Roll */
    OBS_IDX_RATE_DTERM_P,
    OBS_IDX_RATE_DTERM_Y,
    OBS_IDX_RATE_AXIS_R,        /* 三轴控制量 axisOutNorm Roll */
    OBS_IDX_RATE_AXIS_P,
    OBS_IDX_RATE_AXIS_Y,
    OBS_IDX_RATE_MOTOR0,        /* 混控输出 motorOutNorm[0..11] */
    OBS_IDX_RATE_MOTOR1,
    OBS_IDX_RATE_MOTOR2,
    OBS_IDX_RATE_MOTOR3,
    OBS_IDX_RATE_MOTOR4,
    OBS_IDX_RATE_MOTOR5,
    OBS_IDX_RATE_MOTOR6,
    OBS_IDX_RATE_MOTOR7,
    OBS_IDX_RATE_MOTOR8,
    OBS_IDX_RATE_MOTOR9,
    OBS_IDX_RATE_MOTOR10,
    OBS_IDX_RATE_MOTOR11,
    OBS_IDX_RATE_CMD_R,         /* 期望角速率 rateSpDegS Roll */
    OBS_IDX_RATE_CMD_P,
    OBS_IDX_RATE_CMD_Y,
    OBS_IDX_RATE_GYRO_R,        /* 反馈角速率 gyroMeasDegS Roll */
    OBS_IDX_RATE_GYRO_P,
    OBS_IDX_RATE_GYRO_Y,
    OBS_IDX_COUNT               /* ← 数组大小（勿删，置于末尾） */
} EObsIdx_t;

/* 正确性观察值数组（定义于 AFCTask.c，仅此一份；volatile 防优化删除） */
extern volatile uint32_t obs_corr[OBS_IDX_COUNT];

#endif /* AFC7_DIAG_CORRECTNESS_OBS */

#endif /* __AFC_TEST_CORRECT_OBS_H__ */
