/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 文 件 名 ： AFCSHMHealth.h
 * 描    述 ： AFC-7 双核健康/故障编码契约（A35/M33 共用）
 *           —— 32-bit 统一故障码：M33 直接故障 + A35 融合分析故障。
 * 版    本 ： V1.00.261227
 *
 * 【编码布局】（uint32_t EAfc7FaultCode）
 *   [31:24] 分段 Segment  —— 0x00~0x9F = M33 直接故障；0xA0~0xFF = A35 融合分析故障
 *   [23:16] 通道号 Channel —— 0 = 全局/非通道类；1~255 = 通道号（电机/舵机/RC）
 *   [15:0]  故障类型 Type  —— 段内具体故障类型
 *
 * 【分层原则】
 *   M33 只做单器件/单通道的确定性底层阈值判断（自检/超时/停滞/越界/发散/零偏），
 *   产出「硬故障」；A35 做多源融合/趋势/残差等「软故障」。二者统一由 A35 查表
 *   映射为 SYS_STATUS 健康位 + STATUSTEXT 初步原因。
 *****************************************************************************/
#ifndef __AFC_SHM_HEALTH_H__
#define __AFC_SHM_HEALTH_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================= 分段 Segment（[31:24]） ======================= */
/* ---- M33 直接故障段（0x00~0x9F） ---- */
#define AFC_FAULT_SEG_SYS         0x00U   /* 系统级 */
#define AFC_FAULT_SEG_IMU1        0x01U   /* 主惯导 ICM42688 */
#define AFC_FAULT_SEG_IMU2        0x02U   /* 备惯导 ICM20602 */
#define AFC_FAULT_SEG_MAG         0x03U   /* 磁力计 IST8310 */
#define AFC_FAULT_SEG_BARO        0x04U   /* 气压计 DPS310 */
#define AFC_FAULT_SEG_GPS         0x05U   /* GPS u-blox M10 */
#define AFC_FAULT_SEG_RC          0x06U   /* 遥控接收机 */
#define AFC_FAULT_SEG_OPTFLOW     0x07U   /* 光流/测距 MTF02 */
#define AFC_FAULT_SEG_MOTOR       0x08U   /* 电机（通道号 1~8） */
#define AFC_FAULT_SEG_SERVO       0x09U   /* 舵机（通道号 1~12） */
#define AFC_FAULT_SEG_AIRSPEED    0x0AU   /* 空速计 MS5525（预留） */
/* 0x0B~0x1F 传感器段预留；0x20~0x3F 算法段；0x40~0x5F CPU/资源段；0x60~0x9F 预留 */
#define AFC_FAULT_SEG_ALGO        0x20U   /* 算法段（速率/姿态/位置/估计/混控） */
#define AFC_FAULT_SEG_CPU         0x40U   /* CPU/资源段（WCET/负载/任务/栈/内存） */

/* ---- A35 融合分析故障段（0xA0~0xFF） ---- */
#define AFC_FAULT_SEG_A35_CONSIST 0xA0U   /* 多源一致性 */
#define AFC_FAULT_SEG_A35_DRIFT   0xB0U   /* 趋势/漂移 */
#define AFC_FAULT_SEG_A35_RESID   0xC0U   /* 融合残差/新息 */

/* ======================= 故障类型 Type（[15:0]） ======================= */
/* 通用（多数传感器段适用） */
#define AFC_FAULT_TYPE_SELFTEST_FAIL   0x0001U  /* 自检失败（WHOAMI/PID 不符） */
#define AFC_FAULT_TYPE_COMM_TIMEOUT    0x0002U  /* 通信超时/读失败 */
#define AFC_FAULT_TYPE_DATA_STALL      0x0003U  /* 数据停滞（采集值不变） */
#define AFC_FAULT_TYPE_FILTER_NAN      0x0004U  /* 滤波发散（NaN/Inf） */
#define AFC_FAULT_TYPE_BIAS_NO_CONV    0x0005U  /* 零偏过大/不收敛 */
#define AFC_FAULT_TYPE_CH_OVERRANGE    0x0006U  /* 单通道越界 */
#define AFC_FAULT_TYPE_NORM_OVERRANGE  0x0007U  /* 合成值越界 */
#define AFC_FAULT_TYPE_ARB_DIVERGE     0x0008U  /* 双路仲裁分歧/锁定 */
#define AFC_FAULT_TYPE_NO_DATA         0x0009U  /* 无有效数据/失联 */

/* 电机/舵机专属（段 0x08/0x09，通道号 [23:16]） */
#define AFC_FAULT_TYPE_MOTOR_INIT_FAIL 0x0010U  /* 通道初始化失败 */
#define AFC_FAULT_TYPE_MOTOR_UNCALIB   0x0011U  /* 未标校（标校掩码位=0） */
#define AFC_FAULT_TYPE_MOTOR_LOST      0x0012U  /* 通信失联（DShot 遥测无回，待硬件） */
#define AFC_FAULT_TYPE_MOTOR_STALL     0x0013U  /* 堵转（电流判据，待硬件） */
#define AFC_FAULT_TYPE_MOTOR_OVERTEMP  0x0014U  /* 过温（ESC 遥测，待硬件） */

/* 配置/初始化类故障（通用，替换旧 FaultCode_t） */
#define AFC_FAULT_TYPE_CFG_PARAM_INVALID 0x0030U  /* 参数非法 */
#define AFC_FAULT_TYPE_CFG_TIM_CONFLICT  0x0031U  /* 定时器组硬件约束冲突 */
#define AFC_FAULT_TYPE_CFG_NULL_HANDLE   0x0032U  /* 硬件句柄为空 */
#define AFC_FAULT_TYPE_CFG_RATE_INVALID  0x0033U  /* 速率/频率非法 */
#define AFC_FAULT_TYPE_CFG_TIMEOUT       0x0034U  /* 超时 */
#define AFC_FAULT_TYPE_CFG_DATA_ERROR    0x0035U  /* 数据错误 */

/* 系统/CPU 段专属（段 0x00/0x40） */
#define AFC_FAULT_TYPE_ISR_WCET_HIGH   0x0020U  /* 中断 WCET 超预算 */
#define AFC_FAULT_TYPE_CPU_OVERLOAD    0x0021U  /* CPU 负载过高 */
#define AFC_FAULT_TYPE_TASK_OVERTIME   0x0022U  /* 任务超时 */
#define AFC_FAULT_TYPE_SD_WRITE_ERR    0x0023U  /* SD 卡写入错误 */
#define AFC_FAULT_TYPE_HW_SPI_LOCK     0x0024U  /* SPI 锁死 */
#define AFC_FAULT_TYPE_HW_DMA_OVERFLOW 0x0025U  /* DMA 溢出 */

/* A35 融合分析段（0xA0~0xFF） */
#define AFC_FAULT_TYPE_A35_YAW_DRIFT   0x0001U  /* 航向源漂移（磁 vs 陀螺） */
#define AFC_FAULT_TYPE_A35_XYVEL_DIV   0x0002U  /* 水平速度源不一致 */
#define AFC_FAULT_TYPE_A35_ALT_DIV     0x0003U  /* 高度源不一致 */
#define AFC_FAULT_TYPE_A35_INNOV_OVER  0x0004U  /* 融合新息超限 */
#define AFC_FAULT_TYPE_A35_MAG_DRIFT   0x0005U  /* 磁偏置缓慢漂移 */
#define AFC_FAULT_TYPE_A35_INTERMIT    0x0006U  /* 间歇性接触不良 */

/* ======================= 32-bit 故障码组装宏 ======================= */
#define AFC_FAULT(seg, ch, type)  ((uint32_t)(((uint32_t)(seg) << 24) | ((uint32_t)(ch) << 16) | (uint32_t)(type)))
#define AFC_FAULT_SEG(c)          ((uint8_t)(((uint32_t)(c) >> 24) & 0xFFU))
#define AFC_FAULT_CH(c)           ((uint8_t)(((uint32_t)(c) >> 16) & 0xFFU))
#define AFC_FAULT_TYPE(c)         ((uint16_t)((uint32_t)(c) & 0xFFFFU))

/* ======================= 传感器在线/自检位图 =======================
 * u32SensorPresentMask（TM33StatusStru 新增字段）：bit=1 表示该传感器在线且自检通过。
 * 位值对齐 MAVLink SYS_STATUS onboard_control_sensors_* 位，A35 直接透传。 */
#define AFC7_SENSOR_BIT_3D_GYRO       0x01U  /* 陀螺（主惯导 ICM42688 自检通过） */
#define AFC7_SENSOR_BIT_3D_ACCEL      0x02U  /* 加计（同主惯导） */
#define AFC7_SENSOR_BIT_3D_MAG        0x04U  /* 磁力计 IST8310 */
#define AFC7_SENSOR_BIT_ABS_PRESSURE  0x08U  /* 气压计 DPS310 */
#define AFC7_SENSOR_BIT_DIFF_PRESSURE 0x10U  /* 空速计 MS5525（预留） */
#define AFC7_SENSOR_BIT_GPS           0x20U  /* GPS */
#define AFC7_SENSOR_BIT_OPTICAL_FLOW  0x40U  /* 光流/测距 MTF02 */
#define AFC7_SENSOR_BIT_RC            0x10000U /* 遥控接收机（MAVLink MAV_SYS_STATUS_SENSOR_RC_RECEIVER，bit16） */

#ifdef __cplusplus
}
#endif

#endif /* __AFC_SHM_HEALTH_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
