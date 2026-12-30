#ifndef __AFC7_BoardConfig_H__
#define __AFC7_BoardConfig_H__

#include <stdint.h>
#include "AFCSHMTypes.h"   /* AFC7_ROTATION_* —— 板→体安装旋转枚举（Common 权威契约） */

// AFC-7飞控板中的MEMS惯组ICM42688的硬件配置
#define ICM42688_SPI_INSTANCE    hspi1
#define ICM42688_CS_PORT         SPI1_CS_GPIO_Port
#define ICM42688_CS_PIN          SPI1_CS_Pin
#define ICM42688_MaxClockHz      20000000U     // 选择20MHz波特率（ICM42688最大波特率为24MHz）
#define ICM42688_spiMode         0U

// AFC-7飞控板中的MEMS备惯导ICM20602的硬件配置 (SPI4, CS2=PB0, 与DPS310共用SPI4)
#define ICM20602_SPI_INSTANCE    hspi4
#define ICM20602_CS_PORT         SPI4_CS2_GPIO_Port
#define ICM20602_CS_PIN          SPI4_CS2_Pin
#define ICM20602_MaxClockHz      2080000U   // SPI4 SCK=2.08MHz（66.5MHz/32，见 spi.c；ICM20602 上限 10MHz）
#define ICM20602_spiMode         0U

// AFC-7飞控板中的磁力计IST8310的硬件配置 (I2C2, 7位地址 0x0C)
#define IST8310_I2C_INSTANCE     hi2c2
#define IST8310_I2C_ADDR         0x0CU      // CAD1=VSS, CAD0=VSS => 0x0C (IST8310 数据手册)
#define IST8310_I2C_TIMEOUT_MS   20U        // I2C 事务阻塞超时，短超时提升死锁容忍度
#define IST8310_SAMPLE_PERIOD_MS 20U        // 50Hz 采样周期 (对齐 Betaflight/PX4 磁力计 10~100Hz)

// AFC-7飞控板中的气压计DPS310的硬件配置 (SPI4, CS1=PD13, 与ICM20602共用SPI4)
#define DPS310_SPI_INSTANCE      hspi4
#define DPS310_CS_PORT           SPI4_CS1_GPIO_Port
#define DPS310_CS_PIN            SPI4_CS1_Pin
#define DPS310_MaxClockHz        2080000U   // SPI4 SCK=2.08MHz（与ICM20602共用SPI4，DPS310 上限 10MHz）
#define DPS310_spiMode           0U         // DPS310支持mode0/mode3，取mode0与ICM20602一致，避免运行时切模式
#define DPS310_SPI_TIMEOUT_MS    2U         // 阻塞超时上限（与 ICM20602 一致，短超时提升死锁容忍度）
#define DPS310_SAMPLE_PERIOD_MS  50U        // 20Hz 采样（DPS310内部32Hz测量率，20Hz读数恒新鲜）

/* ===================== 板级 PWM/电机 输出通道映射（硬件固定，QGC 不可改） =====================
 * 12 路 PWM 输出（H743 12 路全迁移，TIM1/TIM2/TIM8 各 4 路，均为 50Hz PWM Mode1，
 * PSC=16-1 / ARR=20000-1，由 initMotor 按类型重配）：
 *   主电机1-4  -> TIM1_CH1~4（PD11/PD10/PD9/PD8）
 *   辅电机5-8  -> TIM2_CH1~4（PH5/PA10/PA9/PA5）
 *   通用PWM9-12 -> TIM8_CH1~4（PI2/PI3/PZ6/PG11）
 * 每项 { 定时器句柄, 定时器通道 }，供 AFCMotor 层 initMotor 绑定通道。
 * 用宏封装为数组初始化式（展开点在包含 tim.h 的 .c，htim1/htim2/htim8 由 tim.h 声明）。
 * 注：机架中「哪个电机是油门/转向、用 PWM 还是 DShot、脉宽范围」属机架参数，由 QGC 经
 *     SHM 下发，不在此板级表内；此处只固化「物理通道 -> 定时器/引脚」这一不可变映射。 */
#define AFC7_MOTOR_PHYS_CH_MAX    12U   /* 最大物理 PWM 通道数（板级表长度，纯板级参数，A35/QGC 不用） */
#define AFC7_MOTOR_TIM_CH_COUNT   AFC7_MOTOR_PHYS_CH_MAX   /* = 12，板级映射表长度 */
#define AFC7_MOTOR_TIM_CH_TABLE {                      \
    { &htim1, TIM_CHANNEL_1 },  /* 主电机1  PD11 */     \
    { &htim1, TIM_CHANNEL_2 },  /* 主电机2  PD10 */     \
    { &htim1, TIM_CHANNEL_3 },  /* 主电机3  PD9  */     \
    { &htim1, TIM_CHANNEL_4 },  /* 主电机4  PD8  */     \
    { &htim2, TIM_CHANNEL_1 },  /* 辅电机5  PH5  */     \
    { &htim2, TIM_CHANNEL_2 },  /* 辅电机6  PA10 */     \
    { &htim2, TIM_CHANNEL_3 },  /* 辅电机7  PA9  */     \
    { &htim2, TIM_CHANNEL_4 },  /* 辅电机8  PA5  */     \
    { &htim8, TIM_CHANNEL_1 },  /* PWM9     PI2  */     \
    { &htim8, TIM_CHANNEL_2 },  /* PWM10    PI3  */     \
    { &htim8, TIM_CHANNEL_3 },  /* PWM11    PZ6  */     \
    { &htim8, TIM_CHANNEL_4 },  /* PWM12    PG11 */     \
}

/* M33 独立调试（无 SHM 下发）时的缺省「逻辑执行器编号 → 物理输出通道」映射表。
 * 恒等映射（编号==通道）；板卡改版/特殊接线在此重映射，SHM 下发时会被覆盖。 */
#define AFC7_MOTOR_DEFAULT_PHYS_CH_TABLE { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 }

/* ===================== 报警指示硬件配置 (M33 直驱) =====================
 * 指示灯：PZ5 (= USER_BLUE_LED)，缺省高电平点亮（参照 AFC-6 AFCDio.h 约定；
 *         若板载硬件为低电平点亮，改 AFC7_LED_ON_LEVEL 为 GPIO_PIN_RESET）。
 * 蜂鸣器：有源(自激)通断控制，PB12，接通响/断开停；接通时长编码故障类型（预留）。
 *         注：TIM8_CH4 (PG11) 保留给未来电机电调，蜂鸣器不复用 PWM。 */
#define AFC7_LED_GPIO_PORT        USER_BLUE_LED_GPIO_Port
#define AFC7_LED_GPIO_PIN         USER_BLUE_LED_Pin
#define AFC7_LED_ON_LEVEL         GPIO_PIN_SET
#define AFC7_BUZZER_GPIO_PORT     GPIOB
#define AFC7_BUZZER_GPIO_PIN      GPIO_PIN_12
#define AFC7_BUZZER_ON_LEVEL      GPIO_PIN_SET   /* 高电平接通(响)；若硬件低电平接通改 GPIO_PIN_RESET */

/* ===================== 机体系（前右下 F-R-D）安装方向对齐矩阵 =====================
 * 语义：v_body = ALIGN_MATRIX · v_chip（对加计比力与陀螺角速度同时适用）
 * 约束：元素仅允许 {0, +1, -1}，每行每列恰有一个非零元，且 det = +1（proper rotation）
 *
 * 【芯片坐标系（Chip Frame / Sensor Frame）——ICM42688 / ICM20602 一致，右手系「前-左-上」】
 *    . X轴正向（+X）：顶视（Top View）平面内，由 5-->7 方向。（前方）
 *    . Y轴正向（+Y）：芯片正放时（Pin 1 在左上角、Pin 4 在左下角），箭头由 Pin4 --> Pin1。（左边）
 *    . Z轴正向（+Z）：垂直于芯片正表面（Top Face）并指向上方。（天向）
 *    即「前-左-上」右手系，满足 X × Y = +Z。
 *
 * 【IST8310 磁力计为左手系】前X、右Y、天Z，满足 X × Y = -Z；接入 FRD 机体系须经 det=-1 镜像 DCM。
 *
 * 工程映射说明：芯片「前左天」右手系（+X 前、+Y 左、+Z 上）→ 机体「前右下」右手系（+X 前、+Y 右、+Z 下）。
 * 实机贴装：芯片前 → 机体左、芯片左 → 机体后、芯片上 → 机体上。
 * 对齐矩阵 = { {0,-1,0},{-1,0,0},{0,0,-1} }（det=+1，proper rotation）。
 *
 *        —— 实机装调标定时按设计报告 §5.7.5 实测确定后覆写此表 */
#define ICM42688_ALIGN_MATRIX { {  0, -1,  0 }, \
                                { -1,  0,  0 }, \
                                {  0,  0, -1 } }

#define ICM20602_ALIGN_MATRIX  { {  0, -1,  0 }, \
                                 { -1,  0,  0 }, \
                                 {  0,  0, -1 } }


/* 磁力计IST8310从芯片坐标系到机体系的安装方向对齐矩阵 */
//  芯片坐标系：X+：P16 --> P13 对应飞控板BY+, Y+: P1 --> P4 对应飞控板BX+, Z+: 向上 对应飞控板BZ-。20261116
#define IST8310_ALIGN_MATRIX {  {  0, +1,  0 }, \
                                { +1,  0,  0 }, \
                                {  0,  0, -1 } }

                                 /* 安装方向对齐：body[i] = Σ_j M[i][j]·chip[j]，M 元素 ∈ {0,±1}，等价于"取负+搬移"。
 * 显式 9 项展开，编译期全展开为零浮点、零循环的整数运算（适配 4kHz 极速中断）。
 * 调用：ImuAlignRaw((const int8_t[3][3])ICM42688_ALIGN_MATRIX, chip, body) */
static inline void ImuAlignRaw(const int8_t M[3][3],
                               const int16_t chip[3], int16_t body[3])
{
    body[0] = (int16_t)((int32_t)M[0][0] * chip[0] + (int32_t)M[0][1] * chip[1] + (int32_t)M[0][2] * chip[2]);
    body[1] = (int16_t)((int32_t)M[1][0] * chip[0] + (int32_t)M[1][1] * chip[1] + (int32_t)M[1][2] * chip[2]);
    body[2] = (int16_t)((int32_t)M[2][0] * chip[0] + (int32_t)M[2][1] * chip[1] + (int32_t)M[2][2] * chip[2]);
}

/* ===================== 飞控板系 → 无人机机体系 安装旋转 =====================
 * 语义：v_body = ROT · v_board（与 ImuAlignRaw 的 chip→board 同款 {0,±1} 整数置换）。
 * 旋转方向：rot 表示飞控板相对机体的安装旋转角，以「俯视板正面」为视角、沿初始位置
 *          （板前箭头 = 机体前）顺时针转动为正。例：YAW_90 = 板前箭头顺时针转 90°，
 *          落在机体右侧（板前 = 机右）。
 * 全板唯一：IMU1/IMU2/磁力计均已先经各自 ALIGN_MATRIX 转至飞控板系，此处统一叠加
 * 一次板→体旋转即可，禁止再定义 per-芯片板→体矩阵。
 * 数值对齐 MAVLink MAV_SENSOR_ORIENTATION（见 AFCSHMTypes.h AFC7_ROTATION_*）。
 * 仅支持 90° 整数倍（{0,±1} 置换，零浮点零循环）；45° 等非正交安装回退 NONE。 */

/* 当前生效的板→体旋转：慢环 ReloadSysParamsFromShm 从 SHM 分区1 写入，2kHz ISR 只读；
 * 单字节 volatile，读写天然原子，无需临界区。唯一定义点见 AFCTask.c。 */
extern volatile uint8_t g_u8BoardToBodyRotation;

/* RCIN 板级硬件反相器是否安装（与具体遥控协议无关的板级固定事实，非运行时配置）：
 *   1 = 已装外部反相电路（RCIN RX 先经硬件取反再进 UART）
 *   0 = 未装（RCIN RX 直连 UART）
 * initRc() 据此 + 协议电平极性唯一确定是否需软件反相 RXINV：
 *   needRXINV = (proto==SBUS ? 1 : 0) ^ AFC7_RCIN_HW_INVERTER   */
#define AFC7_RCIN_HW_INVERTER    1

/* 无人机配置参数 M33 本地缓存（A35 侧 afc7Config.json 唯一真源，经 SHM 分区1 T_SHM_SysParams
 * 下发；启动期 ReloadSysParamsFromShm 读取一次缓存，运行期仅读，M33 不再本地管理/持久化）。
 * 唯一定义点见 AFCTask.c。 */
extern volatile uint8_t  g_u8RcProtocol;   /* AFC7_RC_PROTO_*（SBUS/CRSF/FPORT） */
extern volatile uint16_t g_u16UavId;       /* 集群 UAV ID */
extern volatile uint32_t g_u32RunKey;      /* 运行密钥（A35 用 U码+Key码+P码+ID码+时间戳派生 → SHM） */

/* 授权校验：根据运行密钥 g_u32RunKey + 产品授权码 P码(AFC7_PRODUCT_AUTH_CODE) 判定是否授权。
 * 唯一定义点见 AFCTask.c。非授权时由调用方（解锁/动力输出等）做功能受限。 */
bool bAfc7AuthValid(void);

static inline void BoardToBodyRotateRaw(uint8_t rot, const int16_t in[3], int16_t out[3])
{
    /* 先读入局部，保证 in==out 原位调用也安全（每个输出只读原始输入） */
    const int16_t x = in[0], y = in[1], z = in[2];

    switch (rot) {
        default:
        case AFC7_ROTATION_NONE:      /* Roll 0   / Pitch 0   / Yaw 0   */
            out[0] =  x; out[1] =  y; out[2] =  z; break;
        case AFC7_ROTATION_YAW_90:    /* Roll 0   / Pitch 0   / Yaw 90  */
            out[0] = -y; out[1] =  x; out[2] =  z; break;
        case AFC7_ROTATION_YAW_180:   /* Roll 0   / Pitch 0   / Yaw 180 */
            out[0] = -x; out[1] = -y; out[2] =  z; break;
        case AFC7_ROTATION_YAW_270:   /* Roll 0   / Pitch 0   / Yaw 270 */
            out[0] =  y; out[1] = -x; out[2] =  z; break;
        case AFC7_ROTATION_ROLL_180:  /* Roll 180 / Pitch 0   / Yaw 0   */
            out[0] =  x; out[1] = -y; out[2] = -z; break;
        case AFC7_ROTATION_PITCH_180: /* Roll 0   / Pitch 180 / Yaw 0   */
            out[0] = -x; out[1] =  y; out[2] = -z; break;
        case AFC7_ROTATION_ROLL_90:   /* Roll 90  / Pitch 0   / Yaw 0   */
            out[0] =  x; out[1] = -z; out[2] =  y; break;
        case AFC7_ROTATION_ROLL_270:  /* Roll 270 / Pitch 0   / Yaw 0   */
            out[0] =  x; out[1] =  z; out[2] = -y; break;
        case AFC7_ROTATION_PITCH_90:  /* Roll 0   / Pitch 90  / Yaw 0   */
            out[0] =  z; out[1] =  y; out[2] = -x; break;
        case AFC7_ROTATION_PITCH_270: /* Roll 0   / Pitch 270 / Yaw 0   */
            out[0] = -z; out[1] =  y; out[2] =  x; break;
    }
}
#endif