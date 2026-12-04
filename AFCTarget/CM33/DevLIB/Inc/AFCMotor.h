/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCMotor.h
 * 描    述 ： AFC-7 首版执行器（电机/舵机/电调）统一抽象层 — 公开 API 头文件
 *            统一归一化输入 float [0,1]（油门型：0=停、1=满），枚举协议 + 函数指针 ops 表 + 通道实例；
 *            首版仅支持【通用 PWM】与【DShot】。Oneshot125 不单独固化时序分支，
 *            由上层配置 PWM 频率/脉宽（如 freqHz=2000、minUs=125、maxUs=250）走通用 PWM 通路。
 * 版    本 ： V1.12.261203
 *
 * 【架构】与 RC 接收机抽象层（AFCRcCom）同构：
 *   枚举协议 -> ops 函数指针表 -> 实例化通道 -> 上层归一化接口。
 * 【命名】顶层对外接口沿用 AFC 系列传统 motor 命名体系：
 *   initMotor / setMotorVal / getMotorVal / motorTask。
 * 【约定】所有魔术数字集中在本头文件，宏统一大写 + 下划线。
 *****************************************************************************/
#ifndef __AFC_MOTOR_H__
#define __AFC_MOTOR_H__

#include "stm32mp2xx_hal.h"   /* TIM_HandleTypeDef */
#include "AFC7BoardConfig.h"  /* AFC7_MOTOR_TIM_CH_COUNT / AFC7_MOTOR_TIM_CH_TABLE */
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================= 协议枚举（驱动层内部，与 SHM 线协议解耦） ======================= */
typedef enum {
    MOTOR_NONE   = 0,   /* 未绑定协议 */
    MOTOR_PWM    = 1,   /* 通用 PWM：频率/脉宽由 u16FreqHz + u16MinUs/u16MaxUs 决定 */
    MOTOR_DSHOT  = 2,   /* DShot 数字电调：速率由实例 u16DShotRate 决定（150/300/600/1200） */
    MOTOR_PROTO_COUNT
} MotorProtoType_t;

/* 典型电机输出类型枚举 EMotorTypType_t（AFC_MOTOR_PWM_CUSTOM / AFC_MOTOR_ONESHOT125 / ...）
 * 已上移至 Common/AFCSHMTypes.h（u8Proto 线协议，A35/M33 两侧共用）；本头经 AFC7BoardConfig.h
 * 间接包含，直接使用 AFC_MOTOR_* 常量即可。 */

/* ======================= 常量（宏：全大写 + 下划线） ======================= */
#define MOTOR_CH_MAX                    16U       /* 最大通道实例数 */

#define MOTOR_INPUT_MIN                 0.0f      /* 归一化输入下界（油门型：0=停/最小） */
#define MOTOR_INPUT_MAX                 1.0f      /* 归一化输入上界（1=满油门/最大） */

/* 通用 PWM 频率合法区间（越界返回 false 并上报故障） */
#define MOTOR_PWM_FREQ_MIN_HZ           20U
#define MOTOR_PWM_FREQ_MAX_HZ           5000U

/* 推荐频率宏（业务层直接调用，不写死枚举） */
#define PWM_FREQ_50HZ                   50U
#define PWM_FREQ_333HZ                  333U
#define PWM_FREQ_400HZ                  400U
#define PWM_FREQ_2000HZ                 2000U     /* Oneshot125 时序（2kHz 刷新） */

/* DShot：油门 [0,1] -> 0~2047；0=解绑/停机，48=怠速，1~47 为特殊指令码（锁止不输出） */
#define MOTOR_DSHOT_DISARM              0U
#define MOTOR_DSHOT_IDLE                48U
#define MOTOR_DSHOT_MAX                 2047U

/* DShot 速率（存入通道实例 u16DShotRate） */
#define MOTOR_DSHOT_RATE_150            150U
#define MOTOR_DSHOT_RATE_300            300U
#define MOTOR_DSHOT_RATE_600            600U
#define MOTOR_DSHOT_RATE_1200           1200U

/* 定时器计数 tick 目标（内部按定时器时钟动态换算 PSC） */
#define MOTOR_TICK_HZ_PWM               1000000U    /* PWM：1MHz -> 1us/tick */
#define MOTOR_TICK_HZ_DSHOT             20000000U   /* DShot：20MHz -> 50ns/tick（200MHz/10 精确整数分频） */

/* DShot 帧：16bit 数据 + 帧间隔（低电平）。DShot 规范要求 pause ≥ 2 位周期，取 4 位更稳。
 * 注意：本版采用「帧头先 GAP 再数据」的重排布局，GAP 期间由 DMA 完成中断重编码，避免撕裂帧。 */
#define MOTOR_DSHOT_FRAME_BITS          16U
#define MOTOR_DSHOT_GAP_BITS            4U
#define MOTOR_DSHOT_DMA_LEN             (MOTOR_DSHOT_FRAME_BITS + MOTOR_DSHOT_GAP_BITS)

/* DShot 位占空比：1 = 3/4 周期高，0 = 3/8 周期高（BLHeli/DShot 标准） */
#define MOTOR_DSHOT_BIT1_NUM            3U
#define MOTOR_DSHOT_BIT1_DEN            4U
#define MOTOR_DSHOT_BIT0_NUM            3U
#define MOTOR_DSHOT_BIT0_DEN            8U

/* DShot 位周期（ns），按速率区分 */
#define MOTOR_DSHOT150_BIT_NS           6667U
#define MOTOR_DSHOT300_BIT_NS           3333U
#define MOTOR_DSHOT600_BIT_NS           1667U
#define MOTOR_DSHOT1200_BIT_NS          833U

/* ======================= ops 表（函数指针） ======================= */
typedef struct {
    bool (*init)(TIM_HandleTypeDef *htim, uint32_t ch);
    void (*deinit)(TIM_HandleTypeDef *htim, uint32_t ch);
    void (*set)(TIM_HandleTypeDef *htim, uint32_t ch, float val);
    /* 仅 DShot 使用：遥测请求 / 电调配置命令（PWM 驱动置 NULL） */
    void (*sendCmd)(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t cmd);
} MotorOps_t;

/* ======================= 通道实例 ======================= */
typedef struct {
    TIM_HandleTypeDef   *htim;          /* 定时器句柄 */
    uint32_t             timCh;         /* 定时器通道 (TIM_CHANNEL_x) */
    MotorProtoType_t     proto;         /* 协议类型 */
    const MotorOps_t    *ops;           /* 协议 ops 表指针 */
    bool                 bIsServo;      /* true=舵机(位置[-1,+1])，false=油门([0,1]) */
    uint16_t             u16MinUs;      /* PWM 脉宽下限（DShot 不用，置 0） */
    uint16_t             u16MaxUs;      /* PWM 脉宽上限（DShot 不用，置 0） */
    uint16_t             u16FreqHz;     /* PWM 有效：PWM 刷新频率 Hz（20~5000） */
    uint16_t             u16DShotRate;  /* DSHOT 有效：150 / 300 / 600 */
    uint16_t             u16RawThrottle;/* DSHOT 特殊指令原始油门(0~2047)，bRawThrottle 时优先于 curVal */
    bool                 bRawThrottle;  /* true=发送特殊指令(1~47)，false=正常油门 */
    float                curVal;        /* 当前已设置的归一化值 */
} MotorInstance_t;

/* ======================= 板级通道映射（配 AFC7BoardConfig.h 表） ======================= */
typedef struct {
    TIM_HandleTypeDef *htim;   /* 定时器句柄 */
    uint32_t           timCh;  /* 定时器通道 (TIM_CHANNEL_x) */
} MotorTimCh_t;

/* 板级 12 路 PWM 通道映射表（唯一定义点 AFCMotor.c，与 AFC7_MOTOR_TIM_CH_TABLE 一致） */
extern const MotorTimCh_t g_motorBoardTimChMap[AFC7_MOTOR_TIM_CH_COUNT];

/* ======================= 顶层 API（initMotor 统一入口，宏按参数数量分派） =======================
 * 第一参 = 「逻辑执行器编号」：控制算法/混控/QGC 使用的电机(舵机)编号，【非】板级物理通道。
 * 物理通道由电机层内部两级解析：逻辑编号 → 物理通道（SHM 机架配置映射，见 readMotorFromShm）
 * → 定时器/通道（板级表 g_motorBoardTimChMap）。测试阶段映射缺省恒等（编号==物理通道）。
 *   initMotor(act)                          → 缺省类型（AFC_MOTOR_PWM_50HZ）
 *   initMotor(act, typ)                     → 典型类型（查表固化时序）
 *   initMotor(act, typ, dshotKbps)          → DShot 显式波特率（typ 传 DShot 族）
 *   initMotor(act, typ, freq, minUs, maxUs) → 自定义 PWM（typ 传 AFC_MOTOR_PWM_CUSTOM）
 */
bool initMotorDefault(uint8_t actuator);                                                                   /* 1 参 */
bool initMotorType(uint8_t actuator, EMotorTypType_t typ);                                                 /* 2 参 */
bool initMotorDshotKbps(uint8_t actuator, EMotorTypType_t typ, uint16_t dshotKbps);                        /* 3 参 */
bool initMotorPwmCustom(uint8_t actuator, EMotorTypType_t typ, uint16_t freq, uint16_t minUs, uint16_t maxUs); /* 5 参 */

#define AFC_MOTOR_GET_MACRO(_1, _2, _3, _4, _5, NAME, ...) NAME
#define initMotor(...) AFC_MOTOR_GET_MACRO(__VA_ARGS__, \
    initMotorPwmCustom, initMotorDshotKbps, initMotorDshotKbps, initMotorType, initMotorDefault)(__VA_ARGS__)

/**
 * @brief 设置逻辑执行器（编号=电机/舵机编号）归一化输出值 [0,1]（油门型：0=停/最小、1=满油门），
 *        内部经编号→物理通道映射写到对应定时器/通道（ISR 安全、非阻塞）
 */
void setMotorVal(uint8_t actuator, float val);

/**
 * @brief 读取逻辑执行器当前已设置的归一化值 [0,1]
 */
float getMotorVal(uint8_t actuator);

/**
 * @brief 发送 DShot 特殊指令（1~47：beep/旋转方向/解锁等），绕过 [0,1]→[48,2047] 油门映射。
 *        仅对 DShot 通道有效；下一次 setMotorVal 会覆盖回正常油门。
 */
void motorDshotSendCmd(uint8_t actuator, uint16_t cmd);

/**
 * @brief 电调 PWM 标定：全通道强制输出原始脉宽 pwmUs（1000/2000 us），绕过 minUs/maxUs。
 *        仅对 PWM 通道有效；DShot 数字电调无需 PWM 标定，跳过。
 *        供 QGC ESC Calibration (MAV_CMD_PREFLIGHT_CALIBRATION param7) 调用。
 */
void motorEscCalibAll(uint16_t pwmUs);

/* SHM 机架电机配置加载标志：true=已从 SHM 分区1 载入机架配置（编号→物理通道→类型）。
 * 仅由 readMotorFromShm 置位，运行期只读；测试桩/生产初始化据此决定是否走自定义配置。 */
extern volatile bool g_bMotorFromShm;

/* 电调/舵机标校掩码：bit i=1 该执行器已标校(或固定类型无需标校)，0=未标校用默认值。
 * 由 readMotorFromShm 按 SHM 配置计算，AFCTask 上报 QGC 用于提醒用户标校。 */
extern volatile uint16_t g_u16MotorCalibMask;

/* DShot 单次 DMA 已发帧计数（dshotStartDma 每次成功启动 +1）。
 * Live-Watch 观测：持续自增 = setMotorVal 在正常发帧；停住 = 链路断。 */
extern volatile uint32_t g_dshotIrqCnt;

/* HPDMA1 ch8~15 占用掩码：bit i = ch(8+i) 被 DShot 占用。其它硬件用前查 motorDshotDmaIsFree。 */
extern volatile uint32_t g_dshotDmaUsedMask;

/* 查询 HPDMA1 ch(8+idx) 是否空闲（idx 0~7）。供其它传感器/执行机构复用空闲 DMA 通道。 */
bool motorDshotDmaIsFree(uint8_t idx);

/**
 * @brief 从 SHM 分区1 读取机架电机配置（编号→物理通道→类型），【纯读】：仅缓存 + 置 g_bMotorFromShm
 *        并更新「逻辑执行器编号→物理通道」映射表（s_actuatorPhysCh，无 SHM 时缺省恒等）
 *        与标校掩码 g_u16MotorCalibMask，不初始化电机。
 *        【时序】必须在任何 initMotor 之前调用（MainLoopTask 里已排在 AFCTaskInit 前）。
 */
void readMotorFromShm(void);

/**
 * @brief 按已缓存的 SHM 机架配置初始化全部输出通道。
 *        返回是否成功完成初始化：无 SHM 配置返回 false；有配置则逐通道初始化、任一通道失败即 false。
 *        仅做 SHM 配置初始化，不含任何测试桩兜底（测试/用户初始化由 InitializeModel 自行管理）。
 *        由 InitializeModel 调用，替代历史单通道测试 init。
 */
bool bInitMotorAllFromCfg(void);

/**
 * @brief 冷上电时序兜底：M33 由 systemd 自动拉起早于 A35 手动启动，启动期 readMotorFromShm
 *        读不到分区1 配置（g_bMotorFromShm=false），InitializeModel 的 bInitMotorAllFromCfg 因此跳过。
 *        此函数由慢任务周期调用：首次读到有效机架配置（u8MotorCount>0）后补做一次按配置初始化。
 *        已加载则幂等空操作。返回 true=配置已就绪（或已加载），false=仍在等待 A35 写配置。
 */
bool motorReloadFromShmIfNeeded(void);

/**
 * @brief 写入电机测试请求（QGC DO_MOTOR_TEST 等价，对齐 Betaflight motor_disarmed[] 模型）。
 *        写方：10Hz IPC 任务；读方：2kHz 提交点 motorTestGetDisarmVal。
 *        i16ValPermil 为【有符号】permil：电机 [0,1000]→[0,1]，舵机 [-1000,+1000]→[-1,+1]。
 *        安全：仅未解锁时由上层放行；u32TimeoutMs>0 时 2kHz 侧到期自动回 0（防飞车）。
 */
void motorTestSetRequest(uint32_t u32MotorMask, int16_t i16ValPermil, uint32_t u32TimeoutMs);

/**
 * @brief 读取逻辑执行器当前的「未解锁输出值」[0,1]：测试请求命中且未到期返回 permil/1000，
 *        否则返回 0（disarm）。2kHz 提交点在未解锁分支每拍调用。
 */
float motorTestGetDisarmVal(uint8_t actuator);

/**
 * @brief 获取已加载的机架电机配置（仅当 g_bMotorFromShm==true 时内容有效，否则返回 NULL）
 */
const TSHMMotorCfg *motorGetShmCfg(void);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_MOTOR_H__ */
