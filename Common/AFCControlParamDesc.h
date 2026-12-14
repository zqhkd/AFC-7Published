/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 文 件 名 ： AFCControlParamDesc.h
 * 描    述 ： AFC-7 控制参数通道「自描述契约」（M33 与 A35 共用）
 *           —— 控制参数「名字 → 偏移/默认值/元数据」描述表 + 分区 7 载荷固定布局。
 * 版    本 ： V1.00.261103
 *
 * 设计目标（解耦 A35 与 AFCControlParam.h）：
 *   MBD 二次开发改控制算法 → 更新 AFCControlParam.h → 只重编 M33。A35 二进制不再
 *   硬编码任何控制参数字段偏移，改为启动期读取 M33 写入分区 12 的「参数描述表」，
 *   把分区 7 载荷当作「按偏移寻址的字节数组」读写。
 *
 * 铁    律 ：
 *   - 分区 7 载荷固定布局（float 区 + 元数据区），偏移由本文件常量锁定，
 *     不随 AFCControlParam.h 结构体增长而变化。
 *   - 参数描述表 TAfcCtrlParamDesc 的唯一真源在 M33 侧（MBD 工具链生成，
 *     编译进 AFCTarget.elf）；A35 只读，绝不内建字段偏移（兜底表除外，仅开机时序桥）。
 *****************************************************************************/
#ifndef __AFC_CONTROL_PARAM_DESC_H__
#define __AFC_CONTROL_PARAM_DESC_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 分区 7 载荷固定布局 ============================ */
/* 分区 7 载荷 = 定长字节缓冲，内部三段：
 *   [0 .. AFC_CTRL_PARAM_FLOAT_MAX)           float 参数区（M33 强转 TAfcCtrlParamShm，
 *                                              描述表 offset 相对此区 0 基址）
 *   [AFC_CTRL_PARAM_META_OFFSET .. +12)       元数据（版本/门控/预留，固定偏移）
 *   [其余]                                     预留
 */
#define AFC_CTRL_PARAM_PAYLOAD_MAX   1024U   /* 分区 7 载荷总字节 */
#define AFC_CTRL_PARAM_FLOAT_MAX      768U   /* float 参数区预算（MBD 结构体增长上限） */
#define AFC_CTRL_PARAM_META_OFFSET    768U   /* 元数据固定偏移 */

/* 分区 7 载荷元数据（固定偏移，不随 MBD 控制结构体变化；A35/M33 通过常量寻址） */
typedef struct {
    uint32_t u32ParamVer;       /* 参数版本号（A35 每次更新自增） */
    uint32_t u32TuningEnable;   /* 空中实时调参门控（0=禁止 / 1=允许） */
    uint32_t u32Reserved;       /* 预留 */
} TSvmCtrlParamMeta;            /* 12B */

/* ============================ 参数描述条目 ============================ */
/* 「名字 → 偏移/默认值/元数据」唯一真源，由 MBD 工具链从 AFCControlParam.h 生成。
 * 阶段 1 仅填 name/offset/type/def；min/max/unit/group/desc 留待阶段 2（QGC 分组）。 */
typedef struct {
    char     name[24];   /* 参数名（阶段1 保留 AFC_ 前缀；MAVLink param_id ≤16，24 为容余） */
    uint16_t offset;     /* float 字段在分区7 载荷 float 区内的字节偏移（0 起，< FLOAT_MAX） */
    uint16_t type;       /* 0=float（预留 int 扩展） */
    float    def;        /* 默认值 */
    float    min;        /* 阶段2：最小值（阶段1 填 0） */
    float    max;        /* 阶段2：最大值（阶段1 填 0） */
    char     unit[8];    /* 阶段2：单位 */
    char     group[24];  /* 阶段2：分组 = "AFC CtrlParameters" */
    char     desc[48];   /* 阶段2：描述 */
} TAfcCtrlParamDesc;      /* 120B（8 字节对齐） */

/* 描述区最大条目数（当前 57，64 收敛尺寸：分区12 撑满 32KB 窗口需 <=64，勿随意增大） */
#define AFC_CTRL_PARAM_DESC_MAX   64U

/* ============================ 分区 12 描述区载荷 ============================ */
/* M33 启动写一次（SHMWriteData 原子快照），A35 启动读。magic 校验标识有效。 */
typedef struct {
    uint32_t magic;        /* AFC_CTRL_PARAM_DESC_MAGIC */
    uint32_t version;      /* 描述区协议版本 */
    uint32_t count;        /* 有效条目数（≤ AFC_CTRL_PARAM_DESC_MAX） */
    uint32_t reserved;
    TAfcCtrlParamDesc entries[AFC_CTRL_PARAM_DESC_MAX];
} TSvmCtrlParamDesc;

#define AFC_CTRL_PARAM_DESC_MAGIC    0x41464344U   /* 'AFCD' */
#define AFC_CTRL_PARAM_DESC_VERSION  1U

#ifdef __cplusplus
}
#endif

#endif /* __AFC_CONTROL_PARAM_DESC_H__ */
