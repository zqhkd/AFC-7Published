/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCGpsCom.h
 * 描    述 ：AFC-7 GPS通用平台 — 公开API头文件
 *             (initGps/getGpsData/ProGpsComRcvIRQ + 地面站接口 + 工具函数)
 * 版    本 ：V7.01.260806
 * 官    网 ：www.acecreator.com
 * 淘    宝 ：acecreator.taobao.com
 * 公 众 号 ：飞行控制与仿真
*****************************************************************************/
#ifndef __AFC_GPS_COM_H__
#define __AFC_GPS_COM_H__

#include "AFCGpsProtocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 外部全局变量
 * ========================================================================= */
extern bool     g_bUsedOfGps;           // GPS 驱动可用标志 (initGps 后置 true；访问点据此门控)
extern bool     g_bGpsUpdateFlg;        // GPS数据更新标志
extern bool     g_bGpsPpsSignal;        // GPS PPS秒脉冲信号标志
extern GpsInf   g_sGpsInf;              // GPS内部导航信息结构体
extern volatile uint16_t g_gpsFrameCnt; // 本 boot 有效帧累计（逐帧更新，硬故障"无帧"检测用）
extern void     GpsPpsSignal2ModelVar(void);   // PPS 秒脉冲用户钩子 (weak 可覆盖)

/* =========================================================================
 * 第一部分：三大公开接口 (AFC-6兼容)
 * ========================================================================= */

/**
 * @brief 初始化GPS模块 (DMA串口 + RingBuffer + 协议选择)
 * @param iGpsDev  0=ublox M10 (UBX协议), 非0=NMEA (Femtomes/Nano)
 * @note  本函数仅做最基本的初始化, 不发送GPS配置命令。
 *        高级配置(波特率/频率/星座等)由地面站通过GpsSetConfig()下发。
 */
void    initGps(uint8_t iGpsDev);

/**
 * @brief 获取GPS导航信息 (按通道索引返回double值)
 * @param iChannel  通道索引: 0~12 AFC-6兼容, 13~25 AFC-7新增
 * @return double  对应通道的数据值
 * @note  AFC-6兼容通道:
 *        0=GPS时间(s), 1=经度(deg), 2=纬度(deg), 3=高度(m),
 *        4=vN(m/s), 5=vE(m/s), 6=vD(m/s), 7=地速(m/s), 8=航迹角(deg),
 *        9=fix状态, 10=卫星数, 11=HDOP, 12=飞控时间(ms)
 *        AFC-7新增通道:
 *        13=PDOP, 14=VDOP, 15=水平精度(m), 16=垂直精度(m), 17=GeoidSep(m),
 *        18=地面航迹角(deg), 19=运动方向角(deg), 20=GPS周数, 21=GPS周内ms,
 *        22=UTC ms, 23=导航间隔(ms), 24=温度(°C), 25=通信状态
 */
double  getGpsData(uint8_t iChannel);

/**
 * @brief GPS串口DMA空闲中断处理函数
 * @note  由stm32mp2xx_it.c中的UART6_IRQHandler调用
 *        ISR中完成: DMA停止→RingBuffer写入→帧解析→DMA重启
 *        解析限定: 逐字节/逐字符状态机 + 整数运算 + 校验和 + 结构体赋值
 */
void    ProGpsComRcvIRQ(void);

/**
 * @brief GPS 周期服务 (10Hz 传感器采集任务上下文调用)
 * @note  上电自动配置 (u8AutoConfig=1 时，模块稳定 ~2s 后下发一次 CFG-VALSET)。
 *        必须在任务上下文调用，禁止在 ISR 中调用。
 */
void    GpsService(void);

/* =========================================================================
 * 第二部分：地面站GPS配置接口 (由A35跨核命令触发, 通过DTCom帧转发)
 * ========================================================================= */

/** @brief 获取当前GPS配置参数 */
bool    GpsGetConfig(TGpsConfig* pCfg);

/** @brief 设置GPS配置并应用到模块 (触发UBX CFG序列或NMEA命令字串) */
bool    GpsSetConfig(const TGpsConfig* pCfg);

/** @brief 发送原始配置命令字符串到GPS模块 (高级/特殊用途) */
bool    GpsSendConfigCommand(const char* szCmd);

/** @brief 热重启GPS模块 (断电/复位引脚控制, 或发送UBX CFG-RST) */
bool    GpsRestartModule(void);

/** @brief 获取GPS运行状态摘要 (地面站状态面板) */
bool    GpsGetStatusSummary(TGpsStatusSummary* pSummary);

/** @brief 获取GPS通信状态 */
uint8_t GpsGetCommunicationState(void);

/* =========================================================================
 * 第四部分：Home点管理 (由地面站MAVLink命令 → A35 → M33触发)
 * ========================================================================= */

/** @brief 将当前GPS位置设为Home点 (地面站"设Home"按钮) */
bool    GpsSetCurrentAsHome(void);

/** @brief 将指定坐标设为Home点 (地面站地图选点) */
bool    GpsSetHomePosition(double lat, double lon, float alt);

/** @brief 清除Home点 */
void    GpsClearHomePosition(void);

/** @brief 查询Home点是否有效 */
bool    GpsHasHomePosition(void);

/** @brief 获取Home点坐标 */
bool    GpsGetHomePosition(double* lat, double* lon, float* alt);

/* =========================================================================
 * 第五部分：卫星信息按需订阅 (地面站进入/离开卫星视图时调用)
 * ========================================================================= */

/** @brief 开启卫星信息上报 (地面站进入卫星视图)
 *  @param intervalMs  上报间隔(ms), 建议1000~5000
 */
bool    GpsEnableSatelliteReport(uint16_t intervalMs);

/** @brief 关闭卫星信息上报 (地面站离开卫星视图) */
bool    GpsDisableSatelliteReport(void);

/** @brief 获取卫星信息快照 (由上报定时器周期调用) */
bool    GpsGetSatelliteInfo(TGpsSatData* pSatData);

/** @brief 查询卫星信息上报是否活跃 */
bool    GpsIsSatelliteReportActive(void);

/** @brief 卫星星空图上行服务 (周期调用，内部按 s_u16SatReportIntervalMs 节流)。
 *         仅在 GpsEnableSatelliteReport 使能后推送逐星数据到 SHM 分区3 sGpsSat；
 *         默认关闭，飞行时零开销。 */
void    GpsSatelliteReportService(void);

/* =========================================================================
 * 第六部分：导航工具函数 (供Simulink模型AFCToolbox调用)
 * ========================================================================= */

/** @brief 获取当前位置到Home点的水平距离 (m) */
float   GpsGetDistanceToHome(void);

/** @brief 获取当前位置到Home点的方位角 (deg, 0=北, 90=东) */
float   GpsGetBearingToHome(void);

/**
 * @brief 计算两点间的大圆距离
 * @return 水平距离 (m)
 */
float   GpsCalculateDistance(double lat1, double lon1, double lat2, double lon2);

/**
 * @brief 计算从点1到点2的方位角
 * @return 方位角 (deg, 0=北, 顺时针)
 */
float   GpsCalculateBearing(double lat1, double lon1, double lat2, double lon2);

/**
 * @brief WGS84经纬度→本地NED坐标转换 (以Home点为原点)
 * @param[in]  lat,lon,alt  目标点WGS84坐标
 * @param[out] north,east,down  相对于Home点的NED坐标 (m)
 */
void    GpsLlhToNed(double lat, double lon, float alt,
                    float* north, float* east, float* down);

/** @brief 获取当前位置的经度缩放因子 cos(latitude) */
float   GpsGetLongitudeScale(void);

/**
 * @brief 检查GPS数据是否在指定时间内更新过
 * @param maxAgeMs  最大允许数据年龄 (ms)
 * @return true=数据新鲜, false=数据过期
 */
bool    GpsIsDataFresh(uint32_t maxAgeMs);

/** @brief 获取GPS统计与诊断信息 */
bool    GpsGetStatistics(TGpsStatistics* pStats);

/** @brief 复位GPS统计计数器 */
void    GpsResetStatistics(void);

/** @brief 协议驱动报告一次校验和失败 (递增 u32ChecksumErrors，供诊断) */
void    GpsOnChecksumError(void);

/* =========================================================================
 * 第七部分：内部函数声明 (供AFCGpsUblox.c / AFCGpsNmea.c调用)
 * ========================================================================= */

/** @brief 协议检测: 输入首字节, 返回检测到的协议类型 */
EGpsProtocol GpsDetectProtocol(uint8_t firstByte);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_GPS_COM_H__ */

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/