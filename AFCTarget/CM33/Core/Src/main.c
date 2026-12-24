/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can  be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

  // 本文件全局唯一编号，人工分配固定值
#define CURRENT_FILE_NO   1
#include "LogSysRunSts.h"
// PRINT_FILE_MAP()

/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "copro_sync.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "adc.h"
#include "fdcan.h"
#include "hpdma.h"
#include "i2c.h"
#include "ipcc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "stm32mp2xx_it.h"   // DWT_Init (4kHz 极速中断耗时监控的 DWT 周期计数器初始化)

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32mp2xx.h"
// #include "myir_board_defs.h"
// #include "openamp.h"
// #include "virt_uart.h"

#define __GLOBAL_VAR_FIRST_USE__
#include "AFCGlobalVar.h"
#undef  __GLOBAL_VAR_FIRST_USE__

#include "AFCTask.h"
#include "ACGCommonAPI.h"
#include "AFCMotor.h"   /* readMotorFromShm / bInitMotorAllFromCfg / motorDshotSendCmd 等执行器统一抽象层 */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
// AFC-7飞控板的时钟合闸函数实现
void AFC7_Hardware_Clock_Gating_On(void);
// AFC-7 飞控板 MPU 分区与 Cache 高速公路初始化
void AFC7_MPU_Cache_Config(void);
/* 定义最可靠的串口发送函数，避免 printf 卡死 */

 void AFC7_DCache_Enable(void);

// 双核共享内存分区尺寸校验 (定义于独立模块 AFCSHMPartition.c，此处 extern 对接，避免头文件重定义)
extern void CheckShmPartitionSizes(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint32_t testFreq[8] = {0, 0, 0, 0, 0, 0, 0, 0};

/* 复位原因捕获：main 入口读 RCC->HWRSTSCLRR 原样存此，供 GDB 观测，判定本次"整机重启"
 * 到底是供电跌落还是看门狗/软件复位。位含义（见 main() 顶部注释）。 */
volatile uint32_t g_u32BootResetCause = 0;

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
#ifdef __AFC7_DEBUG_MODE__
  __asm volatile ("bkpt #0");
#endif
  /* 复位原因捕获（须在 HAL_Init 之前、任何清标志动作之前读，读后保持不清除）。
   * RCC->HWRSTSCLRR 位定义：
   *   bit0  PORRSTF   上电/PDR 复位（整板断电重上电）
   *   bit1  BORRSTF   掉电复位（Brown-Out，供电电压跌落）★电源问题
   *   bit2  PADRSTF   外部 NRST 复位（复位按键/调试器）
   *   bit4  VCORERSTF VDDCORE 核压跌落复位 ★电源问题
   *   bit5  SYSC1RSTF CPU1(A35) 系统复位
   *   bit6  SYSC2RSTF CPU2(M33) 系统复位（A35 重载 M33 或 M33 自复位）
   *   bit7~11 IWDG1~5SYSRSTF 独立看门狗复位 ★M33 卡死被看门狗复位 */
  g_u32BootResetCause = RCC->HWRSTSCLRR;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* ==== AFC-7 MPU/Cache 高速公路 (20261014) ====
   * 区域0: DDR 0x80000000 256MB -> Normal 可缓存 (WBWA)，加速指令/数据访问
   * 区域1: 跨核共享内存 VIRTIO_SHMEM 0x812F8000 32KB -> Device 不可缓存，保证 M33/A35 核间一致
   *        (AFC-7 分区锚点 0x812F9000 = 基址 +0x1000，避开区首 remoteproc .resource_table)
   * 顺序：先配 MPU 属性与区域 -> 再依次使能 MPU / ICACHE / DCACHE。 */

  HAL_ICACHE_Enable();          // 20261014 开启指令缓存

  /* DCACHE 已开(2026-10-25 c07949e0 起，内环 8× 提速)；MPU 关(DACCVIOL，见 memory)。
   * SHM 区(VIRTIO_SHMEM 0x812F8000)是 RISAF/RIF 保护段，其上 DCACHE 维护命令 CMDENDF 永不置位，
   * 故 SHM 一致性走 AFCSHMTransfer.h 的空操作(跨核靠高频换行写回"碰巧成立"，脆弱但已过验收)；
   * 正确修法 = A35 设备树把 ipc_shmem 配 non-cacheable。DShot/GPS/RC/MTF02 等普通 DDR 缓冲
   * 仍走 AFC_Dcache*Range 做真实 clean/invalidate。 */
  AFC7_DCache_Enable();         // 开启数据缓存

  AFC7_Hardware_Clock_Gating_On();

  /* USER CODE END Init */

  // 统一配置M33完整时钟树，移除分支判断
  SystemClock_Config();
  // 刷新系统时钟全局变量（冗余但保留，兼容HAL库）
  SystemCoreClockUpdate();
  DWT_Init();   // 使能 DWT 周期计数器，供 4kHz 极速中断耗时监控与 GetM33StampTimeUs 使用

  // 1. 移除分支，所有模式统一初始化IPCC（仿真/核间通知全局可用）
  // MX_IPCC1_Init();
  // CoproSync_Init(); // 🚨 恢复它，保证飞控底座健康

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_SPI1_Init();
  MX_SPI4_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_TIM12_Init();
  MX_TIM13_Init();
  MX_TIM14_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_UART7_Init();
  /* USER CODE BEGIN 2 */

 // 在M33启动阶段、任何滤波器调用之前，必须先清零高速数据区，确保滤波器状态和类型初始化为零
  AFC_M33FastBssInit();

  FUNC_DEF_ID(main); // 直接填本函数名
  OutSysRunPID(CURRENT_FILE_NO, RUNPID_FID_GEN(), USER_INIT_HAL);
  // 系统时钟已配置、外设已就绪：启动前做一次共享内存分区尺寸校验，结果经调试串口打印
  CheckShmPartitionSizes();

  // testFreq[0] = HAL_RCC_GetFreq(RCC_CLOCKTYPE_ICN_APB1); // 读取 M33 核心总线时钟，供调试打印
  // testFreq[1] = HAL_RCC_GetFreq(RCC_CLOCKTYPE_ICN_APB2); // 读取 M33 核心总线时钟，供调试打印

 /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();
  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

   /* USER CODE BEGIN 3 */
   
  /* 调度启动后永不执行，删除旧裸机循环 */
   /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
}

/* USER CODE BEGIN 4 */
// AFC-7 飞控板级支持包：MPU 分区 + Cache 高速公路初始化
/**
  * @brief  配置 Armv8-M (Cortex-M33) MPU 内存属性与区域，随后由调用方开启 Cache。
  * @note   区域0 (DDR, 256MB) 设为 Normal 可缓存 WBWA；区域1 (跨核共享内存, 1MB)
  *         设为 Device-nGnRnE 强序不可缓存，避免 M33 数据缓存与 A35 核间共享区不一致。
  *         必须在任何外设 MX_XXX_Init() 与 DMA/核间通讯开始前调用。
  * @retval None
  */
void AFC7_MPU_Cache_Config(void)
{
    MPU_Region_InitTypeDef     mpuRegion = {0};
    MPU_Attributes_InitTypeDef mpuAttr   = {0};

    HAL_MPU_Disable();

    /* MAIR 属性槽0：Device-nGnRnE (强序) -> 仅用于真实外设寄存器 */
    mpuAttr.Number     = MPU_ATTRIBUTES_NUMBER0;
    mpuAttr.Attributes = MPU_DEVICE_NGNRNE;
    HAL_MPU_ConfigMemoryAttributes(&mpuAttr);

    /* MAIR 属性槽1：Normal 写回写分配可缓存 (0xFF) -> 用于加速 DDR */
    mpuAttr.Number     = MPU_ATTRIBUTES_NUMBER1;
    mpuAttr.Attributes = INNER_OUTER(MPU_WRITE_BACK | MPU_NON_TRANSIENT | MPU_RW_ALLOCATE);
    HAL_MPU_ConfigMemoryAttributes(&mpuAttr);

    /* 🚨 新增！MAIR 属性槽2：Normal Non-Cacheable (0x44) -> 专供共享内存！
       既不使用缓存(保证双核同步)，又属于 Normal 内存(允许非对齐访问，绝对不死机) */
    mpuAttr.Number     = MPU_ATTRIBUTES_NUMBER2;
    mpuAttr.Attributes = 0x44; 
    HAL_MPU_ConfigMemoryAttributes(&mpuAttr);

    /* 区域0：DDR 0x80000000 ~ 0x8FFFFFFF (256MB) -> 走槽1 (Cacheable) */
    mpuRegion.Enable           = MPU_REGION_ENABLE;
    mpuRegion.Number           = MPU_REGION_NUMBER0;
    mpuRegion.BaseAddress      = 0x80000000U;
    mpuRegion.LimitAddress     = 0x8FFFFFFFU;
    mpuRegion.AccessPermission = MPU_REGION_ALL_RW;
    mpuRegion.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE; 
    mpuRegion.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
    mpuRegion.AttributesIndex  = MPU_ATTRIBUTES_NUMBER1;
    HAL_MPU_ConfigRegion(&mpuRegion);

    /* 🚨 区域1：共享内存 VIRTIO_SHMEM 0x812F8000 ~ 0x812FFFFF (32KB) -> 走槽2 (Normal Non-Cacheable)
     *   (AFC-7 分区锚点 0x812F9000 = 基址 +0x1000，避开区首 remoteproc .resource_table) */
    mpuRegion.Enable           = MPU_REGION_ENABLE;
    mpuRegion.Number           = MPU_REGION_NUMBER1;
    mpuRegion.BaseAddress      = 0x812F8000U;
    mpuRegion.LimitAddress     = 0x812FFFFFU;    // 0x812F8000 + 32K -1
    mpuRegion.AccessPermission = MPU_REGION_ALL_RW;
    mpuRegion.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE; 
    mpuRegion.IsShareable      = MPU_ACCESS_OUTER_SHAREABLE;   // 允许跨核共享
    mpuRegion.AttributesIndex  = MPU_ATTRIBUTES_NUMBER2; // 🚨 使用 0x44 属性槽
    HAL_MPU_ConfigRegion(&mpuRegion);

    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/* 使能 DCACHE（最小化直接寄存器版，因 HAL 缺 stm32mp2xx_hal_dcache.c/.h）
   * DCACHE = 16KB 数据缓存，位于 M33 S-AHB 总线，缓存 MPU/默认属性标记为可缓存的数据区 */
  void AFC7_DCache_Enable(void)
  {
      /* 1. 全缓存失效，清掉可能残留的脏数据 */
      DCACHE_NS->CR |= DCACHE_CR_CACHEINV;
      while ((DCACHE_NS->SR & DCACHE_SR_BUSYF) != 0U) {
      }
      
      /* 2. 使能 DCACHE */
      DCACHE_NS->CR |= DCACHE_CR_EN;
      while ((DCACHE_NS->CR & DCACHE_CR_EN) == 0U) {
      }
  }

// AFC-7飞控板的时钟合闸函数实现
/**
  * @brief  飞控板级支持包：硬件时钟总线强行常开配置
  * @note   针对 AFC-7 飞控板多核异构环境下的 M33 核心量身定制。
  * 由于 CubeMX 触发了异构保护机制未自动生成时钟门控代码，
  * 本函数必须在 main() 函数调用 HAL_Init() 以及任何外设 MX_XXX_Init() 之前执行！
  * @retval None
  */
void AFC7_Hardware_Clock_Gating_On(void)
{
/* ==================================================================
     * 1. GPIO 全组端口时钟使能 (必须最优先，防止 MX_GPIO_Init 引脚配置死机)
     * ================================================================== */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    // __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE(); // FDCAN / SPI / TIM 常用引脚组
    // __HAL_RCC_GPIOE_CLK_ENABLE(); // 高级定时器 TIM1/TIM8 常用引脚组
    // __HAL_RCC_GPIOF_CLK_ENABLE(); // SPI4 / I2C3 常用引脚组
    __HAL_RCC_GPIOG_CLK_ENABLE(); // UART5 / UART4 常用引脚组
    // __HAL_RCC_GPIOH_CLK_ENABLE(); // 备用 GPIO 组
    __HAL_RCC_GPIOI_CLK_ENABLE(); // 备用 GPIO 组
    __HAL_RCC_GPIOZ_CLK_ENABLE(); // 跨域/低功耗控制引脚组

    /* ==================================================================
     * 2. 基础系统时钟与核心核间通讯 (IPCC1 + HPDMA1)
     * ================================================================== */
    __HAL_RCC_TIM6_CLK_ENABLE();   // 关键死穴：HAL 库自身的 Timebase Source (TIM6)
    // __HAL_RCC_IPCC1_CLK_ENABLE();  // 📢 核间通讯时钟：确保 M33 与 A35 通过 OpenAMP 交互时不卡死
    // __HAL_RCC_HPDMA1_CLK_ENABLE(); // 高性能 DMA1 时钟：用于传感器数据的无感搬运
    // __HAL_RCC_HPDMA2_CLK_ENABLE(); // 高性能 DMA2 时钟：用于传感器数据的无感搬运
    

    /* ==================================================================
     * 3. 强行开启片内共享内存依赖的全部 SRAM 时钟
     * ================================================================== */
    // __HAL_RCC_SYSRAM_CLK_ENABLE();   // 开启系统级 SRAM 总线时钟
    // __HAL_RCC_BKPSRAM_CLK_ENABLE();  // 开启备份 SRAM 时钟
    // __HAL_RCC_RETRAM_CLK_ENABLE();

    /* ==================================================================
     * 4. 模拟采样外设 (ADC1 & ADC2)
     * ================================================================== */
    __HAL_RCC_ADC12_CLK_ENABLE();  // 在 MP2 中，ADC1 和 ADC2 共用该总线时钟开关

    /* ==================================================================
     * 5. 飞控核心车载总线 (双 FDCAN)
     * ================================================================== */
    __HAL_RCC_FDCAN_CLK_ENABLE();  // 使能 FDCAN 外设控制总线时钟（覆盖 FDCAN1 和 FDCAN2）

    /* ==================================================================
     * 6. 板载传感器与通信总线 (I2C & SPI)
     * ================================================================== */
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_I2C3_CLK_ENABLE();

    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_SPI4_CLK_ENABLE();

    /* ==================================================================
     * 7. 电调控制、PWM 输出及捕获定时器阵列 (TIM)
     * ================================================================== */
    // 高级定时器 (Motor Control)
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();
    
    // 通用定时器
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_TIM12_CLK_ENABLE();
    __HAL_RCC_TIM13_CLK_ENABLE();
    __HAL_RCC_TIM14_CLK_ENABLE();

    /* ==================================================================
     * 8. 庞大的串行通讯总线阵列 (UART & USART)
     * ================================================================== */
    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_UART5_CLK_ENABLE();
    __HAL_RCC_UART7_CLK_ENABLE();
    __HAL_RCC_UART8_CLK_ENABLE();
    __HAL_RCC_UART9_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();

     /* ==================================================================
     * 9. 硬件同步屏障 (确保所有总线供电和时钟完全稳定)
     * ================================================================== */
    __DSB(); // Data Synchronization Barrier (数据同步屏障：确保所有时钟寄存器写入已完成)
    __ISB(); // Instruction Synchronization Barrier (指令同步屏障：刷新 M33 内核流水线)
}

void AFC7_Trigger_System_Hot_Reset(void)
{
// 1. 🚨 精准检测：如果不是冷启动（PORRSTF位为0），说明是调试器热复位进来的
    if ((RCC->HWRSTSCLRR & RCC_HWRSTSCLRR_PORRSTF) == 0)
    {
        /* ----------------------------------------------------------------- */
        /* 🤝 局部清洗：不触发系统复位，只对 M33 侧可见的外设进行软清洗 */
        /* ----------------------------------------------------------------- */
        
        // 清除所有的复位状态标志（向该寄存器写全 1 会自动清除对应标志）
        RCC->HWRSTSCLRR = 0xFFFFFFFF;
        
        // 2. 🚨 纯掩码封杀：直接关闭 M33 侧（CPU2）所有的 IPCC1 中断使能
        // 在 MP257 架构中，C2CR 的低 2 位（Bit 0 和 Bit 1）掌控着中断大门
        // 我们用 0xFFFFFFFC 直接把这两位清零，从物理电平上直接断开 A35 的信号源
        IPCC1->C2CR &= 0xFFFFFFFC;
        
        // 3. 强行向状态清除寄存器写全 1，强制洗掉硬件内部属于 M33 侧的所有通道状态 (Occupied/Free)
        IPCC1->C2SCR = 0xFFFFFFFF;
        
        // 4. 清除 M33 侧 NVIC 内部所有可能处于挂起状态的旧中断
        // 🚨 同样改用硬核中断号：在 M33 (Cortex-M33) 的 NVIC 体系中，
        // IPCC1_CPU2 对应的硬件接收和发送中断位置一般为固定的中断向量号，
        // 为了确保头文件兼容，我们可以直接在底层清除这两个潜在的隐患：
        #if defined(IPCC1_CPU2_RX_IRQn)
        HAL_NVIC_ClearPendingIRQ(IPCC1_CPU2_RX_IRQn);
        HAL_NVIC_ClearPendingIRQ(IPCC1_CPU2_TX_IRQn);
        #elif defined(IPCC1_RX_IRQn)
        HAL_NVIC_ClearPendingIRQ(IPCC1_RX_IRQn);
        HAL_NVIC_ClearPendingIRQ(IPCC1_TX_IRQn);
        #else
        // 如果宏定义全部失效，直接通过内核原生 NVIC 寄存器无脑清除（全平台通用）
        // 针对常驻硬件中断线进行 Pending 标志位刷洗
        NVIC->ICPR[0] = 0xFFFFFFFF;
        NVIC->ICPR[1] = 0xFFFFFFFF;
        #endif
        
        // 5. 让内部流水线同步，保证清零立刻生效
        __DSB();
        __ISB();
        
        // 💡 局部复位完成，平滑向下执行，无缝衔接随后的 MX_IPCC1_Init
        return;
    }
    
    // 如果是正常的冷启动上电，同样清洗标志放行
    RCC->HWRSTSCLRR = 0xFFFFFFFF;
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  /* 注：DShot 已改为单次 DMA（setMotorVal 每次发 1 帧，发完即停，对齐 Betaflight），
   * 无需完成中断，也无需在此 PeriodElapsed 回调里重启 DMA。 */
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
