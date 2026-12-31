/**
 * @file dvc_DTS6012M.h
 * @author ZLLC
 * @brief DTS6012M (SDAM) 激光测距模块驱动（UART / I2C 双模式）
 * @version 0.1
 * @date 2026-06-01 0.1
 *
 * @copyright ZLLC 2026
 *
 */

#ifndef DVC_DTS6012M_H
#define DVC_DTS6012M_H

/* Includes ------------------------------------------------------------------*/

#include "stm32h7xx_hal.h"
#include "drv_i2c.h"
#include "drv_uart.h"
#include "daemon.h"
#include "stdint.h"
#include "stdbool.h"
#include "string.h"

/* Exported macros -----------------------------------------------------------*/

#define DTS6012M_DEFAULT_I2C_ADDRESS         0x51U   // 7bit 地址
#define DTS6012M_I2C_TEST_VALUE              0x3BU   // 0x03测试寄存器默认值
#define DTS6012M_DISTANCE_MIN_MM             200U    // 量程下限 0.2m
#define DTS6012M_DISTANCE_MAX_MM             20000U  // 量程上限 20m
#define DTS6012M_DISTANCE_INVALID_MM         0xFFFFU // 无效距离标记
#define DTS6012M_I2C_TIMEOUT_MS              20U
#define DTS6012M_UART_TIMEOUT_MS             100U
#define DTS6012M_UART_RX_BUFFER_SIZE         128U
#define DTS6012M_UART_TX_BUFFER_SIZE         96U
#define DTS6012M_UART_RESPONSE_MAX_LENGTH    64U
#define DTS6012M_DAEMON_RELOAD_COUNT         10U    // 10 × DAEMON_TASK_DT(10ms) = 100ms 离线判定

/**
 * UART 协议 CRC16 字节序。
 * 说明书正文写明“高字节在前、低字节在后”，帧示例也符合该顺序；
 * 但部分命令示例中 CRC 显示为低字节在前。若实测命令 CRC 不匹配，
 * 可将此宏改为 0。接收解析同时兼容两种顺序。
 */
#ifndef DTS6012M_UART_CRC_HIGH_BYTE_FIRST
#define DTS6012M_UART_CRC_HIGH_BYTE_FIRST     1
#endif

/* Exported types ------------------------------------------------------------*/

/**
 * @brief DTS6012M 通信模式
 *
 * 注意：该模块的通信接口由 GPIO5 上下拉状态在上电时选择：
 * GPIO5 下拉 -> UART；GPIO5 上拉或悬空 -> I2C。
 * 驱动按 Init 指定的模式使用对应的通信接口，硬件引脚必须与所选模式一致。
 */
enum Enum_DTS6012M_Mode
{
    DTS6012M_Mode_UART = 0,   // 串口模式，默认 921600bps
    DTS6012M_Mode_I2C,        // I2C 模式，默认 7bit 地址 0x51
};

/**
 * @brief DTS6012M 在线状态
 */
enum Enum_DTS6012M_Status
{
    DTS6012M_Status_DISABLE = 0,
    DTS6012M_Status_ENABLE,
};

/**
 * @brief DTS6012M UART 波特率选择码
 */
enum Enum_DTS6012M_UART_Baud_Rate
{
    DTS6012M_Baud_9600    = 0x00,
    DTS6012M_Baud_14400   = 0x01,
    DTS6012M_Baud_19200   = 0x02,
    DTS6012M_Baud_38400   = 0x03,
    DTS6012M_Baud_43000   = 0x04,
    DTS6012M_Baud_57600   = 0x05,
    DTS6012M_Baud_76800   = 0x06,
    DTS6012M_Baud_115200  = 0x07,
    DTS6012M_Baud_128000  = 0x08,
    DTS6012M_Baud_230400  = 0x09,
    DTS6012M_Baud_256000  = 0x0A,
    DTS6012M_Baud_460800  = 0x0B,
    DTS6012M_Baud_921600  = 0x0C,
};

/**
 * @brief DTS6012M 帧率选择
 */
enum Enum_DTS6012M_Frame_Rate
{
    DTS6012M_Frame_Rate_50FPS  = 0x00,
    DTS6012M_Frame_Rate_100FPS = 0x01,
    DTS6012M_Frame_Rate_250FPS = 0x02,
    DTS6012M_Frame_Rate_DEFAULT = 0xFF,   // 读取时表示未配置，默认 100FPS
};

/**
 * @brief DTS6012M UART 命令码
 *
 * 帧格式：A5 03 20 CMD 00 LEN_H LEN_L DATA... CRC_H CRC_L
 * 数据区多字节数值为低位在前、高位在后。
 */
enum Enum_DTS6012M_UART_Command
{
    DTS6012M_UART_CMD_START_STREAM  = 0x01,   // 开始测量（周期上报）
    DTS6012M_UART_CMD_STOP_STREAM   = 0x02,   // 结束测量
    DTS6012M_UART_CMD_GET_VERSION   = 0x0A,   // 查询版本号
    DTS6012M_UART_CMD_SET_BAUD_RATE = 0x10,   // 设置波特率
    DTS6012M_UART_CMD_GET_BAUD_RATE = 0x11,   // 获取波特率
    DTS6012M_UART_CMD_SET_I2C_ADDR  = 0x12,   // 设置 I2C 地址
    DTS6012M_UART_CMD_GET_I2C_ADDR  = 0x13,   // 获取 I2C 地址
    DTS6012M_UART_CMD_SET_FRAME_RATE = 0x1A,  // 设置帧率
    DTS6012M_UART_CMD_GET_FRAME_RATE = 0x1B,  // 获取帧率
};

/**
 * @brief DTS6012M I2C 寄存器地址
 */
enum Enum_DTS6012M_I2C_Register
{
    DTS6012M_REG_DISTANCE_HIGH = 0x00,   // 测量距离高8位，只读
    DTS6012M_REG_DISTANCE_LOW  = 0x01,   // 测量距离低8位，只读
    DTS6012M_REG_MEASURE_CTRL  = 0x02,   // 开始/结束测量，读写：写1开始 写0结束
    DTS6012M_REG_TEST          = 0x03,   // 测试寄存器，只读，默认 0x3B
};

/**
 * @brief DTS6012M UART 上报帧数据（共14字节）
 */
struct Struct_DTS6012M_UART_Data
{
    uint16_t Sub_Peak_Centroid;     // 次峰质心
    uint16_t Temperature_Code;      // 温度码
    uint16_t Sub_Peak_Intensity;    // 次峰强度
    uint16_t Main_Peak_Centroid;    // 主峰质心，即距离值，单位 mm
    uint16_t Main_Peak_Correction;  // 主峰校正
    uint16_t Main_Peak_Intensity;   // 主峰强度
    uint16_t Sunlight_Base;         // 阳光基底
};

/**
 * @brief DTS6012M 处理后的数据
 */
struct Struct_DTS6012M_Data
{
    uint16_t Distance_MM;               // 距离，单位 mm
    uint16_t Sub_Peak_Centroid;
    uint16_t Temperature_Code;
    uint16_t Sub_Peak_Intensity;
    uint16_t Main_Peak_Centroid;
    uint16_t Main_Peak_Correction;
    uint16_t Main_Peak_Intensity;
    uint16_t Sunlight_Base;
    uint8_t Frame_Rate;                 // 帧率选择码
    uint8_t Test_Register;              // 0x03测试寄存器值
    bool Data_Valid;                    // 距离数据是否有效
    Enum_DTS6012M_Status Status;        // 模块在线状态
};

/**
 * @brief DTS6012M 激光测距模块
 *
 * 通信模式在 Init 时确定，后续 Update、寄存器读写、UART 命令都严格按照
 * Init 指定的模式执行。I2C/UART 句柄和地址由外部注入，驱动不依赖具体任务。
 */
class Class_DTS6012M
{
public:
    void Init(Enum_DTS6012M_Mode __Mode,
              I2C_HandleTypeDef *__hi2c,
              uint16_t __I2C_Address = DTS6012M_DEFAULT_I2C_ADDRESS,
              UART_HandleTypeDef *__huart = nullptr);

    /**
     * @brief 周期更新数据
     *
     * I2C模式下读取一次距离寄存器并更新内部数据；UART模式下数据由
     * UART_RxCpltCallback 异步解析，Update 只负责首次发送开始测量命令。
     */
    bool Update();

    /**
     * @brief UART 接收回调，需由 robot.cpp 中的串口回调转发进来
     */
    void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);

    /* 数据接口 -------------------------------------------------------------*/
    inline uint16_t Get_Distance_MM();
    inline float Get_Distance_M();
    inline bool Get_Data_Valid();
    inline uint16_t Get_Sub_Peak_Centroid();
    inline uint16_t Get_Temperature_Code();
    inline uint16_t Get_Sub_Peak_Intensity();
    inline uint16_t Get_Main_Peak_Centroid();
    inline uint16_t Get_Main_Peak_Correction();
    inline uint16_t Get_Main_Peak_Intensity();
    inline uint16_t Get_Sunlight_Base();
    inline uint8_t Get_Frame_Rate();
    inline uint16_t Get_Frame_Rate_Hz();
    inline uint8_t Get_Test_Register();
    inline Enum_DTS6012M_Status Get_Status();
    inline Enum_DTS6012M_Mode Get_Mode();
    inline uint16_t Get_I2C_Address();
    inline uint32_t Get_Update_Count();

    /* 看门狗接口 -----------------------------------------------------------*/
    /**
     * @brief 获取看门狗判定的模块在线状态（超时未喂狗则为 Device_Offline）
     */
    inline Enum_Device_Status Get_Online_Status();

    /**
     * @brief 模块是否在线
     */
    inline bool Is_Online();

    /**
     * @brief 模块是否离线
     */
    inline bool Is_Offline();

    /**
     * @brief 看门狗离线回调，超时后由 Daemon_Task 调用
     */
    void Offline_Callback_Function();

    DaemonInstance *daemon_instance = nullptr;

    /* UART 命令接口（仅 UART 模式有效） ------------------------------------*/
    bool UART_Start_Stream();
    bool UART_Stop_Stream();
    bool UART_Get_Software_Version(uint8_t *Version, uint16_t *Length, uint16_t Max_Length);
    bool UART_Set_Baud_Rate(Enum_DTS6012M_UART_Baud_Rate Baud_Rate);
    bool UART_Get_Baud_Rate(uint32_t *Baud_Rate);
    bool UART_Set_I2C_Address(uint8_t Address);
    bool UART_Get_I2C_Address(uint8_t *Address);
    bool UART_Set_Frame_Rate(Enum_DTS6012M_Frame_Rate Frame_Rate);
    bool UART_Get_Frame_Rate(uint8_t *Frame_Rate);

    /* I2C 寄存器接口（仅 I2C 模式有效） ------------------------------------*/
    bool I2C_Start_Measurement();
    bool I2C_Stop_Measurement();
    bool I2C_Get_Test_Register(uint8_t *Test_Value);
    bool I2C_Read_Register(uint8_t Register_Address, uint8_t *Data, uint16_t Length);
    bool I2C_Write_Register(uint8_t Register_Address, const uint8_t *Data, uint16_t Length);

private:
    Enum_DTS6012M_Mode Mode = DTS6012M_Mode_I2C;

    I2C_HandleTypeDef *I2C_Handler = nullptr;
    UART_HandleTypeDef *UART_Handler = nullptr;
    uint16_t I2C_Address = DTS6012M_DEFAULT_I2C_ADDRESS;   // 7bit 地址
    bool Started = false;

    uint8_t UART_Rx_Buffer[DTS6012M_UART_RX_BUFFER_SIZE];
    uint16_t UART_Rx_Length = 0;

    volatile bool Response_Ready = false;
    volatile uint8_t Response_Command = 0;
    uint8_t Response_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH];
    volatile uint16_t Response_Length = 0;
    uint8_t Pending_Response_Command = 0;

    uint32_t Update_Count = 0;
    Struct_DTS6012M_Data Data;

    static uint16_t CRC16(const uint8_t *Data, uint16_t Length);
    static uint16_t Read_U16_Little_Endian(const uint8_t *Data);

    bool UART_Send_Frame_Raw(uint8_t Command, const uint8_t *Data, uint16_t Length);
    bool UART_Send_Frame(uint8_t Command, const uint8_t *Data, uint16_t Length);
    bool UART_Command_Transaction(uint8_t Command,
                                  const uint8_t *Tx_Data,
                                  uint16_t Tx_Length,
                                  uint8_t *Rx_Data,
                                  uint16_t *Rx_Length,
                                  uint32_t Timeout);
    void UART_Parse_Buffer();
    void UART_Parse_Measurement_Frame(const uint8_t *Frame_Data, uint16_t Length);

    bool I2C_Read_Register_Raw(uint8_t Register_Address, uint8_t *Data, uint16_t Length);
    bool I2C_Write_Register_Raw(uint8_t Register_Address, const uint8_t *Data, uint16_t Length);
};

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取距离值（mm）
 */
uint16_t Class_DTS6012M::Get_Distance_MM()
{
    return (Data.Distance_MM);
}

/**
 * @brief 获取距离值（m）
 */
float Class_DTS6012M::Get_Distance_M()
{
    return ((float)Data.Distance_MM / 1000.0f);
}

/**
 * @brief 获取距离数据有效性
 */
bool Class_DTS6012M::Get_Data_Valid()
{
    return (Data.Data_Valid);
}

/**
 * @brief 获取次峰质心
 */
uint16_t Class_DTS6012M::Get_Sub_Peak_Centroid()
{
    return (Data.Sub_Peak_Centroid);
}

/**
 * @brief 获取温度码
 */
uint16_t Class_DTS6012M::Get_Temperature_Code()
{
    return (Data.Temperature_Code);
}

/**
 * @brief 获取次峰强度
 */
uint16_t Class_DTS6012M::Get_Sub_Peak_Intensity()
{
    return (Data.Sub_Peak_Intensity);
}

/**
 * @brief 获取主峰质心（距离值）
 */
uint16_t Class_DTS6012M::Get_Main_Peak_Centroid()
{
    return (Data.Main_Peak_Centroid);
}

/**
 * @brief 获取主峰校正
 */
uint16_t Class_DTS6012M::Get_Main_Peak_Correction()
{
    return (Data.Main_Peak_Correction);
}

/**
 * @brief 获取主峰强度
 */
uint16_t Class_DTS6012M::Get_Main_Peak_Intensity()
{
    return (Data.Main_Peak_Intensity);
}

/**
 * @brief 获取阳光基底
 */
uint16_t Class_DTS6012M::Get_Sunlight_Base()
{
    return (Data.Sunlight_Base);
}

/**
 * @brief 获取帧率选择码
 */
uint8_t Class_DTS6012M::Get_Frame_Rate()
{
    return (Data.Frame_Rate);
}

/**
 * @brief 获取帧率（Hz）
 */
uint16_t Class_DTS6012M::Get_Frame_Rate_Hz()
{
    if (Data.Frame_Rate == DTS6012M_Frame_Rate_50FPS)
    {
        return 50;
    }
    if (Data.Frame_Rate == DTS6012M_Frame_Rate_250FPS)
    {
        return 250;
    }
    return 100;
}

/**
 * @brief 获取测试寄存器值
 */
uint8_t Class_DTS6012M::Get_Test_Register()
{
    return (Data.Test_Register);
}

/**
 * @brief 获取模块在线状态
 */
Enum_DTS6012M_Status Class_DTS6012M::Get_Status()
{
    return (Data.Status);
}

/**
 * @brief 获取当前通信模式
 */
Enum_DTS6012M_Mode Class_DTS6012M::Get_Mode()
{
    return (Mode);
}

/**
 * @brief 获取当前 I2C 7bit 地址
 */
uint16_t Class_DTS6012M::Get_I2C_Address()
{
    return (I2C_Address);
}

/**
 * @brief 获取数据更新次数
 */
uint32_t Class_DTS6012M::Get_Update_Count()
{
    return (Update_Count);
}

/**
 * @brief 获取看门狗判定的模块在线状态
 */
Enum_Device_Status Class_DTS6012M::Get_Online_Status()
{
    if (daemon_instance == nullptr)
    {
        return (Device_Offline);
    }

    return (Get_Device_Status(daemon_instance));
}

/**
 * @brief 模块是否在线
 */
bool Class_DTS6012M::Is_Online()
{
    return (Get_Online_Status() == Device_Online);
}

/**
 * @brief 模块是否离线
 */
bool Class_DTS6012M::Is_Offline()
{
    return (Get_Online_Status() == Device_Offline);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
