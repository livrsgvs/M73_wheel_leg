/**
 * @file dvc_SDM20.h
 * @author ZLLC
 * @brief SDM20 激光测距模块驱动（UART / I2C 双模式）
 * @version 0.1
 * @date 2026-06-01 0.1
 *
 * @copyright ZLLC 2026
 *
 */

#ifndef DVC_SDM20_H
#define DVC_SDM20_H

/* Includes ------------------------------------------------------------------*/

#include "stm32h7xx_hal.h"
#include "drv_i2c.h"
#include "drv_uart.h"
#include "daemon.h"
#include "stdint.h"
#include "stdbool.h"
#include "string.h"

/* Exported macros -----------------------------------------------------------*/

#define SDM20_DEFAULT_I2C_ADDRESS            0x52U   // 7bit 地址
#define SDM20_I2C_ID                         0x4AU   // 0x03寄存器默认值
#define SDM20_DISTANCE_MIN_MM                50U     // 量程下限 0.05m
#define SDM20_DISTANCE_MAX_MM                20000U  // 量程上限 20m
#define SDM20_DISTANCE_INVALID_MM            20000U  // 测不到时输出 20000
#define SDM20_I2C_TIMEOUT_MS                 20U
#define SDM20_UART_TIMEOUT_MS                100U
#define SDM20_UART_RX_BUFFER_SIZE            128U
#define SDM20_UART_TX_BUFFER_SIZE            32U
#define SDM20_UART_RESPONSE_MAX_LENGTH       32U
#define SDM20_DAEMON_RELOAD_COUNT            10U    // 10 × DAEMON_TASK_DT(10ms) = 100ms 离线判定

/* Exported types ------------------------------------------------------------*/

/**
 * @brief SDM20 通信模式
 */
enum Enum_SDM20_Mode
{
    SDM20_Mode_UART = 0,    // 串口模式，默认波特率 460800bps
    SDM20_Mode_I2C,         // I2C 模式，最高 400kHz，默认 7bit 地址 0x52
};

/**
 * @brief SDM20 在线状态
 */
enum Enum_SDM20_Status
{
    SDM20_Status_DISABLE = 0,
    SDM20_Status_ENABLE,
};

/**
 * @brief SDM20 UART 命令码
 *
 * 发送帧格式：5A + CMD + LEN + DATA... + CHECKSUM
 * 应答命令码 = 发送命令码 | 0x80
 * 校验：CMD 到最后一个 DATA 字节求和后取反
 */
enum Enum_SDM20_UART_Command
{
    SDM20_UART_CMD_READ_SERIAL_NUMBER = 0x0D,   // 读产品序列号
    SDM20_UART_CMD_READ_VERSION       = 0x16,   // 读软件版本号
    SDM20_UART_CMD_SET_BAUD_RATE      = 0x06,   // 修改波特率
    SDM20_UART_CMD_SET_FREQUENCY      = 0x0B,   // 修改输出频率
    SDM20_UART_CMD_READ_FREQUENCY     = 0x1B,   // 读取输出频率
    SDM20_UART_CMD_SWITCH_TO_I2C      = 0x1F,   // 切换为 I2C
    SDM20_UART_CMD_RANGING            = 0x0A,   // 开启/停止测距
};

/**
 * @brief SDM20 I2C 寄存器地址
 */
enum Enum_SDM20_I2C_Register
{
    SDM20_REG_DISTANCE_HIGH = 0x00,   // 距离高字节，只读
    SDM20_REG_DISTANCE_LOW  = 0x01,   // 距离低字节，只读
    SDM20_REG_LASER_ENABLE  = 0x02,   // 激光使能，只写：0关闭 1打开
    SDM20_REG_ID            = 0x03,   // 激光雷达ID，只读，默认0x4A
    SDM20_REG_SWITCH_UART_H = 0x04,   // 切换UART，写0xA5
    SDM20_REG_SWITCH_UART_L = 0x05,   // 切换UART，同时写0x5A
    SDM20_REG_VERSION_HIGH  = 0x06,   // 软件版本高字节，只读
    SDM20_REG_VERSION_LOW   = 0x07,   // 软件版本低字节，只读
    SDM20_REG_SERIAL_3      = 0x08,   // 序列号最高字节，只读
    SDM20_REG_SERIAL_2      = 0x09,   // 序列号次高字节，只读
    SDM20_REG_SERIAL_1      = 0x0A,   // 序列号次低字节，只读
    SDM20_REG_SERIAL_0      = 0x0B,   // 序列号最低字节，只读
    SDM20_REG_I2C_ADDRESS   = 0x0C,   // I2C从机地址，7bit，读写
    SDM20_REG_FACTORY_RESET = 0x0D,   // 恢复出厂设置，写0x01
};

/**
 * @brief SDM20 处理后的数据
 */
struct Struct_SDM20_Data
{
    uint16_t Distance_MM;               // 距离，单位 mm
    uint32_t Serial_Number;             // 产品序列号
    uint16_t Output_Frequency_Hz;       // UART 输出频率
    uint8_t Software_Version_Major;     // 软件版本主版本
    uint8_t Software_Version_Minor;     // 软件版本次版本
    uint8_t ID;                         // 0x03寄存器读回的ID
    bool Data_Valid;                    // 距离数据是否有效
    Enum_SDM20_Status Status;           // 模块在线状态
};

/**
 * @brief SDM20 激光测距模块
 *
 * 通信模式在 Init 时确定，后续 Update、读写寄存器、发送命令均严格按照 Init
 * 指定的模式执行。驱动不依赖具体任务，I2C/UART 句柄和地址都由外部注入。
 */
class Class_SDM20
{
public:
    void Init(Enum_SDM20_Mode __Mode,
              I2C_HandleTypeDef *__hi2c,
              uint16_t __I2C_Address = SDM20_DEFAULT_I2C_ADDRESS,
              UART_HandleTypeDef *__huart = nullptr);

    /**
     * @brief 周期更新数据
     *
     * I2C模式下读取一次距离寄存器并更新内部数据；UART模式下数据由
     * UART_RxCpltCallback 异步解析，Update 只负责首次发送开启测距命令。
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
    inline uint32_t Get_Serial_Number();
    inline uint16_t Get_Output_Frequency_Hz();
    inline uint8_t Get_Software_Version_Major();
    inline uint8_t Get_Software_Version_Minor();
    inline uint8_t Get_ID();
    inline Enum_SDM20_Status Get_Status();
    inline Enum_SDM20_Mode Get_Mode();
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

    /* 模式切换 -------------------------------------------------------------*/
    /**
     * @brief 在 UART 与 I2C 之间切换模块通信接口
     *
     * 调用方需要保证当前模式对应的通信句柄已经初始化，并且模块当前确实
     * 工作在 Mode 对应的接口上。切换成功后驱动内部 Mode 同步更新，建议
     * 等待模块完成接口切换后再使用新接口通信。
     */
    bool Switch_Mode(Enum_SDM20_Mode __Mode);

    /* UART 命令接口（仅 UART 模式有效） ------------------------------------*/
    bool UART_Set_Baud_Rate(uint32_t Baud_Rate);
    bool UART_Set_Output_Frequency(uint16_t Frequency_Hz);
    bool UART_Get_Output_Frequency(uint16_t *Frequency_Hz);
    bool UART_Get_Serial_Number(uint32_t *Serial_Number);
    bool UART_Get_Software_Version(uint8_t *Major, uint8_t *Minor);
    bool UART_Start_Ranging();
    bool UART_Stop_Ranging();
    bool UART_Switch_To_I2C();

    /* I2C 寄存器接口（仅 I2C 模式有效） ------------------------------------*/
    bool I2C_Start_Ranging();
    bool I2C_Stop_Ranging();
    bool I2C_Switch_To_UART();
    bool I2C_Set_Address(uint8_t Address);
    bool I2C_Get_ID(uint8_t *ID);
    bool I2C_Get_Software_Version(uint8_t *Major, uint8_t *Minor);
    bool I2C_Get_Serial_Number(uint32_t *Serial_Number);
    bool I2C_Soft_Reset();
    bool I2C_Read_Register(uint8_t Register_Address, uint8_t *Data, uint16_t Length);
    bool I2C_Write_Register(uint8_t Register_Address, const uint8_t *Data, uint16_t Length);

private:
    Enum_SDM20_Mode Mode = SDM20_Mode_I2C;

    I2C_HandleTypeDef *I2C_Handler = nullptr;
    UART_HandleTypeDef *UART_Handler = nullptr;
    uint16_t I2C_Address = SDM20_DEFAULT_I2C_ADDRESS;   // 7bit 地址
    bool Started = false;

    uint8_t UART_Rx_Buffer[SDM20_UART_RX_BUFFER_SIZE];
    uint16_t UART_Rx_Length = 0;

    volatile bool Response_Ready = false;
    volatile uint8_t Response_Command = 0;
    uint8_t Response_Data[SDM20_UART_RESPONSE_MAX_LENGTH];
    volatile uint16_t Response_Length = 0;
    uint8_t Pending_Response_Command = 0;

    uint32_t Update_Count = 0;
    Struct_SDM20_Data Data;

    static uint8_t Checksum(const uint8_t *Data, uint16_t Length);

    bool UART_Send_Command_Raw(uint8_t Command, const uint8_t *Data, uint8_t Length);
    bool UART_Send_Command(uint8_t Command, const uint8_t *Data, uint8_t Length);
    bool UART_Command_Transaction(uint8_t Command,
                                  const uint8_t *Tx_Data,
                                  uint8_t Tx_Length,
                                  uint8_t *Rx_Data,
                                  uint8_t *Rx_Length,
                                  uint32_t Timeout);
    void UART_Parse_Buffer();

    bool I2C_Read_Register_Raw(uint8_t Register_Address, uint8_t *Data, uint16_t Length);
    bool I2C_Write_Register_Raw(uint8_t Register_Address, const uint8_t *Data, uint16_t Length);
};

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取距离值（mm）
 */
uint16_t Class_SDM20::Get_Distance_MM()
{
    return (Data.Distance_MM);
}

/**
 * @brief 获取距离值（m）
 */
float Class_SDM20::Get_Distance_M()
{
    return ((float)Data.Distance_MM / 1000.0f);
}

/**
 * @brief 获取距离数据有效性
 */
bool Class_SDM20::Get_Data_Valid()
{
    return (Data.Data_Valid);
}

/**
 * @brief 获取产品序列号
 */
uint32_t Class_SDM20::Get_Serial_Number()
{
    return (Data.Serial_Number);
}

/**
 * @brief 获取 UART 输出频率
 */
uint16_t Class_SDM20::Get_Output_Frequency_Hz()
{
    return (Data.Output_Frequency_Hz);
}

/**
 * @brief 获取软件版本主版本
 */
uint8_t Class_SDM20::Get_Software_Version_Major()
{
    return (Data.Software_Version_Major);
}

/**
 * @brief 获取软件版本次版本
 */
uint8_t Class_SDM20::Get_Software_Version_Minor()
{
    return (Data.Software_Version_Minor);
}

/**
 * @brief 获取激光雷达 ID
 */
uint8_t Class_SDM20::Get_ID()
{
    return (Data.ID);
}

/**
 * @brief 获取模块在线状态
 */
Enum_SDM20_Status Class_SDM20::Get_Status()
{
    return (Data.Status);
}

/**
 * @brief 获取当前通信模式
 */
Enum_SDM20_Mode Class_SDM20::Get_Mode()
{
    return (Mode);
}

/**
 * @brief 获取当前 I2C 7bit 地址
 */
uint16_t Class_SDM20::Get_I2C_Address()
{
    return (I2C_Address);
}

/**
 * @brief 获取数据更新次数
 */
uint32_t Class_SDM20::Get_Update_Count()
{
    return (Update_Count);
}

/**
 * @brief 获取看门狗判定的模块在线状态
 */
Enum_Device_Status Class_SDM20::Get_Online_Status()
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
bool Class_SDM20::Is_Online()
{
    return (Get_Online_Status() == Device_Online);
}

/**
 * @brief 模块是否离线
 */
bool Class_SDM20::Is_Offline()
{
    return (Get_Online_Status() == Device_Offline);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
