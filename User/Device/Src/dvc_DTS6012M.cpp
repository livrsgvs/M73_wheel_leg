/**
 * @file dvc_DTS6012M.cpp
 * @author ZLLC
 * @brief DTS6012M (SDAM) 激光测距模块驱动（UART / I2C 双模式）
 * @version 0.1
 * @date 2026-06-01 0.1
 *
 * @copyright ZLLC 2026
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_DTS6012M.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 看门狗离线回调适配函数
 *
 * @param Param 指向 Class_DTS6012M 实例
 */
static void DTS6012M_Offline_Callback_Function(void *Param)
{
    Class_DTS6012M *Instance = (Class_DTS6012M *)Param;
    Instance->Offline_Callback_Function();
}

/**
 * @brief CRC16/MODBUS 计算
 *
 * 多项式 0x8005，初始值 0xFFFF，输入输出反转，结果异或值 0x0000。
 *
 * @param Data 参与校验的数据首地址
 * @param Length 数据长度
 * @return uint16_t CRC16 结果
 */
uint16_t Class_DTS6012M::CRC16(const uint8_t *Data, uint16_t Length)
{
    uint16_t CRC_Value = 0xFFFF;

    for (uint16_t i = 0; i < Length; i++)
    {
        CRC_Value ^= Data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (CRC_Value & 0x0001)
            {
                CRC_Value = (uint16_t)((CRC_Value >> 1) ^ 0xA001);
            }
            else
            {
                CRC_Value >>= 1;
            }
        }
    }

    return CRC_Value;
}

/**
 * @brief 读取小端 16 位数据
 *
 * @param Data 数据首地址
 * @return uint16_t 解析结果
 */
uint16_t Class_DTS6012M::Read_U16_Little_Endian(const uint8_t *Data)
{
    return (((uint16_t)Data[1] << 8) | Data[0]);
}

/**
 * @brief DTS6012M 初始化
 *
 * 只保存句柄、地址和模式，不在函数内做阻塞式总线访问。
 *
 * DTS6012M 的 UART/I2C 模式由模块 GPIO5 上电电平选择，硬件必须与 __Mode
 * 保持一致：GPIO5 下拉为 UART，上拉或悬空为 I2C。
 *
 * @param __Mode 通信模式，UART 或 I2C
 * @param __hi2c I2C 句柄，使用 I2C 模式时传入
 * @param __I2C_Address 模块的 7bit I2C 地址
 * @param __huart UART 句柄，使用 UART 模式时传入
 */
void Class_DTS6012M::Init(Enum_DTS6012M_Mode __Mode,
                          I2C_HandleTypeDef *__hi2c,
                          uint16_t __I2C_Address,
                          UART_HandleTypeDef *__huart)
{
    Mode = __Mode;
    I2C_Handler = __hi2c;
    I2C_Address = __I2C_Address;
    UART_Handler = __huart;

    Started = false;
    UART_Rx_Length = 0;
    memset(UART_Rx_Buffer, 0, sizeof(UART_Rx_Buffer));

    Response_Ready = false;
    Response_Command = 0;
    Response_Length = 0;
    Pending_Response_Command = 0;

    Update_Count = 0;
    memset(&Data, 0, sizeof(Data));
    Data.Frame_Rate = DTS6012M_Frame_Rate_100FPS;
    Data.Test_Register = DTS6012M_I2C_TEST_VALUE;
    Data.Status = DTS6012M_Status_DISABLE;

    // 注册看门狗实例，成功通信时通过 DaemonReload 喂狗
    if (daemon_instance == nullptr)
    {
        Daemon_Init_Config_s Daemon_Init_Config = Get_DaemonInitConfig_s(DTS6012M_DAEMON_RELOAD_COUNT, this, DTS6012M_Offline_Callback_Function);
        daemon_instance = DaemonRegister(Daemon_Init_Config);
    }
}

/**
 * @brief 看门狗离线回调
 *
 * Daemon_Task 判定模块超时未通信后调用，清除有效标志并让下一次 Update()
 * 重新发送开始测量命令，便于模块重新上电或总线恢复后重新启动。
 */
void Class_DTS6012M::Offline_Callback_Function()
{
    Started = false;
    Data.Status = DTS6012M_Status_DISABLE;
    Data.Data_Valid = false;
}

/**
 * @brief 周期更新距离数据
 *
 * I2C 模式下读取 0x00/0x01 两个距离寄存器；首次调用时先写 0x02 寄存器
 * 开始测量。UART 模式下距离由串口回调异步更新，这里只负责首次发送开始
 * 测量命令。
 *
 * @return bool I2C 模式：本次是否成功读到新数据；UART 模式：返回 false
 */
bool Class_DTS6012M::Update()
{
    if (Mode == DTS6012M_Mode_I2C)
    {
        if (I2C_Handler == nullptr)
        {
            Data.Status = DTS6012M_Status_DISABLE;
            return false;
        }

        if (!Started)
        {
            if (!I2C_Start_Measurement())
            {
                Data.Status = DTS6012M_Status_DISABLE;
                Data.Data_Valid = false;
                return false;
            }
        }

        uint8_t Distance_Buffer[2] = {0};
        if (!I2C_Read_Register_Raw(DTS6012M_REG_DISTANCE_HIGH, Distance_Buffer, 2))
        {
            Data.Status = DTS6012M_Status_DISABLE;
            Data.Data_Valid = false;
            Started = false;
            return false;
        }

        Data.Distance_MM = ((uint16_t)Distance_Buffer[0] << 8) | Distance_Buffer[1];
        Data.Main_Peak_Centroid = Data.Distance_MM;
        Data.Data_Valid = (Data.Distance_MM >= DTS6012M_DISTANCE_MIN_MM) &&
                          (Data.Distance_MM <= DTS6012M_DISTANCE_MAX_MM);
        Data.Status = DTS6012M_Status_ENABLE;
        Update_Count++;

        return true;
    }

    // UART 模式：数据在 UART_RxCpltCallback 中解析，这里只负责启动测量。
    if (!Started)
    {
        if (!UART_Start_Stream())
        {
            Data.Status = DTS6012M_Status_DISABLE;
            return false;
        }
    }

    return false;
}

/**
 * @brief UART 接收回调
 *
 * 将串口收到的字节追加到内部缓冲区后解析，支持任意长度的分包/粘包。
 * 该函数需要在 robot.cpp 的串口回调里调用。
 *
 * @param Rx_Data 接收到的数据
 * @param Length 数据长度
 */
void Class_DTS6012M::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
    if (Mode != DTS6012M_Mode_UART || Rx_Data == nullptr)
    {
        return;
    }

    for (uint16_t i = 0; i < Length; i++)
    {
        if (UART_Rx_Length >= DTS6012M_UART_RX_BUFFER_SIZE)
        {
            // 缓冲区满，丢弃最旧的一个字节
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + 1, DTS6012M_UART_RX_BUFFER_SIZE - 1);
            UART_Rx_Length = DTS6012M_UART_RX_BUFFER_SIZE - 1;
        }
        UART_Rx_Buffer[UART_Rx_Length++] = Rx_Data[i];
    }

    UART_Parse_Buffer();
}

/**
 * @brief 解析 UART 缓冲区
 *
 * 帧格式：A5 03 20 CMD 00 LEN_H LEN_L DATA... CRC_H CRC_L
 * 接收时 CRC 同时兼容高字节在前和低字节在前两种顺序。
 */
void Class_DTS6012M::UART_Parse_Buffer()
{
    while (UART_Rx_Length > 0)
    {
        uint8_t *p = UART_Rx_Buffer;
        uint16_t Frame_Length = 0;

        if (p[0] != 0xA5)
        {
            // 不是帧头，丢弃一个字节
            UART_Rx_Length--;
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + 1, UART_Rx_Length);
            continue;
        }

        if (UART_Rx_Length < 9)
        {
            break;
        }

        if (p[1] != 0x03 || p[2] != 0x20)
        {
            // 设备号或设备类型不匹配，继续向后同步
            UART_Rx_Length--;
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + 1, UART_Rx_Length);
            continue;
        }

        uint16_t Data_Length = ((uint16_t)p[5] << 8) | p[6];
        uint16_t Total_Length = 7 + Data_Length + 2;

        if (Total_Length > DTS6012M_UART_RX_BUFFER_SIZE)
        {
            UART_Rx_Length--;
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + 1, UART_Rx_Length);
            continue;
        }

        if (UART_Rx_Length < Total_Length)
        {
            break;
        }

        uint16_t CRC_Calc = CRC16(p, Total_Length - 2);
        uint16_t CRC_Rx_High_First = ((uint16_t)p[Total_Length - 2] << 8) | p[Total_Length - 1];
        uint16_t CRC_Rx_Low_First = ((uint16_t)p[Total_Length - 1] << 8) | p[Total_Length - 2];

        if (CRC_Calc != CRC_Rx_High_First && CRC_Calc != CRC_Rx_Low_First)
        {
            // 校验失败，丢弃一个字节继续同步
            UART_Rx_Length--;
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + 1, UART_Rx_Length);
            continue;
        }

        // 收到合法 CRC 的帧即认为模块在线
        if (daemon_instance != nullptr)
        {
            DaemonReload(daemon_instance);
        }

        uint8_t Command = p[3];
        uint8_t *Data = &p[7];

        if (Command == DTS6012M_UART_CMD_START_STREAM)
        {
            // 周期上报的测量帧
            if (Data_Length >= 14)
            {
                UART_Parse_Measurement_Frame(Data, Data_Length);
            }
        }
        else if (Pending_Response_Command != 0 && Command == Pending_Response_Command)
        {
            uint16_t Copy_Length = Data_Length;
            if (Copy_Length > DTS6012M_UART_RESPONSE_MAX_LENGTH)
            {
                Copy_Length = DTS6012M_UART_RESPONSE_MAX_LENGTH;
            }
            memcpy(Response_Data, Data, Copy_Length);
            Response_Command = Command;
            Response_Length = Copy_Length;
            Pending_Response_Command = 0;
            Response_Ready = true;
        }

        Frame_Length = Total_Length;

        if (UART_Rx_Length > Frame_Length)
        {
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + Frame_Length, UART_Rx_Length - Frame_Length);
        }
        UART_Rx_Length -= Frame_Length;
    }
}

/**
 * @brief 解析 UART 测量帧数据区
 *
 * 数据区共14字节，所有16位数值均为低位在前、高位在后。
 *
 * @param Frame_Data 数据区首地址
 * @param Length 数据区长度
 */
void Class_DTS6012M::UART_Parse_Measurement_Frame(const uint8_t *Frame_Data, uint16_t Length)
{
    if (Frame_Data == nullptr || Length < 14)
    {
        return;
    }

    Data.Sub_Peak_Centroid = Read_U16_Little_Endian(&Frame_Data[0]);
    Data.Temperature_Code = Read_U16_Little_Endian(&Frame_Data[2]);
    Data.Sub_Peak_Intensity = Read_U16_Little_Endian(&Frame_Data[4]);
    Data.Main_Peak_Centroid = Read_U16_Little_Endian(&Frame_Data[6]);
    Data.Main_Peak_Correction = Read_U16_Little_Endian(&Frame_Data[8]);
    Data.Main_Peak_Intensity = Read_U16_Little_Endian(&Frame_Data[10]);
    Data.Sunlight_Base = Read_U16_Little_Endian(&Frame_Data[12]);

    Data.Distance_MM = Data.Main_Peak_Centroid;
    Data.Data_Valid = (Data.Distance_MM >= DTS6012M_DISTANCE_MIN_MM) &&
                      (Data.Distance_MM <= DTS6012M_DISTANCE_MAX_MM);
    Data.Status = DTS6012M_Status_ENABLE;
    Update_Count++;
}

/**
 * @brief 发送 UART 帧（不检查模式）
 *
 * @param Command 命令码
 * @param Data 数据区，可为空
 * @param Length 数据区长度
 * @return bool 是否发送成功
 */
bool Class_DTS6012M::UART_Send_Frame_Raw(uint8_t Command, const uint8_t *Data, uint16_t Length)
{
    if (UART_Handler == nullptr || Length > (DTS6012M_UART_TX_BUFFER_SIZE - 9))
    {
        return false;
    }

    uint8_t Frame[DTS6012M_UART_TX_BUFFER_SIZE] = {0};
    Frame[0] = 0xA5;
    Frame[1] = 0x03;
    Frame[2] = 0x20;
    Frame[3] = Command;
    Frame[4] = 0x00;
    Frame[5] = (uint8_t)(Length >> 8);
    Frame[6] = (uint8_t)(Length & 0xFF);

    if (Length > 0 && Data != nullptr)
    {
        memcpy(&Frame[7], Data, Length);
    }

    uint16_t CRC_Value = CRC16(Frame, 7 + Length);
#if DTS6012M_UART_CRC_HIGH_BYTE_FIRST
    Frame[7 + Length] = (uint8_t)(CRC_Value >> 8);
    Frame[8 + Length] = (uint8_t)(CRC_Value & 0xFF);
#else
    Frame[7 + Length] = (uint8_t)(CRC_Value & 0xFF);
    Frame[8 + Length] = (uint8_t)(CRC_Value >> 8);
#endif

    return (HAL_UART_Transmit(UART_Handler, Frame, 9 + Length, DTS6012M_UART_TIMEOUT_MS) == HAL_OK);
}

/**
 * @brief 发送 UART 帧（仅 UART 模式）
 *
 * @param Command 命令码
 * @param Data 数据区，可为空
 * @param Length 数据区长度
 * @return bool 是否发送成功
 */
bool Class_DTS6012M::UART_Send_Frame(uint8_t Command, const uint8_t *Data, uint16_t Length)
{
    if (Mode != DTS6012M_Mode_UART)
    {
        return false;
    }

    return UART_Send_Frame_Raw(Command, Data, Length);
}

/**
 * @brief 发送命令并等待应答
 *
 * 注意：该函数需要中断和 HAL 时基正常工作，不能在中断服务函数或
 * 关闭中断的初始化阶段调用。
 *
 * @param Command 发送的命令码
 * @param Tx_Data 发送数据区
 * @param Tx_Length 发送数据长度
 * @param Rx_Data 接收数据缓冲区
 * @param Rx_Length 返回应答数据长度
 * @param Timeout 超时时间，单位 ms
 * @return bool 是否在超时前收到匹配的应答
 */
bool Class_DTS6012M::UART_Command_Transaction(uint8_t Command,
                                              const uint8_t *Tx_Data,
                                              uint16_t Tx_Length,
                                              uint8_t *Rx_Data,
                                              uint16_t *Rx_Length,
                                              uint32_t Timeout)
{
    if (Mode != DTS6012M_Mode_UART || UART_Handler == nullptr)
    {
        return false;
    }

    Response_Ready = false;
    Pending_Response_Command = Command;

    if (!UART_Send_Frame_Raw(Command, Tx_Data, Tx_Length))
    {
        Pending_Response_Command = 0;
        return false;
    }

    uint32_t Start_Tick = HAL_GetTick();
    while (!Response_Ready)
    {
        if ((HAL_GetTick() - Start_Tick) > Timeout)
        {
            Pending_Response_Command = 0;
            return false;
        }
    }

    uint16_t Length = Response_Length;
    if (Length > DTS6012M_UART_RESPONSE_MAX_LENGTH)
    {
        Length = DTS6012M_UART_RESPONSE_MAX_LENGTH;
    }

    if (Rx_Data != nullptr && Rx_Length != nullptr)
    {
        memcpy(Rx_Data, Response_Data, Length);
        *Rx_Length = Length;
    }

    Pending_Response_Command = 0;
    return true;
}

/* UART 命令接口 -------------------------------------------------------------*/

/**
 * @brief 开始连续测量
 *
 * 发送命令后模块按帧率周期上报测量帧，数据通过 UART_RxCpltCallback 解析。
 *
 * @return bool 是否发送成功
 */
bool Class_DTS6012M::UART_Start_Stream()
{
    if (!UART_Send_Frame(DTS6012M_UART_CMD_START_STREAM, nullptr, 0))
    {
        return false;
    }

    Started = true;
    return true;
}

/**
 * @brief 结束连续测量
 *
 * @return bool 是否结束成功，应答 0 表示成功、1 表示失败
 */
bool Class_DTS6012M::UART_Stop_Stream()
{
    uint8_t Rx_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH] = {0};
    uint16_t Rx_Length = 0;

    if (!UART_Command_Transaction(DTS6012M_UART_CMD_STOP_STREAM, nullptr, 0, Rx_Data, &Rx_Length, DTS6012M_UART_TIMEOUT_MS))
    {
        return false;
    }

    if (Rx_Length < 1 || Rx_Data[0] != 0)
    {
        return false;
    }

    Started = false;
    Data.Data_Valid = false;
    return true;
}

/**
 * @brief 查询版本号
 *
 * 应答数据为 ASCII 字符串，例如 DTS6012_APP_V1.2。
 *
 * @param Version 返回版本字符串缓冲区
 * @param Length 返回版本字符串长度
 * @param Max_Length 版本字符串缓冲区最大长度
 * @return bool 是否查询成功
 */
bool Class_DTS6012M::UART_Get_Software_Version(uint8_t *Version, uint16_t *Length, uint16_t Max_Length)
{
    if (Mode != DTS6012M_Mode_UART || Version == nullptr || Length == nullptr || Max_Length == 0)
    {
        return false;
    }

    uint8_t Rx_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH] = {0};
    uint16_t Rx_Length = 0;

    if (!UART_Command_Transaction(DTS6012M_UART_CMD_GET_VERSION, nullptr, 0, Rx_Data, &Rx_Length, DTS6012M_UART_TIMEOUT_MS))
    {
        return false;
    }

    uint16_t Copy_Length = Rx_Length;
    if (Copy_Length > Max_Length)
    {
        Copy_Length = Max_Length;
    }
    memcpy(Version, Rx_Data, Copy_Length);
    *Length = Copy_Length;

    if (Copy_Length < Max_Length)
    {
        Version[Copy_Length] = 0;
    }

    return true;
}

/**
 * @brief 设置 UART 波特率
 *
 * 模块立即切换波特率，因此本函数只负责发送命令，调用方需要在发送后自行
 * 修改 MCU 侧 UART 的波特率。
 *
 * @param Baud_Rate 波特率选择码
 * @return bool 是否发送成功
 */
bool Class_DTS6012M::UART_Set_Baud_Rate(Enum_DTS6012M_UART_Baud_Rate Baud_Rate)
{
    if (Mode != DTS6012M_Mode_UART || (uint8_t)Baud_Rate > 0x0C)
    {
        return false;
    }

    uint8_t Tx_Data[1] = {(uint8_t)Baud_Rate};
    return UART_Send_Frame(DTS6012M_UART_CMD_SET_BAUD_RATE, Tx_Data, 1);
}

/**
 * @brief 获取 UART 波特率
 *
 * 应答数据 4 字节，高字节在前，例如 00 0E 10 00 表示 921600。
 *
 * @param Baud_Rate 返回波特率
 * @return bool 是否获取成功
 */
bool Class_DTS6012M::UART_Get_Baud_Rate(uint32_t *Baud_Rate)
{
    if (Mode != DTS6012M_Mode_UART || Baud_Rate == nullptr)
    {
        return false;
    }

    uint8_t Rx_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH] = {0};
    uint16_t Rx_Length = 0;

    if (!UART_Command_Transaction(DTS6012M_UART_CMD_GET_BAUD_RATE, nullptr, 0, Rx_Data, &Rx_Length, DTS6012M_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 4)
    {
        return false;
    }

    *Baud_Rate = ((uint32_t)Rx_Data[0] << 24) |
                 ((uint32_t)Rx_Data[1] << 16) |
                 ((uint32_t)Rx_Data[2] << 8) |
                 (uint32_t)Rx_Data[3];
    return true;
}

/**
 * @brief 设置 I2C 从机地址
 *
 * 该命令只能在 UART 模式下使用。发送的数据为 (7bit地址 << 1) | 0。
 * 地址设置成功后模块需要重新上电并保持 GPIO5 为 I2C 电平才会以新地址
 * 工作在 I2C 模式。
 *
 * @param Address 新的 7bit 地址
 * @return bool 是否设置成功
 */
bool Class_DTS6012M::UART_Set_I2C_Address(uint8_t Address)
{
    if (Mode != DTS6012M_Mode_UART || Address > 0x7F)
    {
        return false;
    }

    uint8_t Tx_Data[1] = {(uint8_t)(Address << 1)};
    uint8_t Rx_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH] = {0};
    uint16_t Rx_Length = 0;

    if (!UART_Command_Transaction(DTS6012M_UART_CMD_SET_I2C_ADDR, Tx_Data, 1, Rx_Data, &Rx_Length, DTS6012M_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 1 || Rx_Data[0] != Tx_Data[0])
    {
        return false;
    }

    I2C_Address = Address;
    return true;
}

/**
 * @brief 获取 I2C 从机地址
 *
 * @param Address 返回 7bit 地址
 * @return bool 是否获取成功
 */
bool Class_DTS6012M::UART_Get_I2C_Address(uint8_t *Address)
{
    if (Mode != DTS6012M_Mode_UART || Address == nullptr)
    {
        return false;
    }

    uint8_t Rx_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH] = {0};
    uint16_t Rx_Length = 0;

    if (!UART_Command_Transaction(DTS6012M_UART_CMD_GET_I2C_ADDR, nullptr, 0, Rx_Data, &Rx_Length, DTS6012M_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 1)
    {
        return false;
    }

    *Address = (uint8_t)(Rx_Data[0] >> 1);
    I2C_Address = *Address;
    return true;
}

/**
 * @brief 设置测量帧率
 *
 * @param Frame_Rate 帧率选择码：50/100/250FPS
 * @return bool 是否设置成功
 */
bool Class_DTS6012M::UART_Set_Frame_Rate(Enum_DTS6012M_Frame_Rate Frame_Rate)
{
    if (Mode != DTS6012M_Mode_UART || (uint8_t)Frame_Rate > 0x02)
    {
        return false;
    }

    uint8_t Tx_Data[1] = {(uint8_t)Frame_Rate};
    uint8_t Rx_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH] = {0};
    uint16_t Rx_Length = 0;

    if (!UART_Command_Transaction(DTS6012M_UART_CMD_SET_FRAME_RATE, Tx_Data, 1, Rx_Data, &Rx_Length, DTS6012M_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 1 || Rx_Data[0] != Tx_Data[0])
    {
        return false;
    }

    Data.Frame_Rate = Tx_Data[0];
    return true;
}

/**
 * @brief 获取测量帧率
 *
 * @param Frame_Rate 返回帧率选择码，0x00=50FPS，0x01=100FPS，0x02=250FPS，
 *                   0xFF 表示未配置（默认 100FPS）
 * @return bool 是否获取成功
 */
bool Class_DTS6012M::UART_Get_Frame_Rate(uint8_t *Frame_Rate)
{
    if (Mode != DTS6012M_Mode_UART || Frame_Rate == nullptr)
    {
        return false;
    }

    uint8_t Rx_Data[DTS6012M_UART_RESPONSE_MAX_LENGTH] = {0};
    uint16_t Rx_Length = 0;

    if (!UART_Command_Transaction(DTS6012M_UART_CMD_GET_FRAME_RATE, nullptr, 0, Rx_Data, &Rx_Length, DTS6012M_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 1)
    {
        return false;
    }

    *Frame_Rate = Rx_Data[0];
    Data.Frame_Rate = Rx_Data[0];
    return true;
}

/* I2C 寄存器接口 ------------------------------------------------------------*/

/**
 * @brief 读取 I2C 寄存器（不检查模式）
 *
 * @param Register_Address 寄存器地址
 * @param Data 读取数据缓冲区
 * @param Length 读取长度
 * @return bool 是否读取成功
 */
bool Class_DTS6012M::I2C_Read_Register_Raw(uint8_t Register_Address, uint8_t *Data_Buffer, uint16_t Length)
{
    if (I2C_Handler == nullptr || Data_Buffer == nullptr || Length == 0)
    {
        return false;
    }

    uint8_t Status = IIC_Send_Receive_Data(I2C_Handler,
                                           (uint16_t)(I2C_Address << 1),
                                           Register_Address,
                                           I2C_MEMADD_SIZE_8BIT,
                                           Data_Buffer,
                                           Length,
                                           DTS6012M_I2C_TIMEOUT_MS,
                                           IIC_READ);

    if (Status != HAL_OK)
    {
        return false;
    }

    if (daemon_instance != nullptr)
    {
        DaemonReload(daemon_instance);
    }

    return true;
}

/**
 * @brief 写 I2C 寄存器（不检查模式）
 *
 * @param Register_Address 寄存器地址
 * @param Data 写入数据
 * @param Length 写入长度
 * @return bool 是否写入成功
 */
bool Class_DTS6012M::I2C_Write_Register_Raw(uint8_t Register_Address, const uint8_t *Data_Buffer, uint16_t Length)
{
    if (I2C_Handler == nullptr || Data_Buffer == nullptr || Length == 0)
    {
        return false;
    }

    uint8_t Status = IIC_Send_Receive_Data(I2C_Handler,
                                           (uint16_t)(I2C_Address << 1),
                                           Register_Address,
                                           I2C_MEMADD_SIZE_8BIT,
                                           (uint8_t *)Data_Buffer,
                                           Length,
                                           DTS6012M_I2C_TIMEOUT_MS,
                                           IIC_WRITE);

    if (Status != HAL_OK)
    {
        return false;
    }

    if (daemon_instance != nullptr)
    {
        DaemonReload(daemon_instance);
    }

    return true;
}

/**
 * @brief 读取 I2C 寄存器
 *
 * @param Register_Address 寄存器地址
 * @param Data 读取数据缓冲区
 * @param Length 读取长度
 * @return bool 是否读取成功
 */
bool Class_DTS6012M::I2C_Read_Register(uint8_t Register_Address, uint8_t *Data, uint16_t Length)
{
    if (Mode != DTS6012M_Mode_I2C)
    {
        return false;
    }

    return I2C_Read_Register_Raw(Register_Address, Data, Length);
}

/**
 * @brief 写 I2C 寄存器
 *
 * @param Register_Address 寄存器地址
 * @param Data 写入数据
 * @param Length 写入长度
 * @return bool 是否写入成功
 */
bool Class_DTS6012M::I2C_Write_Register(uint8_t Register_Address, const uint8_t *Data, uint16_t Length)
{
    if (Mode != DTS6012M_Mode_I2C)
    {
        return false;
    }

    return I2C_Write_Register_Raw(Register_Address, Data, Length);
}

/**
 * @brief I2C 开始测量
 *
 * 写 0x02 寄存器 1，打开激光并开始刷新距离数据。
 *
 * @return bool 是否成功
 */
bool Class_DTS6012M::I2C_Start_Measurement()
{
    if (Mode != DTS6012M_Mode_I2C || I2C_Handler == nullptr)
    {
        return false;
    }

    uint8_t Enable = 1;
    if (!I2C_Write_Register_Raw(DTS6012M_REG_MEASURE_CTRL, &Enable, 1))
    {
        return false;
    }

    Started = true;
    return true;
}

/**
 * @brief I2C 结束测量
 *
 * 写 0x02 寄存器 0，关闭激光。
 *
 * @return bool 是否成功
 */
bool Class_DTS6012M::I2C_Stop_Measurement()
{
    if (Mode != DTS6012M_Mode_I2C || I2C_Handler == nullptr)
    {
        return false;
    }

    uint8_t Enable = 0;
    if (!I2C_Write_Register_Raw(DTS6012M_REG_MEASURE_CTRL, &Enable, 1))
    {
        return false;
    }

    Started = false;
    Data.Data_Valid = false;
    return true;
}

/**
 * @brief 读取测试寄存器
 *
 * @param Test_Value 返回测试寄存器值，正常默认 0x3B
 * @return bool 是否读取成功
 */
bool Class_DTS6012M::I2C_Get_Test_Register(uint8_t *Test_Value)
{
    if (Mode != DTS6012M_Mode_I2C || Test_Value == nullptr)
    {
        return false;
    }

    if (!I2C_Read_Register_Raw(DTS6012M_REG_TEST, Test_Value, 1))
    {
        return false;
    }

    Data.Test_Register = *Test_Value;
    return true;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
