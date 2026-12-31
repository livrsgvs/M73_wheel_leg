/**
 * @file dvc_SDM20.cpp
 * @author ZLLC
 * @brief SDM20 激光测距模块驱动（UART / I2C 双模式）
 * @version 0.1
 * @date 2026-06-01 0.1
 *
 * @copyright ZLLC 2026
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_SDM20.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 看门狗离线回调适配函数
 *
 * @param Param 指向 Class_SDM20 实例
 */
static void SDM20_Offline_Callback_Function(void *Param)
{
    Class_SDM20 *Instance = (Class_SDM20 *)Param;
    Instance->Offline_Callback_Function();
}

/**
 * @brief UART 校验和计算
 *
 * 说明书定义：从命令字节开始到最后一个数据字节求和后取反。
 *
 * @param Data 参与校验的数据首地址
 * @param Length 数据长度
 * @return uint8_t 校验和
 */
uint8_t Class_SDM20::Checksum(const uint8_t *Data, uint16_t Length)
{
    uint8_t Sum = 0;

    for (uint16_t i = 0; i < Length; i++)
    {
        Sum += Data[i];
    }

    return (uint8_t)(~Sum);
}

/**
 * @brief SDM20 初始化
 *
 * 保存句柄、地址和模式。若调用方同时提供了另一路通信句柄，则按照 Init
 * 指定的模式发送一次接口切换命令（模块本来就在目标模式时该命令无影响）；
 * 只使用目标模式的句柄时，要求模块已经预先配置为对应模式。
 *
 * @param __Mode 通信模式，UART 或 I2C
 * @param __hi2c I2C 句柄，使用 I2C 模式时传入
 * @param __I2C_Address 模块的 7bit I2C 地址
 * @param __huart UART 句柄，使用 UART 模式时传入
 */
void Class_SDM20::Init(Enum_SDM20_Mode __Mode,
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
    Data.Output_Frequency_Hz = 200;
    Data.ID = SDM20_I2C_ID;
    Data.Status = SDM20_Status_DISABLE;

    // 注册看门狗实例，成功通信时通过 DaemonReload 喂狗
    if (daemon_instance == nullptr)
    {
        Daemon_Init_Config_s Daemon_Init_Config = Get_DaemonInitConfig_s(SDM20_DAEMON_RELOAD_COUNT, this, SDM20_Offline_Callback_Function);
        daemon_instance = DaemonRegister(Daemon_Init_Config);
    }

    if (Mode == SDM20_Mode_I2C)
    {
        // 如果外部同时接了 UART，先发送切换到 I2C 的命令；
        // 模块本来就在 I2C 模式时该命令没有影响。
        if (UART_Handler != nullptr)
        {
            uint8_t Switch_Data[2] = {0x1F, 0x1F};
            UART_Send_Command_Raw(SDM20_UART_CMD_SWITCH_TO_I2C, Switch_Data, 2);
        }
    }
    else
    {
        // 如果外部同时接了 I2C，先通过 0x04/0x05 寄存器把模块切到 UART。
        if (I2C_Handler != nullptr)
        {
            uint8_t Switch_Data = 0xA5;
            I2C_Write_Register_Raw(SDM20_REG_SWITCH_UART_H, &Switch_Data, 1);
            Switch_Data = 0x5A;
            I2C_Write_Register_Raw(SDM20_REG_SWITCH_UART_L, &Switch_Data, 1);
        }
    }
}

/**
 * @brief 看门狗离线回调
 *
 * Daemon_Task 判定模块超时未通信后调用，清除有效标志并让下一次 Update()
 * 重新发送开启测距命令，便于模块重新上电或总线恢复后重新启动。
 */
void Class_SDM20::Offline_Callback_Function()
{
    Started = false;
    Data.Status = SDM20_Status_DISABLE;
    Data.Data_Valid = false;
}

/**
 * @brief 周期更新距离数据
 *
 * I2C 模式下直接读取 0x00/0x01 两个距离寄存器；首次调用时先写 0x02
 * 寄存器打开激光。UART 模式下距离由串口回调异步更新，这里只负责在首次
 * 调用时发送开启测距命令。
 *
 * @return bool I2C 模式：本次是否成功读到新数据；UART 模式：返回 false
 */
bool Class_SDM20::Update()
{
    if (Mode == SDM20_Mode_I2C)
    {
        if (I2C_Handler == nullptr)
        {
            Data.Status = SDM20_Status_DISABLE;
            return false;
        }

        if (!Started)
        {
            if (!I2C_Start_Ranging())
            {
                Data.Status = SDM20_Status_DISABLE;
                Data.Data_Valid = false;
                return false;
            }
        }

        uint8_t Distance_Buffer[2] = {0};
        if (!I2C_Read_Register_Raw(SDM20_REG_DISTANCE_HIGH, Distance_Buffer, 2))
        {
            Data.Status = SDM20_Status_DISABLE;
            Data.Data_Valid = false;
            Started = false;
            return false;
        }

        Data.Distance_MM = ((uint16_t)Distance_Buffer[0] << 8) | Distance_Buffer[1];
        Data.Data_Valid = (Data.Distance_MM >= SDM20_DISTANCE_MIN_MM) &&
                          (Data.Distance_MM < SDM20_DISTANCE_INVALID_MM);
        Data.Status = SDM20_Status_ENABLE;
        Update_Count++;

        return true;
    }

    // UART 模式：数据在 UART_RxCpltCallback 中解析，这里只负责启动测距。
    if (!Started)
    {
        if (!UART_Start_Ranging())
        {
            Data.Status = SDM20_Status_DISABLE;
            return false;
        }
    }

    return false;
}

/**
 * @brief UART 接收回调
 *
 * 将串口收到的字节追加到内部环形缓冲区后解析，支持任意长度的分包/粘包。
 * 该函数需要在 robot.cpp 的串口回调里调用。
 *
 * @param Rx_Data 接收到的数据
 * @param Length 数据长度
 */
void Class_SDM20::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
    if (Mode != SDM20_Mode_UART || Rx_Data == nullptr)
    {
        return;
    }

    for (uint16_t i = 0; i < Length; i++)
    {
        if (UART_Rx_Length >= SDM20_UART_RX_BUFFER_SIZE)
        {
            // 缓冲区满，丢弃最旧的一个字节
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + 1, SDM20_UART_RX_BUFFER_SIZE - 1);
            UART_Rx_Length = SDM20_UART_RX_BUFFER_SIZE - 1;
        }
        UART_Rx_Buffer[UART_Rx_Length++] = Rx_Data[i];
    }

    UART_Parse_Buffer();
}

/**
 * @brief 解析 UART 缓冲区
 *
 * 支持两种帧：
 *   1. 测距数据帧：5C + 距离低字节 + 距离高字节 + 校验和，共4字节；
 *   2. 命令应答帧：5A + (命令码|0x80) + 长度 + 数据 + 校验和。
 */
void Class_SDM20::UART_Parse_Buffer()
{
    while (UART_Rx_Length > 0)
    {
        uint8_t *p = UART_Rx_Buffer;
        uint16_t Frame_Length = 0;

        if (p[0] == 0x5C)
        {
            // 测距数据帧
            if (UART_Rx_Length < 4)
            {
                break;
            }

            if (p[3] == Checksum(&p[1], 2))
            {
                uint16_t Distance = (uint16_t)p[1] | ((uint16_t)p[2] << 8);
                Data.Distance_MM = Distance;
                Data.Data_Valid = (Distance >= SDM20_DISTANCE_MIN_MM) &&
                                  (Distance < SDM20_DISTANCE_INVALID_MM);
                Data.Status = SDM20_Status_ENABLE;
                Update_Count++;
                if (daemon_instance != nullptr)
                {
                    DaemonReload(daemon_instance);
                }
                Frame_Length = 4;
            }
        }
        else if (p[0] == 0x5A)
        {
            // 命令应答帧
            if (UART_Rx_Length < 3)
            {
                break;
            }

            uint16_t Data_Length = p[2];
            uint16_t Total_Length = 3 + Data_Length + 1;

            if (Total_Length > SDM20_UART_RX_BUFFER_SIZE)
            {
                Frame_Length = 0;
            }
            else if (UART_Rx_Length < Total_Length)
            {
                break;
            }
            else if (p[Total_Length - 1] == Checksum(&p[1], Total_Length - 2))
            {
                // 收到合法应答帧也说明模块在线
                if (daemon_instance != nullptr)
                {
                    DaemonReload(daemon_instance);
                }

                if (Pending_Response_Command != 0 && p[1] == Pending_Response_Command)
                {
                    uint16_t Copy_Length = Data_Length;
                    if (Copy_Length > SDM20_UART_RESPONSE_MAX_LENGTH)
                    {
                        Copy_Length = SDM20_UART_RESPONSE_MAX_LENGTH;
                    }
                    memcpy(Response_Data, &p[3], Copy_Length);
                    Response_Command = p[1];
                    Response_Length = Copy_Length;
                    Pending_Response_Command = 0;
                    Response_Ready = true;
                }
                Frame_Length = Total_Length;
            }
        }

        if (Frame_Length == 0)
        {
            // 当前字节不是有效帧头或校验失败，丢弃一个字节继续同步
            UART_Rx_Length--;
            memmove(UART_Rx_Buffer, UART_Rx_Buffer + 1, UART_Rx_Length);
        }
        else
        {
            if (UART_Rx_Length > Frame_Length)
            {
                memmove(UART_Rx_Buffer, UART_Rx_Buffer + Frame_Length, UART_Rx_Length - Frame_Length);
            }
            UART_Rx_Length -= Frame_Length;
        }
    }
}

/**
 * @brief 发送 UART 命令帧（不检查模式）
 *
 * @param Command 命令码
 * @param Data 数据区，可为空
 * @param Length 数据区长度
 * @return bool 是否发送成功
 */
bool Class_SDM20::UART_Send_Command_Raw(uint8_t Command, const uint8_t *Data, uint8_t Length)
{
    if (UART_Handler == nullptr || Length > (SDM20_UART_TX_BUFFER_SIZE - 4))
    {
        return false;
    }

    uint8_t Frame[SDM20_UART_TX_BUFFER_SIZE] = {0};
    Frame[0] = 0x5A;
    Frame[1] = Command;
    Frame[2] = Length;

    if (Length > 0 && Data != nullptr)
    {
        memcpy(&Frame[3], Data, Length);
    }

    Frame[3 + Length] = Checksum(&Frame[1], 2 + Length);

    return (HAL_UART_Transmit(UART_Handler, Frame, 4 + Length, SDM20_UART_TIMEOUT_MS) == HAL_OK);
}

/**
 * @brief 发送 UART 命令帧（仅 UART 模式）
 *
 * @param Command 命令码
 * @param Data 数据区，可为空
 * @param Length 数据区长度
 * @return bool 是否发送成功
 */
bool Class_SDM20::UART_Send_Command(uint8_t Command, const uint8_t *Data, uint8_t Length)
{
    if (Mode != SDM20_Mode_UART)
    {
        return false;
    }

    return UART_Send_Command_Raw(Command, Data, Length);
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
bool Class_SDM20::UART_Command_Transaction(uint8_t Command,
                                           const uint8_t *Tx_Data,
                                           uint8_t Tx_Length,
                                           uint8_t *Rx_Data,
                                           uint8_t *Rx_Length,
                                           uint32_t Timeout)
{
    if (Mode != SDM20_Mode_UART || UART_Handler == nullptr)
    {
        return false;
    }

    Response_Ready = false;
    Pending_Response_Command = (uint8_t)(Command | 0x80);

    if (!UART_Send_Command_Raw(Command, Tx_Data, Tx_Length))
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
    if (Length > SDM20_UART_RESPONSE_MAX_LENGTH)
    {
        Length = SDM20_UART_RESPONSE_MAX_LENGTH;
    }

    if (Rx_Data != nullptr && Rx_Length != nullptr)
    {
        memcpy(Rx_Data, Response_Data, Length);
        *Rx_Length = (uint8_t)Length;
    }

    Pending_Response_Command = 0;
    return true;
}

/**
 * @brief 在 UART 与 I2C 之间切换模块通信接口
 *
 * UART -> I2C：发送 5A 1F 02 1F 1F A0；
 * I2C -> UART：依次写 0x04=0xA5、0x05=0x5A。
 *
 * @param __Mode 目标模式
 * @return bool 切换是否成功
 */
bool Class_SDM20::Switch_Mode(Enum_SDM20_Mode __Mode)
{
    if (__Mode == Mode)
    {
        return true;
    }
    if ((__Mode == SDM20_Mode_I2C && I2C_Handler == nullptr) ||
        (__Mode == SDM20_Mode_UART && UART_Handler == nullptr))
    {
        return false;
    }

    if (__Mode == SDM20_Mode_I2C)
    {
        // UART -> I2C：模块收到命令后切换接口，应答可能因接口切换而丢失，
        // 因此这里只确认命令发送成功，不等待应答。
        uint8_t Tx_Data[2] = {0x1F, 0x1F};
        if (!UART_Send_Command_Raw(SDM20_UART_CMD_SWITCH_TO_I2C, Tx_Data, 2))
        {
            return false;
        }
    }
    else
    {
        // I2C -> UART
        uint8_t Switch_Data = 0xA5;
        if (!I2C_Write_Register_Raw(SDM20_REG_SWITCH_UART_H, &Switch_Data, 1))
        {
            return false;
        }
        Switch_Data = 0x5A;
        if (!I2C_Write_Register_Raw(SDM20_REG_SWITCH_UART_L, &Switch_Data, 1))
        {
            return false;
        }
    }

    Mode = __Mode;
    Started = false;
    return true;
}

/* UART 命令接口 -------------------------------------------------------------*/

/**
 * @brief 修改 UART 波特率
 *
 * 支持 9600/19200/38400/115200/230400/256000/460800。
 * 模块收到命令后会立即切换波特率，因此本函数只负责发送命令，调用方
 * 需要在发送后自行修改 MCU 侧 UART 的波特率。
 *
 * @param Baud_Rate 目标波特率
 * @return bool 是否发送成功
 */
bool Class_SDM20::UART_Set_Baud_Rate(uint32_t Baud_Rate)
{
    if (Mode != SDM20_Mode_UART)
    {
        return false;
    }

    switch (Baud_Rate)
    {
    case 9600:
    case 19200:
    case 38400:
    case 115200:
    case 230400:
    case 256000:
    case 460800:
        break;
    default:
        return false;
    }

    uint16_t Value = (uint16_t)(Baud_Rate / 100);
    uint8_t Tx_Data[2] = {(uint8_t)(Value & 0xFF), (uint8_t)(Value >> 8)};

    return UART_Send_Command(SDM20_UART_CMD_SET_BAUD_RATE, Tx_Data, 2);
}

/**
 * @brief 设置 UART 输出频率
 *
 * 仅支持 200/100/50/20/10/1Hz，分频因子 = 10000/频率 - 1。
 *
 * @param Frequency_Hz 目标频率
 * @return bool 是否设置成功
 */
bool Class_SDM20::UART_Set_Output_Frequency(uint16_t Frequency_Hz)
{
    if (Mode != SDM20_Mode_UART ||
        (Frequency_Hz != 200 && Frequency_Hz != 100 && Frequency_Hz != 50 &&
         Frequency_Hz != 20 && Frequency_Hz != 10 && Frequency_Hz != 1))
    {
        return false;
    }

    uint16_t Divider = (uint16_t)(10000 / Frequency_Hz - 1);
    uint8_t Tx_Data[2] = {(uint8_t)(Divider & 0xFF), (uint8_t)(Divider >> 8)};
    uint8_t Rx_Data[SDM20_UART_RESPONSE_MAX_LENGTH] = {0};
    uint8_t Rx_Length = 0;

    if (!UART_Command_Transaction(SDM20_UART_CMD_SET_FREQUENCY, Tx_Data, 2, Rx_Data, &Rx_Length, SDM20_UART_TIMEOUT_MS))
    {
        return false;
    }

    Data.Output_Frequency_Hz = Frequency_Hz;
    return true;
}

/**
 * @brief 读取 UART 输出频率
 *
 * @param Frequency_Hz 返回频率
 * @return bool 是否读取成功
 */
bool Class_SDM20::UART_Get_Output_Frequency(uint16_t *Frequency_Hz)
{
    if (Mode != SDM20_Mode_UART || Frequency_Hz == nullptr)
    {
        return false;
    }

    uint8_t Tx_Data[2] = {0x1B, 0x1B};
    uint8_t Rx_Data[SDM20_UART_RESPONSE_MAX_LENGTH] = {0};
    uint8_t Rx_Length = 0;

    if (!UART_Command_Transaction(SDM20_UART_CMD_READ_FREQUENCY, Tx_Data, 2, Rx_Data, &Rx_Length, SDM20_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 2)
    {
        return false;
    }

    uint16_t Divider = (uint16_t)Rx_Data[0] | ((uint16_t)Rx_Data[1] << 8);
    if (Divider >= 10000)
    {
        return false;
    }

    *Frequency_Hz = (uint16_t)(10000 / (Divider + 1));
    Data.Output_Frequency_Hz = *Frequency_Hz;
    return true;
}

/**
 * @brief 读取产品序列号
 *
 * 应答数据 4 字节，小端模式（低位在前）。示例 10 01 00 00 表示 272。
 *
 * @param Serial_Number 返回序列号
 * @return bool 是否读取成功
 */
bool Class_SDM20::UART_Get_Serial_Number(uint32_t *Serial_Number)
{
    if (Mode != SDM20_Mode_UART || Serial_Number == nullptr)
    {
        return false;
    }

    uint8_t Tx_Data[4] = {0x0D, 0x0D, 0x0D, 0x0D};
    uint8_t Rx_Data[SDM20_UART_RESPONSE_MAX_LENGTH] = {0};
    uint8_t Rx_Length = 0;

    if (!UART_Command_Transaction(SDM20_UART_CMD_READ_SERIAL_NUMBER, Tx_Data, 4, Rx_Data, &Rx_Length, SDM20_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 4)
    {
        return false;
    }

    *Serial_Number = (uint32_t)Rx_Data[0] |
                     ((uint32_t)Rx_Data[1] << 8) |
                     ((uint32_t)Rx_Data[2] << 16) |
                     ((uint32_t)Rx_Data[3] << 24);
    Data.Serial_Number = *Serial_Number;
    return true;
}

/**
 * @brief 读取软件版本号
 *
 * 说明书示例：应答数据 03 02 表示 V2.3，小端模式下 02 为2、03为3。
 *
 * @param Major 返回主版本
 * @param Minor 返回次版本
 * @return bool 是否读取成功
 */
bool Class_SDM20::UART_Get_Software_Version(uint8_t *Major, uint8_t *Minor)
{
    if (Mode != SDM20_Mode_UART || Major == nullptr || Minor == nullptr)
    {
        return false;
    }

    uint8_t Tx_Data[2] = {0x16, 0x16};
    uint8_t Rx_Data[SDM20_UART_RESPONSE_MAX_LENGTH] = {0};
    uint8_t Rx_Length = 0;

    if (!UART_Command_Transaction(SDM20_UART_CMD_READ_VERSION, Tx_Data, 2, Rx_Data, &Rx_Length, SDM20_UART_TIMEOUT_MS))
    {
        return false;
    }
    if (Rx_Length < 2)
    {
        return false;
    }

    *Major = Rx_Data[1];
    *Minor = Rx_Data[0];
    Data.Software_Version_Major = *Major;
    Data.Software_Version_Minor = *Minor;
    return true;
}

/**
 * @brief 开启 UART 测距
 *
 * @return bool 是否发送成功
 */
bool Class_SDM20::UART_Start_Ranging()
{
    uint8_t Tx_Data[2] = {0x02, 0x00};

    if (!UART_Send_Command(SDM20_UART_CMD_RANGING, Tx_Data, 2))
    {
        return false;
    }

    Started = true;
    return true;
}

/**
 * @brief 停止 UART 测距
 *
 * @return bool 是否发送成功
 */
bool Class_SDM20::UART_Stop_Ranging()
{
    uint8_t Tx_Data[2] = {0x00, 0x00};

    if (!UART_Send_Command(SDM20_UART_CMD_RANGING, Tx_Data, 2))
    {
        return false;
    }

    Started = false;
    Data.Data_Valid = false;
    return true;
}

/**
 * @brief 通过 UART 命令切换为 I2C 模式
 *
 * @return bool 是否切换成功
 */
bool Class_SDM20::UART_Switch_To_I2C()
{
    return Switch_Mode(SDM20_Mode_I2C);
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
bool Class_SDM20::I2C_Read_Register_Raw(uint8_t Register_Address, uint8_t *Data_Buffer, uint16_t Length)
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
                                           SDM20_I2C_TIMEOUT_MS,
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
bool Class_SDM20::I2C_Write_Register_Raw(uint8_t Register_Address, const uint8_t *Data_Buffer, uint16_t Length)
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
                                           SDM20_I2C_TIMEOUT_MS,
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
bool Class_SDM20::I2C_Read_Register(uint8_t Register_Address, uint8_t *Data, uint16_t Length)
{
    if (Mode != SDM20_Mode_I2C)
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
bool Class_SDM20::I2C_Write_Register(uint8_t Register_Address, const uint8_t *Data, uint16_t Length)
{
    if (Mode != SDM20_Mode_I2C)
    {
        return false;
    }

    return I2C_Write_Register_Raw(Register_Address, Data, Length);
}

/**
 * @brief I2C 开启测距（打开激光）
 *
 * @return bool 是否成功
 */
bool Class_SDM20::I2C_Start_Ranging()
{
    if (Mode != SDM20_Mode_I2C || I2C_Handler == nullptr)
    {
        return false;
    }

    uint8_t Enable = 1;
    if (!I2C_Write_Register_Raw(SDM20_REG_LASER_ENABLE, &Enable, 1))
    {
        return false;
    }

    Started = true;
    return true;
}

/**
 * @brief I2C 停止测距（关闭激光）
 *
 * @return bool 是否成功
 */
bool Class_SDM20::I2C_Stop_Ranging()
{
    if (Mode != SDM20_Mode_I2C || I2C_Handler == nullptr)
    {
        return false;
    }

    uint8_t Enable = 0;
    if (!I2C_Write_Register_Raw(SDM20_REG_LASER_ENABLE, &Enable, 1))
    {
        return false;
    }

    Started = false;
    Data.Data_Valid = false;
    return true;
}

/**
 * @brief 通过 I2C 寄存器切换为 UART 模式
 *
 * 依次写 0x04=0xA5、0x05=0x5A。
 *
 * @return bool 是否切换成功
 */
bool Class_SDM20::I2C_Switch_To_UART()
{
    return Switch_Mode(SDM20_Mode_UART);
}

/**
 * @brief 修改 I2C 从机地址
 *
 * 写 0x0C 寄存器，地址为 7bit 格式（0~127）。写入成功后驱动内部地址同步
 * 更新。同一总线挂载多个同型号模块时，需要在只有一个模块在线的条件下
 * 分别配置地址，否则会发生地址冲突。
 *
 * @param Address 新的 7bit 地址
 * @return bool 是否设置成功
 */
bool Class_SDM20::I2C_Set_Address(uint8_t Address)
{
    if (Mode != SDM20_Mode_I2C || I2C_Handler == nullptr || Address > 0x7F)
    {
        return false;
    }

    if (!I2C_Write_Register_Raw(SDM20_REG_I2C_ADDRESS, &Address, 1))
    {
        return false;
    }

    I2C_Address = Address;
    return true;
}

/**
 * @brief 读取激光雷达 ID
 *
 * @param ID 返回 ID，正常默认 0x4A
 * @return bool 是否读取成功
 */
bool Class_SDM20::I2C_Get_ID(uint8_t *ID)
{
    if (Mode != SDM20_Mode_I2C || ID == nullptr)
    {
        return false;
    }

    if (!I2C_Read_Register_Raw(SDM20_REG_ID, ID, 1))
    {
        return false;
    }

    Data.ID = *ID;
    return true;
}

/**
 * @brief 读取软件版本号
 *
 * @param Major 返回主版本
 * @param Minor 返回次版本
 * @return bool 是否读取成功
 */
bool Class_SDM20::I2C_Get_Software_Version(uint8_t *Major, uint8_t *Minor)
{
    if (Mode != SDM20_Mode_I2C || Major == nullptr || Minor == nullptr)
    {
        return false;
    }

    uint8_t Version[2] = {0};
    if (!I2C_Read_Register_Raw(SDM20_REG_VERSION_HIGH, Version, 2))
    {
        return false;
    }

    *Major = Version[0];
    *Minor = Version[1];
    Data.Software_Version_Major = *Major;
    Data.Software_Version_Minor = *Minor;
    return true;
}

/**
 * @brief 读取产品序列号
 *
 * @param Serial_Number 返回序列号
 * @return bool 是否读取成功
 */
bool Class_SDM20::I2C_Get_Serial_Number(uint32_t *Serial_Number)
{
    if (Mode != SDM20_Mode_I2C || Serial_Number == nullptr)
    {
        return false;
    }

    uint8_t Serial[4] = {0};
    if (!I2C_Read_Register_Raw(SDM20_REG_SERIAL_3, Serial, 4))
    {
        return false;
    }

    *Serial_Number = ((uint32_t)Serial[0] << 24) |
                     ((uint32_t)Serial[1] << 16) |
                     ((uint32_t)Serial[2] << 8) |
                     (uint32_t)Serial[3];
    Data.Serial_Number = *Serial_Number;
    return true;
}

/**
 * @brief I2C 恢复出厂设置
 *
 * 写 0x0D 寄存器 0x01。
 *
 * @return bool 是否成功
 */
bool Class_SDM20::I2C_Soft_Reset()
{
    if (Mode != SDM20_Mode_I2C || I2C_Handler == nullptr)
    {
        return false;
    }

    uint8_t Reset = 0x01;
    if (!I2C_Write_Register_Raw(SDM20_REG_FACTORY_RESET, &Reset, 1))
    {
        return false;
    }

    // 恢复出厂设置后模块地址回到默认值，激光状态也回到默认
    I2C_Address = SDM20_DEFAULT_I2C_ADDRESS;
    Started = false;
    return true;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
