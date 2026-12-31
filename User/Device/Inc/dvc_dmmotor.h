/**
 * @file dvc_dmmotor.h
 * @author cjw by yssickjgd
 * @brief 达妙电机配置与操作
 * @version 0.1
 * @date 2025-07-1 0.1 26赛季定稿
 *
 * @copyright ZLLC 2026
 *
 */

#ifndef DVC_DMMOTOR_H
#define DVC_DMMOTOR_H

/* Includes ------------------------------------------------------------------*/

#include "drv_math.h"
#include "alg_pid.h"
#include "drv_can.h"
#include "dvc_dwt.h"
#include "daemon.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 达妙电机的ID枚举类型
 *
 */
enum Enum_DM_Motor_ID : uint8_t
{
    DM_Motor_ID_UNDEFINED = 0,
    DM_Motor_ID_0x01,
    DM_Motor_ID_0x02,
    DM_Motor_ID_0x03,
    DM_Motor_ID_0x04,
    DM_Motor_ID_0x05,
    DM_Motor_ID_0x06,
    DM_Motor_ID_0x07,
    DM_Motor_ID_0x08,

    // 与M73_GIMBAL参考驱动保持一致的0xA1~0xA8槽位：
    // 反馈帧ID为0xA1~0xA8，枚举值为对应的控制帧ID 0xF1~0xF8。
    DM_Motor_ID_0xA1 = 0xF1,
    DM_Motor_ID_0xA2 = 0xF2,
    DM_Motor_ID_0xA3 = 0xF3,
    DM_Motor_ID_0xA4 = 0xF4,
    DM_Motor_ID_0xA5 = 0xF5,
    DM_Motor_ID_0xA6 = 0xF6,
    DM_Motor_ID_0xA7 = 0xF7,
    DM_Motor_ID_0xA8 = 0xF8,
};

/**
 * @brief 达妙电机控制状态
 *
 */
enum Enum_DM_Motor_Control_Status
{
    DM_Motor_Control_Status_DISABLE = 0,
    DM_Motor_Control_Status_ENABLE,
};

/**
 * @brief 达妙电机控制方式
 *
 */
enum Enum_DM_Motor_Control_Method
{
    DM_Motor_Control_Method_MIT_POSITION = 0,
    DM_Motor_Control_Method_MIT_OMEGA,
    DM_Motor_Control_Method_MIT_TORQUE,
    DM_Motor_Control_Method_POSITION_OMEGA,
    DM_Motor_Control_Method_OMEGA,
    // 参考工程中的MIT角度闭环(角度环输出速度环目标)
    DM_Motor_Control_Method_MIT_ANGLE,
};

/**
 * @brief 达妙电机的控制算法/方式
 *
 */
enum Enum_DM_Motor_Control_Alg
{
    DM_Motor_DISANLE,
    DM_PID_Omega,
    DM_PID_Angle,
};

/**
 * @brief 达妙电机源数据
 *
 */
struct Struct_DM_Motor_CAN_Rx_Data
{
    Enum_DM_Motor_ID CAN_ID;
    uint16_t Position_Reverse;
    uint8_t Omega_11_4;
    uint8_t Omega_3_0_Torque_11_8;
    uint8_t Torque_7_0;
    uint8_t MOS_Temperature;
    uint8_t Rotor_Temperature;
} __attribute__((packed));

/**
 * @brief 达妙电机经过处理的数据, 扭矩非国际单位制
 *
 */
struct Struct_DM_Motor_Rx_Data
{
    Enum_DM_Motor_ID CAN_ID;
    float Now_Angle;
    float Now_Omega;
    float Now_Torque;
    float Now_MOS_Temperature;
    float Now_Rotor_Temperature;
    uint16_t Pre_Position;
    int32_t Total_Position;
    int32_t Total_Round;
};

/**
 * @brief 达妙电机在线状态
 *
 */
enum Enum_DM_Motor_Status
{
    DM_Motor_Status_DISABLE = 0,
    DM_Motor_Status_ENABLE,
};

/**
 * @brief 达妙电机错误码
 *
 */
enum Enum_DM_Motor_ErrorCode : uint8_t
{
    ERROR_Disabled = 0x0,               // 失能
    ERROR_Enabled = 0x1,                // 使能
    ERROR_OutputShaftCalibration = 0x3, // 输出轴校准异常
    ERROR_SensorOutput = 0x4,           // 传感器输出异常
    ERROR_MotorSensor = 0x5,
    ERROR_MotorParameterRead = 0x6,     // 读取电机参数错误
    ERROR_OverVoltage = 0x8,            // 超压
    ERROR_UnderVoltage = 0x9,           // 欠压
    ERROR_OverCurrent = 0xA,            // 过电流
    ERROR_MOS_OverTemp = 0xB,           // MOS过温
    ERROR_Motor_OverTemp = 0xC,         // 电机线圈过温
    ERROR_LossCAN = 0xD,                // 通讯丢失
    ERROR_OverLoad = 0xE,               // 过载
};

/**
 * @brief 达妙电机公共反馈数据
 *
 */
struct Struct_DM_Motor_Feedback
{
    uint8_t CAN_ID; // 反馈D0的低四位
    Enum_DM_Motor_ErrorCode ErrorCode;
    float Now_Angle;
    float Now_Omega;
    float Now_Torque;
    float Now_MOS_Temperature;
    float Now_Rotor_Temperature;
};

/**
 * @brief DM4310无刷电机驱动, 控制帧与反馈协议与M73_GIMBAL参考驱动一致
 *
 * @note 初始化时Omega_Max/Torque_Max/Angle_Max必须与达妙调参助手里的VMAX/TMAX/PMAX一致,
 *       否则反馈解码和控制帧映射的比例都会错误。
 *       MIT模式控制帧ID为CAN_ID, 使能/失能帧也发送到CAN_ID。
 */
class Class_DM_Motor_4310
{
public:
    // PID角度环控制
    Class_PID PID_Angle;
    // PID角速度环控制
    Class_PID PID_Omega;

    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method, float __Omega_Max, float __Torque_Max, float __Angle_Max);

    Enum_DM_Motor_Status Get_DM_Motor_Status();
    Enum_DM_Motor_Control_Status Get_DM_Motor_Control_Status();
    Enum_DM_Motor_ErrorCode Get_ErrorCode();

    // 获取电机当前角度, rad
    float Get_Now_Angle();
    // 兼容原GM6020调用, 返回当前角度(rad)
    float Get_Now_Radian();
    // 获取当前角度, 0~360度, 用于裁判系统UI显示
    float Get_Now_Angle_Degree();
    // 获取电机当前角速度, rad/s
    float Get_Now_Omega();
    // 获取电机当前扭矩, Nm
    float Get_Now_Torque();
    // 获取电机当前MOS管温度, 摄氏度
    float Get_Now_MOS_Temperature();
    // 获取电机当前绕组温度, 摄氏度
    float Get_Now_Rotor_Temperature();

    Enum_DM_Motor_Control_Method Get_Control_Method();
    float Get_MIT_K_P();
    float Get_MIT_K_D();
    float Get_Target_Angle();
    float Get_Target_Omega();
    float Get_Target_Torque();

    // 安装方向修正: +1为默认, -1为电机安装方向与GM6020相反(反馈和控制量一起取反)
    void Set_Angle_Direction(float __Angle_Direction);
    float Get_Angle_Direction();

    void Set_DM_Control_Status(Enum_DM_Motor_Control_Status __Control_Status);
    void Set_DM_Motor_Control_Method(Enum_DM_Motor_Control_Method __Control_Method);
    void Set_MIT_K_P(float __MIT_K_P);
    void Set_MIT_K_D(float __MIT_K_D);
    void Set_Target_Angle(float __Target_Angle);
    void Set_Target_Omega(float __Target_Omega);
    void Set_Target_Torque(float __Target_Torque);

    // Rx_Data 指向一帧已分发给本对象的8字节反馈
    void CAN_RxCpltCallback(uint8_t *Rx_Data);
    // 周期性发送使能/失能帧
    void TIM_Alive_PeriodElapsedCallback();
    // 执行控制环并打包发送MIT/速度控制帧
    void TIM_PID_PeriodElapsedCallback();
    // 只打包并发送当前目标
    void TIM_Process_PeriodElapsedCallback();

    // 提交最近一次打包的控制帧, 返回CAN发送状态
    uint8_t Send_Control_Frame();

protected:
    // 初始化相关变量
    Struct_CAN_Manage_Object *CAN_Manage_Object = nullptr;
    Enum_DM_Motor_ID CAN_ID = DM_Motor_ID_UNDEFINED;
    uint8_t *CAN_Tx_Data = nullptr;
    // 协议量程, 与调参助手中的PMAX、VMAX、TMAX一致
    float Angle_Max = 3.141593f;
    float Omega_Max = 30.0f;
    float Torque_Max = 7.0f;
    // +1: 标准方向; -1: 反馈和控制量都按安装反向处理
    float Angle_Direction = 1.0f;

    // 内部变量
    // 待发送控制帧的ID和长度, 长度为0表示没有待发送帧
    uint16_t Control_Tx_ID = 0;
    uint16_t Control_Tx_Length = 0;
    volatile uint32_t Flag = 0;
    uint32_t Pre_Flag = 0;

    // 读变量
    Enum_DM_Motor_Status DM_Motor_Status = DM_Motor_Status_DISABLE;
    Struct_DM_Motor_Feedback Data = {};

    // 读写变量
    Enum_DM_Motor_Control_Status DM_Motor_Control_Status = DM_Motor_Control_Status_DISABLE;
    Enum_DM_Motor_Control_Method DM_Motor_Control_Method = DM_Motor_Control_Method_MIT_TORQUE;
    float MIT_K_P = 0.0f;
    float MIT_K_D = 0.0f;
    float Target_Angle = 0.0f;
    float Target_Omega = 0.0f;
    float Target_Torque = 0.0f;

    // 内部函数
    void Pack_Control_Frame(float angle, float omega, float torque, float kp, float kd);
    void Data_Process(uint8_t *Rx_Data);
};

/**
 * @brief J4310无刷电机, 单片机控制输出控制帧
 * DM_Motor_Control_Method_POSITION_OMEGA模式下, 需调参助手辅助设置位置环PI参数, 空载250与0
 * 
 * PMAX值需在调参助手设置为3.141593, 即PI, 此时可在MIT模式下当舵机使用
 *
 */
class Class_DM_Motor_8009P
{
public:
    friend class Class_Leg;

    Class_PID PID_Angle;
    Class_PID PID_Omega;

    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method = DM_Motor_Control_Method_MIT_TORQUE, int32_t __Position_Offset = 0, float __Omega_Max = 20.94359f, float __Torque_Max = 7.0f);

    inline Enum_DM_Motor_Control_Status Get_DM_Motor_Control_Status();
    inline float Get_Now_Angle();
    inline float Get_Now_Omega();
    inline float Get_Now_Torque();
    inline float Get_Now_MOS_Temperature();
    inline float Get_Now_Rotor_Temperature();
    inline Enum_DM_Motor_Control_Method Get_Control_Method();
    inline float Get_MIT_K_P();
    inline float Get_MIT_K_D();
    inline float Get_Target_Angle();
    inline float Get_Target_Omega();
    inline float Get_Target_Torque();
    inline float Get_Transform_Angle();
    inline float Get_Transform_Omega();
    inline float Get_Output_Torque();
    inline uint8_t Get_CAN_ID();

    inline void Set_DM_Motor_Control_Alg(Enum_DM_Motor_Control_Alg __DM_Motor_Control_Alg);
    inline void Set_DM_Motor_Control_Method(Enum_DM_Motor_Control_Method __DM_Motor_Control_Method);
    inline void Set_MIT_K_P(float __MIT_K_P);
    inline void Set_MIT_K_D(float __MIT_K_D);
    inline void Set_Target_Angle(float __Target_Angle);
    inline void Set_Target_Omega(float __Target_Omega);
    inline void Set_Target_Torque(float __Target_Torque);
    inline void Set_Transform_Angle(float __Transform_Angle);
    inline void Set_Transform_Omega(float __Transform_Omega);

    void CAN_RxCpltCallback(uint8_t *Rx_Data);
    void Offline_Callback_Function();
    void TIM_Process_PeriodElapsedCallback();
    void TIM_PID_PeriodElapsedCallback();
    void Compensite_Out(float Compensite_Value);

    DaemonInstance *daemon_instance;

protected:
    //初始化相关变量

    //绑定的CAN
    Struct_CAN_Manage_Object *CAN_Manage_Object;
    //收数据绑定的CAN ID, 控制帧是0xxa1~0xxaf
    Enum_DM_Motor_ID CAN_ID;
    //发送缓存区
    uint8_t *CAN_Tx_Data;
    //位置反馈偏移
    uint32_t Position_Offset;
    //最大速度, 调参助手设置, 推荐20.94359, 也就是最大转速200rpm
    float Omega_Max;
    //最大扭矩, 调参助手设置
    float Torque_Max = 15.0f;

    //常量
    
    //一圈位置刻度
    const int32_t Position_Max = 65536;

    //内部变量

    //读变量

    //电机对外接口信息
    Struct_DM_Motor_Rx_Data Data;

    //写变量

    //读写变量

    //电机控制方式
    Enum_DM_Motor_Control_Method DM_Motor_Control_Method = DM_Motor_Control_Method_MIT_TORQUE;

    //电机的控制算法
    Enum_DM_Motor_Control_Alg DM_Motor_Control_Alg = DM_PID_Omega;

    //MIT的Kp值, 0~500, 空载6, 位置控制需要
    float MIT_K_P = 0.0f;
    //MIT的Kd值, 0~5, 空载0.2, 位置和速度控制需要
    float MIT_K_D = 0.0f;
    //目标的角度, rad
    float Target_Angle = 0.0f;
    //目标的速度
    float Target_Omega = 0.0f;
    //目标的扭矩
    float Target_Torque = 0.0f;

    float Out = 0.0f;
    //要输出的角度
    float Output_Angle  = 0.0f;
    //要输出的速度
    float Output_Omega  = 0.0f;
    //输出的扭矩
    float Output_Torque = 0.0f;

    //PID角度
    float Transform_Angle  = 0.0f;
    //PID速度
    float Transform_Omega  = 0.0f;

    //内部函数

    void Data_Process();
    void Set_Output_Torque(float __Output_Torque);              //只有友元才能使用该函数，防止别的乱改
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取当前的角度, rad
 *
 * @return float 当前的角度, rad
 */
float Class_DM_Motor_8009P::Get_Now_Angle()
{
    return (Data.Now_Angle);
}

/**
 * @brief 获取当前的速度, rad/s
 *
 * @return float 当前的速度, rad/s
 */
float Class_DM_Motor_8009P::Get_Now_Omega()
{
    return (Data.Now_Omega);
}

/**
 * @brief 获取当前的扭矩, 直接采用反馈值
 *
 * @return float 当前的扭矩, 直接采用反馈值
 */
float Class_DM_Motor_8009P::Get_Now_Torque()
{
    return (Data.Now_Torque);
}

/**
 * @brief 获取当前MOS管的温度, 开氏度
 *
 * @return float 当前MOS管的温度, 开氏度
 */
float Class_DM_Motor_8009P::Get_Now_MOS_Temperature()
{
    return (Data.Now_MOS_Temperature);
}

/**
 * @brief 获取当前绕组的温度, 开氏度
 *
 * @return float 当前绕组的温度, 开氏度
 */
float Class_DM_Motor_8009P::Get_Now_Rotor_Temperature()
{
    return (Data.Now_Rotor_Temperature);
}

/**
 * @brief 获取电机控制方式
 *
 * @return Enum_DM_Motor_Control_Method 电机控制方式
 */
Enum_DM_Motor_Control_Method Class_DM_Motor_8009P::Get_Control_Method()
{
    return (DM_Motor_Control_Method);
}

/**
 * @brief 获取MIT的Kp值, 0~500
 *
 * @return float MIT的Kp值, 0~500
 */
float Class_DM_Motor_8009P::Get_MIT_K_P()
{
    return (MIT_K_P);
}

/**
 * @brief 获取MIT的Kd值, 0~5
 *
 * @return float MIT的Kd值, 0~5
 */
float Class_DM_Motor_8009P::Get_MIT_K_D()
{
    return (MIT_K_D);
}

/**
 * @brief 获取目标的角度, rad
 *
 * @return float 目标的角度, rad
 */
float Class_DM_Motor_8009P::Get_Target_Angle()
{
    return (Target_Angle);
}

/**
 * @brief 获取目标的速度
 *
 * @return float 目标的速度
 */
float Class_DM_Motor_8009P::Get_Target_Omega()
{
    return (Target_Omega);
}

/**
 * @brief 获取目标的扭矩
 *
 * @return float 目标的扭矩
 */
float Class_DM_Motor_8009P::Get_Target_Torque()
{
    return (Target_Torque);
}

/**
 * @brief 获取当前角度
 *
 * @return float 
 */
inline float Class_DM_Motor_8009P::Get_Transform_Angle()
{
  return (Transform_Angle);
}

/**
 * @brief 获取当前角速度
 *
 * @return float 
 */
inline float Class_DM_Motor_8009P::Get_Transform_Omega()
{
  return (Transform_Omega);
}

inline float Class_DM_Motor_8009P::Get_Output_Torque()
{
  return Output_Torque;
}

inline uint8_t Class_DM_Motor_8009P::Get_CAN_ID()
{
  return (Data.CAN_ID);
}

/**
 * @brief 设定电机控制方式
 *
 * @param __Control_Method 电机控制方式
 */
void Class_DM_Motor_8009P::Set_DM_Motor_Control_Method(Enum_DM_Motor_Control_Method __Control_Method)
{
    DM_Motor_Control_Method = __Control_Method;
}

inline void Class_DM_Motor_8009P::Set_DM_Motor_Control_Alg(Enum_DM_Motor_Control_Alg __DM_Motor_Control_Alg)
{
    DM_Motor_Control_Alg = __DM_Motor_Control_Alg;
}

/**
 * @brief 设定MIT的Kp值, 0~500, 空载6, 位置控制需要
 *
 * @param __MIT_K_P MIT的Kp值, 0~500, 空载6, 位置控制需要
 */
void Class_DM_Motor_8009P::Set_MIT_K_P(float __MIT_K_P)
{
    MIT_K_P = __MIT_K_P;
}

/**
 * @brief 设定MIT的Kd值, 0~5, 空载0.2, 位置和速度控制需要
 *
 * @param __MIT_K_D MIT的Kd值, 0~5, 空载0.2, 位置和速度控制需要
 */
void Class_DM_Motor_8009P::Set_MIT_K_D(float __MIT_K_D)
{
    MIT_K_D = __MIT_K_D;
}

/**
 * @brief 设定目标的角度, rad
 *
 * @param __Target_Angle 目标的角度, rad
 */
void Class_DM_Motor_8009P::Set_Target_Angle(float __Target_Angle)
{
    Target_Angle = __Target_Angle;
}

/**
 * @brief 设定目标的速度, rad/s
 *
 * @param __Target_Omega 目标的速度, rad/s
 */
void Class_DM_Motor_8009P::Set_Target_Omega(float __Target_Omega)
{
    Target_Omega = __Target_Omega;
}

/**
 * @brief 设定目标的扭矩
 *
 * @param __Target_Torque 目标的扭矩
 */
void Class_DM_Motor_8009P::Set_Target_Torque(float __Target_Torque)
{
    Target_Torque = __Target_Torque;
}

/**
 * @brief 设定当前角度
 *
 * @param __Target_Torque 
 */
inline void Class_DM_Motor_8009P::Set_Transform_Angle(float __Transform_Angle)
{
    Transform_Angle = __Transform_Angle;
}

/**
 * @brief 设定当前角速度
 *
 * @param __Target_Torque 
 */
inline void Class_DM_Motor_8009P::Set_Transform_Omega(float __Transform_Omega)
{
    Transform_Omega = __Transform_Omega;
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/