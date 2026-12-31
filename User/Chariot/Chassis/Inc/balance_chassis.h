#ifndef __BALANCE_CHASSIS_H
#define __BALANCE_CHASSIS_H

#include "Leg.h"

#include "kalman_filter.h"
#include "dvc_dr16.h"
#include "dvc_imu.h"
#include "Td.h"
#include "dvc_supercap.h"
#include "dvc_referee.h"

class Class_Balance_Chassis;

extern Class_Balance_Chassis Balance_Chassis;

#ifdef UNFLLOW_ENABLE

typedef struct {
  float Left_X;
  float Left_Y;
  float Right_X;
  float Right_Y;
  uint8_t Control_Type;
}CMD_Data_s;

#endif

//具体到底盘的实现

enum Enum_Chassis_Control_Type : uint8_t
{
  Chassis_Control_Type_DISABLE = 0,
  Chassis_Control_Type_FLLOW,
  Chassis_Control_Type_SPIN,
  Chassis_Control_Type_JUMP_1,            //蹭上台阶
  Chassis_Control_Type_UNFLLOW,           //适用于无云台下的正常运动调试
  Chassis_Control_Type_RESERVE,           //倒地自启
  //!! 只能追加在末尾：dvc_GraphicsSendTask.cpp 的 switch 用裸数字，
  //   CAN 包 Chassis_To_Gimbal_Data_s 也直接传这个枚举，插在中间会串模式 !!
  Chassis_Control_Type_JUMP_2,            //气弹簧辅助跳跃（与 JUMP_1 完全独立）

};

typedef struct {
  float Target_Velocity_X;
  float Target_Delta_Length;
  float Target_Delta_Yaw;
  uint8_t Complex_Flag;
  Enum_Chassis_Control_Type Target_Control_Type;
} Target_CMD_s;

typedef struct __packed
{
  Enum_Chassis_Control_Type Chassis_Control_Type;
  uint8_t reserve_1;
  uint16_t reserve_2;
  uint32_t reserve_3;
}Chassis_To_Gimbal_Data_s;

struct Gimbal_To_Chassis_s{
  int16_t tmp_Velocity_X;
  int16_t dr16_left_y;
  int8_t Pitch_uint8;
  uint8_t Complex_Flag_1;
  uint8_t Complex_Flag;
  Enum_Chassis_Control_Type control_type;
}__attribute__((packed));

enum Enum_Reserve_Status : uint8_t
{
  Reserve_Disable,                        //没有倒地
  Reserve_Status_1,                       //Pitch翻车,摆正车体
  Reserve_Status_2,                       //摆杆摆正过程
  Reserve_Complete,                       //自救完成
};

/**
 * @brief 底盘冲刺状态枚举
 *
 */
enum Enum_Sprint_Status : uint8_t
{
    Sprint_Status_DISABLE = 0, 
    Sprint_Status_ENABLE,
};

/**
 * @brief 摩擦轮控制类型
 *
 */
enum Enum_Friction_Control_Type
{
    Friction_Control_Type_DISABLE = 0,
    Friction_Control_Type_ENABLE,
};

enum Enum_Referee_UI_Refresh_Status : uint8_t
{
    Referee_UI_Refresh_Status_DISABLE = 0,
    Referee_UI_Refresh_Status_ENABLE,
};

/**
 * @brief 云台控制类型
 *
 */
enum Enum_Gimbal_Control_Type :uint8_t
{
    Gimbal_Control_Type_DISABLE = 0,
    Gimbal_Control_Type_NORMAL,
    Gimbal_Control_Type_MINIPC,
};

typedef enum {
    JUMP_BACK_SWING,            //向后摆腿蹭上台阶
    JUMP_RECOVER,               //恢复到正常状态   
    JUMP_DONE                   //上台阶完成，回归正常控制  
} JumpState_e;

/**
 * @brief 气弹簧辅助跳跃状态（JUMP_2 专用，与 JumpState_e 完全独立）
 *
 * 阶段转移：
 *   AJ_IDLE   -> AJ_CROUCH  由外部把 Chassis_Control_Type 切成 JUMP_2 触发
 *   AJ_CROUCH -> AJ_LAUNCH  双腿压到 AJ_L_CROUCH 附近，或超时 AJ_T_CROUCH
 *   AJ_LAUNCH -> AJ_TUCK    腿伸到 AJ_L_LAUNCH 附近，或超时 AJ_T_LAUNCH(=t1)
 *   AJ_TUCK   -> AJ_LAND    超时 AJ_T_TUCK(=t2+t3)
 *   AJ_LAND   -> AJ_RECOVER 腿长稳定在 AJ_L_LAND 附近超过 AJ_T_LAND
 *   AJ_RECOVER-> AJ_IDLE    无条件，同时把模式交回 UNFLLOW/FOLLOW
 *
 * !! 全程不使用 Air_Status / ForceSlove（离地检测现在是关着的），
 *    飞行判断用独立的 AJ_Fly_Flag，纯计时，不依赖任何测距模块 !!
 */
typedef enum {
    AJ_IDLE = 0,                //待命（由外部切模式进入）
    AJ_CROUCH,                  //蓄力下蹲：把气弹簧压到最短腿长（弹簧储能）
    AJ_LAUNCH,                  //爆发伸展：关掉弹簧补偿，弹簧+电机一起推
    AJ_TUCK,                    //空中收腿：减小转动惯量，为着陆留行程
    AJ_LAND,                    //着陆缓冲：半蹲腿长吸收冲击
    AJ_RECOVER,                 //恢复站立，交回正常控制
} AssistJumpState_e;

struct LESO_X_hat
{
  float X;
  float Vx;
  float Yaw_Angle;
  float GyroYaw;
  float Left_theta;
  float Left_d_theta;
  float Right_theta;
  float Right_d_theta;
  float Pitch_Angle;
  float GyroPitch;
  float d1,d2,d3,d4;
};

//腿组装成为底盘
class Class_Balance_Chassis{
  public:

    Class_IMU IMU;              //整车姿态
    
    Class_Leg Left_Leg;         //注意左右腿建模方向不一致
    Class_Leg Right_Leg;

    Class_PID Tp_PID;           //防劈叉PID
    Class_PID Roll_PID;
    Class_PID Turn_Angle_PID;   //转向角度环
    Class_PID Turn_Omega_PID;   //转向速度环

    Class_DR16 DR16;

    Class_Referee Referee;
    Class_DM_Motor_4310 Motor_Yaw;

    Class_Supercap Supercap;

    void Init();

    inline uint8_t IS_NORMAL();
    inline float Get_aver_v();
    inline float Get_True_Vx();
    inline float Get_True_X();
    inline float Get_Target_X();
    inline float Get_Target_Vx();
    inline float Get_True_Target_Vx();
    inline float Get_Target_Length();
    inline float Get_Target_Yaw_Angle();
    inline float Get_Target_Omega();
    inline float Get_Now_Omega();
    inline float Get_Pitch_Angle();
    inline float Get_Roll_Angle();
    inline float Get_Yaw_Angle();
    inline float Get_LQR_3();
    inline float Get_LQR_2();
    inline JumpState_e Get_Jump_State();
    inline AssistJumpState_e Get_Assist_Jump_State();
    inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

    void Set_Target_V(float __Target_Vx);
    void Set_Target_Length(float __Target_Length);
    void Set_Target_Omega(float __Target_Omega);
    void Set_Spin_Omega(float __Spin_Omega);
    void Set_Target_Yaw_Angle(float __Target_Yaw_Angle);
    void Set_Reserve_Status(Enum_Reserve_Status __Reserve_Status);
    void Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);
    void Set_Jump_Enable_Flag(uint8_t __Jump_Enable_Flag);
    void Reset_Chassis_Stable_Count();
    void DR16_Control_Chasssis();
    struct LESO_X_hat LESO_X_hat_Data;

    void LESO_Calc();

    void CAN_Chassis_Rx_Gimbal_Callback(uint8_t *Rx_Data);

    void TIM_Calculate_PeriodElapsedCallback();             //周期性调用的逻辑函数

    DaemonInstance *Gimbal_Daemon;
    DaemonInstance *Referee_Daemon;
    DaemonInstance *Supercap_Daemon;

    Target_CMD_s Target_CMD_Data;

    uint8_t Emergency_Stop_Flag = 0;
    uint32_t Chassis_Stable_Count = 0;

    volatile float Target_l_theta = 0.0f, Target_l_dtheta = 0.0f;
    volatile float Target_r_theta = 0.0f, Target_r_dtheta = 0.0f;

    float Compensite_F0 = 0.0f;                             //转向前馈补偿力
    float Limit_Power_Vx_Max = 2.0f;
    float Chassis_Forward = 1.0f;
    float Last_Chassis_Forward = 1.0f;
    uint8_t Chassis_Forward_Switch_Flag = 0;                            //切换前进方向的标志位，1表示正在切换，0表示没有切换

    uint8_t MiniPC_Aim = 0;             //0 上位机离线   1 没瞄到在线   2 在线瞄到

    float Gimbal_Pitch_Angle = 0.0f;
    Enum_Reserve_Status Reserve_Status = Reserve_Disable;
    Enum_Sprint_Status Sprint_Status = Sprint_Status_DISABLE;
    Enum_Friction_Control_Type Fric_Status = Friction_Control_Type_DISABLE;
    Enum_Gimbal_Control_Type Gimbal_Control_Type = Gimbal_Control_Type_DISABLE;
    Enum_Referee_UI_Refresh_Status Referee_UI_Refresh_Status = Referee_UI_Refresh_Status_DISABLE;
    Enum_Referee_UI_Refresh_Status Last_Referee_UI_Refresh_Status = Referee_UI_Refresh_Status_DISABLE;

    uint8_t Switch_Chassis_Forward = 0;
    uint8_t Last_Switch_Chassis_Forward = 0;
    float Accel_X = 0.0f;

    float tmp_X_Err, tmp_Vx_Err, tmp_Yaw_Err, tmp_Pitch_Err, tmp_Left_Theta_Err, tmp_Right_Theta_Err;

  protected:

    float X = 0.0f;
    float Vx = 0.0f;
    float Accel_Z = 0.0f, Accel_Z_b = 0.0f;
    float Pitch_Angle = 0.0f, GyroPitch = 0.0f;                  // rad
    float Roll_Angle = 0.0f, GyroRoll_1 = 0.0f, GyroRoll = 0.0f; // rad
    float Yaw_Angle = 0.0f, GyroYaw = 0.0f;                      // angle
    my_kalman GyroRoll_kalman;
    float LQR_FL, LQR_FR;
    float average_leg_length, average_leg_dlength, average_target_length;
    float True_Target_Vx = 0.0f;
    volatile float Target_X = 0.0f, Target_Vx = 0.0f;

    volatile float Target_Pitch_Angle = 0.0f, Target_Picth_Omega = 0.0f; // rad
    volatile float Target_Length =0.15;
    volatile float Target_Yaw_Angle = 0.0f;                                   //rad
    volatile float Target_Roll_Angle = 0.0f;

    volatile float Spin_Omega = 0.0f;
    volatile float Target_Omega = 0.0f;
float LESO_flag=0;
    float a=0.5f;
    float Limit_Power = 70.0f;
    float Limit_Power_Kp = 0.3f;

    uint8_t Jump_Enable_Flag = 0;

    /* ================= 气弹簧辅助跳跃（JUMP_2）=================
     * 与 JUMP_1（蹭上台阶）完全独立，JUMP_1 的 jump_state / JUMP_1_FSM /
     * JUMP_1_Output 一行都没动。
     *
     * 气弹簧助力的注入点只有一个：
     *   aj_gas_k = 1 -> F0 = dLength_out - Gas_Force_Axial()   弹簧对腿长环"透明"
     *   aj_gas_k = 0 -> 起跳段不再减弹簧项，弹簧等效力(≈1.35*raw)
     *                   80~137N/腿 全部叠成地面反力          <-- 这就是"辅助"
     * 只有 AJ_LAUNCH 走"不补偿"路径，其余阶段一律 aj_gas_k = 1。
     *
     * 参数全部是成员变量，直接在 Keil 的 watch 窗口里在线调。
     * ========================================================= */
    AssistJumpState_e aj_state = AJ_IDLE;   //跳跃状态机当前阶段
    uint8_t AJ_Fly_Flag       = 0;          //跳跃自己的飞行标志（不用 Air_Status）
    float   aj_gas_k          = 1.0f;       //气弹簧补偿系数 1=补偿(站立一致) 0=全助力
    float   aj_launch_ff      = 250.0f;       //★起跳段电机附加前馈[N/腿]，从 0 开始往上加
    float   aj_theta_tgt      = 0.0f;      //摆腿角保持目标[rad]，进入时按当前值初始化

    //腿长目标[m]（Length_MIN=0.15  Length_MAX=0.32）
    float   AJ_L_CROUCH       = 0.15f;      //蓄力下蹲
    float   AJ_L_LAUNCH       = 0.35f;      //起跳伸展（弹簧全伸限位≈0.315，留 15mm 余量）
    float   AJ_L_TUCK         = 0.15f;      //空中收腿
    float   AJ_L_LAND         = 0.20f;      //着陆缓冲，不能太大，否则时间对不上，车落地后再伸长腿，姿态不稳
    float   AJ_L_STAND        = 0.18f;      //恢复站立
    //腿长变化率[m/s]
    float   AJ_CROUCH_RATE    = 0.60f;      //蓄力下蹲速率
    float   AJ_TUCK_RATE      = 10.0f;      //空中收腿速率，必须大一点，收腿快一点
    //各阶段超时[ms]（ROBOT_TASK_DT=2ms）
    float   AJ_T_CROUCH       = 400.0f;     //蓄力最长等待，超时强制起跳
    float   AJ_T_LAUNCH       = 150.0f;     //起跳段时长 = 弹道学 t1，超时进收腿，时间要长一点，给伸腿的时间
    float   AJ_T_TUCK         = 150.0f;     //空中段时长 = t2+t3，超时进着陆
    float   AJ_T_LAND         = 120.0f;     //落地稳定判定时间
    //到位容差[m]
    float   AJ_CROUCH_TOL     = 0.015f;
    float   AJ_LAUNCH_TOL     = 0.020f;
    float   AJ_LAND_TOL       = 0.010f;
    //限幅 / 增益
    float   AJ_KD_LAUNCH      = 1.0f;       //起跳段速度阻尼[N/(m/s)]，默认 0=纯弹簧基准
                                            //腿快顶到机械限位时再往上加(5~15)
    float   AJ_TP_KP          = 80.0f;      //摆腿角 P
    float   AJ_TP_KD          = 0.5f;       //摆腿角 D

    float   AJ_ATT_EN         = 1.0f;       //0=关掉姿态环（回到改动前行为）
    float   AJ_ATT_KP         = 20.0f;      //俯仰 P [N*m/rad]
    float   AJ_ATT_KD         = 0.0f;       //俯仰 D [N*m/(rad/s)]
    float   AJ_TP_MAX         = 20.0f;      //Tp 总限幅[N*m]（腿是风筝形四连杆 j12=j22=0.5）


    float   AJ_AIRW_EN        = 1.0f;       //空中轮子姿态环总开关
    float   AJ_AIRW_SIGN      = 1.0f;       //符号，台架验证后确认（反了改 -1.0）
    float   AJ_AIRW_KP        = 40.0f;      //俯仰 P [N*m/rad]
    float   AJ_AIRW_KD        = 8.0f;       //俯仰 D [N*m/(rad/s)]
    float   AJ_AIRW_MAX       = 4.2f;       //单轮限幅[N*m]，和 NormalOutput 一致
    float   aj_airw_cmd       = 0.0f;       //watch 用：空中轮子姿态环输出

    float   AJ_THETA_W_OFS    = -0.1f;
    float   AJ_OUT_MAX        = 150.0f;     //跳跃期间 dLength_PID 输出限幅（站立是 100N）
    float   AJ_F0_LIMIT       = 350.0f;     //跳跃期间 F0 最终限幅[N]
    uint8_t   AJ_Statous=0;
    TD_HandleTypeDef Target_Vx_Td;

    KalmanFilter_t V_EstimateKF;

    JumpState_e jump_state = JUMP_BACK_SWING;
    
    volatile Enum_Chassis_Control_Type Chassis_Control_Type = Chassis_Control_Type_DISABLE;

  private:
    void LQR_Calc();
    void LQR_Output_Calc(float __tmp_x_err, float __tmp_vx_err, float __tmp_yaw_err, float __tmp_left_theta_err, float __tmp_right_theta_err, float __tmp_pitch_err);
    void LengthControl();         // 腿长控制，Roll保持机体水平
    void SynthesizeMotion();      // 转向和抗劈叉
    void SpeedUpdata();
    void ParamUpdata();
    void SpeedEstimate();
    void Power_Control_Task(float *__Target_Vx);
    void Reserve_FSM();           //倒地自起状态机
    void JUMP_1_FSM();            //蹭上台阶的状态机
    void Assist_Jump_FSM();       //气弹簧辅助跳跃状态机（JUMP_2 专用）

    void NormalOutput();
    void JUMP_1_Output();
    void Assist_Jump_Output();    //气弹簧辅助跳跃专用输出（JUMP_2 专用）
    void ReserveOutput();
    void Chassis_Disable();

    void get_Ls(float l_left, float l_right);              //根据当前腿长获取L矩阵
    void Get_Polyfit_K();              //根据当前腿长获取K矩阵
    void V_EstimateKF_Init();

    Chassis_To_Gimbal_Data_s Chassis_To_Gimbal_Data;
    void CAN_Chassis_To_Gimbal_Data_Process();

    //相关中间变量小写
    float aver_v;
    float theta_error;
    float K[4][10];
    float LQR_Out[4];                  //Tr, Tl, WTr, WTl

    float Ls[14][10];
    float Aed[14][14];
    float Bed[14][4];

    #ifdef UNFLLOW_ENABLE
    CMD_Data_s CMD_Data;
    #endif

    #ifdef NORMAL_CHASSIS
    Gimbal_To_Chassis_s Gimbal_To_Chassis_Data;
    #endif
};


/**
 * @brief 获取车体此时的状态是否处于正常运动状态
 */
inline uint8_t Class_Balance_Chassis::IS_NORMAL()
{
  return ((Chassis_Control_Type == Chassis_Control_Type_FLLOW || Chassis_Control_Type == Chassis_Control_Type_SPIN || Chassis_Control_Type == Chassis_Control_Type_UNFLLOW) 
  && (Chassis_Stable_Count >= 300) && (Balance_Chassis.Left_Leg.Air_Status == Leg_UnAir) && (Balance_Chassis.Right_Leg.Air_Status == Leg_UnAir));
}

inline float Class_Balance_Chassis::Get_aver_v()
{
  return aver_v;
}

inline float Class_Balance_Chassis::Get_True_Vx()
{
  return Vx;
}

inline float Class_Balance_Chassis::Get_True_X()
{
  return X;
}

inline float Class_Balance_Chassis::Get_Target_X()
{
  return Target_X;
}

inline float Class_Balance_Chassis::Get_Target_Vx()
{
  return Target_Vx;
}

inline float Class_Balance_Chassis::Get_True_Target_Vx()
{
  return True_Target_Vx;
}

inline float Class_Balance_Chassis::Get_Target_Length()
{
  return Target_Length;
}

inline float Class_Balance_Chassis::Get_Target_Yaw_Angle()
{
  return Target_Yaw_Angle;
}

inline float Class_Balance_Chassis::Get_Target_Omega()
{
    return Target_Omega;
}

inline float Class_Balance_Chassis::Get_Now_Omega()
{
  return GyroYaw;
}

inline float Class_Balance_Chassis::Get_Pitch_Angle()
{
  return Pitch_Angle;
}

inline float Class_Balance_Chassis::Get_Roll_Angle()
{
  return (Roll_Angle);
}

inline float Class_Balance_Chassis::Get_Yaw_Angle()
{
  return Yaw_Angle; 
}

inline float Class_Balance_Chassis::Get_LQR_3()
{
  return (LQR_Out[3]);
}

inline float Class_Balance_Chassis::Get_LQR_2()
{
  return (LQR_Out[2]);
}

inline Enum_Chassis_Control_Type Class_Balance_Chassis::Get_Chassis_Control_Type()
{
  return Chassis_Control_Type;
}

inline JumpState_e Class_Balance_Chassis::Get_Jump_State()
{
  return jump_state;
}

inline AssistJumpState_e Class_Balance_Chassis::Get_Assist_Jump_State()
{
  return aj_state;
}

#endif