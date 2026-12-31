#ifndef __LEG_H
#define __LEG_H

#include "dvc_djimotor.h"
#include "dvc_dmmotor.h"              //记得检查达妙数据接收喝发送，使能是否正常
#include "my_kalman.h"
#include "alg_LESO_Leg.h"             //腿长通道 LESO（气弹簧非线性残差 + 机械摩擦观测）

enum Enum_Leg_Air_Status{
  Leg_UnAir = 0,
  Leg_Air,
};

typedef enum{
  Left,
  Right
}Enum_Leg;

extern void PrintfTask();

#define GAS_LS_FULL         0.200f      /* [m] 全伸总长 200±2 mm */
#define GAS_STROKE          0.060f      /* [m] 行程 60 mm */
#define GAS_LS_MIN          (GAS_LS_FULL - GAS_STROKE)  /* [m] 全压缩 140 mm */
#define GAS_D_CYL           0.015f      /* [m] 缸筒外径 15 mm */
#define GAS_D_ROD           0.006f      /* [m] 活塞杆直径 6 mm */
#define GAS_AREA_RATIO      0.160f      /* A_rod/A_cyl = (6/15)^2 */
#define GAS_F1_NOMINAL      350.0f      /* [N] 公称力 F1 */
#define GAS_F_TOL           0.10f       /* 力值公差 ±10% */
/* F_axial = F_s * dLs/dL0；F_s 取公称值常数（式样书 3.2：全程基本恒定） */
#define GAS_F_S             GAS_F1_NOMINAL  /* [N] 弹簧本体沿轴线出力 */

/* dLs/dL0 = C0 + C1*L0 + C2*L0^2，SW_Ls_Data_Rl.xlsx 42 点(L0=115~320mm)斜率拟合，
 * rms 4.0e-4、最大残差 2.1e-3（折合 F_axial 0.74 N，且只出现在 115mm 端点） */
#define DSD_C0             (-0.019292f)
#define DSD_C1             ( 1.398275f)
#define DSD_C2             (-1.323177f)
/* 必须为 0：整个 F_axial(L0) 都要扣掉，见本文件顶部说明 */
#define GAS_REF_FORCE       0.0f
#define LEG_SUPPORT_FORCE  90.0f

#define AIR_DET_CNT         20         /* 连续 40ms 才置离地 */
#define GND_DET_CNT         2         /* 连续 50ms 才回地 */
#define DET_LOCKOUT_CNT     100        /* 回地后 300ms 内不再判离地 */

#define LEG_LESO_DT         0.002f     /* = ROBOT_TASK_DT/1000，单位是秒 */
#define LEG_LESO_W0         30.0f      /* 观测器带宽 [rad/s]，上限 50 (=0.1/Dt) */
#define LEG_LESO_WC         15.0f      /* 注入低通 [rad/s]，必须 <= W0/2 */

#define LEG_LESO_FLIM       45.0f      /* 残差补偿限幅 [N] */
#define LEG_LESO_M_EQ       8.0f       /* 腿长自由度等效质量 [kg]，只影响收敛速度 */
    
class Class_Leg{

  friend void PrintfTask();
  friend class Class_Balance_Chassis;

  public:

    Class_PID Length_PID;
    Class_PID dLength_PID;

    Class_DJI_Motor_C620 Wheel_Motor;
    Class_DM_Motor_8009P Front_Joint;               //自身坐标系下的前关节电机
    Class_DM_Motor_8009P Back_Joint;                //自身坐标系下的后关节电机 

    /* 腿长通道 LESO：观测气弹簧非线性残差 + 机械摩擦 */
    Class_LESO_Leg Gas_LESO;

    uint8_t Gas_LESO_Enable = 0;

    void Init();
    void VMC_Calc();
    void LQR_Calc();
    void Leg_V_Calc();
    void Length_Calc();
    void ForceSlove();
    void ParamUpdata();                             //更新VMC相关的参数
    void VMCProject();                              //VMC参数的映射

    float Get_Theta();
    float Gas_Force_Axial_Raw();                    //气弹簧等效力原始模型[N]，不受 GAS_COMP_SCALE 影响(自救用)
    float Gas_Force_Axial();                        //气弹簧沿虚拟腿方向的等效力[N]，标定说明见本文件顶部
    float Gas_Torque_Swing();                       //气弹簧在摆腿方向的广义力矩[N*m]，标定说明见本文件顶部

    /* ---------- 腿长通道 LESO 相关 ---------- */
    void  Gas_LESO_Calc();                          //每周期调用一次，放在 VMC_Calc() 之后
    float F0_Nominal();                             //F0 里"不含 LQR_FL、不含残差补偿"的那部分[N]
    float Gas_Residual_Comp();                      //LESO 残差补偿量[N]，空中/关闭时返回 0

    template <Enum_Leg T>
    void Torque_Output();

    void Disable();

    inline float Get_LQR_Tp();
    inline float Get_LQR_Wheel_T();
    inline float Get_Length();
    inline float Get_Target_L0();
    inline Enum_Leg_Air_Status Get_Air_Status();
    inline float Get_GAS_COMP_SCALE();
  protected:

    //重要的变量
    float Pitch = 0.0f;
    float GyroPitch = 0.0f;
    float theta = 0.0f, d_theta = 0.0f;
    float L0 = 0.0f, d_L0 = 0.0f;           //m
    float FN = 0.0f, Accel_Z = 0.0f;
    float d_alpha_true, d_theta_true, d_L0_true;
    float tmp_F=0.f;
    float Target_L0 = 0.16f;
    float LEG_LESO_GAIN=0.0f   ;    /* !! 环路增益乘数 1/(1-G)，不是"补偿强度" !!
                                     * 实测 comp/LQR = -G/(1-G)，见本文件顶部警告。
                                     * G=1.0 代数发散；建议 <= 0.3（乘数 <= 1.43）。
                                     * 0 = 只观测不注入（安全默认）。 */
    float Tp, F0, Wheel_T, T_Front, T_Back;
float F0_1 = 0.0f;              //假定着地时的 F0[N]，ForceSlove 用它算 FN
    float Wheel_Speed  = 0.0f;

    uint8_t Status = 0;
    uint32_t Status_Count = 0;

    //相关中间变量小写
    float w_ed = 0.0f, leg_v = 0.0f, leg_v_true = 0.0f;                    //没有进行融合的腿部速度，修正后的机体轮速
    float pitch_offset = 0.0f;
    float theta_offset = 0.0f, d_theta_offset = 0.0f;

    my_kalman Wheel_Speed_Kalman;
    my_kalman leg_v_Kalman;
    my_kalman d_L0_Kalman, d_alpha_Kalman, d_theta_Kalman;
    my_kalman FN_KF;

    //vmc 相关变量
    float l1, l2, l3, l4, l5;     //m
    float XB, YB, XD, YD, XC, YC;
    float d_XC, d_YC;
    float alpha, d_alpha;       //-PI -- PI
    float lBD;            //BD两点的距离
    float phi1, phi2, phi3, phi4, phi0;
    float d_phi1, d_phi4, d_phi0;
    float A0, B0, C0;
    float dd_theta, dd_L0;
    float j11, j12, j21, j22; // 雅可比矩阵的关节系数
    float last_d_theta, last_d_L0;
    /* 1.0 = 按式样书公称值正常补偿；0.0 = 关闭（改动前的老行为） */
    float GAS_COMP_SCALE = 1.45f;
    /* M_alpha = GAS_ALPHA_RATIO * F_axial；dLs/dalpha = +0.008 m/rad 太小，
     * 一维 L0 补偿已够，默认 0（要开就取 0.008 / 0.21 ≈ 0.038） */
    float GAS_ALPHA_RATIO = 0.0f;
    float dt;                   //任务的运行周期 
    float force_axial;
    uint8_t first_flag = 0;

    /* ---- 腿长通道 LESO ---- */
    float comp_gas = 0.0f;      //残差补偿量[N]，已滤波+限幅，未做空中门控（方便watch看）
    float leso_u   = 0.0f;      //上一拍 LESO 的输入 u = F0 - F0_Nominal()

    Enum_Leg_Air_Status Air_Status = Leg_UnAir;         //离地标志位

    /* ---- 离地检测（ForceSlove）---- */
    uint16_t Air_Det_Cnt = 0;       // 离地连续计数
    uint16_t Gnd_Det_Cnt = 0;       // 回地连续计数
    uint16_t Lockout_Cnt = 0;       // 回地后防抖计数
    float air_time=0;
    float LQR_K_calc(const float *coe,float len);

};

inline float Class_Leg::Get_LQR_Wheel_T()
{
  return (Wheel_T);
}

inline float Class_Leg::Get_Length()
{
  return (L0);
}

inline float Class_Leg::Get_Target_L0()
{
  return Target_L0;
}

inline Enum_Leg_Air_Status Class_Leg::Get_Air_Status()
{
  return Air_Status;
}
 inline float Class_Leg:: Get_GAS_COMP_SCALE(){
  return GAS_COMP_SCALE;
 }

template <Enum_Leg T>
void Class_Leg::Torque_Output()
{
  Front_Joint.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_TORQUE);
  Back_Joint.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_TORQUE);
  Wheel_Motor.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_TORQUE);

  if(T == Left){
    Front_Joint.Set_Output_Torque(T_Front);
    Back_Joint.Set_Output_Torque(T_Back);
  }
  else if(T == Right){        //输出轴方向不一致，需要加负号
    Front_Joint.Set_Output_Torque(-T_Front);
    Back_Joint.Set_Output_Torque(-T_Back);
  }
  else{
    Front_Joint.Set_Output_Torque(0.0f);
    Back_Joint.Set_Output_Torque(0.0f);
  }
  
  Wheel_Motor.Set_Target_Torque(Wheel_T);
//   Front_Joint.Set_Output_Torque(0.0f);
//   Back_Joint.Set_Output_Torque(0.0f);
 // Wheel_Motor.Set_Target_Torque(0.0f);

  Front_Joint.TIM_Process_PeriodElapsedCallback();
  Back_Joint.TIM_Process_PeriodElapsedCallback();
  Wheel_Motor.TIM_PID_PeriodElapsedCallback();              //实际不是PID，是一个线性映射
}


#endif