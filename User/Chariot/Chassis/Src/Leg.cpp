#include "Leg.h"
#include "config.h"
#include "drv_can.h"

void Class_Leg::Init()
{
  // 左上第一条边为l1，逆时针编号
  l5 = 0.0f; // AE长度 m
  l1 = 0.21f;
  l2 = 0.25f;
  l3 = 0.25f;
  l4 = 0.21f;

  dt = ROBOT_TASK_DT/1000.0f; //任务的运行周期

  Front_Joint.TIM_Process_PeriodElapsedCallback();                //处理一次数据防止上电时刻0的数组线性映射到力矩不为0
  Back_Joint.TIM_Process_PeriodElapsedCallback();

  Length_PID.Init(25.0f, 0.0f, 0.11f, 0.0f, 0.0f, 1.5f);
  dLength_PID.Init(150.0f, 0.0f, 0.0f, 0.0f, 0.0f, 100.0f);         //腿太硬了回没有缓冲，容易进入离地

  kalman_Init(&d_L0_Kalman, 0.99f, 0.01f, 0.0f, 1.0f);
  kalman_Init(&d_alpha_Kalman, 0.99f, 0.2f, 0.0f, 1.0f);
  kalman_Init(&d_theta_Kalman, 0.99f, 0.2f, 0.0f, 1.0f);
  kalman_Init(&Wheel_Speed_Kalman, 0.99f, 0.002f, 0.0f, 1.0f);
  kalman_Init(&leg_v_Kalman, 0.99f, 0.01f, 0.0f, 1.0f);
  kalman_Init(&FN_KF, 0.99f,0.0005f,0.0f,1.0f);

  /* 腿长通道 LESO：观测气弹簧非线性残差 + 机械摩擦
   *   参数含义见 Leg.h 顶部，调参顺序见 get_LESO_GasLeg.m 报告 */
  Gas_LESO.Init(LEG_LESO_M_EQ, LEG_LESO_W0, LEG_LESO_WC,
                LEG_LESO_GAIN, LEG_LESO_FLIM, LEG_LESO_DT);
  Gas_LESO_Enable = 0;
  comp_gas = 0.0f;
  leso_u   = 0.0f;
}

void Class_Leg::VMC_Calc()
{
  // 如果定义车体符合右手系，这里VMC定义的应该是左腿x朝前，右腿x朝后
  // 两边腿的VMC X轴方向不一致 导致角度的正方向什么也不一样 面朝外侧逆时针方向为正
  // 有关x方向的变量应该刚好是倒过来的
  YD = l4 * arm_sin_f32(phi4);      // D的y坐标
  YB = l1 * arm_sin_f32(phi1);      // B的y坐标
  XD = l5 + l4 * arm_cos_f32(phi4); // D的x坐标
  XB = l1 * arm_cos_f32(phi1);      // B的x坐标

  lBD = sqrt((XD - XB) * (XD - XB) + (YD - YB) * (YD - YB));

  A0 = 2.0f * l2 * (XD - XB);
  B0 = 2.0f * l2 * (YD - YB);
  C0 = l2 * l2 + lBD * lBD - l3 * l3;
  phi2 = 2.0f * atan2f((B0 + sqrt(A0 * A0 + B0 * B0 - C0 * C0)), A0 + C0);
  phi3 = atan2f(YB - YD + l2 * arm_sin_f32(phi2), XB - XD + l2 * arm_cos_f32(phi2));
  // C点直角坐标
  XC = l1 * arm_cos_f32(phi1) + l2 * arm_cos_f32(phi2);
  YC = l1 * arm_sin_f32(phi1) + l2 * arm_sin_f32(phi2);
  // C点极坐标
  L0 = sqrt((XC - l5 / 2.0f) * (XC - l5 / 2.0f) + YC * YC); // 虚拟杆长L0
  phi0 = atan2f(YC, (XC - l5 / 2.0f));                      // phi0用于计算lqr需要的theta

  // 等效杆长与机体Y轴夹角
  alpha = phi0 - PI / 2.0f;     //左右腿x正方向不同，但公式是一样的，实际上左右腿的角度在相同姿态下会因为这个差一个负号

  if (alpha > PI)               //alpha的限幅
    alpha -= 2.0f * PI;
  else if (alpha < -PI)
    alpha += 2.0f * PI;

  // 关注一下theta的计算
  // 两边腿的VMC X轴方向不一致，左腿超前右腿朝后  导致角度的正方向什么也不一样   面朝外侧逆时针方向为正
  theta = phi0 + Pitch - PI / 2.0f; // 得到状态变量1

  if (theta > PI)
    theta -= 2.0f * PI;
  else if (theta < -PI)
    theta += 2.0f * PI;

  // 计算雅可比矩阵
  j11 = (l1 * arm_sin_f32(phi0 - phi3) * arm_sin_f32(phi1 - phi2)) / arm_sin_f32(phi3 - phi2);
  j12 = (l1 * arm_cos_f32(phi0 - phi3) * arm_sin_f32(phi1 - phi2)) / (L0 * arm_sin_f32(phi3 - phi2));
  j21 = (l4 * arm_sin_f32(phi0 - phi2) * arm_sin_f32(phi3 - phi4)) / arm_sin_f32(phi3 - phi2);
  j22 = (l4 * arm_cos_f32(phi0 - phi2) * arm_sin_f32(phi3 - phi4)) / (L0 * arm_sin_f32(phi3 - phi2));

  // d_phi0计算应改为雅可比矩阵求解
  d_L0 = j11 * d_phi1 + j21 * d_phi4;
  d_phi0 = j12 * d_phi1 + j22 * d_phi4;

  if(first_flag == 0){
    first_flag   = 1;
    last_d_L0    = d_L0;          //可以试试不加这个处理
    last_d_theta = d_theta;
  }

  //计算phi0变化率，d_phi0用于计算lqr需要的d_theta
  d_alpha = d_phi0;
  d_theta = d_phi0 - GyroPitch; // 得到状态变量2

  dd_L0 = (d_L0 - last_d_L0) / dt; // 腿长L0的二阶导数
  last_d_L0 = d_L0;

  dd_theta = (d_theta - last_d_theta) / dt;
  last_d_theta = d_theta;

  Kalman_PeriodElapsedCallback(&d_L0_Kalman, d_L0);
  Kalman_PeriodElapsedCallback(&d_alpha_Kalman, d_alpha);
  Kalman_PeriodElapsedCallback(&d_theta_Kalman, d_theta);

  d_L0_true    = Kalman_Get_Out(d_L0_Kalman);
  d_alpha_true = Kalman_Get_Out(d_alpha_Kalman);
  d_theta_true = Kalman_Get_Out(d_theta_Kalman);
}

void Class_Leg::LQR_Calc()
{

}

void Class_Leg::Leg_V_Calc()
{
  //HK建模，Pitch方向和哈工程相反了，所以直接在Pitch上加一个负号就可以
  w_ed = Wheel_Speed + d_alpha + GyroPitch;           
  leg_v = w_ed * Wheel_Diameter + L0 * d_theta * arm_cos_f32(theta) + d_L0_true * arm_sin_f32(theta);

  //速度滤波                  
  Kalman_PeriodElapsedCallback(&leg_v_Kalman, leg_v);
  leg_v_true = Kalman_Get_Out(leg_v_Kalman);
}

void Class_Leg::Length_Calc()
{
  Length_PID.Set_Now(L0);
  dLength_PID.Set_Now(d_L0_true);
  
  Length_PID.Set_Target(Target_L0);
  Length_PID.TIM_Adjust_PeriodElapsedCallback();
  dLength_PID.Set_Target(Length_PID.Get_Out());
  dLength_PID.TIM_Adjust_PeriodElapsedCallback();
}

/**
 * @brief 气弹簧等效力原始模型 [N]（**不受 GAS_COMP_SCALE 影响**）
 * @note  给"必须无条件补偿"的场合用（自救）：那里长度环输出限幅只有 ±100N，
 *        而弹簧在该区间有 56~108N，不补偿根本拉不动腿。
 *        tmp_F 是这个原始值，方便在 watch 窗口看。
 */
float Class_Leg::Gas_Force_Axial_Raw()
{
  tmp_F = GAS_F_S * (DSD_C0 + DSD_C1 * L0 + DSD_C2 * L0 * L0);

  return tmp_F;
}

/**
 * @brief 
 */
float Class_Leg::Gas_Force_Axial()
{
  if(GAS_COMP_SCALE <= 0.0f){
    return 0.0f;                                    //补偿关闭，等价于改动前
  }

  force_axial = (Gas_Force_Axial_Raw() - GAS_REF_FORCE) * GAS_COMP_SCALE;

  return force_axial;
}

/**
 * @brief 气弹簧在"摆腿方向"的广义力矩(横向分量) [N*m]
 * @note  M_alpha = F_s * dLs/dalpha ≈ GAS_ALPHA_RATIO * F_axial
 *        来源与符号说明见 Leg.h 顶部。
 *        注入点是 Class_Balance_Chassis::LQR_Calc() 里的 LQR_Out[0]/[1]，
 *        那边负责按 Air_Status 清零（与 F0 的门控一致）。
 */
float Class_Leg::Gas_Torque_Swing()
{
  if(GAS_COMP_SCALE <= 0.0f){
    return 0.0f;                                    //补偿关闭，等价于改动前
  }

  return GAS_ALPHA_RATIO * Gas_Force_Axial();
}
/**
 * @brief F0 里"不含 LQR_FL、不含残差补偿"的那部分[N]
 */
float Class_Leg::F0_Nominal()
{
  return LEG_SUPPORT_FORCE / arm_cos_f32(theta) - Gas_Force_Axial();
}

/**
 * @brief 腿长通道 LESO 每周期更新
 * @note  必须在 VMC_Calc() 之后调用（那时 L0 / d_L0_true / theta 才是本拍的）
 */
void Class_Leg::Gas_LESO_Calc()
{
  /* 只在"站立"这类 F0 结构自洽的模式下观测；跳跃、空中一律停用。
   * 停用用 Disable() 而不是"只把注入清零"：
   *   Disable() 会把 Health 清 0，重新启用时补偿要花约 100ms 从 0 爬上来，
   *   不会出现"落地瞬间 comp 从 0 跳到几十牛"的力阶跃。
   *   同时 Init_Flag 清 0，重新启用时用实测 L0 / d_L0_true 重新起步。 */
  if(!Gas_LESO_Enable){
    Gas_LESO.Disable();
    comp_gas = 0.0f;
    return;
  }

  if(Air_Status == Leg_Air){
    /* 空中气弹簧不再承重，弹簧力变成纯扰动，不能计入腿长环 */
    Gas_LESO.Disable();
    comp_gas = 0.0f;
    return;
  }

  leso_u = F0 - F0_Nominal();          //上一拍实际施加的偏置量

  Gas_LESO.Set_Now_L0(L0);
  Gas_LESO.Set_Now_dL0(d_L0_true);
  Gas_LESO.Set_Input_Force(leso_u);
  Gas_LESO.TIM_Adjust_PeriodElapsedCallback();

  comp_gas = Gas_LESO.Get_Compensation_Out();
}

/**
 * @brief LESO 残差补偿量[N]（正值 = 需要从 F0 里减掉的力）
 * @note  空中清零；GAS_COMP_SCALE<=0 时恒为 0，行为与改动前一致。
 */
float Class_Leg::Gas_Residual_Comp()
{
  if(GAS_COMP_SCALE <= 0.0f){
    return 0.0f;                                    //补偿关闭，等价于改动前
  }

  if(Air_Status == Leg_Air){
    return 0.0f;                                    //空中冻结注入
  }

  return comp_gas;
}


/**
 * @brief 支持力解算 + 离地检测
 * @note  FN 掉下去 = 这条腿离地，FN 回到地面水平 = 回到地上。
 */
void Class_Leg::ForceSlove()
{
  float tmp_gas = Gas_Force_Axial();

  // 空中把气弹簧扣掉，否则弹簧 90~152N 顶着腿冲到行程末端，离地特征被抹掉
  float f0 = (Air_Status == Leg_Air) ? (F0 - tmp_gas) : F0;

  // // 腿部机构的力 + 轮子重力
  FN = f0 * arm_cos_f32(theta) + Tp * arm_sin_f32(theta) / L0
     + 0.588f * (9.81f + Accel_Z
                 + 2.0f * d_L0_true * d_theta * arm_sin_f32(theta)
                 + L0 * d_theta * d_theta * arm_cos_f32(theta)
                 - dd_L0 * arm_cos_f32(theta))
     + tmp_gas * arm_cos_f32(theta);

  // 阈值按目标腿长分档（167/211/350mm 手抬标定），宁漏勿误
  float air_thr = (Target_L0 < 0.20f) ? 45.0f : ((Target_L0 < 0.30f) ? 42.0f : 50.0f);
  float gnd_thr = (Target_L0 < 0.20f) ? 62.0f : ((Target_L0 < 0.30f) ? 62.0f : 70.0f);

  if (Lockout_Cnt > 0U) { Lockout_Cnt--; }

  if (Air_Status == Leg_UnAir) {
    if (Lockout_Cnt == 0U && FN < air_thr) {
      if (++Air_Det_Cnt >= AIR_DET_CNT) { Air_Det_Cnt = 0; Air_Status = Leg_Air; air_time++;}
    }
    if(air_time>250){
      Air_Status  = Leg_UnAir;
      air_time=0.f;
    }
    else { Air_Det_Cnt = 0; }
  }
  else {
    if (FN > gnd_thr) {
      if (++Gnd_Det_Cnt >= GND_DET_CNT) {
        Gnd_Det_Cnt = 0;
        Air_Status  = Leg_UnAir;
        Lockout_Cnt = DET_LOCKOUT_CNT;
      }
    }
    else { Gnd_Det_Cnt = 0; }
  }
}

void Class_Leg::ParamUpdata()
{

}

void Class_Leg::VMCProject()
{
  // // 空中扣掉气弹簧，让净竖直力就是 F0（否则弹簧把腿顶到行程末端）
  // float f0 = (Air_Status == Leg_Air) ? (F0 - Gas_Force_Axial()) : F0;

  T_Front = j11 * F0 + j12 * Tp;
  T_Back  = j21 * F0 + j22 * Tp;

  Math_Constrain(&T_Front, -JOINT_MAX_TORQUE, JOINT_MAX_TORQUE);
  Math_Constrain(&T_Back, -JOINT_MAX_TORQUE, JOINT_MAX_TORQUE);

}

float Class_Leg::Get_Theta()
{
  return theta;
}

void Class_Leg::Disable()
{
  Tp = 0.0f;
  F0 = 0.0f;
  T_Back  = 0.0f;
  T_Front = 0.0f;
  Wheel_T = 0.0f;

  Target_L0 = 0.16f;

  Air_Status = Leg_UnAir;
  Air_Det_Cnt = 0;
  Gnd_Det_Cnt = 0;
  Lockout_Cnt = 0;

  Status = 0;
  Status_Count = 0;

  //重新使能后角度可能已经变了，清掉VMC选支记忆，让首帧重新按默认物理支起算
  first_flag = 0;

  //腿长通道 LESO 一并复位，重新使能后从头收敛
  Gas_LESO.Disable();
  Gas_LESO_Enable = 0;
  comp_gas = 0.0f;
  leso_u   = 0.0f;

  Length_PID.Set_Integral_Error(0.0f);
  dLength_PID.Set_Integral_Error(0.0f);
}

float Class_Leg::LQR_K_calc(const float *coe, float len)
{
  return (coe[0]*len*len*len+coe[1]*len*len+coe[2]*len+coe[3]);
}
