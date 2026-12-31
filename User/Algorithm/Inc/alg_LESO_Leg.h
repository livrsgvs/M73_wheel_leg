#ifndef __ALG_LESO_LEG_H
#define __ALG_LESO_LEG_H


#include "stdint.h"
#include "math.h"

/* =====================================================================
 *  腿长通道 LESO —— 气弹簧非线性残差 + 机械摩擦观测器
 *  ---------------------------------------------------------------------
 *  [为什么需要它]
 *   LQR 的 10 维状态里没有 L0（L0 只是增益调度参数），所以现有的 14 维 LESO
 *   从物理上就看不见气弹簧力。而气弹簧等效力是 L0 的非线性函数
 *   （多变气体定律 F = F1*(1-s/Lg)^-n，不是线性），固件里 GAS_C0/C1/C2
 *   是"弹簧力线性"假设下拟合的，残差 + 摩擦滞回 + 几何误差全部留在腿长环里。
 *
 *  [被控对象]  把腿长看成一个自由度：
 *      m_eq * ddL0 = u + f
 *      u = F0 - F0_nominal    （F0 相对"标称力"的偏置）
 *      f = 未建模轴向力 / m_eq = (气弹簧残差 + 机械摩擦 + 支撑力模型误差)/m_eq
 *
 *  [扩张状态]  x1 = L0, x2 = dL0, x3 = f
 *      e  = L0 - z1                              <-- 测量 - 估计
 *      z1 += Dt * (z2 + b1*e)
 *      z2 += Dt * (z3 + b2*e + b0*u)
 *      z3 += Dt * (      b3*e)
 *      b1 = 3*w0,  b2 = 3*w0^2,  b3 = w0^3      （带宽整定法，只调 w0）
 *
 *  [符号约定] 三个校正项全部取 +，e = 测量 - 估计。与 alg_LESO.cpp 的
 *             Observe_Motor_Angle 分支完全一致，别写成 z3 -= b3*e。
 *
 *  [F0_nominal 的定义]
 *      F0_nominal = LEG_SUPPORT_FORCE/cos(theta) - Gas_Force_Axial()
 *   也就是 F0 里"不含 LQR_FL、不含残差补偿"的那部分。
 *   !! 绝对不能把整个 F0 当成 u 送进来 !! 否则 z3 会把支撑力也当成扰动补掉，
 *   等于 LEG_SUPPORT_FORCE 被抵消两次，腿会直接缩到底或者顶飞。
 *
 *  [输出]
 *      F_Res_hat        = z3 / b0 = z3 * m_eq        [N]  未建模轴向力（未滤波）
 *      Compensation_Out = GAIN * Health * LPF(F_Res_hat)  [N]  已限幅，可直接反相注入
 *
 *  [b0 的性质] 稳态时 z3 -> f 与 b0 取值无关（只影响收敛速度），所以 m_eq
 *   不用标得很准；但符号必须对（b0>0）。验证方法：给 ΔF0 = +5N，看 L0 是
 *   变长还是变短，变长则 b0 > 0。
 *
 *  [dt / w0 约束]  dt = 2 ms（ROBOT_TASK_DT），Euler 离散要求 w0*dt << 1，
 *   即 w0 <= 50 rad/s。推荐 w0 = 20~30，且 wc <= w0/2。
 * ===================================================================== */

/* =====================================================================
 *  可信度保护（观测不准就不加补偿）
 *  ---------------------------------------------------------------------
 *  三个判据都是"自检量"，不依赖任何外部传感器：
 *   1) |F_res_hat| < SANE_F : 估计出来的扰动力超出合理范围 -> 模型崩了
 *   2) |L0 - z1|   < SANE_E : 新息太大 -> 观测器根本没跟上
 *   3) |dL0|       < SANE_V : 速度异常 -> 撞击 / 腾空 / 撞限位，模型不成立
 *
 *  动作（Health 是 0~1 的可信度系数，直接乘在补偿量上）：
 *   - 任一判据失败就累加 Fault_Cnt，连续 FAULT_N 拍失败 -> 判定故障
 *   - 故障后 Health 按 RAMP_DN 每拍退坡到 0（不是突变，避免力的阶跃）
 *   - 连续 FAULT_N 拍全部恢复，Fault_Cnt 归零 -> Health 按 RAMP_UP 恢复
 *   - Health = 0 时 comp 恒为 0，完全等价于 LESO 不存在
 *
 *  为什么用"连续 N 拍"而不是单拍阈值：
 *   单拍阈值会被落地冲击、电机换向尖峰误触发，导致补偿抖动；
 *   N 拍计数相当于一个 50 ms 的确认窗口（对应你原来 d1~d4 那段阈值保护
 *   想做的事，但那边写的是"四个都超阈值才启用"，应该是"任一超阈值就禁用"）。
 * ===================================================================== */
/* ================== 2026-10 实机重新标定（务必看完再动） ==================
 * 数据来源：Ozone_DataSampling_26.csv，GAIN=0.56，93 s，腿长已能跟上目标。
 *
 * 旧值 SANE_F=30 / SANE_E=6mm / FAULT_N=25 / RAMP_DN=0.06 造成了一个
 * 1.2 Hz 的继电振荡：comp 把 F_res 压到接近 -30N -> 误判故障 -> comp 16N
 * 在 34ms 内归零 -> F_res 回落到 -20N -> 故障清零 -> comp 爬回来 -> 再漂下去。
 * 实测周期 0.83 s，Compensation_Out 在 -16N 和 0N 之间方波跳变。
 * 也就是说："保护"本身变成了一个 16N 的激振源，比它要防的扰动还大。
 *
 * 新值依据（全部来自同一份 CSV）：
 *   SANE_F: 残差真实量级到过 -67.1 N（L0≈0.31~0.34 段），30N 必然误报 -> 100
 *   SANE_E: 健康稳态 |e| <= 2.5 mm；只有落地冲击(±0.77 m/s)才到 17 mm
 *           -> 15 mm（落地仍会判故障，那是对的，那时观测器确实没跟上）
 *   SANE_V: |d_L0_true| 峰值 1.139 m/s，离 1.2 只剩 5%，千万不要再下调
 *   FAULT_N: 25 拍=50ms 太短，抖一下就判死 -> 100 拍=200ms
 *   RAMP_DN: 34ms 归零等于力阶跃 -> 0.004，1->0.3 约 350ms
 *   RAMP_UP: 100ms 爬起来太急 -> 0.004，0->1 约 500ms
 * ======================================================================== */
#define LEG_LESO_SANE_F      100.0f    /* [N]   残差估计的合理上限（实测 -67N） */
#define LEG_LESO_SANE_E      0.015f    /* [m]   新息上限，约 15mm */
#define LEG_LESO_SANE_V      1.20f     /* [m/s] 腿长速度上限（实测峰值 1.139，勿下调） */
#define LEG_LESO_FAULT_N     100       /* 连续 100 拍 = 200ms 才判故障 */
#define LEG_LESO_RAMP_UP     0.004f    /* 每拍上升步长：0->1 约 500ms */
#define LEG_LESO_RAMP_DN     0.004f    /* 每拍下降步长：1->0.3 约 350ms */
/* Health 地板：确认故障也只降到 0.3，绝不归零。
 * 理由：comp 从满值跳到 0 是一次几十牛的力阶跃，比"补偿稍微不准"危害大得多。
 * 真正需要把补偿清零的场合（空中/跳跃/超行程）走的是 Disable()，不受这里影响。 */
#define LEG_LESO_HEALTH_MIN  0.30f

class Class_LESO_Leg{

public:

  void Init(float __m_eq, float __w0, float __wc, float __Gain, float __F_Limit, float __Dt = 0.002f);
  void Disable();

  inline void Set_Now_L0(float __Now_L0);        //m，由 VMC 正解算出的 L0
  inline void Set_Now_dL0(float __Now_dL0);      //m/s，用滤波后的 d_L0_true
  inline void Set_Input_Force(float __u);        //N，= F0 - F0_nominal

  inline float Get_L0_hat();                     //m
  inline float Get_dL0_hat();                    //m/s
  inline float Get_Disturbance_hat();            //m/s^2
  inline float Get_F_Res_hat();                  //N，未滤波
  inline float Get_F_Res_Lpf();                  //N，滤波后
  inline float Get_Health();                     //0~1 可信度系数
  inline uint8_t Get_Fault_Cnt();                //连续故障拍数，0 = 正常
  inline float Get_Compensation_Out();           //N，已乘增益并限幅

  void TIM_Adjust_PeriodElapsedCallback();

private:

  /* 默认值 = Init() 的参数，这样即使没调 Init 上电了也不会算出 NaN */
  uint8_t Init_Flag = 0;

  float Dt      = 0.002f;
  float m_eq    = 8.0f;
  float b0      = 0.125f;

  float w0      = 20.0f;
  float beta1   = 60.0f;
  float beta2   = 1200.0f;
  float beta3   = 8000.0f;

  float wc      = 10.0f;
  float Klpf    = 0.02f;
  float Gain    = 0.f;
  float F_Limit = 45.0f;

  float Now_L0          = 0.0f;
  float Now_dL0         = 0.0f;
  float Input_Force     = 0.0f;

  float L0_hat          = 0.0f;
  float dL0_hat         = 0.0f;
  float Disturbance_hat = 0.0f;

  float F_Res_hat       = 0.0f;
  float F_Res_Lpf       = 0.0f;
  float Compensation_Out = 0.0f;

  /* 可信度保护状态 */
  float   Health    = 0.0f;      //0 = 完全不加补偿，1 = 全额补偿
  uint8_t Fault_Cnt = 0;         //连续故障拍数
};


inline void Class_LESO_Leg::Init(float __m_eq, float __w0, float __wc, float __Gain, float __F_Limit, float __Dt)
{
  Init_Flag = 0;

  m_eq    = __m_eq;
  w0      = __w0;
  wc      = __wc;
  Gain    = __Gain;
  F_Limit = __F_Limit;
  Dt      = __Dt;

  b0 = 1.0f / m_eq;

  beta1 = 3.0f * w0;
  beta2 = 3.0f * w0 * w0;
  beta3 = w0 * w0 * w0;

  Klpf = wc * Dt;                      //一阶低通的每拍系数

  Now_L0          = 0.0f;
  Now_dL0         = 0.0f;
  Input_Force     = 0.0f;
  L0_hat          = 0.0f;
  dL0_hat         = 0.0f;
  Disturbance_hat = 0.0f;
  F_Res_hat       = 0.0f;
  F_Res_Lpf       = 0.0f;
  Compensation_Out = 0.0f;

  Health    = 0.0f;
  Fault_Cnt = 0;
}

inline void Class_LESO_Leg::Disable()
{
  Init_Flag = 0;

  L0_hat          = Now_L0;
  dL0_hat         = 0.0f;
  Disturbance_hat = 0.0f;
  F_Res_hat       = 0.0f;
  F_Res_Lpf       = 0.0f;
  Compensation_Out = 0.0f;

  Health    = 0.0f;
  Fault_Cnt = 0;
}

inline void Class_LESO_Leg::TIM_Adjust_PeriodElapsedCallback()
{
  float e;
  float tmp;
  uint8_t sane;

  /* 首拍用实测 L0 初始化，防止上电瞬间的一次大发散 */
  if(!Init_Flag){
    L0_hat          = Now_L0;
    dL0_hat         = Now_dL0;
    Disturbance_hat = 0.0f;
    F_Res_Lpf       = 0.0f;
    Compensation_Out = 0.0f;
    Health          = 0.0f;      //从 0 慢慢爬起来，绝不阶跃
    Fault_Cnt       = 0;
    Init_Flag = 1;
  }

  e = Now_L0 - L0_hat;                 //测量 - 估计

  /* ---- 预测 ---- */
  L0_hat          = L0_hat          + Dt * (dL0_hat + beta1 * e);
  dL0_hat         = dL0_hat         + Dt * (Disturbance_hat + beta2 * e + b0 * Input_Force);
  Disturbance_hat = Disturbance_hat + Dt * (beta3 * e);

  /* ---- 换算成力 ---- */
  F_Res_hat = Disturbance_hat * m_eq;                    //= z3 / b0

  /* ================= 可信度自检 ================= */
  sane = 1;

  if(fabsf(F_Res_hat) >= LEG_LESO_SANE_F){
    sane = 0;                                   //扰动力估计超出合理范围
  }
  if(fabsf(e) >= LEG_LESO_SANE_E){
    sane = 0;                                   //新息大，观测器没跟上
  }
  if(fabsf(Now_dL0) >= LEG_LESO_SANE_V){
    sane = 0;                                   //撞击 / 腾空 / 撞限位
  }

  /* ---- 注入路径一阶低通 ----
   * z3 的高频成分是惯量/接触模型误差和 L0 的测量噪声，直接进环路等于
   * 白送相位滞后。而气弹簧残差是 L0 的静态函数（低频），把这条通路做慢，
   * 精度一点不损失，却白赚相位裕度。
   *
   * !! 只在自检通过时更新 !!
   *   原来是无条件更新：观测器一旦没跟上（e 很大），就会把那段错误的扰动量
   *   灌进这个低通；等它恢复时补偿已经跑偏，而 LPF 又慢，于是长期挂着错值。
   *   失锁期间冻结 F_Res_Lpf，恢复后从上次的可信值继续。 */
  if(sane){
    F_Res_Lpf = F_Res_Lpf + Klpf * (F_Res_hat - F_Res_Lpf);
  }

  /* 故障计数：累加快、偿还慢（4:1）。
   * 原来上下都是 1 拍，占空比 50% 的抖动就能把计数累到 FAULT_N，
   * 所以 comp 会在 0 和满值之间来回跳（实测 1.2Hz / 16N 方波）。
   * 改成 4:1 之后，占空比低于 80% 的间歇抖动会被自然滤掉，不再累积。 */
  if(sane){
    if(Fault_Cnt >= 4){
      Fault_Cnt -= 4;                           //慢慢还清故障计数
    }
    else{
      Fault_Cnt = 0;
    }
  }
  else{
    if(Fault_Cnt < 255){
      Fault_Cnt++;
    }
  }

  if(Fault_Cnt == 0){                           //完全正常：逐步恢复
    Health = Health + LEG_LESO_RAMP_UP;
    if(Health > 1.0f){
      Health = 1.0f;                            //!! 必须有这个夹，否则会跑到 1.02
    }
  }
  else if(Fault_Cnt >= LEG_LESO_FAULT_N){       //确认故障：缓降到地板，不归零
    Health = Health - LEG_LESO_RAMP_DN;
    if(Health < LEG_LESO_HEALTH_MIN){
      Health = LEG_LESO_HEALTH_MIN;
    }
  }
  /* 1 <= Fault_Cnt < FAULT_N：介于两者之间，Health 冻结（滞回区） */

  /* ================= 增益 + 可信度 + 限幅 ================= */
  tmp = Gain * F_Res_Lpf*Health;    //最终输出 = 增益 * 可信度 * 滤波后扰动估计

  if(tmp >  F_Limit){
    tmp =  F_Limit;
  }
  if(tmp < -F_Limit){
    tmp = -F_Limit;
  }

  Compensation_Out = tmp;
}

/* ------------------------- inline 接口 ------------------------- */

inline void Class_LESO_Leg::Set_Now_L0(float __Now_L0)
{
  Now_L0 = __Now_L0;
}

inline void Class_LESO_Leg::Set_Now_dL0(float __Now_dL0)
{
  Now_dL0 = __Now_dL0;
}

inline void Class_LESO_Leg::Set_Input_Force(float __u)
{
  Input_Force = __u;
}

inline float Class_LESO_Leg::Get_L0_hat()
{
  return L0_hat;
}

inline float Class_LESO_Leg::Get_dL0_hat()
{
  return dL0_hat;
}

inline float Class_LESO_Leg::Get_Disturbance_hat()
{
  return Disturbance_hat;
}

inline float Class_LESO_Leg::Get_F_Res_hat()
{
  return F_Res_hat;
}

inline float Class_LESO_Leg::Get_F_Res_Lpf()
{
  return F_Res_Lpf;
}

inline float Class_LESO_Leg::Get_Health()
{
  return Health;
}

inline uint8_t Class_LESO_Leg::Get_Fault_Cnt()
{
  return Fault_Cnt;
}

inline float Class_LESO_Leg::Get_Compensation_Out()
{
  return Compensation_Out;
}

#endif
