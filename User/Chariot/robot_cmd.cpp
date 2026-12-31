/**
 * @file    robot_cmd.cpp
 * @brief   底盘指令加工任务
 *
 * 职责：把「遥控器 / 上位机指令」+「底盘当前状态」加工成一组**平滑、受限、模式正确**
 *       的目标值，写回 Balance_Chassis。
 *
 * 写出的 4 个量：
 *   Set_Target_V       前进目标速度   [m/s]
 *   Set_Target_Omega   目标偏航角速度 [rad/s]
 *   Set_Target_Yaw_Angle 目标航向角   [rad]
 *   Set_Target_Length  目标腿长       [m]
 *
 * 执行流程（CMDProcess_Task 每 CMDProcess_TASK_DT = 5ms 调一次）：
 *   遥控/上位机
 *     └─(1) 模式管理   HandleChassisMode()      急停/禁用/自救/模式切换
 *     └─(2) 前进方向   UpdateChassisForward()   按钮翻转 + 小陀螺强制正向
 *     └─(3) 目标生成   ComputeTargets()         离地保护 / 腿长积分 / 航向与角速度 / 速度斜坡
 *     └─(4) 收尾       Finalize()               归一化 + 限幅
 *     └─(5) 写回       ApplyTargets()
 */

#include "robot_cmd.h"

#include "balance_chassis.h"

/* ==========================================================================
 * 可调参数（集中在这里，方便现场调）
 * ========================================================================== */

/* 不随动模式下，目标 yaw 允许"领先实际 yaw"的最大量 [rad]。
 * UNFLLOW 是把 Target_Yaw_Angle 一拍拍累加上去的（积分量），摇杆一拨大目标就跑到
 * 实际前面很远，LQR 里被限幅成满力矩，长时间满力矩会把轮力矩顶到限幅，左右轮差模
 * 被截断就退化成共模，车就会往前/后窜。
 * 把领先量限死，等价于把"角度累加"变成"带限幅的速率指令"。
 * 0.15~0.40 之间调：小了转向变慢，大了还是容易窜。 */
float Yaw_Lead_Max = 0.70f;

/* 前进方向翻转时，每周期允许的航向角步进 [rad] */
static const float FORWARD_SWITCH_MAX_STEP = 1.3f;
/* 航向误差小于该值认为翻转完成 [rad] */
static const float FORWARD_SWITCH_DONE_EPS = 0.5f;

/* 小陀螺角加速度上限 [rad/s^2] */
static const float SPIN_MAX_OMEGA_ACC = 12.0f;
/* 小陀螺退出：实测角速度低于该值才允许切回随动 [rad/s] */
static const float SPIN_EXIT_OMEGA    = 3.0f;

/* 高重心时的额外限速 [m/s] 与高重心腿长阈值 [m] */
static const float HIGH_CG_LENGTH     = 0.28f;
static const float HIGH_CG_V_MAX      = 1.8f;

/* ms -> s */
static const float MS_TO_S = 1.0f / 1000.0f;
/* 本任务的调用周期 [s] */
static const float CMD_DT_S = CMDProcess_TASK_DT * MS_TO_S;

/* ==========================================================================
 * 全局状态
 * ========================================================================== */

uint8_t SPIN_Exit_FLLOW_Flag = 0;   // 1 = 正在做"小陀螺 -> 随动"的降速过渡
uint8_t qqqq = 0;                   
uint8_t aaah = 0;                   // 调试占位：本拍处于离地保护时置 1

/* 一拍的临时目标（只在 CMDProcessTask 内部流转） */
struct ChassisTarget_s
{
    float v;        // 目标速度   [m/s]
    float omega;    // 目标角速度 [rad/s]
    float yaw;      // 目标航向   [rad]
    float length;   // 目标腿长   [m]
};

/* ==========================================================================
 * (1) 模式管理
 * ========================================================================== */

/**
 * @brief 处理急停 / 禁用 / 自救 / 正常模式切换
 * @return true  处于正常模式，可以继续算目标
 * @return false 处于禁用、自救或已提前返回，调用者应直接 return
 */
static bool HandleChassisMode()
{
    /* 急停：强制禁用 */
    if (Balance_Chassis.Emergency_Stop_Flag)
    {
        Balance_Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        return false;
    }

    /* 上位机要求禁用 */
    if (Balance_Chassis.Target_CMD_Data.Target_Control_Type == Chassis_Control_Type_DISABLE)
    {
        Balance_Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        return false;
    }

    /* 当前是禁用：进入自救 */
    if (Balance_Chassis.Get_Chassis_Control_Type() == Chassis_Control_Type_DISABLE)
    {
        Balance_Chassis.Set_Reserve_Status(Reserve_Disable);
        Balance_Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_RESERVE);
        return false;
    }

    /* 当前是自救：等自救状态机跑完，不碰目标值 */
    if (Balance_Chassis.Get_Chassis_Control_Type() == Chassis_Control_Type_RESERVE)
    {
        return false;
    }

    /* 正常状态：跟随上位机切换模式。
     * "小陀螺 -> 不随动"不直接切，先走降速过渡（SPIN_Exit_FLLOW_Flag），
     * 等角速度降下来再由 ComputeSpinTarget 切到随动。
     * 其他模式（JUMP_1 等）在这里不动。 */
    if (Balance_Chassis.IS_NORMAL())
    {
        const bool exiting_spin =
            (Balance_Chassis.Get_Chassis_Control_Type() == Chassis_Control_Type_SPIN) &&
            (Balance_Chassis.Target_CMD_Data.Target_Control_Type == Chassis_Control_Type_UNFLLOW);

        if (exiting_spin)
        {
            SPIN_Exit_FLLOW_Flag = 1;
        }
        else
        {
            SPIN_Exit_FLLOW_Flag = 0;
            Balance_Chassis.Set_Chassis_Control_Type(
                Balance_Chassis.Target_CMD_Data.Target_Control_Type);
        }
    }

    return true;
}

/* ==========================================================================
 * (2) 前进方向
 * ========================================================================== */

/**
 * @brief 更新底盘前进方向
 * @note  按钮上升沿翻转；小陀螺强制正向。
 */
static void UpdateChassisForward()
{
    /* 上升沿翻转 */
    if (Balance_Chassis.Switch_Chassis_Forward == 1 &&
        Balance_Chassis.Last_Switch_Chassis_Forward == 0)
    {
        Balance_Chassis.Chassis_Forward *= -1.0f;
    }

    /* 无论是否翻转都要更新 last，保证边沿检测正确 */
    Balance_Chassis.Last_Switch_Chassis_Forward = Balance_Chassis.Switch_Chassis_Forward;

    /* 小陀螺强制正向 */
    if (Balance_Chassis.Get_Chassis_Control_Type() == Chassis_Control_Type_SPIN)
    {
        Balance_Chassis.Chassis_Forward = 1.0f;
    }
}

/** @brief 是否任意一条腿离地 */
static bool IsAnyLegAirborne()
{
    return (Balance_Chassis.Left_Leg.Get_Air_Status()  == Leg_Air) ||
           (Balance_Chassis.Right_Leg.Get_Air_Status() == Leg_Air);
}

/* ==========================================================================
 * (3) 目标生成
 * ========================================================================== */

/**
 * @brief 随动模式：把航向锁在参考方向，方向翻转时平滑过去
 */
static void ComputeFollowTarget(ChassisTarget_s &tgt)
{
    tgt.omega = 0.0f;

    /* 检测前进方向变化，进入切换过渡 */
    if (Balance_Chassis.Chassis_Forward_Switch_Flag == 0 &&
        Balance_Chassis.Last_Chassis_Forward != Balance_Chassis.Chassis_Forward)
    {
        Balance_Chassis.Chassis_Forward_Switch_Flag = 1;
    }

    if (Balance_Chassis.Chassis_Forward_Switch_Flag == 1)
    {
        /* 当前方向对应的目标航向 */
        const float desired_yaw = (Balance_Chassis.Chassis_Forward == 1.0f)
                                  ? Reference_Rad
                                  : (Reference_Rad - PI);

        float delta = Normalize_Angle_Radian_PI_to_PI(
                          desired_yaw - Balance_Chassis.Get_Yaw_Angle());

        if (fabsf(delta) < FORWARD_SWITCH_DONE_EPS)
        {
            /* 到位：退出过渡，本拍 yaw 保持上游传进来的值 */
            Balance_Chassis.Chassis_Forward_Switch_Flag = 0;
        }
        else
        {
            /* 限步进，平滑旋转到目标角度 */
            Math_Constrain(&delta, -FORWARD_SWITCH_MAX_STEP, FORWARD_SWITCH_MAX_STEP);
            tgt.yaw = Normalize_Angle_Radian_PI_to_PI(
                          Balance_Chassis.Get_Yaw_Angle() + delta);
        }
    }
    else
    {
        /* 稳态：直接锁定在参考方向 */
        tgt.yaw = (Balance_Chassis.Chassis_Forward == 1.0f)
                  ? Reference_Rad
                  : (Reference_Rad - PI);
    }
}

/**
 * @brief 小陀螺模式：目标角速度斜坡 + 航向按角速度积分推进 + 退出降速
 */
static void ComputeSpinTarget(ChassisTarget_s &tgt)
{
    /* 1) 目标角速度：退出过渡期间降为 0 */
    const float target_omega = (SPIN_Exit_FLLOW_Flag == 1) ? 0.0f : SPIN_OMEGA;

    /* 2) 角速度斜坡限制：本拍加速度需求超限时只走一步 */
    const float prev_omega = Balance_Chassis.Get_Target_Omega();
    const float omega_err  = target_omega - prev_omega;
    const float req_acc    = fabsf(omega_err) / CMD_DT_S;

    if (req_acc > SPIN_MAX_OMEGA_ACC)
    {
        const float step = SPIN_MAX_OMEGA_ACC * CMD_DT_S;
        tgt.omega = prev_omega + ((omega_err > 0.0f) ? step : -step);
    }
    else
    {
        tgt.omega = target_omega;
    }

    /* 3) 退出小陀螺：角速度足够低才切随动 */
    const bool can_exit_spin = (SPIN_Exit_FLLOW_Flag == 1) &&
                               (fabsf(Balance_Chassis.Get_Now_Omega()) < SPIN_EXIT_OMEGA);

    if (can_exit_spin)
    {
        SPIN_Exit_FLLOW_Flag = 0;
        tgt.omega = 0.0f;

        /* 用 yaw 电机角度决定退出后朝哪边走 */
        float delta_rad = -Balance_Chassis.Motor_Yaw.Get_Now_Radian() + Reference_Rad;
        delta_rad = Normalize_Angle_Radian_PI_to_PI(delta_rad);
        Balance_Chassis.Chassis_Forward = (fabsf(delta_rad) < PI / 2.0f) ? 1.0f : -1.0f;

        tgt.yaw = Balance_Chassis.Get_Yaw_Angle();      /* 保持一帧 */
        Balance_Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FLLOW);
    }
    else
    {
        /* 仍在小陀螺中：yaw 用角速度积分推进 */
        tgt.yaw = Balance_Chassis.Get_Yaw_Angle() + tgt.omega * CMD_DT_S;
    }
}

/**
 * @brief 不随动模式：角速度为 0，yaw 累加遥控增量，并限制"领先量"
 */
static void ComputeUnfollowTarget(ChassisTarget_s &tgt)
{
    tgt.omega = 0.0f;

    const float delta_yaw = Balance_Chassis.Target_CMD_Data.Target_Delta_Yaw;
    tgt.yaw -= delta_yaw;

    /* 抗积分饱和：只有摇杆有指令时才限制领先量；
     * 摇杆回中后目标原地保持（这一段就是松开摇杆后的航向保持）。 */
    if (delta_yaw != 0.0f)
    {
        float yaw_err = Normalize_Angle_Radian_PI_to_PI(
                            tgt.yaw - Balance_Chassis.Get_Yaw_Angle());
        Math_Constrain(&yaw_err, -Yaw_Lead_Max, Yaw_Lead_Max);
        tgt.yaw = Balance_Chassis.Get_Yaw_Angle() + yaw_err;
    }
}

/**
 * @brief 按当前控制模式计算目标 yaw 和角速度
 */
static void ComputeYawAndOmega(ChassisTarget_s &tgt)
{
    switch (Balance_Chassis.Get_Chassis_Control_Type())
    {
        case Chassis_Control_Type_FLLOW:
            ComputeFollowTarget(tgt);
            break;

        case Chassis_Control_Type_SPIN:
            ComputeSpinTarget(tgt);
            break;

        case Chassis_Control_Type_UNFLLOW:
            ComputeUnfollowTarget(tgt);
            break;

        default:            /* JUMP_1 等：不转向，航向锁当前 */
            tgt.omega = 0.0f;
            tgt.yaw   = Balance_Chassis.Get_Yaw_Angle();
            break;
    }
}

/**
 * @brief 目标速度的加速度斜坡
 * @note  正/反向用不同的加速度参数：前进方向的"加速"= 反方向的"减速"。
 */
static void ApplyVelocityRamp(ChassisTarget_s &tgt)
{
    const float current_v = Balance_Chassis.Get_Target_Vx();
    const float dv        = tgt.v - current_v;

    /* 按前进方向选择加速/减速参数 */
    float acc_max;
    float dec_max;
    if (Balance_Chassis.Chassis_Forward == 1.0f)
    {
        acc_max = Acc_Max_1;
        dec_max = ACC_Max_2;
    }
    else
    {
        acc_max = ACC_Max_2;
        dec_max = Acc_Max_1;
    }

    if (dv > 0.0f)
    {
        /* 加速：需求加速度超限则只按 acc_max 走一步 */
        const float req_acc = dv / CMD_DT_S;
        if (req_acc > acc_max)
        {
            tgt.v = current_v + acc_max * CMD_DT_S;
        }
    }
    else
    {
        /* 减速：需求减速度超限则只按 dec_max 走一步 */
        const float req_dec = -dv / CMD_DT_S;
        if (req_dec > dec_max)
        {
            tgt.v = current_v - dec_max * CMD_DT_S;
        }
    }
}

/**
 * @brief 生成一拍的目标（速度 / 角速度 / 航向 / 腿长）
 */
static void ComputeTargets(ChassisTarget_s &tgt)
{
    /* 初值：都以"上一拍写下的目标"为基准，天然实现"没被改动的量保持不变" */
    tgt.v      = Balance_Chassis.Target_CMD_Data.Target_Velocity_X
                 * Balance_Chassis.Chassis_Forward;
    tgt.omega  = 0.0f;
    tgt.yaw    = Balance_Chassis.Get_Target_Yaw_Angle();
    tgt.length = Balance_Chassis.Get_Target_Length();

    if (IsAnyLegAirborne())
    {
        /* 离地保护：冻结转向和腿长，速度也不做斜坡。
         * 注意"冻结"= 保持上一拍的 Target_Yaw_Angle（tgt.yaw 初值就是它），
         * 不是把 yaw 目标改成当前 yaw —— 后者会把已经累加的目标丢掉，
         * 激烈转向时腿容易被判离地，目标被反复清掉，表现就是转着转着停一下。 */
        tgt.omega  = 0.0f;
        tgt.yaw    = Balance_Chassis.Get_Target_Yaw_Angle();
        tgt.length = Balance_Chassis.Get_Target_Length();
        aaah = 1;
        return;
    }

    /* 着地：腿长按 dt 积分。
     * 原来是不带 dt 的累加：Target_Delta_Length 来自 DR16，最大 ±0.5，
     * 每 5ms 无条件加一次 => 满杆 0.5m/周期 = 100m/s，摇杆静态偏 0.012 也有 1.2m/s，
     * 目标腿长会在 0.1~0.2s 内顶到限位并一直贴着，腿长完全不可重复。
     * 按 dt 积分后满杆 = 0.5 m/s，0.17m 行程约 0.34s。 */
    tgt.length += Balance_Chassis.Target_CMD_Data.Target_Delta_Length * CMD_DT_S;

    ComputeYawAndOmega(tgt);
    ApplyVelocityRamp(tgt);
}

/* ==========================================================================
 * (4) 收尾：归一化 + 限幅
 * ========================================================================== */

/**
 * @brief 目标航向归一化到 [-PI, PI]
 */
static void NormalizeTargetYaw(ChassisTarget_s &tgt)
{
    // 目标航向统一保持[-PI,PI]; 误差归一化放在LQR计算处, 避免两个任务反复±2PI
    tgt.yaw = Normalize_Angle_Radian_PI_to_PI(tgt.yaw);
}

/**
 * @brief 目标速度和腿长的最终限幅（按模式区分）
 */
static void ConstrainTargets(ChassisTarget_s &tgt)
{
    if (Balance_Chassis.Get_Chassis_Control_Type() == Chassis_Control_Type_SPIN)
    {
        Math_Constrain(&tgt.length, Length_MIN_SPIN, Length_MAX_SPIN);
        Math_Constrain(&tgt.v,      -V_MAX_SPIN,     V_MAX_SPIN);
        return;
    }

    const float v_max = (Balance_Chassis.Sprint_Status == Sprint_Status_ENABLE)
                        ? V_MAX_2 : V_MAX;

    Math_Constrain(&tgt.length, Length_MIN, Length_MAX);
    Math_Constrain(&tgt.v,      -v_max,     v_max);

    /* 高重心时进一步限制速度，防止翻车 */
    if (Balance_Chassis.Get_Target_Length() > HIGH_CG_LENGTH)
    {
        Math_Constrain(&tgt.v, -HIGH_CG_V_MAX, HIGH_CG_V_MAX);
    }
}

static void Finalize(ChassisTarget_s &tgt)
{
    NormalizeTargetYaw(tgt);
    ConstrainTargets(tgt);
}

/* ==========================================================================
 * (5) 写回
 * ========================================================================== */

static void ApplyTargets(const ChassisTarget_s &tgt)
{
    /* 本拍方向保存下来，供下一拍做"方向变化"边沿检测 */
    Balance_Chassis.Last_Chassis_Forward = Balance_Chassis.Chassis_Forward;

    Balance_Chassis.Set_Target_V(tgt.v);
    Balance_Chassis.Set_Target_Omega(tgt.omega);
    Balance_Chassis.Set_Target_Yaw_Angle(tgt.yaw);
    Balance_Chassis.Set_Target_Length(tgt.length);
}

/* ==========================================================================
 * 对外接口：CMDProcessTask
 * ========================================================================== */

void CMDProcessTask()
{
    /* (1) 模式管理：不处于正常模式就直接返回，不碰目标值 */
    if (!HandleChassisMode())
    {
        return;
    }

    /* (1.5) 气弹簧辅助跳跃：全程交给 Assist_Jump_FSM，
     *       本任务不再写任何目标值（否则 5ms 一次的 Set_Target_Length 会跟状态机抢腿长）。
     *       触发条件已挪到别处，这里只做"让路"。 */
    if (Balance_Chassis.Get_Chassis_Control_Type() == Chassis_Control_Type_JUMP_2)
    {
        return;
    }

    /* (2) 前进方向 */
    UpdateChassisForward();

    /* (3)~(4) 生成 + 收尾 */
    ChassisTarget_s tgt;
    ComputeTargets(tgt);
    Finalize(tgt);

    /* (5) 写回 */
    ApplyTargets(tgt);
}
