#ifndef __CHASSIS_CONFIG_H
#define __CHASSIS_CONFIG_H


#define RC_BUF_SIZE   64u                    /* 旧遥控接收缓冲区大小（字节），当前 DMA 缓冲由 rc_receiver.c 管理 */

#define APP_RC_LOST_TIMEOUT_MS   500u        /* 旧遥控超时（ms），底盘任务实际使用 remote.h 的 REMOTE_CONTROL_TIMEOUT_MS */

#define BRAKE_CURRENT          5.0f          /* 预留刹车电流（A），当前台阶流程通过下发零轮速停车 */

/* 底盘几何与轮速换算。 */

#define WheelBase             0.520f       /* 底盘轮距（m），参与转向速度解算 */
#define TrackWidth            0.5195f         /* 底盘轴距（m），参与转向速度解算 */
#define CHASSIS_R            (WheelBase + TrackWidth) / 2.0f  /* 转向解算用的等效力臂（m），由轮距和轴距计算 */
#define WHEEL_D              0.127f          /* 主轮直径（m），用于将底盘线速度换算为轮速 */
#define PI                   3.141592f       /* 圆周率，用于轮速和齿轮角度换算 */
#define GEAR_RATIO           1.0f            /* 预留减速比，升降和导向分别使用 M3508、M2006 的减速比 */

/* 左挡 1 手动。左挡 2 下，右挡从 1 拨至 2 只启动一次。改完需重新编译。 */
#ifndef STEP_RC_ACTION
#define STEP_RC_ACTION          1             /* 遥控动作选择，1 正向上，2 正向下，3 反向上，4 反向下 */
#endif
#if STEP_RC_ACTION < 1 || STEP_RC_ACTION > 4
#error "STEP_RC_ACTION must be 1, 2, 3 or 4"
#endif

/* Keil Watch 单次指令。正式运行时改为 0，遥控和四个启动接口仍可用。 */
#ifndef STEP_DEBUG_ENABLE
#define STEP_DEBUG_ENABLE       1             /* 1 启用 debug_step_cmd，0 移除调试入口和反馈变量 */
#endif

/* 自动上下台阶共用伸缩终点。车速填正值，任务按前进或后退决定符号。 */
#define STEP_LIFT_DOWN_MM        0.0f        /* 自动收腿终点（mm），以各电机首帧编码器位置为零点 */
#ifndef STEP_LIFT_UP_MM
#define STEP_LIFT_UP_MM        300.0f        /* 自动伸腿终点（mm），减去 STEP_LIFT_DOWN_MM 得到完整行程 */
#endif

/* 上台阶。先导组为行进方向一侧的两条腿，后随组为另一侧的两条腿。 */
#define STEP_LIFT_READY_DEG    600.0f        /* 起步角度门限（°），须满足 1 号输出轴角度 < -STEP_LIFT_READY_DEG 且四路光电全高 */
#define STEP_APPROACH_M_S        0.30f       /* 上台接近台沿和导向换向时的车速（m/s） */
#define STEP_LEAD_M_S            0.20f       /* 上台收第一组腿时的车速（m/s） */
#define STEP_TRAIL_ACCEL_MM_S2 500.0f        /* 上台收第二组腿的加速度上限（mm/s²），调小会延长收腿时间 */
#define STEP_CRAWL_M_S           0.05f       /* 上台收第二组腿时的慢行速度（m/s） */
#define STEP_CROSS_M_S           0.38f       /* 上台第二组腿收高后，驶过台沿的车速（m/s） */
#define STEP_READY_MM           50.0f        /* 上台收高门限（mm），同组两腿均低于此值才允许收下一组或提速 */

/* 自动上下台阶共用的超时保护。 */
#define STEP_PHASE_TIMEOUT_MS  5000u         /* 上下台任一阶段的最长持续时间（ms），超时中止动作 */
#define STEP_FEEDBACK_MS         20u         /* 任一升降或导向电机连续未更新反馈达到此时长（ms）就中止动作 */

/* 下台阶。两组分别伸腿，越过台沿后四腿同步收回。 */
#define DOWN_GUIDE_MM          102.0f        /* 下台导向单侧目标（mm），先朝行进方向再反向，须小于 GUIDE_LIMIT_MM */
#define DOWN_GUIDE_TOL_MM        5.0f        /* 下台导向到位容差（mm），伸出、换向和回中均按绝对误差判断 */
#define DOWN_LIFT_TOL_MM        10.0f        /* 下台单腿到位容差（mm），每条受检腿与目标的偏差都不能超过此值 */
#define DOWN_APPROACH_M_S        0.25f       /* 下台最先触发的光电越沿前的接近速度（m/s） */
#define DOWN_EDGE_M_S            0.12f       /* 下台减速后至第二组伸腿前的行驶速度（m/s） */
#define DOWN_CLEAR_M_S           0.12f       /* 下台四腿伸到位后继续驶离台沿的车速（m/s） */
#define DOWN_CLEAR_MS         1200u          /* 驶离台沿的持续时间（ms），与 DOWN_CLEAR_M_S 相乘得到指令距离（mm） */
#define DOWN_BRAKE_MS          450u          /* 下台停车后到同步收腿前的最短等待时间（ms），还须确认导向回中和四腿到位 */
#define DOWN_EXTEND_ACCEL_MM_S2 5000.0f      /* 下台分组伸腿的加速度上限（mm/s²），两组共用 */
#define DOWN_LOWER_ACCEL_MM_S2  1500.0f      /* 下台四腿同步收回的加速度上限（mm/s²），调小会减缓车身下降 */

/* 导向架以中位为零。上下台分别调整单侧目标，两侧均须预留机械余量。 */
#define GEAR_D                   52.0f       /* 导向齿轮分度圆直径（mm），用于齿条位移与输出轴角度换算 */
#define GUIDE_DISTANCE_MM       110.0f       /* 上台导向单侧目标（mm），前后共用，须小于 GUIDE_LIMIT_MM */
#define GUIDE_LIMIT_MM          115.0f       /* 中位到单侧机械止挡的距离（mm），取实测总行程的一半，实际位移达到此值就中止 */
#define GUIDE_HOLD_MARGIN_MM      5.0f       /* 中止时保持指令与机械止挡的最小间距（mm），仅用于中止保持 */
#define GUIDE_GATE_DEG          170.0f       /* 上台收腿前导向输出轴须沿目标方向超过的角度（°），应小于目标角绝对值 */
#define GUIDE_FORWARD_ANGLE  (-GUIDE_DISTANCE_MM / (PI * GEAR_D) * 360.0f)  /* 上台前伸目标角（°），负向，按行程自动换算 */
#define GUIDE_BACKWARD_ANGLE ( GUIDE_DISTANCE_MM / (PI * GEAR_D) * 360.0f)  /* 上台后伸目标角（°），正向，按行程自动换算 */

/* M3508 升降，位移以各电机首次反馈为零点。速度和加速度均为正值。 */
#define LIFT_GEAR_DIAMETER_MM     52.0f      /* 升降齿轮分度圆直径（mm），用于伸长量与电机角度换算 */
#define LIFT_UP_MM               310.0f      /* 手动伸腿目标（mm），对应右挡 2，自动伸腿用 STEP_LIFT_UP_MM */
#define LIFT_DOWN_MM              10.0f      /* 手动收腿目标（mm），对应右挡 1，自动收腿用 STEP_LIFT_DOWN_MM */
#define LIFT_RESET_MM             30.0f      /* 调用 chassis_reset_all() 时四腿的复位目标（mm） */

/* S 曲线达到限速时，时长 = 行程 / 限速 + 限速 / 限加速度 + 过渡时间。 */
#define LIFT_MAX_SPEED_MM_S     1000.0f      /* 升降轨迹的最大速度（mm/s），伸腿和收腿共用 */
#define LIFT_MAX_ACCEL_MM_S2    5000.0f      /* 常规升降加速度上限（mm/s²），分组动作还受各阶段上限约束 */
#define LIFT_UP_ACCEL_MM_S2     (1000.0f / 0.150f)  /* 四腿同步顶升的加速度上限（mm/s²），分母为加速时间参数（s） */
#define LIFT_ACCEL_RAMP_MS        50u        /* S 曲线加速度从零升至峰值的过渡时间（ms），调大使变化更平缓 */
#define LIFT_SPEED_I_LIMIT_MA   6000.0f      /* 每台 M3508 速度环积分项的电流上限（mA） */

/* 四腿同程升降。最高与最低的差值决定公共轨迹倍率，各腿相对均值纠偏。 */
#define LIFT_SYNC_SLOW_MM          2.0f      /* 四腿最大高度差超过此值（mm）时，开始降低公共轨迹速度 */
#define LIFT_SYNC_HALF_MM          8.0f      /* 四腿最大高度差达到此值（mm）时，目标倍率降至 0.5，须大于减速门限 */
#define LIFT_SYNC_SLOW_RATE       10.0f      /* 同步降速时轨迹倍率每秒最大降幅（1/s） */
#define LIFT_SYNC_RECOVER_RATE     2.0f      /* 常规同步时轨迹倍率每秒最大恢复量（1/s） */
#define LIFT_SYNC_UP_RECOVER_RATE  5.0f      /* 四腿同步顶升时轨迹倍率每秒最大恢复量（1/s） */
#define LIFT_SYNC_BAND_MM          0.3f      /* 单腿相对四腿平均高度的允许偏差（mm），仅对超出部分做位置纠偏 */
#define LIFT_SYNC_KP              14.0f      /* 同步位置增益（1/s），每超出 1 mm 产生的速度修正量（mm/s） */
#define LIFT_SYNC_KV               0.6f      /* 同步速度增益（无量纲），按单腿与平均速度之差抑制追赶过冲 */
#define LIFT_SYNC_MAX_MM_S       150.0f      /* 同步时单腿速度修正量的绝对值上限（mm/s） */
#define LIFT_SYNC_BRAKE_S          0.035f    /* 出现较大高度差后，按实测速度为制动预留的响应时间（s） */
#define LIFT_UP_BRAKE_MIN_S        0.015f    /* 顶升高度差刚超过减速门限时的最小制动预留时间（s） */
#define LIFT_UP_BRAKE_FULL_MM      4.0f      /* 顶升时峰值高度差达到此值（mm）后使用完整制动预留时间 */
#define LIFT_SYNC_RX_TIMEOUT_S     0.005f    /* 任一升降反馈中断达到此时长（s）时暂停同步纠偏，同步轨迹目标倍率降至 0.5 */

/* 重力前馈只在静止承重时估算，按每台电机的新反馈帧计数。 */
#define LIFT_GRAVITY_SAMPLES       250u      /* 每台电机估算重力补偿所需的连续静止反馈帧数（帧） */
#define LIFT_GRAVITY_MAX_MA     6000.0f      /* 单台升降电机重力补偿电流上限（mA） */
#define LIFT_GRAVITY_STILL_RPM     8.0f      /* 判定静止时转子实测和目标转速的绝对值上限（rpm） */
#define LIFT_GRAVITY_STILL_MM      0.10f     /* 估算重力补偿时允许的最大位置误差（mm） */

/* 下位保持与同步下降末段的纠偏限速。 */
#define LIFT_DOWN_HOLD_BAND_MM     0.05f     /* 下位保持时的位置死区（mm），偏差在范围内时目标速度为零 */
#define LIFT_DOWN_HOLD_RATE_PER_S 18.0f      /* 下位纠偏增益（1/s），每超出死区 1 mm 对应的限速增量（mm/s） */

#endif /* __CHASSIS_CONFIG_H */
