#ifndef __CHASSIS_CONFIG_H
#define __CHASSIS_CONFIG_H


#define RC_BUF_SIZE   64u              //接收缓冲区大小（已不用：DMA 缓冲归 rc_receiver.c）

#define APP_RC_LOST_TIMEOUT_MS   500u  //遥控失联判定(ms)：超过这么久 frames 没增长就清零目标

#define BRAKE_CURRENT          5.0f       //刹车电流，单位 A

//底盘数据

#define WheelBase             0.47942f     //底盘轮距，单位 m
#define TrackWidth            0.415f     //底盘轴距，单位 m
#define CHASSIS_R            (WheelBase + TrackWidth) / 2.0f    //底盘半径，单位 m
#define WHEEL_D              0.154f      //轮子直径，单位 m
#define PI                   3.141592f //圆周率
#define GEAR_RATIO           1.0f     //减速比

/* M3508 升降，位移以各电机首次反馈为零点。速度和加速度均为正值。 */
#define LIFT_GEAR_DIAMETER_MM     52.0f  /* 齿轮直径 */
#define LIFT_UP_MM               310.0f  /* 升降上限 */
#define LIFT_DOWN_MM              10.0f  /* 升降下限 */
#define LIFT_RESET_MM             30.0f  /* 升降复位位置 */
/* 达到限速的 S 曲线时长 = 行程 / 限速 + 限速 / 限加速度 + 过渡时间。
 * 四腿同程上升 10 → 310 mm 为 300 + 150 + 50 = 500 ms（未同步降速）。
 * 下降和分组动作维持原加速度，300 mm 为 550 ms。 */
#define LIFT_MAX_SPEED_MM_S     1000.0f  /* 最大速度，单位 mm/s */
#define LIFT_MAX_ACCEL_MM_S2    5000.0f  /* 常规加速度上限，单位 mm/s² */
#define LIFT_UP_ACCEL_MM_S2     (1000.0f / 0.150f)
#define LIFT_ACCEL_RAMP_MS        50u   /* 加速度从零到满值的时间 */
#define LIFT_SPEED_I_LIMIT_MA   6000.0f /* 四个 M3508 速度环的积分电流上限 */
/* 四腿同程升降。最高与最低的差值决定公共轨迹倍率，各腿相对均值纠偏。 */
#define LIFT_SYNC_SLOW_MM          2.0f
#define LIFT_SYNC_HALF_MM          8.0f
#define LIFT_SYNC_SLOW_RATE       10.0f  /* 倍率每秒最大降幅 */
#define LIFT_SYNC_RECOVER_RATE     2.0f  /* 缩小落差后缓慢恢复 */
#define LIFT_SYNC_UP_RECOVER_RATE  5.0f  /* 上升时加快恢复，仍受加速度限制 */
#define LIFT_SYNC_BAND_MM          0.3f  /* 相对均值的容差 */
#define LIFT_SYNC_KP              14.0f  /* 每毫米偏差修正的速度，mm/s */
#define LIFT_SYNC_KV               0.6f  /* 相对速度反馈，减小追赶过冲 */
#define LIFT_SYNC_MAX_MM_S       150.0f
#define LIFT_SYNC_BRAKE_S          0.035f /* 追赶后按实测速度预留的制动响应时间 */
#define LIFT_UP_BRAKE_MIN_S        0.015f /* 上升仅有小偏差时的制动预留 */
#define LIFT_UP_BRAKE_FULL_MM      4.0f   /* 最大落差达到此值使用完整制动预留 */
#define LIFT_SYNC_RX_TIMEOUT_S     0.005f
/* 重力前馈只在静止承重时估算，按每台电机的新反馈帧计数。 */
#define LIFT_GRAVITY_SAMPLES       250u
#define LIFT_GRAVITY_MAX_MA     6000.0f
#define LIFT_GRAVITY_STILL_RPM     8.0f /* 转子转速 */
#define LIFT_GRAVITY_STILL_MM      0.10f
/* 仅下位静止保持。容差外每偏离 1 mm，最多给 18 mm/s 的纠偏速度。 */
#define LIFT_DOWN_HOLD_BAND_MM     0.05f
#define LIFT_DOWN_HOLD_RATE_PER_S 18.0f

#endif /* __CHASSIS_CONFIG_H */
