#include "chassis_task.h"
#include "main.h"        /* SystemCoreClock（测周期用）        */
#include "osal_time.h"
#include "osal_task.h"   /* OSAL_Task_DelayUntil：严格周期节拍 */
#include "chassis_rise.h"
#include "chassis_alg.h"
#include "remote.h"
#include "light_signal.h"

#define CHASSIS_TASK_PERIOD_MS   1u     /* 控制周期：严格 1 ms */

#define FORWARD_SPEED  0.30f

uint8_t ch1=3;
uint8_t ch2=3;
uint8_t ch3=3;
uint8_t ch4=3;
/* ---------------------------------------------------------------------------
 * 台阶任务状态机
 *
 * 原来用 forward_up_sign / forward_down_sign / backward_up_sign / backward_down_sign
 * 四个独立标志位表示任务阶段，判断要写成
 *     if (a==1 && b==0 && c==0 && d==0)
 * 既有"四个里两个同时为 1"这种非法组合的可能，读到一半被改还会出现撕裂的中间态。
 * 改成一个枚举：任何时刻只可能是下面五个状态之一，判断也就变成一次比较。
 * ------------------------------------------------------------------------- */
typedef enum
{
    CHASSIS_TASK_IDLE     = 0u,   /* 空闲：没有台阶任务在跑          */
    CHASSIS_TASK_FWD_UP   = 1u,   /* 向前上台阶                      */
    CHASSIS_TASK_FWD_DOWN = 2u,   /* 向前下台阶（预留，暂未实现）    */
    CHASSIS_TASK_BWD_UP   = 3u,   /* 向后上台阶                      */
    CHASSIS_TASK_BWD_DOWN = 4u    /* 向后下台阶（预留，暂未实现）    */
} chassis_task_state_t;

/* 底盘控制权：1 = 台阶状态机接管底盘，0 = 交回主流程（遥控/跑点） */
typedef enum
{
    CHASSIS_AUTH_MAIN = 0u, /* 主流程接管!*/
    CHASSIS_AUTH_STEP = 1u  /* 台阶状态机接管底盘*/
} chassis_auth_t;

chassis_task_state_t chassis_step_state = CHASSIS_TASK_IDLE;   /* 当前台阶任务状态 */
chassis_auth_t       chassis_auth       = CHASSIS_AUTH_MAIN;   /* 底盘控制权归属   */

ChassisVelocity chassis_velocity = {0.0f, 0.0f, 0.0f}; //x向前，y向左，yaw逆时针

RemoteControlData_t rc;                   

/* 上一拍 → 这一拍的实际周期（由 DWT 周期计数器测，分辨率 1/CPU主频 ≈ 3.6 ns @275MHz）。
 * 放在文件作用域，方便调试器 Watch，或直接塞进 VOFA 看节拍稳不稳：
 *   float v[2] = { g_chassis_dt_s, (float)g_chassis_dt_us };
 * 正常应稳定在 1.000 ms；偶尔 2 ms 说明漏拍，长期偏大说明任务超时。 */
volatile float    g_chassis_dt_s  = 0.0f;   /* 周期，单位 秒   */

static void chassis_speedset(float x,float y,float yaw){
        chassis_velocity.x = x;
        chassis_velocity.y = y;
        chassis_velocity.yaw = yaw;
}

/* 台阶状态机里的每一层都是"死等"式循环：里面没有任何阻塞调用，
 * 如果不主动让出 CPU，空闲任务永远跑不到（vTaskDelay 一次都不调），
 * 轻则看门狗/低优先级任务饿死，重则调度器表现异常。
 * 所以下面每个 while 循环体末尾都补一次 1 ms 延时。 */
#define STEP_LOOP_DELAY()   OSAL_Time_DelayMs(1u)

void chassis_task(void *argument)
{
    uint32_t period_tick = 0u;      /* OSAL_Task_DelayUntil 的周期锚点 */
    uint32_t dt_last_cnt = 0u;      /* DWT 计数缓存（OSAL_Time_Dt 用）  */

    chassis_rise_init();
    Light_Signal_Init();
    (void)RemoteControl_Init();

    /* 周期测量的计时基准：DWT 按 CPU 主频计数。
     * 用 SystemCoreClock 推导，以后改主频这里不用跟着改。 */
    (void)OSAL_Time_Init((uint32_t)(SystemCoreClock / 1000000u));
    OSAL_Time_ResetDt(&dt_last_cnt);    /* 预置计数，避免第一拍算出巨大的 dt */

    for (;;)
    {
        /* 放在循环最前面：量的是"上一拍进入循环 → 这一拍进入循环"，
         * 正好是任务周期（含 1 ms 睡眠 + 本轮执行时间）。 */
        g_chassis_dt_s  = OSAL_Time_Dt(&dt_last_cnt);



        if (RemoteControl_IsOnline(REMOTE_CONTROL_TIMEOUT_MS) &&   /* 300 ms 内有帧 */
            RemoteControl_GetSnapshot(&rc) &&
            rc.power_on && rc.left_gear==1 )
        {
            chassis_velocity.x = (float)rc.left_y / 100.0f * 2.0f;   //左摇杆Y轴控制前进后退
            chassis_velocity.y = (float)-rc.left_x / 100.0f * 2.0f;   //左摇杆X轴控制左右平移
            chassis_velocity.yaw = (float)-rc.right_x / 100.0f * 3.14f; //右摇杆X轴控制旋转
            if(rc.right_gear==1){
                chassis_down_all();
            }
            else if(rc.right_gear==2){
                chassis_up_all();
            }
        }
        // Light_Signal_Update();
        // ch1=Light_Signal_Get(LIGHT_SIGNAL_CH1);
        // ch2=Light_Signal_Get(LIGHT_SIGNAL_CH2);
        // ch3=Light_Signal_Get(LIGHT_SIGNAL_CH3);
        // ch4=Light_Signal_Get(LIGHT_SIGNAL_CH4);
        //调试距离使用
//        if(rc.right_gear==1){
//            guide_forward();
//        }
//        else if(rc.right_gear==2){
//            guide_backward();
//        }

        //上台阶任务
        //向前上：状态机处于 CHASSIS_TASK_FWD_UP 时整段流程都由这里接管

//        if(chassis_step_state == CHASSIS_TASK_FWD_UP)
//        {   
//            chassis_auth = CHASSIS_AUTH_STEP;
//            while(1){
//                chassis_up_all();
//                chassis_pid();
//                guide_pid();
//                STEP_LOOP_DELAY();          /* 让出 CPU */
//                if(chassis_motor[0].RxData.Total_Output_Angle_Deg < -600.0f){
//                    break;
//                }
//            }
//            while(1){
//                guide_forward();
//                guide_pid();
//                chassis_pid();
//                Light_Signal_Update();
//                chassis_speedset(FORWARD_SPEED,0.0f,0.0f);
//                chassis_speedsend(chassis_velocity);
//                while(Light_Signal_Get(LIGHT_SIGNAL_CH1)==0 && guide_motor[0].RxData.Total_Output_Angle_Deg <-170.0f){//待调
//                    chassis_down_3_4();
//                    guide_pid();
//                    chassis_pid();
//                    chassis_speedset(0.2f,0.0f,0.0f);
//                    chassis_speedsend(chassis_velocity);
//                    Light_Signal_Update();
//                    STEP_LOOP_DELAY();      /* 让出 CPU */
//                    while(Light_Signal_Get(LIGHT_SIGNAL_CH2)==0){
//                        guide_backward();
//                        guide_pid();
//                        chassis_speedset(FORWARD_SPEED,0.0f,0.0f);
//                        chassis_pid();
//                        chassis_speedsend(chassis_velocity);
//                        Light_Signal_Update();
//                        STEP_LOOP_DELAY();  /* 让出 CPU */
//                        while(Light_Signal_Get(LIGHT_SIGNAL_CH3)==0){
//                            chassis_down_1_2();
//                            chassis_speedset(0.2f,0.0f,0.0f);
//                            guide_pid();
//                            chassis_pid();
//                            chassis_speedsend(chassis_velocity);
//                            Light_Signal_Update();
//                            STEP_LOOP_DELAY();  /* 让出 CPU */
//                            while (Light_Signal_Get(LIGHT_SIGNAL_CH4)==0)
//                            {
//                                guide_reset();
//                                guide_pid();
//                                chassis_pid();
//                                chassis_speedset(0.0f,0.0f,0.0f);
//                                chassis_speedsend(chassis_velocity);
//                                STEP_LOOP_DELAY();  /* 让出 CPU */
//                                chassis_step_state = CHASSIS_TASK_IDLE;   /* 向前上完成 */
//                                break;
//                            }
//                            if(chassis_step_state == CHASSIS_TASK_IDLE){
//                                chassis_speedsend(chassis_velocity);
//                                break;
//                            }
//                        }
//                        if(chassis_step_state == CHASSIS_TASK_IDLE){
//                            chassis_speedsend(chassis_velocity);
//                            break;
//                        }
//                    }
//                    if(chassis_step_state == CHASSIS_TASK_IDLE){
//                        chassis_speedsend(chassis_velocity);
//                        break;
//                    }
//                }
//                if(chassis_step_state == CHASSIS_TASK_IDLE){
//                    chassis_speedsend(chassis_velocity);
//                    break;
//                }
//                STEP_LOOP_DELAY();          /* 让出 CPU：CH1 已满足时这层也会空转 */
//            }    
//            chassis_auth = CHASSIS_AUTH_MAIN;
//        }
//        
//        //向后上


//        if(chassis_step_state == CHASSIS_TASK_BWD_UP)
//        {
//            chassis_auth = CHASSIS_AUTH_STEP;
//            while(1){
//                chassis_up_all();
//                chassis_pid();
//                guide_pid();
//                STEP_LOOP_DELAY();          /* 让出 CPU */
//                if(chassis_motor[0].RxData.Total_Output_Angle_Deg < -600.0f){
//                    break;
//                }
//            }
//            while(1){
//                guide_backward();
//                guide_pid();
//                chassis_pid();
//                Light_Signal_Update();
//                chassis_speedset(-FORWARD_SPEED,0.0f,0.0f);
//                chassis_speedsend(chassis_velocity);
//                while(Light_Signal_Get(LIGHT_SIGNAL_CH4)==0 && guide_motor[0].RxData.Total_Output_Angle_Deg > 170.0f){//待调
//                    chassis_down_1_2();
//                    guide_pid();
//                    chassis_pid();
//                    chassis_speedset(-0.2f,0.0f,0.0f);
//                    chassis_speedsend(chassis_velocity);
//                    Light_Signal_Update();
//                    STEP_LOOP_DELAY();      /* 让出 CPU */
//                    while(Light_Signal_Get(LIGHT_SIGNAL_CH3)==0){
//                        guide_forward();
//                        guide_pid();
//                        chassis_speedset(-FORWARD_SPEED,0.0f,0.0f);
//                        chassis_pid();
//                        chassis_speedsend(chassis_velocity);
//                        Light_Signal_Update();
//                        STEP_LOOP_DELAY();  /* 让出 CPU */
//                        while(Light_Signal_Get(LIGHT_SIGNAL_CH2)==0){
//                            chassis_down_3_4();
//                            chassis_speedset(-0.2f,0.0f,0.0f);
//                            guide_pid();
//                            chassis_pid();
//                            chassis_speedsend(chassis_velocity);
//                            Light_Signal_Update();
//                            STEP_LOOP_DELAY();  /* 让出 CPU */
//                            while (Light_Signal_Get(LIGHT_SIGNAL_CH1)==0)
//                            {
//                                guide_reset();
//                                guide_pid();
//                                chassis_pid();
//                                chassis_speedset(0.0f,0.0f,0.0f);
//                                chassis_speedsend(chassis_velocity);
//                                STEP_LOOP_DELAY();  /* 让出 CPU */
//                                chassis_step_state = CHASSIS_TASK_IDLE;   /* 向后上完成 */
//                                break;
//                            }
//                            if(chassis_step_state == CHASSIS_TASK_IDLE){
//                                chassis_speedsend(chassis_velocity);
//                                break;
//                            }
//                        }
//                        if(chassis_step_state == CHASSIS_TASK_IDLE){
//                            chassis_speedsend(chassis_velocity);
//                            break;
//                        }
//                    }
//                    if(chassis_step_state == CHASSIS_TASK_IDLE){
//                        chassis_speedsend(chassis_velocity);
//                        break;
//                    }
//                }
//                if(chassis_step_state == CHASSIS_TASK_IDLE){
//                    chassis_speedsend(chassis_velocity);
//                    break;
//                }
//                STEP_LOOP_DELAY();          /* 让出 CPU：CH1 已满足时这层也会空转 */
//            }            
//            chassis_auth = CHASSIS_AUTH_MAIN;
//        }

//        //向前下
//        // if(rc.left_gear==2 && rc.right_gear==1){
//        //     chassis_step_state = CHASSIS_TASK_FWD_DOWN;
//        // }
//        // else if(rc.left_gear==2 && rc.right_gear==2){
//        if(rc.left_gear==2 && rc.right_gear==1){
//            chassis_step_state = CHASSIS_TASK_FWD_DOWN;
//        }
//        else if(rc.left_gear==2 && rc.right_gear==2){       
//        if(chassis_step_state == CHASSIS_TASK_FWD_DOWN){
//            chassis_auth = CHASSIS_AUTH_STEP;
//            while(1){
//                chassis_down_all();
//                guide_forwar_down();
//                chassis_speedset(FORWARD_SPEED,0.0f,0.0f);
//                chassis_speedsend(chassis_velocity);
//                chassis_pid();
//                guide_pid();
//                Light_Signal_Update();
//                STEP_LOOP_DELAY();          /* 让出 CPU */
//                while(Light_Signal_Get(LIGHT_SIGNAL_CH2)==1){
//                    chassis_up_3_4();
//                    chassis_speedsend(chassis_velocity);
//                    chassis_pid();
//                    guide_pid();
//                    Light_Signal_Update();
//                    STEP_LOOP_DELAY();          /* 让出 CPU */
//                    while(Light_Signal_Get(LIGHT_SIGNAL_CH3)==1){
//                        guide_backward();
//                        chassis_speedsend(chassis_velocity);
//                        chassis_pid();
//                        guide_pid(); 
//                        STEP_LOOP_DELAY();          /* 让出 CPU */
//                        Light_Signal_Update();
//                        while(Light_Signal_Get(LIGHT_SIGNAL_CH4)==1){
//                            chassis_up_1_2();
//                            chassis_speedsend(chassis_velocity);
//                            chassis_pid();
//                            guide_pid(); 
//                            STEP_LOOP_DELAY();          /* 让出 CPU */
//                            while(chassis_motor[0].RxData.Total_Output_Angle_Deg < -700.0f){
//                                guide_reset();
//                                chassis_speedsend(chassis_velocity);
//                                chassis_pid();
//                                guide_pid(); 
//                                STEP_LOOP_DELAY();
//                                if(guide_motor[0].RxData.Total_Output_Angle_Deg < 10.0f){
//                                    chassis_step_state = CHASSIS_TASK_IDLE;
//                                    chassis_speedsend(chassis_velocity);
//                                    break;
//                                }
//                            }
//                            if(chassis_step_state == CHASSIS_TASK_IDLE){
//                                chassis_speedsend(chassis_velocity);
//                                break;
//                            }
//                        }
//                        if(chassis_step_state == CHASSIS_TASK_IDLE){
//                            chassis_speedsend(chassis_velocity);
//                            break;
//                        }
//                    }
//                    if(chassis_step_state == CHASSIS_TASK_IDLE){
//                        chassis_speedsend(chassis_velocity);
//                        break;
//                    }
//                }
//                if(chassis_step_state == CHASSIS_TASK_IDLE){
//                    chassis_speedsend(chassis_velocity);
//                    break;
//                }
//            }
//            chassis_auth = CHASSIS_AUTH_MAIN;
//        }
//        }            
//        chassis_reset_all();
        chassis_speedsend(chassis_velocity);//合并后注释
        guide_pid();
        chassis_pid();

        /* 长时间停在台阶状态机里之后，period_tick 会远远落后于当前 tick。
         * 这里先重新对齐一次，否则回到主循环会连续"追赶"几十上百拍、
         * 每拍都不睡，反而把 CPU 占满（等于又卡了一次）。 */
        if ((OSAL_Time_GetTick() - period_tick) > (2u * CHASSIS_TASK_PERIOD_MS))
        {
            period_tick = 0u;       /* 0 = 下一次 DelayUntil 自动取当前 tick */
        }

        /* 严格 1 ms 周期：按【绝对唤醒时刻】睡，不把本轮执行时间累加进去。
         * 原来的 OSAL_Time_DelayMs(1) 是"相对延时"，周期 = 执行时间 + 1 ms，会慢慢漂。
         * 若某轮执行超过 1 ms，会立刻返回并尽快追上节拍（不补睡）。 */
        (void)OSAL_Task_DelayUntil(&period_tick, CHASSIS_TASK_PERIOD_MS);
    }
}
