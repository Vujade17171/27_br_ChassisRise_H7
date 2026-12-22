#include "pid.h"
#define PID_MAX_ERR_SUM 10000.0f
#define PID_MAX_OUTPUT 10000.0f

void PID_init(pid_type *pid,float Kp,float Ki,float Kd)
{
	pid->Kp = Kp;
	pid->Ki = Ki;
	pid->Kd = Kd;
	
	pid->last_val   = 0.00;
	pid->actual_val = 0.00;
	pid->target_val = 0.00;
	pid->total_val  = 0.00;
	
	pid->err      = 0.00;
	pid->err_last = 0.00;
	pid->err_sum  = 0.00;

	pid->pidoutput = 0.00;
	
}

float PID_realize(pid_type  * pid,float actual_val)
{
	pid->actual_val           = actual_val;
	pid->err                  = pid->target_val - pid->actual_val;
	pid->err_sum              += pid->err;
	pid->err_last             = pid->err;
	
	if(pid->err_sum >= PID_MAX_ERR_SUM)
	{
		pid->err_sum = PID_MAX_ERR_SUM;
	}
	if(pid->err_sum <= -PID_MAX_ERR_SUM)
	{
		pid->err_sum = -PID_MAX_ERR_SUM;
	}

	pid->pidoutput = (pid->Kp*pid->err) + (pid->Ki*pid->err_sum) + (pid->Kd*(pid->err - pid->err_last));
	
	if(pid->pidoutput>PID_MAX_OUTPUT){
	  pid->pidoutput=PID_MAX_OUTPUT;
	}
	else if(pid->pidoutput<-PID_MAX_OUTPUT){
	  pid->pidoutput=-PID_MAX_OUTPUT;
	}
	return pid->pidoutput;
}

float PI_realize_limited(pid_type *pid, float actual_val, float i_limit)
{
    return PI_realize_limited_ff(pid, actual_val, i_limit, 0.0f);
}

float PI_realize_limited_ff(pid_type *pid, float actual_val, float i_limit, float feedforward)
{
    float base;
    pid->actual_val = actual_val;
    pid->err = pid->target_val - actual_val;
    pid->err_last = pid->err;
    base = feedforward + pid->Kp * pid->err;

    if (pid->Ki > 0.0f && i_limit > 0.0f) {
        float sum_limit = i_limit / pid->Ki;
        float next_sum = pid->err_sum + pid->err;
        float trial = base + pid->Ki * next_sum;

        /* 只积到总输出的剩余裕量。已经饱和时禁止继续同向累积，
         * 保留原有积分，允许使输出退出饱和的反向积分。 */
        if (trial > PID_MAX_OUTPUT && pid->err > 0.0f) {
            float upper = (PID_MAX_OUTPUT - base) / pid->Ki;
            next_sum = (upper > pid->err_sum) ? upper : pid->err_sum;
        } else if (trial < -PID_MAX_OUTPUT && pid->err < 0.0f) {
            float lower = (-PID_MAX_OUTPUT - base) / pid->Ki;
            next_sum = (lower < pid->err_sum) ? lower : pid->err_sum;
        }

        if (next_sum > sum_limit) { next_sum = sum_limit; }
        if (next_sum < -sum_limit) { next_sum = -sum_limit; }
        pid->err_sum = next_sum;
    } else {
        pid->err_sum = 0.0f;
    }

    pid->pidoutput = base + pid->Ki * pid->err_sum;
    if (pid->pidoutput > PID_MAX_OUTPUT) { pid->pidoutput = PID_MAX_OUTPUT; }
    if (pid->pidoutput < -PID_MAX_OUTPUT) { pid->pidoutput = -PID_MAX_OUTPUT; }
    return pid->pidoutput;
}


