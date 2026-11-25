#include "remote.h"
#include "pid.h"
#include "main.h"
#include "tim.h"

const float Gyro_G = 0.03051756f*2;	  	// 陀螺仪比例系数（±2000deg/s），1/(65536/4000)=0.03051756*2（deg/s 每LSB）
const float Gyro_Gr = 0.0005326f*2;     // 陀螺仪角速度由度/秒转换为弧度/秒：2*0.03051756*0.0174533 = 0.0005326*2

const float roll_pitch_ratio = 0.04f;
const float yaw_ratio =  0.0015f;

void remoteInit(void)
{
	// 内环：角速度PID（单位：deg/s）
	
	pidGyrox.kp = received_pid_data[0];
	pidGyroy.kp = 0.0f;
	pidGyroz.kp = 0.0f;
	
	pidGyrox.ki = received_pid_data[1];
	pidGyroy.ki = 0.0f;
	pidGyroz.ki = 0.0f;
	
	pidGyrox.kd = received_pid_data[2];
	pidGyroy.kd = 0.0f;
	pidGyroz.kd = 0.0f;
	
	// 外环：角度PID（单位：deg）
	
	pidPitch.kp = received_pid_data[3];
	pidRoll.kp  = 0.0f;
	pidYaw.kp   = 0.0f;	
	
	pidPitch.ki = received_pid_data[4];
	pidRoll.ki  = 0.0f;
	pidYaw.ki   = 0.0f;	
	
	pidPitch.kd = received_pid_data[5];
	pidRoll.kd  = 0.0f;
	pidYaw.kd   = 0.0f;	
}

void remoteMath(void)
{
	// 遥控数据解算（将通道脉宽转换为期望角度，单位：deg）
	// 也可根据实际遥控量程进行比例与零点校准
	pidPitch.desired = (received_data[2] - 2012)/12.0f;
  pidRoll.desired  = (received_data[1] - 2012)/12.0f;
	
	// 读取传感器测量值（角速度：deg/s，角度：deg）
	pidGyrox.measured = gyrox * Gyro_G;	// X轴角速度
	pidGyroy.measured = gyroy * Gyro_G;	// Y轴角速度
	pidGyroz.measured = gyroz * Gyro_G;	// Z轴角速度

	pidPitch.measured = pitch;	// 俯仰角
	pidRoll.measured = roll;		// 横滚角
	pidYaw.measured = yaw;			// 航向角
	
	// 外环PID：角度 -> 输出期望角速度
	PID_calc(&pidRoll,pidRoll.desired,pidRoll.measured);
	pidGyrox.desired = pidRoll.out;		// Roll外环输出 -> X轴角速度期望
	PID_calc(&pidGyrox,pidGyrox.desired,pidGyrox.measured);

	PID_calc(&pidPitch,pidPitch.desired,pidPitch.measured);
	pidGyrox.desired = pidPitch.out;	// 注意：此处原逻辑复用X轴变量，按现有代码保持不改动
	PID_calc(&pidGyroy,pidGyroy.desired,pidGyroy.measured);

	PID_calc(&pidYaw,pidYaw.desired,pidYaw.measured);
	pidGyrox.desired = pidYaw.out;		// 注意：此处原逻辑复用X轴变量，按现有代码保持不改动
	PID_calc(&pidGyroz,pidGyroz.desired,pidGyroz.measured);

}
int16_t motor[4];
#define motor1 motor[0]
#define motor2 motor[1]
#define motor3 motor[2]
#define motor4 motor[3]

void motorControl()
{
	int16_t throttle;
	if(received_data[0]<950)		// 油门过低：关闭电机输出（解锁前安全保护）											
	{
		motor1 = motor2 = motor3 = motor4=0;
	}
	else
	{
	throttle = (received_data[0] - 1000)/4;

	// 电机混控（四轴X布局示例，需根据实际电机方向校正）
	  // 方案2（当前启用）
		motor3 = throttle + pidRoll.out - pidPitch.out + pidYaw.out;
		motor2 = throttle - pidRoll.out - pidPitch.out - pidYaw.out;
		motor1 = throttle - pidRoll.out + pidPitch.out + pidYaw.out;
		motor4 = throttle + pidRoll.out + pidPitch.out - pidYaw.out;
	}
	// PWM输出
  __HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,pid_ABS(motor1));	
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,pid_ABS(motor2));
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,pid_ABS(motor3));
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,pid_ABS(motor4));
	
	
	// 限幅（可选：也可直接写CCR）
//  TIM2->CCR1 = pid_Data_Limit(motor1,0,1000);
//	TIM2->CCR2 = pid_Data_Limit(motor2,0,1000);
//	TIM2->CCR3 = pid_Data_Limit(motor3,0,1000);
//	TIM2->CCR4 = pid_Data_Limit(motor4,0,1000);
	
}
