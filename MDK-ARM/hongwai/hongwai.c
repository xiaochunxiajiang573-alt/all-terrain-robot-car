#include "stm32f4xx.h"
#include "main.h"
#include "motor.h"
#include "Servo.h"

uint8_t sensor_flag = 1;
uint16_t flag_count=0;

void flag_Stop()
{
	if(sensor_flag==0)
	{
		Motor_Stop();
		Servo_SetAngle1(30);
		
	
	}
	flag_count++;
	
	if(flag_count==3)
	{
		Motor_Slow_Go();
	}
}