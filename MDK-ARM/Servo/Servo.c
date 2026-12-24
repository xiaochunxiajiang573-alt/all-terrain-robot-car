#include "stm32f4xx.h"
#include "main.h"
#include "tim.h"
#include "adc.h"
#include "dma.h"
#include "Motor.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "stdlib.h"


uint16_t Angle1,Angle2,Angle3;
uint8_t catch_OK=0;
uint8_t put_OK=0;



/**
  * @brief  设置舵机1角度（0~180°）
  * @param  Set_Angle1: 目标角度，范围 0~180
  */
void Servo_SetAngle1(uint32_t Set_Angle1)
{
    if (Set_Angle1 > 180) Set_Angle1 = 180;   // 限幅
    // 线性映射 0~180° -> 500~2500 us
    uint32_t pulse = (Set_Angle1 * 2000 / 180) + 500;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}

/**
  * @brief  设置舵机2角度（0~180°）
  * @param  Set_Angle2: 目标角度，范围 0~180
  */
void Servo_SetAngle2(uint32_t Set_Angle2)
{
    if (Set_Angle2 > 270) Set_Angle2 = 270;
    uint32_t pulse = (Set_Angle2 * 2000 / 270) + 500;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pulse);
}

/**
  * @brief  设置舵机3角度（0~180°）
  * @param  Set_Angle3: 目标角度，范围 0~180
  */
void Servo_SetAngle3(uint32_t Set_Angle3)
{
    if (Set_Angle3 > 270) Set_Angle3 = 270;
    uint32_t pulse = (Set_Angle3 * 2000 / 270) + 500;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pulse);
}

void Servo_Init()
{
     HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
     HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
     HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
//    Servo_SetAngle1(20);
//    Servo_SetAngle2(90);
//    Servo_SetAngle3(90);
}

void Servo_turn_catch(void)
{
	
  Servo_SetAngle3(34);
  HAL_Delay(2000);
 
 Servo_SetAngle2(120);
 HAL_Delay(2000);
  
 Servo_SetAngle1(150);
	
}

void Servo_turn_catch1(void)
{
	Servo_SetAngle3(33);
 
    Servo_SetAngle2(200);
 
    Servo_SetAngle1(150);
}

void Servo_Back(void)
{
	
	Servo_SetAngle1(65); 
	Servo_SetAngle2(200);
	Servo_SetAngle3(150);
	
}

void Servo_Back1(void)
{
	Servo_SetAngle1(40);
	Servo_SetAngle2(110);
	Servo_SetAngle3(0);
	
}

void Servo_put(void)
{
	Servo_SetAngle3(42);
	Servo_SetAngle2(155);
	Servo_SetAngle1(30);
	
}
