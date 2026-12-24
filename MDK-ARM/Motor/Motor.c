#include "stm32f4xx.h"
#include "main.h"
#include "tim.h"

extern uint8_t rx_buffer[500];
#define RX_BUFFER_SIZE  500

// 电机停止
void Motor_Stop(void)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET);
	
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0); 
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0); 	
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0); 
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
}

// 右电机
void right_motor1(int16_t speed)
{
    if(speed>0)
    {       
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,speed);
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,0);        
    }
    else if(speed<0)   
    {
		uint16_t ads_speed=-speed;
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,0);
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,ads_speed);
    }
	else 
	{
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,0);
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,0);
	}
		
}

void left_motor1(int16_t speed)
{
    if(speed>0)
    {
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_1,speed);
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_2,0);
    }
    else if(speed<0)
    {
		uint16_t ads_speed=-speed;
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_1,0);
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_2,ads_speed);
    }
	else 
	{
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_1,0);
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_2,0);
		
	}
}

void right_motor2(int16_t speed)
{
    if(speed>0)
    {
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_3,speed);
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_4,0);
    }
    else if(speed<0)
    {
		uint16_t ads_speed=-speed;
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_3,0);
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_4,ads_speed);
    }
	else
	{
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_3,0);
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_4,0);
		
	}
}

void left_motor2(int16_t speed)
{
    if(speed>0) 
    {
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,speed);
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4,0);
    }
    else if(speed<0)
    {
		uint16_t ads_speed=-speed;
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,0);
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4,ads_speed);
    }
	else
	{
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,0);
        __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4,0);
	}
}

void Motor_Go(void)
{
	right_motor1(28);
	right_motor2(28);
	left_motor1(28);
	left_motor2(28);
	
	
}



void Motor_Left(void)
{
	right_motor1(75);
	right_motor2(75);
	left_motor1(-35);
	left_motor2(-35);
}

void Motor_Slow_Left(void)
{
	right_motor1(45);
	right_motor2(45);
	left_motor1(-30);
	left_motor2(-30);
}

void Motor_Right(void)
{
	
	right_motor1(-42);
	right_motor2(-42);
	left_motor1(85);
	left_motor2(85);
	
}

void Motor_Slow_Right(void)
{
	right_motor1(-30);
	right_motor2(-30);
	left_motor1(45);
	left_motor2(45);
}

void Motor_Stop1(void)
{
	right_motor1(0);
	right_motor2(0);
	left_motor1(0);
	left_motor2(0);
	
}

void Motor_Turn(void)
{
	left_motor1(60);
	right_motor1(-40);
	left_motor2(60);
	right_motor2(-40);
	
}

void Motor_Slow_Go(void)
{
	right_motor1(24);
	right_motor2(24);
	left_motor1(24);
	left_motor2(24);
	
}

void Motor_Back(void)
{
	
	right_motor1(-24);
	right_motor2(-24);
	left_motor1(-24);
	left_motor2(-24);
	
}

void Motor_Back1(void)
{
	
	right_motor1(-75);
	right_motor2(-75);
	left_motor1(16);
	left_motor2(16);
	
}

void Motor_Left1(void)
{
	
	right_motor1(-40);
	left_motor1(75);
	left_motor2(35);
	right_motor2(-55);
	
}

void turn_left_90(void)
{
	right_motor1(-25);
	right_motor2(-30);
	left_motor1(55);
	left_motor2(35);
	
}

void Motor_turn_go(void)
{
	right_motor1(22);
	right_motor2(22);
	left_motor1(20);
	left_motor2(20);
}



