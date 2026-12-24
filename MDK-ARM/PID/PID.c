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

uint16_t adc_gray[4];
float ch1_avg;
float ch3_avg;
float ch5_avg;
float ch10_avg;
uint16_t right_thresold,left_thresold,middle_thresold;
#define ADC_CHANNEL_NUM     4       // 通道数量
#define ADC_SAMPLE_COUNT    10      // 每个通道采样次数（用于平均滤波）
uint8_t sensor_right,sensor_left,sensor_middle;
volatile uint16_t adc_average[ADC_CHANNEL_NUM];
volatile uint16_t adc_dma_buffer[ADC_CHANNEL_NUM * ADC_SAMPLE_COUNT];
volatile uint8_t adc_data_ready = 0;
uint8_t location_flag;
static uint32_t adc_sum[ADC_CHANNEL_NUM] = {0};
volatile uint8_t is_stopped_globally=0;

void Gray_Process(void)
{
   
    uint16_t R = adc_gray[0];
    uint16_t M = adc_gray[1];
    uint16_t L = adc_gray[2];
	
	printf("R:%d,M:%d,L:%d\r\n",R,M,L);
}

void ADC_DMA_Start(void)
{
    // 清空累计和
    for (int i = 0; i < ADC_CHANNEL_NUM; i++)
    {
        adc_sum[i] = 0;
        adc_average[i] = 0;
    }
    adc_data_ready = 0;

    // 启动 DMA：外设到内存，循环模式，传输 3*10 = 30 个半字
   HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buffer, ADC_CHANNEL_NUM * ADC_SAMPLE_COUNT);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {        
        for (int ch = 0; ch < ADC_CHANNEL_NUM; ch++)
        {
            uint32_t sum = 0;
            for (int i = 0; i < ADC_SAMPLE_COUNT; i++)
            {
                sum += adc_dma_buffer[i * ADC_CHANNEL_NUM + ch];
            }
            adc_average[ch] = (uint16_t)(sum / ADC_SAMPLE_COUNT);
        }
        adc_data_ready = 1;
    }
}

uint16_t ADC_GetAverage(uint8_t channel)
{
    if (channel >= ADC_CHANNEL_NUM) return 0;

    return adc_average[channel];
}

/**
  * @brief  检查是否有新数据
  */
uint8_t ADC_IsDataReady(void)
{
    if (adc_data_ready)
    {
        adc_data_ready = 0;  // 清除标志
        return 1;
    }
    return 0;
}



void get_thresold()
{
        if (ADC_IsDataReady())
        {
             ch1_avg = adc_gray[0];
			 ch3_avg = adc_gray[1];
			 ch5_avg = adc_gray[2];
			 ch10_avg = adc_gray[3];
        }
}


uint16_t last_turn = 0;   // 1:左, 2:中, 3:右
uint32_t start_time = 0; // 丢线计时器
uint16_t if_right=1;
volatile uint8_t is_lose_line=0;

// 0：没遇过弯空白  1：已经遇过第一次弯空白
uint8_t first_white_flag = 0; 





void track(void)
{
	if (ADC_IsDataReady())
        {
            ch1_avg = ADC_GetAverage(0);  // PA1 - ADC_CHANNEL_1
            ch3_avg = ADC_GetAverage(1);  // PA3 - ADC_CHANNEL_3
            ch5_avg = ADC_GetAverage(2);  // PA5 - ADC_CHANNEL_5
           
        }

//    // 全白区域  
//    if(is_stopped_globally == 1) 
//    {
//        Motor_Stop(); // 保持停止状态
//        return;       // 直接跳出函数，不执行下方的任何转向指令
//    }

    // 正常巡线
    if(ch3_avg < ch1_avg && ch3_avg < ch5_avg+200)
    {
        Motor_Go();
        last_turn = 2;
    }
    else if(ch1_avg < ch3_avg && (ch1_avg) < ch5_avg)
    {
        Motor_Left();
        last_turn = 1;
    }
    else if(ch5_avg< ch3_avg && ch5_avg <ch1_avg)
    {
        Motor_Right();
        last_turn = 3;
    }

}

void track2(void)
{
	if (ADC_IsDataReady())
        {
            ch1_avg = ADC_GetAverage(0);  // PA1 - ADC_CHANNEL_1
            ch3_avg = ADC_GetAverage(1);  // PA3 - ADC_CHANNEL_3
            ch5_avg = ADC_GetAverage(2);  // PA5 - ADC_CHANNEL_5
           
        }

//    // 全白区域  
//    if(is_stopped_globally == 1) 
//    {
//        Motor_Stop(); // 保持停止状态
//        return;       // 直接跳出函数，不执行下方的任何转向指令
//    }

    // 正常巡线
    if(ch3_avg<ch1_avg&&ch3_avg<ch5_avg)
    {
        Motor_Slow_Go();
        last_turn = 2;
    }
    else if(ch1_avg < ch3_avg && ch1_avg < ch5_avg)
    {
        Motor_Slow_Left();
        last_turn = 1;
    }
    else if(ch5_avg<ch3_avg && ch5_avg<ch1_avg )
    {
        Motor_Slow_Right();
        last_turn = 3;
    }

}

void Left()
{
	if (ADC_IsDataReady())
        {
            ch1_avg = ADC_GetAverage(0);  // PA1 - ADC_CHANNEL_1
            ch3_avg = ADC_GetAverage(1);  // PA3 - ADC_CHANNEL_3
            ch5_avg = ADC_GetAverage(2);  // PA5 - ADC_CHANNEL_5
           
        }
		turn_left_90();
}




void Left1()
{
	if (ADC_IsDataReady())
        {
            ch1_avg = ADC_GetAverage(0);  // PA1 - ADC_CHANNEL_1
            ch3_avg = ADC_GetAverage(1);  // PA3 - ADC_CHANNEL_3
            ch5_avg = ADC_GetAverage(2);  // PA5 - ADC_CHANNEL_5
           
        }
		Motor_Left1();
}


void matrix()
{
    right_motor1(58);
    right_motor2(58);
    left_motor1(62);
    left_motor2(62);
}




volatile uint8_t  is_in_real_white_zone = 0;
volatile uint8_t pass_90_turn=0;
volatile uint8_t allow_stop_detection = 0; // 默认为0，禁止停车判定

//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
//{
//    if (htim->Instance == TIM2) 
//    {
//        // --- 核心修改：如果还没允许停车判定，直接退出，不运行任何检测逻辑 ---
//        if (allow_stop_detection == 0) return;

//        uint16_t diff_limit = 120; 

//        // --- 步骤 1：利用差值检测 90 度右弯 ---
//        if(!pass_90_turn) 
//        {
//            // 修正：使用整数三目运算代替 fabs，防止浮点数转换警告或溢出
//            uint16_t d35 = (ch3_avg > ch5_avg) ? (ch3_avg - ch5_avg) : (ch5_avg - ch3_avg);
//            if(d35 < diff_limit && ch3_avg < 450 && ch5_avg < 420) 
//            {
//                pass_90_turn = 1; 
//            }
//        }

//        // --- 步骤 2：执行停车判定 ---
//        if(pass_90_turn) 
//        {
//            uint16_t d13 = (ch1_avg > ch3_avg) ? (ch1_avg - ch3_avg) : (ch3_avg - ch1_avg);
//            uint16_t d53 = (ch5_avg > ch3_avg) ? (ch5_avg - ch3_avg) : (ch3_avg - ch5_avg);

//            if(d13 < diff_limit && d53 < diff_limit&&ch3_avg>1500 ) 
//            {
//                is_stopped_globally = 1; 
//                if(!is_lose_line) 
//                {
//                    start_time = HAL_GetTick();
//                    is_lose_line = 1;
//                }
//                if(HAL_GetTick() - start_time > 3500)
//                    is_in_real_white_zone = 1;
//            }
//            else 
//            {
//                if(is_in_real_white_zone == 1) 
//                {
//                    Motor_Stop();
//                    is_stopped_globally = 1; 
//                } 
//                else 
//                {
//                    if(d13 > 600 || ch3_avg < 1800) 
//                    {
//                        is_stopped_globally = 0;
//                        is_lose_line = 0;
//                    }
//                }
//            }
//        }
//    }
//}

// 定义在 main.c 或头文件中
//static uint8_t stability_cnt = 0; // 放在文件作用域内，或者全局变量

//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
//{
//    if (htim->Instance == TIM2 && allow_stop_detection) 
//    {
//        // 只有当弯道标志位未被触发时，才进行检测
//        if (!pass_90_turn) 
//        {
//            uint16_t diff_limit = 210; 
//            // 计算差值
//            uint16_t d35 = (ch3_avg > ch5_avg) ? (ch3_avg - ch5_avg) : (ch5_avg - ch3_avg);
//            
//            // 核心判断逻辑
//            if (d35 < diff_limit && (ch1_avg > ch3_avg && ch1_avg > ch5_avg)) 
//            {
//                stability_cnt++; // 满足条件，计数累加
//            }
//            else 
//            {
//                stability_cnt = 0; // 不满足，立即清零，防抖动干扰
//            }
//            
//            // 只有连续满足 10 次（防误触），才判定为真转弯
//            if (stability_cnt >= 10) 
//            {
//                pass_90_turn = 1; 
//                start_time = HAL_GetTick(); // 记录时间
//                stability_cnt = 0;          // 重置计数器，给下次留用
//            }
//        }
//    }
//}

