#ifndef _PID_H
#define _PID_H

uint16_t ADC_GetAverage(uint8_t channel);
uint8_t ADC_IsDataReady(void);
void get_thresold(void);
void sensor_detect(void);
void matrix(void);
void Gray_Process(void);
void ADC_DMA_Start(void);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);
void track(void);
void track2(void);
void Left1(void);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void Left(void);
void turn(void);





#endif