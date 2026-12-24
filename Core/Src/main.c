/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Motor.h"
#include "PID.h"
#include "stdio.h"
#include "string.h"
#include "Servo.h"
#include "hongwai.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
int fputc(int ch,FILE*f)
{
	HAL_UART_Transmit(&huart1,(uint8_t*)&ch,1,100);
	return ch;
}


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern uint16_t adc_gray[4];
extern float speed_target_left;
extern float speed_target_right;//Ŀ��
extern float ch1_avg;
extern float ch3_avg;
extern float ch5_avg;
extern float ch10_avg;
extern volatile uint8_t is_stopped_globally;
extern uint8_t sensor_flag;
extern volatile uint8_t allow_stop_detection;
extern uint32_t start_time;

// 定义系统大状态
typedef enum {
    STATE_VISION_SEARCH,  // 视觉搜寻物块
    STATE_TURN_TO_LINE,   // 识别后左转找线
    STATE_NORMAL_TRACK,   // 正常循迹
	STATE_NORMAL_TRACK2,  //缓慢循迹左转
    STATE_BLACK_DASH,     // 全黑区域加速冲刺
    STATE_BOX_DELIVERY,   // 识别箱子并投递
    STATE_FINAL_STOP      // 到达终点停止
} SystemState_t;

// 定义视觉识别子状态
typedef enum {
    VISION_LOOKING,       // 正在识别
    VISION_LOCKED         // 已锁定目标
} VisionState_t;

// 全局标志位
volatile SystemState_t current_state = STATE_VISION_SEARCH;
extern volatile uint8_t pass_90_turn ;   // 90度弯标志位
volatile uint8_t box_count = 0;      // 红外传感器计箱子数
volatile uint8_t box_count1 = 0;
volatile uint8_t item_type = 0;      // 视觉识别到的物块类型 (1,2,3...)
volatile uint8_t item_type1 = 0;
volatile uint8_t hongwai_type=0;
volatile uint8_t hongwai_type1=0;
volatile uint8_t approach_started = 0;
volatile uint8_t turn_left = 0;
volatile uint8_t init_done=0;
volatile uint8_t black_dash_lock = 0;
extern volatile uint8_t  is_in_real_white_zone ;
extern volatile uint8_t is_lose_line;
volatile uint8_t ir_waiting_for_release = 0; // 0: 准备好检测新箱子, 1: 正在通过箱子（锁定中）
uint32_t dash_start_time = 0; // 用来存开始冲刺的时间戳
uint8_t ir_val = 1;
volatile uint8_t ir_lock = 0; // 0: 允许计次, 1: 已触发，等待离开箱子
volatile uint8_t ir_lock1 = 0;
volatile uint8_t vision_round = 0;   // 0: 校准/空转阶段, 1: 正式识别阶段

volatile uint32_t s_count = 0; // 三角计数
volatile uint32_t y_count = 0; // 正方计数
volatile uint32_t f_count = 0; // 圆柱计数

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t rx_buffer[50];

volatile uint8_t motor_cmd=0;

uint32_t last_box_time = 0;
uint32_t search_start_time=0;

uint16_t rx_main_size;
uint8_t main_print_buf[64];
/* USER CODE BEGIN PFP */

uint16_t Read_ItemType_From_Flash(void);
void Save_ItemType_To_Flash(uint16_t data);

/* USER CODE END PFP */



 

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
	

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_4);
  
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4);
  
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
  
 HAL_TIM_Base_Start_IT(&htim2);
  
 HAL_UARTEx_ReceiveToIdle_IT(&huart3,rx_buffer,sizeof(rx_buffer));
 HAL_NVIC_EnableIRQ(USART3_IRQn);
 Servo_Init();
  
 item_type = Read_ItemType_From_Flash();
  
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  ADC_DMA_Start();
  
  Motor_Stop();
  get_thresold();
  
  
  uint16_t i;
  for(i=0;i<15;i++)
  {
	  if(ADC_IsDataReady())
	  {
		  ADC_GetAverage(0);
		  ADC_GetAverage(1);
		  ADC_GetAverage(2);
		  ADC_GetAverage(3);
	  }
	  HAL_Delay(15);
  }

  
   Servo_Back();
  
 
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  
	  

	  
//	  track();
//	  
//	  
//	  if (ADC_IsDataReady())
//        {
//            ch1_avg = ADC_GetAverage(0);  // PA1 - ADC_CHANNEL_1
//            ch3_avg = ADC_GetAverage(1);  // PA3 - ADC_CHANNEL_3
//            ch5_avg = ADC_GetAverage(2);  // PA5 - ADC_CHANNEL_5
//			
//           
//        }
//		
//		printf("l:%f,m:%f,r:%f\r\n",ch5_avg,ch3_avg,ch1_avg);
//		HAL_Delay(300);
//		uint8_t ir_val = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2);
//		printf("Current IR_val: %d\r\n", ir_val);
//		HAL_Delay(200);
	  
	switch (current_state)
	{
//	case STATE_VISION_SEARCH:
//	if (init_done == 0)
//        {
//            allow_stop_detection = 0;
//            is_stopped_globally = 0;
//            box_count = 0;
//            item_type = 255;
//            hongwai_type = 0;
//			hongwai_type1=0;
//			pass_90_turn = 0;          
//			is_in_real_white_zone = 0;
//			approach_started = 0;
//            
//            // --- 【核心修复：第二圈重置清锁】 ---
//            ir_lock = 0;
//			ir_lock1 = 0;
//            black_dash_lock = 0;    
//            s_count = 0; y_count = 0; f_count = 0;

//            // --- 【核心修复：重新开启串口接收中断】 ---
//            memset(rx_buffer, 0, sizeof(rx_buffer));
//            HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
//            
//            init_done = 1;
//        }
//		Motor_Back1();
//		HAL_Delay(700);
		
//        current_state = STATE_TURN_TO_LINE;
//	switch (motor_cmd)
//	{
//		case 0: 
//			Motor_Slow_Go(); 
//			break;
//		case 1:
//			Motor_Stop1();
//		if(s_count>y_count&&s_count>f_count)
//		{
//			item_type=1;
//		}
//		else if(y_count>f_count&&y_count>s_count)
//		{
//			item_type=2;
//		}
//		else if(f_count>y_count&&f_count>s_count)
//		{
//			item_type=3;
//		}
//		
//			Servo_turn_catch();
//			HAL_Delay(1000);
//			Servo_turn_catch1();
//			HAL_UART_AbortReceive(&huart3);
//			motor_cmd = 255;
//			current_state = STATE_TURN_TO_LINE;
//			break;
//		case 2: 
//			Motor_Back(); 
//			break;
//		case 3: 
//			Motor_Stop(); 
//			break;
//		default: break;
//	}
//	break;

	case STATE_VISION_SEARCH:
    if (init_done == 0) {
        // --- 初始化区域 ---
        allow_stop_detection = 0;
        is_stopped_globally = 0;
        box_count = 0;
        item_type = 255;
        hongwai_type = 0;
        pass_90_turn = 0;          
        is_in_real_white_zone = 0; 
        ir_lock = 0;            
        black_dash_lock = 0;  
    	ir_lock1 = 0;		
        
        // --- 视觉控制变量 ---
        vision_round = 0; // 初始为第0轮（校准轮）
        s_count = 0; y_count = 0; f_count = 0;
	            

        memset(rx_buffer, 0, sizeof(rx_buffer));
        HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
		
        
        init_done = 1;
    }
	
	       

    switch (motor_cmd) {
        case 0: 
		//Motor_Slow_Go();
		Motor_Back();
		break;
        case 1:
			Motor_Stop1();
            if (vision_round == 0) {
                // --- 第一阶段：只校准，不识别 ---
				Motor_Stop1();
				motor_cmd = 255;  // 维持电机指令，保持当前姿态
				
				__HAL_UART_CLEAR_OREFLAG(&huart3);
                memset(rx_buffer, 0, sizeof(rx_buffer));
                HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
				
				HAL_Delay(4000);
                s_count = 0; y_count = 0; f_count = 0; // 清空计数
				__HAL_UART_CLEAR_OREFLAG(&huart3);
                
                
                // 给小车一点时间稳住姿态
                //Motor_Stop1();
				vision_round = 1; // 标记进入第二轮正式识别
                
                // 重新开启串口接收，准备获取正式数据
                memset(rx_buffer, 0, sizeof(rx_buffer));
                HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
				
				HAL_Delay(2000);
				
				motor_cmd=1;
            } 
            else {
				Motor_Stop1();
                // --- 第二阶段：正式识别 ---
                if (s_count > y_count && s_count > f_count) item_type = 1;
                else if (y_count > f_count && y_count > s_count) item_type = 2;
                else if (f_count > y_count && f_count > s_count) item_type = 3;
				else item_type=1;
				
				HAL_UART_AbortReceive(&huart3);
                
                Servo_turn_catch();
                HAL_Delay(1000);
                Servo_turn_catch1();
                
                
                motor_cmd = 255;
                current_state = STATE_TURN_TO_LINE; // 识别完成，进入巡线
            }
            break;
        case 2: 
			//Motor_Back();
			Motor_Slow_Go();
			break;
        case 3: 
			Motor_Stop(); 
		break;
        default: 
		break;
    }
    break;

	case STATE_TURN_TO_LINE:
	Left1();
	if(ch3_avg<1200||ch5_avg<1200)
	{
		current_state=STATE_NORMAL_TRACK;
		break;
	}
	break;

	
		
	case STATE_NORMAL_TRACK:
	{
		hongwai_type = 1;
		track();
//		uint32_t pass2_time=HAL_GetTick();
//		while(HAL_GetTick()- pass2_time < 4000)
//		{ 
//			hongwai_type = 1;
//		}
	
		
		
	uint8_t ir_val = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);
	// 情况 A：没上锁且看到箱子 -> 计次并上锁
	if (hongwai_type == 1 && ir_lock == 0 && ir_val == GPIO_PIN_RESET) 
	{
	HAL_Delay(20); // 消抖
	if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET) 
	{
		box_count++;
		ir_lock = 1; // 【核心】立刻锁死，防止连续触发
		current_state = STATE_BOX_DELIVERY;
	}
	}

	// 情况 B：已经上锁且看到白区 -> 解锁，准备下一个箱子
	if (ir_lock == 1 && ir_val == GPIO_PIN_SET) 
	{
	HAL_Delay(10); // 10ms 过滤掉箱子边缘的低电平闪烁毛刺
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET) 
    {
        ir_lock = 0; // 确定彻底离开箱子挡板、来到安全空地了，才准解锁！
    }
	}

	// ... 冲刺逻辑保持不变 ...
//	if (black_dash_lock == 0) // 只有锁开着的时候才判定
//	{
//	uint16_t d13 = (ch1_avg > ch3_avg) ? (ch1_avg - ch3_avg) : (ch3_avg - ch1_avg);
//	uint16_t d53 = (ch5_avg > ch3_avg) ? (ch5_avg - ch3_avg) : (ch3_avg - ch5_avg);

//	// 判定条件：扫到栅格（全黑区域特征）
//	if ((d13 < 320 || d53 < 350) && ch3_avg < 1750) 
//	{
//		black_dash_lock = 1;           // 【关键】一旦判定成功，立刻上锁
////		dash_start_time = HAL_GetTick(); // 记录冲刺开始时间
//		current_state = STATE_BLACK_DASH; 
//	}
//	}
	break;
	}
	

	case STATE_BOX_DELIVERY:
	// 1. 【核心分流】首先判断是不是第三个箱子
	if (box_count >= 3)
	{
		// === 第 3 个箱子的特殊处理：不执行 while，直接秒切 ===
		if (item_type != 255 && item_type == box_count) 
		{
			// 如果匹配就扔
			Motor_Stop1();
			HAL_Delay(1500);
			Servo_put();
			HAL_Delay(1000);
			Servo_Back();
			item_type = 255; 
			// 扔完后平滑巡线驶离区段 1 秒
            uint32_t t_escape3 = HAL_GetTick();
            while (HAL_GetTick() - t_escape3 < 1000) 
            { 
                track(); 
            }
		}
		else
		{
		Motor_Stop1();
		HAL_Delay(1000);
		uint32_t pass1_time=HAL_GetTick();
		while(HAL_GetTick()- pass1_time < 1000)
		{ 
			track();
		}
			
		}
		current_state = STATE_FINAL_STOP;
		
	}
	// 2. 如果是第 1、2 个箱子，完全保留你原先的 while 延时防错逻辑
	else
	{
		if (item_type != 255 && item_type == box_count) 
		{
			// 【情况 A】第1或2个箱子匹配：做动作 + 500ms 物理延时
			Motor_Stop1();
			HAL_Delay(1500);
			Servo_put();
			HAL_Delay(1000);
			Servo_Back();
			item_type = 255; 
			
			uint32_t t_escape = HAL_GetTick();
			while (HAL_GetTick() - t_escape < 1000) 
			{ 
				track(); 
			}
		}
		else
		{
			// 【情况 B】第1或2个箱子不匹配：0毫秒秒过 + 1000ms 物理延时
			uint32_t t_pass = HAL_GetTick();
			while (HAL_GetTick() - t_pass < 1000) 
			{ 
				track(); 
			}
		}
		
		// 第 1、2 个箱子处理完缓冲区后，正常回到普通巡线
		current_state = STATE_NORMAL_TRACK;
	}
	break;



	case STATE_BLACK_DASH:
	track();
//	HAL_Delay(1800);
	hongwai_type = 1;
	current_state = STATE_NORMAL_TRACK;
	break;
	
	

	case STATE_NORMAL_TRACK2:
{
    static uint8_t sub_state = 2; // 2: 巡线模式, 0: 转弯模式, 1: 盲行检测模式
    
    // 1. 正常巡线模式
    if (sub_state == 2)
    {
        track();
        // 监测到特定地形，切换到转弯模式
        if (ch3_avg>2500&&ch1_avg>2500&&ch5_avg>2580)
        {
			Motor_Stop1();
            HAL_Delay(500);
            sub_state = 0;
        }
    }
    
    // 2. 转弯模式
    if (sub_state == 0)
    {
        static uint8_t turn_started = 0;
        static uint8_t line_found = 0;       // 新增：是否已经找到黑线的标记
        static uint32_t track_start_time = 0;// 新增：记录开始循迹的时间戳
        
        // 刚进入状态时，死等 500ms 方便调试
        if(turn_started == 0)
        {
			
//			Motor_Go();
//			HAL_Delay(350);
			
			
            turn_started = 1;
            line_found = 0; // 初始化标记
        }
        
        // 步骤 A：还没找到线，继续左转
        if (line_found == 0)
        {
            Left();
            if(ch3_avg < 1200&&(ch3_avg<ch1_avg&&ch3_avg<ch5_avg))
            {
                line_found = 1;                  // 标记抓到黑线了
                track_start_time = HAL_GetTick(); // 记录当前时间（毫秒）
            }
        }
        // 步骤 B：已经抓到线了，强行让它在线上循迹 500ms 摆正车身
        else
        {
            track2(); // 或者是 track2(); 根据你过弯后想用的循迹函数决定
            
            // 检查循迹时间是否达到了 500ms
            if(HAL_GetTick() - track_start_time >= 200)
            {
                sub_state = 1;    // 500ms 修正结束，正式进入盲行检测模式
                turn_started = 0; // 复位局部静态变量，留给下次使用
                line_found = 0;
            }
        }
    }
    
    // 3. 盲行检测模式
    if (sub_state == 1)
{
    // 1. 判断是否进入全白区（只做一次判断，触发后进入“红外找物”模式）
    if ((ch5_avg < ch3_avg && ch5_avg < ch1_avg) && (ch3_avg > 1800)&&(ch1_avg>1800)&&(ch5_avg>1800))
    {
        // 动作：检测到全白，执行一次性动作
        // 【关键】这里不应该用死循环的 if，而应该通过一个标志位只执行一次
        static uint8_t action_done = 0;
        if (action_done == 0)
        {
            Motor_Stop1();
            HAL_Delay(500);
            Motor_Go();
            action_done = 1; // 标记动作已完成，不再重复走这一段
        }

        // 2. 红外检测模式（保持实时扫描）
        if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2) == GPIO_PIN_RESET) 
        {
            HAL_Delay(20);
            if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2) == GPIO_PIN_RESET) 
            {
                Motor_Stop1();
				current_state = STATE_FINAL_STOP; // 切换状态
                action_done = 0; // 重置标志位
                sub_state = 2;   // 回到循迹模式
                
            }
        }
    }
    else
    {
        track2(); // 还没到全白区，持续循迹
    }
}
}
break;

		case STATE_FINAL_STOP:
		Motor_Stop1(); // 保持停止状态
		is_stopped_globally = 0;
		allow_stop_detection = 0;
		init_done =0;
		HAL_Delay(3000);
		current_state = STATE_VISION_SEARCH;
		break;
		}

//	printf("item_type:%d,box_count:%d\r\n",item_type,box_count);
//	printf("motor_cmd:%d\r\n",rx_buffer[0]);
//	HAL_Delay(200);

	

	
	

	  
	  
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


/* USER CODE BEGIN 0 */

/* ==================== 1. 地址与扇区宏定义 ==================== */
#define FLASH_SAVE_ADDR    0x080E0000       // 扇区起始地址 (根据你的芯片调整)
#define FLASH_SAVE_SECTOR  FLASH_SECTOR_11  // 对应的扇区编号

/* ==================== 2. 写 Flash 函数 (F4专用) ==================== */
void Save_ItemType_To_Flash(uint16_t data)
{
    HAL_FLASH_Unlock();
    
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t SectorError;
    
    EraseInitStruct.TypeErase    = FLASH_TYPEERASE_SECTORS;
    EraseInitStruct.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    EraseInitStruct.Sector       = FLASH_SAVE_SECTOR;
    EraseInitStruct.NbSectors    = 1;
    
    if (HAL_FLASHEx_Erase(&EraseInitStruct, &SectorError) == HAL_OK)
    {
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, FLASH_SAVE_ADDR, data);
    }
    
    HAL_FLASH_Lock();
}

/* ==================== 3. 读 Flash 函数 (通用) ==================== */
uint16_t Read_ItemType_From_Flash(void)
{
    uint16_t val = *(__IO uint16_t*)FLASH_SAVE_ADDR;
    if (val == 0xFFFF || val == 0)
    {
        return 1; // 默认初始值
    }
    return val;
}

/* USER CODE END 0 */




/* USER CODE BEGIN 4 */




void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart->Instance == USART3) 
    {
        // 依然可以保留打印给电脑看的功能，方便你调试
        HAL_UART_Transmit(&huart1, rx_buffer, Size, 100);
        
        // 解析数据并转换成电机指令
        if (Size > 0)
        {
			
			if (vision_round == 1)
            {
                if      (rx_buffer[0] == 's') { s_count++; }
                else if (rx_buffer[0] == 'y') { y_count++; }
                else if (rx_buffer[0] == 'f') { f_count++; }
            }
			else
			{
			
            if (rx_buffer[0] == 'n') 
            {
                motor_cmd = 3; // 收到 'n'，代表没东西，电机指令设为0
            }
            else if (rx_buffer[0] == 's' && Size >= 2) 
            {
                if (rx_buffer[1] == '1') {
                    motor_cmd = 1; 
					
                }
                else if (rx_buffer[1] == '2') {
                    motor_cmd = 2; 
					
                }
                else if (rx_buffer[1] == '0') {
                    motor_cmd = 0; 
					
                }
				s_count++;
            }
			else if (rx_buffer[0] == 'y' && Size >= 2) 
            {
                if (rx_buffer[1] == '1') {
                    motor_cmd = 1;
					
                }
                else if (rx_buffer[1] == '2') {
                    motor_cmd = 2; 
					
                }
                else if (rx_buffer[1] == '0') {
                    motor_cmd = 0;
					
                }
				y_count++;
            }
			else if (rx_buffer[0] == 'f' && Size >= 2) 
            {
                if (rx_buffer[1] == '1') {
                    motor_cmd = 1;
				
                }
                else if (rx_buffer[1] == '2') {
                    motor_cmd = 2; 
				
                }
                else if (rx_buffer[1] == '0') {
                    motor_cmd = 0; 
					
                }
				f_count++;
            }
		}
        }
		 memset(rx_buffer, 0, sizeof(rx_buffer));
         HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
		
//		if (motor_cmd != 1) 
//        {
//            memset(rx_buffer, 0, sizeof(rx_buffer));
//            HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
//        }
//		if (vision_round == 1 || motor_cmd != 1) { 
//		HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer)); 
//}
        
//        // 扫地出门：清空数组，马上重新开启接收
//        memset(rx_buffer, 0, sizeof(rx_buffer));
//        HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
    }
}


// 错误恢复函数保持不变
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART3)
    {
        HAL_UARTEx_ReceiveToIdle_IT(&huart3, rx_buffer, sizeof(rx_buffer));
    }
}



/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
