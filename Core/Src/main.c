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
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include "PS4_ESP.h"
#include "PID.h"
#include "DRIVER_PID_AML.h"
#include "TIMER_TIMEOUT.h"
#include "MECANUM_FIELD_KIN.h"
#include "WT901C.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// Bien PS4
extern volatile BS Button_State;
volatile BS Last_Button = BUTTON_NONE;
typedef enum
{
  BUTTON_IDLE,
  BUTTON_PRESSED,
  BUTTON_RELEASED
} ButtonState_t;
volatile ButtonState_t Button_Hold_State = BUTTON_IDLE;

// Timeout va Flags
Task_Timeout Task_TO[TASK_NUMS];
uint16_t Timer_OVF_Flag_2 = 0;
volatile uint8_t tick_1ms_flag = 0;
volatile uint8_t ps4_req_flag = 0;
volatile uint8_t motor_send_flag = 0;

// Robot Mecanum
MRb Mecanum_4_Bot;
PID_TypeDef Mecanum_Omega_PID;

// IMU
WT901C IMU;
uint8_t Robot_Reset_Home = 0;
float initial_angle = 0.0f;

// Trang thai nut bam
uint8_t Button_X_Active = 0;
uint8_t Button_Circle_Active = 0;

// Motor drivers
Motor_Driver Wheel_Motors[4];

// Buzzer
typedef enum
{
  LED_A,
  LED_B,
  LED_RUN,
  LED_FAULT
} LED_TypeDef;
struct Bz
{
  uint8_t state;
  uint16_t duration;
  uint16_t stm_time;
} Buzzer;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Robot_Hold_Stop(void);
void HandleButtonPress(void);

void Set_LED_State(LED_TypeDef led, GPIO_PinState state)
{
  (void)led;
  (void)state;
}

void Set_Buzzer_State(uint16_t duration)
{
  Buzzer.state = 1;
  Buzzer.duration = duration;
  Buzzer.stm_time = 0;
}

void Buzzer_Update(void)
{
  if (Buzzer.stm_time >= Buzzer.duration)
  {
    Buzzer.state = 0;
    Buzzer.stm_time = 0;
  }
  else
    Buzzer.stm_time++;
}

// Timer callback - 1ms
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM5)
  {
    tick_1ms_flag = 1;

    if (++Timer_OVF_Flag_2 > 10)
    {
      Timer_OVF_Flag_2 = 0;
      ps4_req_flag = 1;
    }

    if (Buzzer.state)
      Buzzer_Update();
  }
  else if (htim->Instance == TIM16)
  {
    HandleButtonPress();
  }
}

void Robot_Hold_Stop(void)
{
  for (int i = 0; i < 4; i++)
    Wheel_Motors[i].Set_Point = 0;
}

/*------------------------------------UART Tx Rx IT Handle--------------------------------------*/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  /* KHÔNG BAO GIỞ gọi UART trong callback! Chỉ set flag */
  if (huart->Instance == USART3) // Motor driver UART
  {
    motor_send_flag = 0; // Đã gửi xong, cho phép gửi tiếp
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    PS4_UART_Rx_IDLE_Handle();
    Timer_Timeout_Reset(&Task_TO[0]);
  }
  if (huart->Instance == USART2)
  {
    WT901C_UART_Rx_IDLE_Hanlde(&IMU);
    Timer_Timeout_Reset(&Task_TO[1]); // Timeout cho IMU
  }
}

// Xu ly nut bam PS4
void HandleButtonPress(void)
{
  switch (Button_Hold_State)
  {
  case BUTTON_IDLE:
    if (Button_State != 0)
    {
      Last_Button = Button_State;
      Button_Hold_State = BUTTON_PRESSED;
    }
    break;

  case BUTTON_PRESSED:
    if (Button_State == 0)
      Button_Hold_State = BUTTON_RELEASED;
    break;

  case BUTTON_RELEASED:
    if (Last_Button & BUTTON_CROSS) // Nut X - Khoa goc hien tai
    {
      Button_X_Active = !Button_X_Active;
      if (Button_X_Active)
      {
        Mecanum_4_Bot.fix_angle = -IMU.Yaw;
        Mecanum_4_Bot.is_yaw_fix = 1;
        Button_Circle_Active = 0;
        Set_Buzzer_State(150);
      }
      else
      {
        Mecanum_4_Bot.is_yaw_fix = 0;
        Set_Buzzer_State(50);
      }
    }
    else if (Last_Button & BUTTON_CIRCLE) // Nut Circle - Ve goc home
    {
      Button_Circle_Active = !Button_Circle_Active;
      if (Button_Circle_Active)
      {
        Mecanum_4_Bot.fix_angle = initial_angle;
        Mecanum_4_Bot.is_yaw_fix = 1;
        Button_X_Active = 0;
        Set_Buzzer_State(100);
      }
      else
      {
        Mecanum_4_Bot.is_yaw_fix = 0;
        Set_Buzzer_State(50);
      }
    }
    else if (Last_Button & BUTTON_TRIANGLE) // Nut Triangle - Reset IMU
    {
      Robot_Reset_Home = 1;
      Set_Buzzer_State(200);
    }
    Button_Hold_State = BUTTON_IDLE;
    break;
  }

  // Cap nhat trang thai giu goc
  if (Button_X_Active)
    Mecanum_4_Bot.is_yaw_fix = 1;
  else if (Button_Circle_Active)
  {
    Mecanum_4_Bot.fix_angle = initial_angle;
    Mecanum_4_Bot.is_yaw_fix = 1;
  }
}

// Xu ly PS4
void PS4_Process(void)
{
  if (ps4_req_flag)
  {
    ps4_req_flag = 0;
    PS4_UART_Req();
  }
}

// Tinh toan dong hoc Mecanum
void Mecanum_Calculate(void)
{
  // Dieu chinh toc do theo R2 (30%)
  Mecanum_4_Bot.max_speed = 0.84f - (0.54f * PS4_Dat.r2_analog / 255.0f);
  Mecanum_4_Bot.max_omega = Mecanum_4_Bot.max_speed * 0.6f;

  // Doc joystick va chuan hoa
  float mapped_x = (float)PS4_Dat.l_stick_x / 128.0f;
  float mapped_y = (float)PS4_Dat.l_stick_y / 128.0f;
  float mapped_z = (float)PS4_Dat.r_stick_x / 128.0f;

  // Deadband
  if (mapped_x > -0.02f && mapped_x < 0.02f)
    mapped_x = 0.0f;
  if (mapped_y > -0.02f && mapped_y < 0.02f)
    mapped_y = 0.0f;
  if (mapped_z > -0.02f && mapped_z < 0.02f)
    mapped_z = 0.0f;

  // Axis ratio filter
  float abs_x = fabsf(mapped_x);
  float abs_y = fabsf(mapped_y);
  if (abs_y > 0.0f && abs_x < (0.15f * abs_y))
    mapped_x = 0.0f;
  if (abs_x > 0.0f && abs_y < (0.15f * abs_x))
    mapped_y = 0.0f;

  // Tinh van toc mong muon
  float vx_cmd = mapped_y * Mecanum_4_Bot.max_speed;
  float vy_cmd = mapped_x * Mecanum_4_Bot.max_speed;
  float omg_cmd = -mapped_z * Mecanum_4_Bot.max_omega;

  // Cap nhat goc IMU
  Mecanum_4_Bot.IMU_theta = -IMU.Yaw;

  // PID giu goc neu bat
  if (Mecanum_4_Bot.is_yaw_fix)
  {
    float angle_error = fabsf(Mecanum_4_Bot.fix_angle - Mecanum_4_Bot.IMU_theta);
    if (angle_error > 5.0f)
    {
      PID_Compute(&Mecanum_Omega_PID);
      extern double Mecanum_Omega_PID_Out;
      omg_cmd = (float)Mecanum_Omega_PID_Out * 0.5f;
    }
    else
      omg_cmd = 0.0f;
  }

  // Tinh dong hoc Mecanum
  MecanumRobot_SetMotion(&Mecanum_4_Bot, vx_cmd, -vy_cmd, omg_cmd, IMU.Yaw, 0);

  // Gan setpoint cho motor
  Wheel_Motors[0].Set_Point = (int16_t)(Mecanum_4_Bot.u[0] / 1.5f);
  Wheel_Motors[1].Set_Point = -(int16_t)(Mecanum_4_Bot.u[1]);
  Wheel_Motors[2].Set_Point = (int16_t)(Mecanum_4_Bot.u[2]);
  Wheel_Motors[3].Set_Point = -(int16_t)(Mecanum_4_Bot.u[3]) / 3;
}

// Cap nhat motor
void Motor_Update(void)
{
  Timer_Timeout_Check(Task_TO);

  if (Task_TO[0].Time_Out_Flag == 1)
  {
    Set_LED_State(LED_FAULT, GPIO_PIN_SET);
    Set_LED_State(LED_RUN, GPIO_PIN_RESET);
    Robot_Hold_Stop();
  }
  else
  {
    Set_LED_State(LED_FAULT, GPIO_PIN_RESET);
    Set_LED_State(LED_RUN, GPIO_PIN_SET);
  }

  if (motor_send_flag == 0)
  {
    motor_send_flag = 1;
    Driver_Send_Setpoints_U1(Wheel_Motors, 4);
  }
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM16_Init();
  MX_TIM17_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // Khoi tao PS4
  PS4_Init(&huart1);

  // Khoi tao IMU
  WT901C_Init(&IMU, &huart2);
  WT901C_Begin_Recieve(&IMU);

  // Khoi tao Robot Mecanum
  MecanumRobot_Init(&Mecanum_4_Bot, Robot_Max_Speed, Robot_Max_Omega);

  // Khoi tao Motor drivers
  Driver_PID_AML_Init_UART(&huart3, Wheel_Motors);
  Assign_PID_AML_Id(&Wheel_Motors[0], 1);
  Assign_PID_AML_Id(&Wheel_Motors[1], 2);
  Assign_PID_AML_Id(&Wheel_Motors[2], 3);
  Assign_PID_AML_Id(&Wheel_Motors[3], 4);
  Driver_Send_Setpoints_U1(Wheel_Motors, 4);

  // Khoi tao Timeout Timer
  Timeout_Begin();
  Timer_Timeout_Start(&htim5);
  HAL_TIM_Base_Start_IT(&htim16);

  Set_Buzzer_State(500);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /*----------------------------XỬ LÝ RESET IMU HOME----------------------------*/
    if (Robot_Reset_Home)
    {
      Robot_Reset_Home = 0;
      WT901C_Reset_Angles(&IMU);
      Set_Buzzer_State(100);
    }
    /*----------------------------MAIN LOOP - X\u1eeaL L\u00dd THEO FLAG----------------------------*/
    /* Ch\u1ec9 x\u1eed l\u00fd khi c\u00f3 flag t\u1eeb timer interrupt */
    if (tick_1ms_flag)
    {
      tick_1ms_flag = 0;

      /* 1. X\u1eed l\u00fd PS4 request */
      PS4_Process();

      /* 2. T\u00ednh to\u00e1n \u0111\u1ed9ng h\u1ecdc Mecanum */
      Mecanum_Calculate();

      /* 3. C\u1eadp nh\u1eadt motor (bao g\u1ed3m timeout check) */
      Motor_Update();
    }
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

  /** Supply configuration update enable
   */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
   */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
  }

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 12;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 4096;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
   */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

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
