/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mavlink.h"
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>
#include <limits.h>
#include "utility.h"
#include "queue.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

//********** LSM defines **************
#define LSM_ADDR 	0x6A << 1
#define CTRL1_XL	0x10
#define CTRL2_G		0x11
#define OUTX_L_G	0x22
#define OUTY_L_G	0x24
#define	OUTZ_L_G	0x26
#define OUTX_L_XL	0x28
#define	OUTY_L_XL	0x2A
#define OUTZ_L_XL	0x2C
#define OUT_TEMP_L	0x20


//********** HMC defines ***************
#define HMC5883L_ADDR	0x1E << 1
#define CONF_A		0x00
#define CONF_B		0x01
#define MODE		0x02
#define DOUT_XM		0x03
#define DOUT_XL		0x04
#define DOUT_ZM		0x05
#define DOUT_ZL		0x06
#define DOUT_YM		0x07
#define DOUT_YL		0x08
#define STATUS		0x09



// ******* Map parameters ************
#define OBSTACLE_THRESHOLD 20.0f
#define MAX_X 5
#define MAX_Y 5
#define MAX_NODES (MAX_X * MAX_Y)




/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

osThreadId defaultTaskHandle;
osThreadId motionTaskHandle;
osThreadId visionTaskHandle;
osThreadId positionTaskHandle;
osThreadId OrientationTaskHandle;
osThreadId obstacleHandlerHandle;
osThreadId CompassTaskHandle;
osMessageQId posQueueHandle;
osMessageQId obsQueueHandle;
osMutexId UartMutexHandle;
osMutexId mapMutexHandle;
/* USER CODE BEGIN PV */

// debut typdefs
uint8_t rxBuffer[MAVLINK_MAX_PACKET_LEN];
uint8_t txBuffer[MAVLINK_MAX_PACKET_LEN];

typedef struct
{
    float x;
    float y;
} position_t;

typedef struct {
    int x, y; // Coordonnées du nœud
} Node;

typedef struct {
    Node nodes[MAX_NODES];
    int size;
} Path;

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float previous_error;
} PID;

PID pid_azimuth = {0.8, 0.0, 0.1, 0, 0};  // Pour maintenir la direction en ligne droite
PID pid_yaw = {1.2, 0.0, 0.2, 0, 0};      // Pour tourner précisément



// fin typedefs


float distanceF, distanceR, distanceL;
int etat,turn_decision, isFirstF, isFirstL, isFirstR, firstTime = 0, capt1F, capt1L, capt1R, capt2F, capt2L, capt2R, axe_x = 0, axe_y = 0;



position_t coordinates, last_coordinates, obstacle_coordinates;


// variables pour gyroscope
float incx, incy, incz;
float acclx, accly, acclz;
float offset_x = 0.0f, offset_y = 0.0f, offset_z = 0.0f, temp_offset = 0.0f, offset_G_x = 0.0f, offset_G_y = 0.0f, offset_G_z = 0.0f;
uint32_t last_time = 0;
uint32_t current_time;
float theta, theta_diff = 0.0f, last_theta, target_angle;
const float alpha = 0.6;

const float RVR_SP = 0.8f;

// cap stuff
// Offset (hard iron) pour X et Y
float offset[2] = {0.03233904, 0.0472606};

// Matrice de correction (soft iron) 2x2
float transform[2][2] = {
    {-0.97221399, -0.23409389},
    { 0.23409389, -0.97221399}
};
float correctedData[2];

float azimuthNAV = 0.0f, azimuthPos = 0.0f;
int option;




// map vars
float current_x, current_y;
 // 0 == not explored || 1 == explored || -1 == obstacle
int map[MAX_X][MAX_Y] = {
    {0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0}
};

position_t myPos;
int XP, YP;
float angle;


float distanceRD = 0, distanceRG = 0 ;
int condD = 1, condG = 1, rotateCond = 1;




/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C2_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void const * argument);
void StartMotionTask(void const * argument);
void StartVisionTask(void const * argument);
void StartPositionTask(void const * argument);
void StartOrientationTask(void const * argument);
void StartObsHandler(void const * argument);
void StartCompass(void const * argument);

/* USER CODE BEGIN PFP */

void get_position(void);
void lsm_init(void);
int16_t read_axis(uint8_t reg);
void get_acceleration(void);
void get_inclinaison(void);
void calibrate_accelerometer(void);
void calibrate_gyroscope(void);
void low_passFilter(float new_value, float old_value, float alpha);
void precise_angle(float *theta);
Path aStar(int rows, int cols, int grid[rows][cols], Node start, Node goal);
int areNodesEqual(Node a, Node b);
int isValid(int x, int y, int rows, int cols, int grid[rows][cols]);
int manhattanDistance(Node a, Node b);
void findNearestUnvisited(position_t currentPos, int *nearestX, int *nearestY);
float calculate_rotation_angle(Node current, Node next, Node prev);
void HMC5883L_Init(void);
float pid_compute(PID* pid, float error, float dt);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_3);
  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  isFirstF = 0;
  isFirstL = 0;
  isFirstR = 0;
  etat = 0;
  axe_y = 1;
  theta = 0.0f;
  turn_decision = 1;
//  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_CC1);

  lsm_init();
  calibrate_accelerometer();
//  calibrate_temperature();
  calibrate_gyroscope();
  HMC5883L_Init();


//  srand(time(NULL)); // Seed the random number generator
  HAL_UART_Receive_IT(&huart1, rxBuffer, sizeof(rxBuffer));

  /* USER CODE END 2 */

  /* Create the mutex(es) */
  /* definition and creation of UartMutex */
  osMutexDef(UartMutex);
  UartMutexHandle = osMutexCreate(osMutex(UartMutex));

  /* definition and creation of mapMutex */
  osMutexDef(mapMutex);
  mapMutexHandle = osMutexCreate(osMutex(mapMutex));

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* definition and creation of posQueue */
  osMessageQDef(posQueue, 16, position_t);
  posQueueHandle = osMessageCreate(osMessageQ(posQueue), NULL);

  /* definition and creation of obsQueue */
  osMessageQDef(obsQueue, 16, position_t);
  obsQueueHandle = osMessageCreate(osMessageQ(obsQueue), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityIdle, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of motionTask */
  osThreadDef(motionTask, StartMotionTask, osPriorityNormal, 0, 700);
  motionTaskHandle = osThreadCreate(osThread(motionTask), NULL);

  /* definition and creation of visionTask */
  osThreadDef(visionTask, StartVisionTask, osPriorityNormal, 0, 300);
  visionTaskHandle = osThreadCreate(osThread(visionTask), NULL);

  /* definition and creation of positionTask */
  osThreadDef(positionTask, StartPositionTask, osPriorityNormal, 0, 600);
  positionTaskHandle = osThreadCreate(osThread(positionTask), NULL);

  /* definition and creation of OrientationTask */
  osThreadDef(OrientationTask, StartOrientationTask, osPriorityAboveNormal, 0, 300);
  OrientationTaskHandle = osThreadCreate(osThread(OrientationTask), NULL);

  /* definition and creation of obstacleHandler */
  osThreadDef(obstacleHandler, StartObsHandler, osPriorityNormal, 0, 500);
  obstacleHandlerHandle = osThreadCreate(osThread(obstacleHandler), NULL);

  /* definition and creation of CompassTask */
  osThreadDef(CompassTask, StartCompass, osPriorityAboveNormal, 0, 500);
  CompassTaskHandle = osThreadCreate(osThread(CompassTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSE;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 7;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 80-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1000;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_6|GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 PC2 PC3
                           PC6 PC8 PC9 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_6|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PB13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */



void u_delay(int utime)
{
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	while(__HAL_TIM_GET_COUNTER(&htim1) < utime);
}

void trigger_pull(int which)
{
	switch(which)
	{
	case 1:
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, SET);
		u_delay(15);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, RESET);
		break;
	case 2:
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, SET);
		u_delay(15);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, RESET);
		break;
	case 3:
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, SET);
		u_delay(15);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, RESET);
		break;
	default:
		printf("Wrong input for the trigger_pull function\n\n");
		break;
	}

}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
//	printf("IC_Callback\n\r");
	if (htim->Instance == TIM1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
	{
//		printf("condDition YES\n\r");
		if(isFirstF == 0){
		    	capt1F = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
		    	isFirstF = 1;
		    	__HAL_TIM_SET_CAPTUREPOLARITY(&htim1, TIM_CHANNEL_3, TIM_INPUTCHANNELPOLARITY_FALLING);
		}
		else if(isFirstF == 1)
		{
			capt2F = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
			if (capt2F >= capt1F)
			{
				distanceF = (capt2F - capt1F) / 58;
			}
			else if(capt2F < capt1F)
			{
				distanceF = (65535 + capt2F - capt1F) / 58;
			}
			isFirstF = 0;
        	__HAL_TIM_SET_CAPTUREPOLARITY(&htim1, TIM_CHANNEL_3, TIM_INPUTCHANNELPOLARITY_RISING);
        	__HAL_TIM_DISABLE_IT(htim, TIM_IT_CC1);
		}
	}

	else if (htim->Instance == TIM1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
	{
//		printf("condDition YES\n\r");
		if(isFirstL == 0){
		    	capt1L = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
		    	isFirstL = 1;
		    	__HAL_TIM_SET_CAPTUREPOLARITY(&htim1, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
		}
		else if(isFirstL == 1)
		{
			capt2L = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
			if (capt2L >= capt1L)
			{
				distanceL = (capt2L - capt1L) / 58;
			}
			else if(capt2L < capt1L)
			{
				distanceL = (65535 + capt2L - capt1L) / 58;
			}
			isFirstL = 0;
        	__HAL_TIM_SET_CAPTUREPOLARITY(&htim1, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
        	__HAL_TIM_DISABLE_IT(htim, TIM_IT_CC1);
		}
	}

	else if (htim->Instance == TIM1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
	{
//		printf("condDition YES\n\r");
		if(isFirstR == 0){
		    	capt1R = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
		    	isFirstR = 1;
		    	__HAL_TIM_SET_CAPTUREPOLARITY(&htim1, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_FALLING);
		}
		else if(isFirstR == 1)
		{
			capt2R = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
			if (capt2R >= capt1R)
			{
				distanceR = (capt2R - capt1R) / 58;
			}
			else if(capt2R < capt1R)
			{
				distanceR = (65535 + capt2R - capt1R) / 58;
			}
			isFirstR = 0;
        	__HAL_TIM_SET_CAPTUREPOLARITY(&htim1, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_RISING);
        	__HAL_TIM_DISABLE_IT(htim, TIM_IT_CC1);
		}
	}



}




void pitch(float distanceIN)
{
	float prevDist = distanceRD;
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, SET);
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, SET);
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 59 * 1000 / 100);
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 51 * 1000 / 100);
//			osDelay((int)(distance/RVR_SP * 1000));
			while(distanceRD < prevDist + 0.88 * distanceIN );
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
}


//void yaw(int sens){
//	theta = 0;
//	rotateCond = 0;
//	if (sens == 0)
//	{
//		// do nothing
//	}else if (sens < 0)
//	{
//		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 53 * 1000 / 100);
//		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 50 * 1000 / 100);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, SET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, SET);
//		while(theta > sens );
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, SET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, SET);
//		osDelay(50);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
//
//	}else if(sens > 0)
//	{
//		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 53 * 1000 / 100);
//		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 51 * 1000 / 100);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, SET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, SET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
//		while(theta < sens );
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, SET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, SET);
//		osDelay(50);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
//		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
//
//
//
//	}else
//	{
//		for (int i = 0 ; i < 10 ; i++){
//		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
//		HAL_Delay(500);
//		}
//	}
//	rotateCond = 1;
//
//}

void yaw(float angle_trigo)
{
    rotateCond = 0;
    theta = 0.0f;  // On suppose que theta sera mis à jour en tâche de fond par interruption ou boucle

    // TOLÉRANCE sur angle gyroscope
    float tolerance = 2.0f;

    // Configuration PWM et GPIO
    if (angle_trigo > 0)
    {
    	option = 1;
        // Rotation anti-horaire
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 53 * 1000 / 100);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 49 * 1000 / 100);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
    }
    else if (angle_trigo < 0)
    {
    	option = 2;
        // Rotation horaire
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 51 * 1000 / 100);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 45 * 1000 / 100);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, SET);
    }
    else
    {
       // Aucun mouvement demandé
    }

    // Boucle jusqu'à atteindre l'angle voulu (en tenant compte d'une marge)
    while (fabsf(theta) < fabsf(angle_trigo) - tolerance)
    {
        osDelay(1);  // petite pause
    }

    // STOP moteurs
    if (option == 1)
    {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 53 * 1000 / 100);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 49 * 1000 / 100);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, SET);
        osDelay(30);
    }else if (option == 2)
    {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 53 * 1000 / 100);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 49 * 1000 / 100);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
        osDelay(30);
    }
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);

    rotateCond = 1;
}




void prime_angle(void)
{
//	if((theta <= -3) && (theta >= -15))
//	{
//
//	}
//	else if((theta >= 3) && (theta <= 15))
//	{
//
//	}
//	if((theta <= -93) && (theta >= -105))
//		{
//
//		}
//		else if((theta >= 93) && (theta <= 105))
//		{
//
//		}
//	if((theta <= -183) && (theta >= -193))
//		{
//
//		}
//		else if((theta >= 183) && (theta <= 193))
//		{
//
//		}

	if((theta > 0) && (angle > 0))
	{
		theta_diff = angle - theta;
		yaw(theta_diff);

	}
	else if((theta < 0) && (angle < 0))
	{
		theta_diff = angle - theta;
		yaw(theta_diff);
	}


}








//void pitch(float distanceIN)
//{
//    float targetDistance = distanceRD + 0.88 * distanceIN;
//    float initialAzimuth = azimuthNAV;
//    uint32_t last_time = HAL_GetTick();
//
//    // Avancer
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, SET);
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, SET);
//
//    while(distanceRD < targetDistance)
//    {
//        uint32_t now = HAL_GetTick();
//        float dt = (now - last_time) / 1000.0f; // en secondes
//        last_time = now;
//
//        float error = azimuthNAV - initialAzimuth;
//        float correction = pid_compute(&pid_azimuth, error, dt);
//
//        // Ajuste les PWM
//        float base_pwm = 50.0;
//        float pwm_right = base_pwm - correction;
//        float pwm_left  = base_pwm + correction;
//
//        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_right * 1000 / 100);
//        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_left  * 1000 / 100);
//        HAL_Delay(50);
//    }
//
//    // Arrêt
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
//}
//
//void yaw(int angle_target)
//{
//    float target = azimuthNAV + angle_target;
//    float error = target - azimuthNAV;
//    uint32_t last_time = HAL_GetTick();
//
//    while(fabsf(error) > 2.0) // marge de tolérance
//    {
//        uint32_t now = HAL_GetTick();
//        float dt = (now - last_time) / 1000.0f;
//        last_time = now;
//
//        error = target - azimuthNAV;
//        float correction = pid_compute(&pid_yaw, error, dt);
//
//        float base_pwm = 40.0;
//        float pwm_right = base_pwm + correction;
//        float pwm_left  = base_pwm - correction;
//
//        // Tourner en place
//        if (angle_target > 0) {
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, SET);
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, SET);
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
//        } else {
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, SET);
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, SET);
//        }
//
//        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_right * 1000 / 100);
//        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_left  * 1000 / 100);
//        HAL_Delay(50);
//    }
//
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, RESET);
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, RESET);
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, RESET);
//    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, RESET);
//}



void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	mavlink_status_t status;
	mavlink_message_t msg;
	printf("Inside interruption\n\r");
	if(huart->Instance == USART1)
	{

		for (int i = 0 ;  i < sizeof(rxBuffer) ; i ++)
		{
			if(mavlink_parse_char(MAVLINK_COMM_0, rxBuffer[i], &msg, &status))
			{
				switch(msg.msgid)
				{
				case MAVLINK_MSG_ID_HEARTBEAT:
					printf("Heartbeat Recu \n\r");
				break;


				case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
					mavlink_local_position_ned_t pos;
					printf("Local pos ned file received\n\r");
					mavlink_msg_local_position_ned_decode(&msg, &pos);
					printf("Position properties\nX : %.2f\nY : %.2f\nZ : %.2f\n",pos.x, pos.y, pos.z);
					map[(int)pos.x][(int)pos.y] = 2;

					break;

				case MAVLINK_MSG_ID_VISION_POSITION_ESTIMATE:
					mavlink_vision_position_estimate_t posE;
					printf("Obstacle Pos received \n\r");
					mavlink_msg_vision_position_estimate_decode(&msg, &posE);
					map[(int)posE.x][(int)posE.y] = -1;

					break;

				case MAVLINK_MSG_ID_BATTERY_STATUS:
					mavlink_battery_status_t batts;
					printf("Battery status pack received \n\r");
					mavlink_msg_battery_status_decode(&msg, &batts);
					break;

				case MAVLINK_MSG_ID_COMMAND_INT:
                     mavlink_command_int_t cmd;
                     mavlink_msg_command_int_decode(&msg, &cmd);
                     printf("Command received : %d\n", cmd.command);
                     switch (cmd.command)
                     {
                     case MAV_CMD_NAV_WAYPOINT:
                       printf("Go to waypoint :\nLat : %f\nLon :%f\nAlt : %f",
                       cmd.x / 1E7, cmd.y / 1E7, cmd.z);
                     break;

                     case MAV_CMD_DO_SET_MODE:
                       printf("Changing the mode : %d\n", (int)cmd.param1);
                       break;

                     default:
                       printf("Unmanaged MAVLINK_MSG_ID_COMMAND_INT type\n\n");
                     break;
				     }

				break;

				case MAVLINK_MSG_ID_COMMAND_LONG:
                     mavlink_command_long_t lcmd;
                     mavlink_msg_command_long_decode(&msg, &lcmd);
                     printf("Command received : %d\n", lcmd.command);
                     switch (lcmd.command)
                     {
                     case MAV_CMD_REQUEST_MESSAGE:
                    	 switch ((int)lcmd.param1)
				         {
				         	 case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
				         		 // Do whatever processing you want IDC
				         		 // we responding to the request using infos in buffers
				         		 break;

				         	 case MAVLINK_MSG_ID_BATTERY_STATUS:
				         		 // en plus
				         		 break;

				         	 default:
				         		 printf("Default for now \n\r");
				         		 break;
				        }
                    	 break;

                    case MAV_CMD_NAV_WAYPOINT:
				         printf("Go to waypoint :\nLat : %f\nLon :%f\nAlt : %f\n",
				         lcmd.param5, lcmd.param6, lcmd.param7);
				         break;

				    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
				         printf("Returing to launch\n");
				         // do the necessary processing to go back home
				         break;

				    case MAV_CMD_DO_CHANGE_SPEED:
				         printf("Changing the speed : %f m/s\n",lcmd.param2);
				         break;

				    default:
				    	printf("Unmanaged type of messaeg yet \n\r");
				    	break;

                     }
                     break;

				}

			}

		}
        HAL_UART_Receive_IT(&huart1, rxBuffer, sizeof(rxBuffer));

	}
}



void lsm_init()
{
	uint8_t data[2];
//	Conifg de l'accelerometre
	data[0] = CTRL1_XL;
	data[1] = 0x40;
	HAL_I2C_Master_Transmit(&hi2c2, LSM_ADDR, data, 2, HAL_MAX_DELAY);

//	Config du gyroscope
	data[0] = CTRL2_G;
	data[1] = 0x40;
	HAL_I2C_Master_Transmit(&hi2c2, LSM_ADDR, data, 2, HAL_MAX_DELAY);

}



int16_t read_axis(uint8_t reg)
{
	uint8_t data[2];
	uint16_t value;

	HAL_I2C_Mem_Read(&hi2c2, LSM_ADDR, reg, 1, data, 2, HAL_MAX_DELAY);
	value = (int16_t)(data[1] << 8 | data[0]); // Convertir en 16 bits

	return value;
}


void calibrate_accelerometer() {
    int num_samples = 100;
    for (int i = 0; i < num_samples; i++) {
        offset_x += read_axis(OUTX_L_XL);
        offset_y += read_axis(OUTY_L_XL);
        offset_z += read_axis(OUTZ_L_XL);
        HAL_Delay(10);
    }
    offset_x /= num_samples;
    offset_y /= num_samples;
    offset_z /= num_samples;
}


void calibrate_gyroscope()
{
	int samples = 100;
	for (int i = 0 ; i < samples ; i++)
	{
		offset_G_x += read_axis(OUTX_L_G);
		offset_G_y += read_axis(OUTY_L_G);
		offset_G_z += read_axis(OUTZ_L_G);
		HAL_Delay(10);
	}
	offset_G_x /= samples;
	offset_G_y /= samples;
	offset_G_z /= samples;
}


void get_acceleration()
{

	acclx = 0.000061 * read_axis(OUTX_L_XL) * 9.81;
	accly = 0.000061 * read_axis(OUTY_L_XL) * 9.81;
	acclz = 0.000061 * read_axis(OUTZ_L_XL) * 9.81;
}

void get_inclinaison(void)
{

	incx = 0.00875 * (read_axis(OUTX_L_G) - offset_G_x);
	incy = 0.00875 * (read_axis(OUTY_L_G) - offset_G_y);
	incz = 0.00875 * (read_axis(OUTZ_L_G) - offset_G_z);

}


void low_passFilter(float new_value, float old_value, float alpha)
{
	theta = new_value * (1 - alpha) + alpha * old_value;
}

void precise_angle(float *theta)
{
    if(fabs(*theta) < 0.25)
    {
    	*theta = 0.0;
    }

    else if ( (*theta < 90.25) && (*theta > 89.75) )
    {
    	*theta = 90.0;
    }
    else if ( (*theta < -89.75) && (*theta > -90.25) )
        {
        	*theta = -90.0;
        }
    else if ( (*theta < 180.25) && (*theta > 179.75) )
        {
        	*theta = 180.0;
        }
    else if ( (*theta > -180.25) && (*theta < -179.75) )
        {
        	*theta = -180.0;
        }

}

void findNearestUnvisited(position_t currentPos, int *nearestX, int *nearestY)
{
    float distance, min_distance = -1;
    *nearestX = -1;
    *nearestY = -1;

    for (int i = 0; i < MAX_X; i++)
    {
        for (int j = 0; j < MAX_Y; j++)
        {
            if (map[i][j] == 0)
            {
                distance = sqrt(pow(myPos.x - i, 2) + pow(myPos.y - j, 2));
                if (min_distance == -1 || distance < min_distance)
                {
                    min_distance = distance;
                    *nearestX = i;
                    *nearestY = j;
                }
            }
        }
    }
}


// Fonction pour calculer la distance de Manhattan
int manhattanDistance(Node a, Node b) {
    return abs(a.x - b.x) + abs(a.y - b.y);
}

// Vérifie si une position est valide
int isValid(int x, int y, int rows, int cols, int grid[rows][cols]) {
    return (x >= 0 && x < rows && y >= 0 && y < cols && grid[x][y] != -1);
}

// Vérifie si deux nœuds sont égaux
int areNodesEqual(Node a, Node b) {
    return (a.x == b.x && a.y == b.y);
}

// A* Algorithm
Path aStar(int rows, int cols, int grid[rows][cols], Node start, Node goal) {
    int closedList[rows][cols];
    int openList[rows][cols];
    int gCost[rows][cols];
    int fCost[rows][cols];
    Node cameFrom[rows][cols];

    // Initialisation
    for (int i = 0; i < rows; i++) {
        for (int j = 0; j < cols; j++) {
            closedList[i][j] = 0;
            openList[i][j] = 0;
            gCost[i][j] = INT_MAX;
            fCost[i][j] = INT_MAX;
        }
    }

    gCost[start.x][start.y] = 0;
    fCost[start.x][start.y] = manhattanDistance(start, goal);
    openList[start.x][start.y] = 1;

    Node directions[4] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}}; // Droite, Bas, Gauche, Haut

    while (1) {
        Node current = { -1, -1 };
        int lowestF = INT_MAX;

        // Trouver le nœud avec le coût F le plus bas
        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < cols; j++) {
                if (openList[i][j] && fCost[i][j] < lowestF) {
                    lowestF = fCost[i][j];
                    current = (Node){i, j};
                }
            }
        }

        if (current.x == -1 && current.y == -1) {
            Path empty = { .size = 0 };
            return empty; // Aucun chemin trouvé
        }

        // Si le but est atteint
        if (areNodesEqual(current, goal)) {
            Path path;
            path.size = 0;

            while (!areNodesEqual(current, start)) {
                path.nodes[path.size++] = current;
                current = cameFrom[current.x][current.y];
            }
            path.nodes[path.size++] = start;

            // Inverser le chemin
            for (int i = 0; i < path.size / 2; i++) {
                Node temp = path.nodes[i];
                path.nodes[i] = path.nodes[path.size - i - 1];
                path.nodes[path.size - i - 1] = temp;
            }
            return path;
        }

        openList[current.x][current.y] = 0;
        closedList[current.x][current.y] = 1;

        // Vérifier les voisins
        for (int i = 0; i < 4; i++) {
            Node neighbor = {current.x + directions[i].x, current.y + directions[i].y};

            if (isValid(neighbor.x, neighbor.y, rows, cols, grid) && !closedList[neighbor.x][neighbor.y]) {
                int tentativeGCost = gCost[current.x][current.y] + 1;

                if (!openList[neighbor.x][neighbor.y]) {
                    openList[neighbor.x][neighbor.y] = 1;
                } else if (tentativeGCost >= gCost[neighbor.x][neighbor.y]) {
                    continue;
                }

                cameFrom[neighbor.x][neighbor.y] = current;
                gCost[neighbor.x][neighbor.y] = tentativeGCost;
                fCost[neighbor.x][neighbor.y] = gCost[neighbor.x][neighbor.y] + manhattanDistance(neighbor, goal);
            }
        }
    }
}


// Fonction de calcul de l’angle de rotation
float calculate_rotation_angle(Node current, Node next, Node prev)
{
    int dx1 = current.x - prev.x;
    int dy1 = current.y - prev.y;

    int dx2 = next.x - current.x;
    int dy2 = next.y - current.y;

    float dot = dx1 * dx2 + dy1 * dy2;
    float det = dx1 * dy2 - dy1 * dx2;

    float angle_rad = atan2(det, dot);
    return angle_rad * (180.0f / M_PI);
}



void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

	if((GPIO_Pin == GPIO_PIN_13) && (rotateCond))
	{
		if(condD){
//		printf("EXTI 13\n\n");
			distanceRD = distanceRD + 0.20724 / 2.0;
			}
		condD = !condD;
	}
}


void HMC5883L_Init(void) {
    uint8_t configA[2] = {0x00, 0x70}; // 8 échantillons @ 15Hz, Normal measurement
    uint8_t configB[2] = {0x01, 0x20}; // Gain = 1.3 Gauss
    uint8_t mode[2] = {0x02, 0x00};    // Continuous measurement mode
    // Écrire dans le registre reg_A
        if (HAL_I2C_Master_Transmit(&hi2c1, HMC5883L_ADDR, configA, 2, HAL_MAX_DELAY) != HAL_OK) {
            printf("Erreur : Impossible de configurer Reg_A\n");
        }

        // Écrire dans le registre reg_B
            if (HAL_I2C_Master_Transmit(&hi2c1, HMC5883L_ADDR, configB, 2, HAL_MAX_DELAY) != HAL_OK) {
                printf("Erreur : Impossible de configurer Reg_B\n");
            }


    // Écrire dans le registre de mode
    if (HAL_I2C_Master_Transmit(&hi2c1, HMC5883L_ADDR, mode, 2, HAL_MAX_DELAY) != HAL_OK) {
        printf("Erreur : Impossible de configurer le mode\n");
    }
}

void correct_magnetometer_2d(float raw[2], float corrected[2]) {
    float adjusted[2];

    // Appliquer l'offset
    adjusted[0] = raw[0] - offset[0]; // X corrigé
    adjusted[1] = raw[1] - offset[1]; // Y corrigé

    // Appliquer la matrice de transformation
    corrected[0] = transform[0][0] * adjusted[0] + transform[0][1] * adjusted[1];
    corrected[1] = transform[1][0] * adjusted[0] + transform[1][1] * adjusted[1];
}


void HMC5883L_ReadData(int16_t *x, int16_t *y, int16_t *z) {
    uint8_t data[6];
    uint8_t reg = 0x03; // Adresse du premier registre de données (X MSB)

    // Demander les données du capteur
    if (HAL_I2C_Master_Transmit(&hi2c1, HMC5883L_ADDR, &reg, 1, HAL_MAX_DELAY) != HAL_OK) {
        // Gestion d'erreur
        *x = *y = *z = 0; // Réinitialiser les valeurs en cas d'erreur
        printf("Transmit error \n");
        return;
    }

    // Recevoir les 6 octets de données (X, Z, Y)
    if (HAL_I2C_Master_Receive(&hi2c1, HMC5883L_ADDR, data, 6, HAL_MAX_DELAY) != HAL_OK) {
        // Gestion d'erreur
        *x = *y = *z = 0; // Réinitialiser les valeurs en cas d'erreur
        printf("Receive error \n");
        return;
    }

    // Combiner les octets MSB et LSB pour chaque axe
    *x = (int16_t)((data[0] << 8) | data[1]);
    *z = (int16_t)((data[2] << 8) | data[3]);
    *y = (int16_t)((data[4] << 8) | data[5]);
}

void update_Coordinates(void)
{
	coordinates.x = coordinates.x + distanceRD * cos(azimuthPos);
	coordinates.y = coordinates.y + distanceRD * sin(azimuthPos);
	xQueueSend(posQueueHandle, &coordinates, HAL_MAX_DELAY);
}



float pid_compute(PID* pid, float error, float dt)
{
    pid->integral += error * dt;
    float derivative = (error - pid->previous_error) / dt;
    pid->previous_error = error;
    return pid->Kp * error + pid->Ki * pid->integral + pid->Kd * derivative;
}














/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	  osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartMotionTask */
/**
* @brief Function implementing the motionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotionTask */
void StartMotionTask(void const * argument)
{
  /* USER CODE BEGIN StartMotionTask */
	printf("Motion Task\n\r");
	myPos.x = 0;
	myPos.y = 0;
	map[0][0] = 1;
	Node prev, current, next;
    current.x = 0; current.y = 0;
    next.x = 0; next.y = 1;

    // Init direction fictive (pour premier mouvement)
    int dx = next.x - current.x;
    int dy = next.y - current.y;
    prev.x = current.x - dx;
    prev.y = current.y - dy;
    angle = calculate_rotation_angle(current, next, prev);
    yaw(angle);
    osDelay(10);
//	theta_diff = angle - theta;
//	yaw(theta_diff);
//	last_theta = theta;
    pitch(1);
//    osDelay(10);
//    yaw(last_theta - theta);
    map[next.x][next.y] = 1;
	myPos.x = next.x;
	myPos.y = next.y;
	update_Coordinates();
	distanceRD = 0;


  /* Infinite loop */
	HAL_Delay(3000);
  for(;;)
  {
	switch (etat)
	{
	case 0: // Recherche de chemin
		printf("etat 0\n\n");
		findNearestUnvisited(myPos, &XP, &YP);
		Node goal = {XP, YP};
		Node start = {myPos.x, myPos.y};
		Path path = aStar(MAX_X, MAX_Y, map, start, goal);

		if (path.size > 0)
		{
		   printf("Chemin trouve :\n");
		   for (int i = 0; i < path.size; i++)
		   {
		      printf("(%d, %d)\n", path.nodes[i].x, path.nodes[i].y);
		   }
		} else {
		   printf("Aucun chemin trouve\n");
		}
		etat = 1;
		break;

	case 1: // Mouvement
//		printf("etat 1\n\n");
		if (path.size < 2)
		{
			printf("Pas de path retourne\n\n"); // Pas de chemin à suivre
		    etat = 0;
		}
	    for (int i = 1; i < path.size; ++i)
	    {

	        next = path.nodes[i];

	        angle = calculate_rotation_angle(current, next, prev);
//	        printf("angle calculated %.2f", angle);
	        yaw(angle);
	        osDelay(50);
//	    	theta_diff = angle - theta;
//	    	yaw(theta_diff);
//
//	    	last_theta = theta;
	        pitch(1);
//	        osDelay(10);
//	        yaw(last_theta - theta);
//	        printf("After pitch\n\n");
	        map[next.x][next.y] = 1;
	    	myPos.x = next.x;
	    	myPos.y = next.y;
	        prev = current;
	        current = next;
	        osDelay(100);
	    }
	    etat = 0;
		break;

	default:
		printf("Wrong value given to 'etat'\n\n");
		break;
	}
	osDelay(100);
  }
  /* USER CODE END StartMotionTask */
}

/* USER CODE BEGIN Header_StartVisionTask */
/**
* @brief Function implementing the visionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartVisionTask */
void StartVisionTask(void const * argument)
{
  /* USER CODE BEGIN StartVisionTask */
	printf("Vision task \n\r");
  /* Infinite loop */
  for(;;)
  {
//	  printf("inFor\n\r");
	  osDelay(50);
	  trigger_pull(3);
	  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_CC1);
	  osDelay(50);
	  trigger_pull(1);
	  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_CC1);
	  osDelay(50);
	  trigger_pull(2);
	  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_CC1);

  }
  /* USER CODE END StartVisionTask */
}

/* USER CODE BEGIN Header_StartPositionTask */
/**
* @brief Function implementing the positionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartPositionTask */
void StartPositionTask(void const * argument)
{
  /* USER CODE BEGIN StartPositionTask */
	mavlink_message_t msg;
	uint32_t time = 0;
	position_t pos;
	float x, y, z, vx, vy, vz;
	int len;

	mavlink_message_t msg2;
	float xo, yo, zo, convariance[21];
	convariance[0] = NAN;
	int len2;
	position_t pos2;

	// map stuff
	int i,j;
	int ib, jb;

  /* Infinite loop */
  for(;;)
  {
	  time = HAL_GetTick();
	  if (xQueueReceive(posQueueHandle, &pos, 10000) == pdPASS){
	  		  	 x = pos.x * 10;
	  		  	 y = pos.y * 10;
	  		  	 z = 0;
	  		  	 vx = 0;
	  		  	 vy = 0;
	  		  	 vz = 0;
	  		  	 i = 0;
	  		  	 j = 0;
	              map[i][j] = 1;

	  		  	  	mavlink_msg_local_position_ned_pack(1, 1, &msg, time, x, y, z, vx, vy, vz);
	  		  	  	 len = mavlink_msg_to_send_buffer(txBuffer, &msg);
	  		  	 if (osMutexWait(UartMutexHandle, osWaitForever) == osOK) {
	  		  	  	HAL_UART_Transmit(&huart1, (uint8_t *)txBuffer, len, HAL_MAX_DELAY);
//	  		  	  	printf("Mavlink position sent\n");
	  		  	  	osMutexRelease(UartMutexHandle);
	  		  	 }
	  }

	  time = HAL_GetTick();
	  if (xQueueReceive(obsQueueHandle, &pos2, 10000) == pdPASS){
	  	  		  	 xo = pos2.x * 10;
	  	  		  	 yo = pos2.y * 10;
	  	  		  	 zo = 0;

	  	  		  	 ib = 0;
	  	  		  	 jb = 0;
	  	  		  	 map[ib][jb] = -1;
	  	  		  		mavlink_msg_vision_position_estimate_pack(1, 2, &msg2, time, xo, yo, zo, 0, 0, 0, convariance, 0);
	  	  		  	  	 len2 = mavlink_msg_to_send_buffer(txBuffer, &msg2);
	  	  		  	if (osMutexWait(UartMutexHandle, osWaitForever) == osOK) {
	  	  		  	  	HAL_UART_Transmit(&huart1, (uint8_t *)txBuffer, len2, HAL_MAX_DELAY);
	  //	  		  	printf("Mavlink position sent\n");
	  	  		  	  	osMutexRelease(UartMutexHandle);
	  	  		  	}
	  	  }

	  	    osDelay(10);
  }
  /* USER CODE END StartPositionTask */
}

/* USER CODE BEGIN Header_StartOrientationTask */
/**
* @brief Function implementing the OrientationTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartOrientationTask */
void StartOrientationTask(void const * argument)
{
  /* USER CODE BEGIN StartOrientationTask */
  /* Infinite loop */
	last_time = HAL_GetTick(); // Initialisation
	int cp = 0;
	float dt;
  for(;;)
  {
	  	  	  	current_time = HAL_GetTick();
	  	        dt = (current_time - last_time) / 1000.0f; // ms → s
	  	        last_time = current_time; // Mise à jour du dernier timestamp


	  	        get_inclinaison(); // Récupérer les valeurs du gyroscope

	  //	        new_value += incz * dt; // Mise à jour de l'angle avec intégration correcte
	  	        theta += incz * dt;
	  	        theta = fmodf(theta, 360.0f);
	  //	        low_passFilter(new_value, last_theta, alpha);
	  	        cp ++;
	  	        precise_angle(&theta);
	  	        if (cp == 100)
	  	        {
	  	        printf("Angle de rotation : %.2f\n", theta);
	  	        cp = 0;
	  	        }

	  //	        last_theta = theta;
	  	        osDelay(10); // Garde un intervalle constant
  }
  /* USER CODE END StartOrientationTask */
}

/* USER CODE BEGIN Header_StartObsHandler */
/**
* @brief Function implementing the obstacleHandler thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartObsHandler */
void StartObsHandler(void const * argument)
{
  /* USER CODE BEGIN StartObsHandler */
	int obs_x, obs_y;            // Coordonnées de l'obstacle
    printf("Obstacle Handler Task démarrée.\n");
    position_t obsPos;
  /* Infinite loop */
  for(;;)
  {
	  // Convertir theta en radians

	          // Vérifier les capteurs de distance
	          if (distanceF < OBSTACLE_THRESHOLD) {
	              // Obstacle détecté en face
	              printf("Obstacle détecté en face à %.2f cm.\n", distanceF);

	              // Calculer la position de l'obstacle en fonction de l'orientation
	              obs_x = (int)(current_x + distanceF * cos(azimuthPos) / 10.0f);
	              obs_y = (int)(current_y + distanceF * sin(azimuthPos) / 10.0f);
	              obsPos.x = obs_x;
	              obsPos.y = obs_y;
	              xQueueSend(obsQueueHandle, &obsPos, HAL_MAX_DELAY);

	              // Protéger l'accès à la carte
	              if (xSemaphoreTake(mapMutexHandle, portMAX_DELAY) == pdTRUE) {
	                  // Marquer l'obstacle sur la carte
	                  if (obs_x >= 0 && obs_x < MAX_X && obs_y >= 0 && obs_y < MAX_Y) {
	                      map[obs_x][obs_y] = -1; // -1 représente un obstacle
	                      printf("Obstacle marqué sur la carte à (%d, %d).\n", obs_x, obs_y);
	                      etat =  0;
	                  }
	                  xSemaphoreGive(mapMutexHandle);
	              }
	          }

	          if (distanceL < OBSTACLE_THRESHOLD) {
	              // Obstacle détecté à gauche
	              printf("Obstacle détecté à gauche à %.2f cm.\n", distanceL);

	              // Calculer la position de l'obstacle à gauche
	              obs_x = (int)(current_x + distanceL * cos(azimuthPos + M_PI_2) / 10.0f); // +90° en radians
	              obs_y = (int)(current_y + distanceL * sin(azimuthPos + M_PI_2) / 10.0f);
	              obsPos.x = obs_x;
	              obsPos.y = obs_y;
	              xQueueSend(obsQueueHandle, &obsPos, HAL_MAX_DELAY);
	              // Protéger l'accès à la carte
	              if (xSemaphoreTake(mapMutexHandle, portMAX_DELAY) == pdTRUE) {
	                  // Marquer l'obstacle sur la carte
	                  if (obs_x >= 0 && obs_x < MAX_X && obs_y >= 0 && obs_y < MAX_Y) {
	                      map[obs_x][obs_y] = -1; // -1 représente un obstacle
	                      printf("Obstacle marqué sur la carte à (%d, %d).\n", obs_x, obs_y);
	                  }
	                  xSemaphoreGive(mapMutexHandle);
	              }
	          }

	          if (distanceR < OBSTACLE_THRESHOLD) {
	              // Obstacle détecté à droite
	              printf("Obstacle détecté à droite à %.2f cm.\n", distanceR);

	              // Calculer la position de l'obstacle à droite
	              obs_x = (int)(current_x + distanceR * cos(azimuthPos - M_PI_2) / 10.0f); // -90° en radians
	              obs_y = (int)(current_y + distanceR * sin(azimuthPos - M_PI_2) / 10.0f);
	              obsPos.x = obs_x;
	              obsPos.y = obs_y;
	              xQueueSend(obsQueueHandle, &obsPos, HAL_MAX_DELAY);
	              // Protéger l'accès à la carte
	              if (xSemaphoreTake(mapMutexHandle, portMAX_DELAY) == pdTRUE) {
	                  // Marquer l'obstacle sur la carte
	                  if (obs_x >= 0 && obs_x < MAX_X && obs_y >= 0 && obs_y < MAX_Y) {
	                      map[obs_x][obs_y] = -1; // -1 représente un obstacle
	                      printf("Obstacle marqué sur la carte à (%d, %d).\n", obs_x, obs_y);
	                  }
	                  xSemaphoreGive(mapMutexHandle);
	              }
	          }

    osDelay(10);
  }
  /* USER CODE END StartObsHandler */
}

/* USER CODE BEGIN Header_StartCompass */
/**
* @brief Function implementing the CompassTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCompass */
void StartCompass(void const * argument)
{
  /* USER CODE BEGIN StartCompass */
	int16_t mag_x, mag_y, mag_z;
	float RX, RY, RZ,  gain = 1090.0;
	int cpt = 0;
	float raw[2];
	printf("HMC Start\n\n");

  /* Infinite loop */
  for(;;)
  {
	  	  HMC5883L_ReadData(&mag_x, &mag_y, &mag_z);
	  	  RX  = mag_x / gain; RY = mag_y / gain ; RZ = mag_z / gain;
	  	  raw[0] = RX ; raw[1] = RY;
	  	  correct_magnetometer_2d(raw, correctedData);

	  	  azimuthNAV = atan2((float)correctedData[1], (float)correctedData[0]) * (180.0 / M_PI) - 10; // Pour avoir 0 en EST
	  	  azimuthPos = atan2((float)correctedData[1], (float)correctedData[0]);
	  //	  	  azimuthNAV = atan2((float)RY, (float)RX) * (180.0 / M_PI);

	  	  if (azimuthNAV < 0)
	  		  {
	  		  azimuthNAV += 360.0;
	  		  }
	  	  else if (azimuthNAV > 360)
	  		  {
	  			  azimuthNAV -= 360;
	  		  }
	  	  cpt ++;
	  	  if (cpt == 1)
	  	  {
	  //		  printf("[%d, %d, %d],\n", mag_x, mag_y, mag_z);
	  //		  printf("X: %d, Y: %d, Z: %d, azimuthNAV: %.2f\n", mag_x, mag_y, mag_z, azimuthNAV);
	  //	  		  printf("[%f, %f, %f],\n",correctedData[0], correctedData[1], RZ);
	  //	  		  printf("[%f, %f, %f],\n",RX, RY, RZ);
	  		  printf("L'azimuthNAV %.2f\n", azimuthNAV);
	  		  cpt = 0;
	  	  }

    osDelay(10);
  }
  /* USER CODE END StartCompass */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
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

#ifdef  USE_FULL_ASSERT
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
