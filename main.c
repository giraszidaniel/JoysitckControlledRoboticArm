/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "cmsis_os.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/*
   Léptetőmotor kivezetések.
   Ezek a feltöltött kódod szerinti pinek.
*/
#define IN1_PIN     GPIO_PIN_5
#define IN1_PORT    GPIOA

#define IN2_PIN     GPIO_PIN_6
#define IN2_PORT    GPIOA

#define IN3_PIN     GPIO_PIN_9
#define IN3_PORT    GPIOA

#define IN4_PIN     GPIO_PIN_5
#define IN4_PORT    GPIOB

/*
   Szervó PWM beállítások.
   TIM2 legyen 1 MHz időalapú:
   Prescaler = 83, ha a timer clock 84 MHz.
   Period = 19999 -> 20 ms periódus.
*/
#define SERVO_MIN_US       500
#define SERVO_MAX_US       2500
#define SERVO_MAX_ANGLE    180

/*
   Joystick holtzóna.
   12 bites ADC esetén kb. 0–4095 tartomány.
*/
#define JOY_LOW_LIMIT      1800
#define JOY_HIGH_LIMIT     2300

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* Task handles */
osThreadId_t ServoTaskHandle;
osThreadId_t StepperTaskHandle;
osThreadId_t UartTaskHandle;

/* Task attributes */
const osThreadAttr_t ServoTask_attributes = {
  .name = "ServoTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

const osThreadAttr_t StepperTask_attributes = {
  .name = "StepperTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

const osThreadAttr_t UartTask_attributes = {
  .name = "UartTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* USER CODE BEGIN PV */

volatile uint32_t readvalue[2];

volatile uint16_t xvalue = 0;
volatile uint16_t yvalue = 0;
volatile uint8_t button_state = 0;

volatile uint8_t servo1_angle = 90;
volatile uint8_t servo2_angle = 90;
volatile uint8_t servo3_angle = 90;

char buffer[128];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);

void StartServoTask(void *argument);
void StartStepperTask(void *argument);
void StartUartTask(void *argument);

/* USER CODE BEGIN PFP */

void Set_Servo_Angle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t angle);
void Stepper_Step(int8_t direction);
void Stepper_Off(void);

/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

const uint8_t step_sequence[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1}
};

void Set_Servo_Angle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t angle)
{
    if (angle > SERVO_MAX_ANGLE)
    {
        angle = SERVO_MAX_ANGLE;
    }

    uint32_t pulse = SERVO_MIN_US +
                     ((uint32_t)angle * (SERVO_MAX_US - SERVO_MIN_US)) / SERVO_MAX_ANGLE;

    __HAL_TIM_SET_COMPARE(htim, channel, pulse);
}

void Stepper_SetPins(const uint8_t step[4])
{
    HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, step[0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, step[1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN3_PORT, IN3_PIN, step[2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN4_PORT, IN4_PIN, step[3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Stepper_Off(void)
{
    HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN3_PORT, IN3_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN4_PORT, IN4_PIN, GPIO_PIN_RESET);
}

void Stepper_Step(int8_t direction)
{
    static uint8_t index = 0;

    if (direction > 0)
    {
        index++;
        if (index >= 8)
        {
            index = 0;
        }
    }
    else if (direction < 0)
    {
        if (index == 0)
        {
            index = 7;
        }
        else
        {
            index--;
        }
    }
    else
    {
        Stepper_Off();
        return;
    }

    Stepper_SetPins(step_sequence[index]);
}

/* USER CODE END 0 */

int main(void)
{
  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();

  /* USER CODE BEGIN 2 */

  /*
     ADC DMA indítása:
     readvalue[0] = ADC channel 0, joystick X
     readvalue[1] = ADC channel 1, joystick Y
  */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)readvalue, 2);

  /*
     Három szervo PWM csatorna indítása.
     CubeMX-ben TIM2 CH1, CH2, CH3 legyen PWM Generation módban.
  */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);

  /*
     TIM3 szabadon használható lenne mikroszekundumos időzítésre,
     de ebben a verzióban a léptetőmotor osDelay alapú taskból megy.
  */
  HAL_TIM_Base_Start(&htim3);

  Set_Servo_Angle(&htim2, TIM_CHANNEL_2, 90);
  Set_Servo_Angle(&htim3, TIM_CHANNEL_1, 90);
  Set_Servo_Angle(&htim3, TIM_CHANNEL_3, 90);

  Stepper_Off();

  /* USER CODE END 2 */

  osKernelInitialize();

  ServoTaskHandle = osThreadNew(StartServoTask, NULL, &ServoTask_attributes);
  StepperTaskHandle = osThreadNew(StartStepperTask, NULL, &StepperTask_attributes);
  UartTaskHandle = osThreadNew(StartUartTask, NULL, &UartTask_attributes);

  osKernelStart();

  while (1)
  {
  }
}

/**
  * @brief System Clock Configuration
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 |
                                RCC_CLOCKTYPE_PCLK2;

  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;

  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;

  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;

  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  *
  * TIM2:
  * Prescaler = 83  -> 1 MHz timer tick, ha TIM clock = 84 MHz
  * Period = 19999  -> 20 ms PWM periódus
  */
static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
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
  sConfigOC.Pulse = 1500;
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

  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_TIM_MspPostInit(&htim2);
}

/**
  * @brief TIM3 Initialization Function
  */
static void MX_TIM3_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC =  {0};
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    {
      Error_Handler();
    }
    /* CSATORNA 3 konfiguráció -> PC8 (Gombos szervó) */
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
    {
       Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim3);
}

/**
  * @brief USART2 Initialization Function
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;

  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();

  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);

  /*
     Léptetőmotor kimenetek:
     PA5, PA6, PA9, PB5
  */
  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*
     PA8 gomb.
     Pull-up mellett lenyomva GPIO_PIN_RESET.
  */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*
     PC10 és PC11 opcionális gomb bemenetek.
     Itt sima inputként vannak kezelve, nem interruptként.
  */
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  /* PC8 láb -> TIM3_CH3 Alternatív Funkció (Gombos Szervó) */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/**
  * @brief Servo task
  *
  * 3 szervo kezelése:
  * Servo 1 -> TIM2 CH1
  * Servo 2 -> TIM2 CH2
  * Servo 3 -> TIM2 CH3
  *
  * Példa vezérlés:
  * Joystick X -> Servo 1
  * Joystick Y -> Servo 2
  * PA8 gomb   -> Servo 3
  */
void StartServoTask(void *argument)
{
  for (;;)
  {
    xvalue = (uint16_t)readvalue[0];
    yvalue = (uint16_t)readvalue[1];
    button_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);

    /*
       Servo 1: joystick X tengely
    */
    if (xvalue < JOY_LOW_LIMIT)
    {
      if (servo1_angle > 0)
      {
        servo1_angle--;
      }
    }
    else if (xvalue > JOY_HIGH_LIMIT)
    {
      if (servo1_angle < 180)
      {
        servo1_angle++;
      }
    }

    /*
       Servo 2: joystick Y tengely
    */
    if (yvalue < JOY_LOW_LIMIT)
    {
      if (servo2_angle > 0)
      {
        servo2_angle--;
      }
    }
    else if (yvalue > JOY_HIGH_LIMIT)
    {
      if (servo2_angle < 180)
      {
        servo2_angle++;
      }
    }

    /*
       Servo 3: gomb alapján.
       PA8 pull-up: lenyomva RESET.
    */
    if (button_state == GPIO_PIN_RESET)
    {
      servo3_angle = 180;
    }
    else
    {
      servo3_angle = 0;
    }

    Set_Servo_Angle(&htim2, TIM_CHANNEL_2, servo1_angle);
    Set_Servo_Angle(&htim3, TIM_CHANNEL_1, servo2_angle);
    Set_Servo_Angle(&htim3, TIM_CHANNEL_3, servo3_angle);

    osDelay(20);
  }
}

/**
  * @brief Stepper task
  *
  * Léptetőmotor külön taskban.
  * Példában PC10 és PC11 gombbal vezéreljük:
  * PC10 lenyomva -> egyik irány
  * PC11 lenyomva -> másik irány
  *
  * Ha inkább joystickkal akarod vezérelni,
  * akkor a PC10/PC11 részt kicserélheted readvalue[0] vagy readvalue[1] alapjánira.
  */
void StartStepperTask(void *argument)
{
  GPIO_PinState pc10_state;
  GPIO_PinState pc11_state;

  for (;;)
  {
    pc10_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_10);
    pc11_state = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11);

    if (pc10_state == GPIO_PIN_RESET)
    {
      Stepper_Step(1);
      osDelay(3);
    }
    else if (pc11_state == GPIO_PIN_RESET)
    {
      Stepper_Step(-1);
      osDelay(3);
    }
    else
    {
      Stepper_Off();
      osDelay(10);
    }
  }
}

/**
  * @brief UART debug task
  */
void StartUartTask(void *argument)
{
  for (;;)
  {
    snprintf(buffer,
             sizeof(buffer),
             "X: %u, Y: %u, S1: %u, S2: %u, S3: %u, Button: %u\r\n",
             xvalue,
             yvalue,
             servo1_angle,
             servo2_angle,
             servo3_angle,
             button_state);

    HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), 50);

    osDelay(500);
  }
}

/**
  * @brief Period elapsed callback in non blocking mode
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
}

/**
  * @brief Error Handler
  */
void Error_Handler(void)
{
  __disable_irq();

  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
}

#endif
