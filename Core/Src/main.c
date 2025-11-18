/* USER CODE BEGIN Header */
/**
 * DMA TEST(INI BISAAAA)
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
//#include "ecg_dummy.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    int dataPoint;
    int peak;
    int asys;
//    uint32_t processTime;
} SampleMsg;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SAMPLES_PER_PROCESS 2
#define ADC_BUFFER_SIZE SAMPLES_PER_PROCESS

#define lpfBufferSize 30
#define hpfBufferSize 48
#define derivBufferSize 5
#define mwiWindowSize 16
#define REFRACTORY_PERIOD_SAMPLES 40
#define MSG_QUEUE_SIZE 256
#define ASYSTOLE_TIMEOUT_SEC 4
#define SAMPLING_RATE 300
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */

static SampleMsg msgQueue[MSG_QUEUE_SIZE];
static volatile uint16_t head = 0, tail = 0;
volatile int asystoleFlag = 0;

//Variable process time
volatile uint32_t processStart = 0;
volatile uint32_t processEnd = 0;
volatile uint32_t processTime = 0;

// Buffer DMA utama
uint16_t adcBuffer[ADC_BUFFER_SIZE];
static volatile uint32_t totalSampleCount = 0;
static volatile uint32_t adcReadIndex = 0;
static volatile uint8_t newDataReady = 0;

int lpf_buffer[lpfBufferSize] = {0};
int lpfPtr = 0;
long lpf_y1 = 0, lpf_y2 = 0;

int hpf_buffer[hpfBufferSize] = {0};
int hpfPtr = 0;
long hpf_y1 = 0;

//Derivative Variables
int deriv_buffer[derivBufferSize] = {0};
int derivPtr = 0;

int mwi_buffer[mwiWindowSize] = {0};
int mwiPtr = 0;

long mwiSum = 0;
int spki = 0, npki = 0;
int threshold1 = 0, threshold2 = 0;
int sample_count = 0;
int refractory_period = 0;
int lastQrs = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
void panTompkins_init(void);
int lowPassFilter(int input);
int highPassFilter(int input);
int derivFilter(int input);
int squaring(int input);
int movingWindowIntegration(int input);
int peakDetection(int input);
int checkAsystole(int peak);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief Low-pass filter implementation for Pan-Tompkins algorithm
 * @param input Raw ADC sample
 * @return Filtered sample
 */

int lowPassFilter(int input) {
    long y0;

    int x9  = lpf_buffer[(lpfPtr + lpfBufferSize - 9) % lpfBufferSize];
    int x18 = lpf_buffer[(lpfPtr + lpfBufferSize - 18) % lpfBufferSize];

    y0 = 2*lpf_y1 - lpf_y2 + input - 2*x9 + x18;

    lpf_y2 = lpf_y1;
    lpf_y1 = y0;

    lpf_buffer[lpfPtr] = input;
    lpfPtr = (lpfPtr + 1) % lpfBufferSize;

    return (int)(y0 >> 5);
}


/**
 * @brief High-pass filter implementation for Pan-Tompkins algorithm
 * @param input Low-pass filtered sample
 * @return Filtered sample
 */
int highPassFilter(int input) {
    long y0;
    int x16Ptr = (hpfPtr + hpfBufferSize - 16) % hpfBufferSize;
    int x17Ptr = (hpfPtr + hpfBufferSize - 17) % hpfBufferSize;
    int x32Ptr = (hpfPtr + hpfBufferSize - 32) % hpfBufferSize;

    y0 = hpf_y1 - (input/32) + hpf_buffer[x16Ptr] - hpf_buffer[x17Ptr] + (hpf_buffer[x32Ptr]/32);
    hpf_y1 = y0;
    hpf_buffer[hpfPtr] = input;
    hpfPtr = (hpfPtr + 1) % hpfBufferSize;

    return (int)(y0);
}

/**
 * @brief Derivative filter implementation
 * @param input High-pass filtered sample
 * @return Derivative value
 */
int derivFilter(int input) {
    long y0;
    int x1Ptr = (derivPtr + derivBufferSize - 1) % derivBufferSize;
    int x3Ptr = (derivPtr + derivBufferSize - 3) % derivBufferSize;
    int x4Ptr = (derivPtr + derivBufferSize - 4) % derivBufferSize;
    y0 = 2 * input + deriv_buffer[x1Ptr] - deriv_buffer[x3Ptr] - 2 * deriv_buffer[x4Ptr];
    deriv_buffer[derivPtr] = input;
    derivPtr = (derivPtr + 1) % derivBufferSize;
    return (int)(y0 >> 3);
}

/**
 * @brief Squaring function for Pan-Tompkins algorithm
 * @param input Derivative sample
 * @return Squared value
 */
int squaring(int input) {
    return (input * input) >> 5;
}

/**
 * @brief Moving window integration
 * @param input Squared sample
 * @return Integrated value
 */
int movingWindowIntegration(int input) {
    int oldInput = mwi_buffer[mwiPtr];
    mwiSum -= oldInput;
    mwiSum += input;
    mwi_buffer[mwiPtr] = input;
    mwiPtr = (mwiPtr + 1) % mwiWindowSize;

    if (mwiWindowSize > 0) {
        return (int)(mwiSum / mwiWindowSize);
    } else {
        return (int)mwiSum;
    }
}

/**
 * @brief QRS peak detection using adaptive thresholds
 * @param input Moving window integrated sample
 * @return 1 if peak detected, 0 otherwise
 */
int peakDetection(int mwi)
{
    static int prev = 0;
    static int rising = 0;
    static int peak_val = 0;
    static int SPKI = 0;
    static int NPKI = 0;
    static int TH = 1500;
    static int refractory = 0;
    static int sample = 0;
    sample++;

    if (refractory > 0) {
        refractory--;
        prev = mwi;
        return 0;
    }

    if (mwi > prev) {
        if (!rising && mwi > TH) {
            rising = 1;
            peak_val = mwi;
        } else if (rising && mwi > peak_val) {
            peak_val = mwi;
        }
    }

    if (rising && mwi < prev) {
        rising = 0;
        SPKI = (7 * SPKI + peak_val) / 8;
        TH = NPKI + (SPKI - NPKI) / 4;
        refractory = 60;
        prev = mwi;
        return 1;
    }

    if (!rising && mwi > NPKI) {
        NPKI = (7 * NPKI + mwi) / 8;
        TH = NPKI + (SPKI - NPKI) / 4;
    }

    prev = mwi;
    return 0;
}

/**
 * @brief Initialize Pan-Tompkins algorithm variables
 */
void panTompkins_init(void) {
    memset(hpf_buffer, 0, sizeof(hpf_buffer));
    memset(lpf_buffer, 0, sizeof(lpf_buffer));
    memset(deriv_buffer, 0, sizeof(deriv_buffer));
    memset(mwi_buffer, 0, sizeof(mwi_buffer));
    hpfPtr = lpfPtr = derivPtr = mwiPtr = 0;
    hpf_y1 = lpf_y1 = lpf_y2 = mwiSum = 0;
    spki = 20;
    npki = 10;
    threshold1 = npki + ((spki - npki) / 4);
    threshold2 = threshold1 / 2;
    sample_count = 0;
    refractory_period = 0;
    lastQrs = 0;
}

/**
 * @brief Add processed sample to message queue
 * @param mwi Moving window integrated value
 * @param peak Peak detection result
 * @param idx Sample index
 */
void enqueueMsg(int dataPoint, int rpeak, int asys) {
    uint16_t next = (head + 1) % MSG_QUEUE_SIZE;
    if (next != tail) {
        msgQueue[head] = (SampleMsg){dataPoint, rpeak, asys};
        head = next;
    }
}


int checkAsystole(int peak) {
    static uint32_t lastPeakSample = 0;
    static int initialized = 0;

    if (!initialized) {
        lastPeakSample = totalSampleCount;
        initialized = 1;
    }

    if (peak) {

        lastPeakSample = totalSampleCount;
        asystoleFlag = 0;
        return 0;
    } else {

        uint32_t samplesForTimeout = ASYSTOLE_TIMEOUT_SEC * SAMPLING_RATE;

        if ((totalSampleCount - lastPeakSample) >= samplesForTimeout) {
            asystoleFlag = 1;
            return 1;
        } else {
            return 0;
        }
    }
}
/**
 * @brief ADC conversion complete callback
 * @param hadc ADC handle
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1) {
        newDataReady = 1;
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
    MX_ADC1_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();

    /* USER CODE BEGIN 2 */
    panTompkins_init();
    HAL_TIM_Base_Start(&htim2);
    HAL_TIM_Base_Start(&htim3);

    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adcBuffer, SAMPLES_PER_PROCESS);
    //uint32_t lastTick = 0;
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1) {
        if (newDataReady) {
//            uint32_t startTime = HAL_GetTick();

            newDataReady = 0;

            for (int i = 0; i < SAMPLES_PER_PROCESS; i++) {
                uint16_t raw = adcBuffer[(adcReadIndex + i) % ADC_BUFFER_SIZE];
                int lpf_out = lowPassFilter(raw);
                int hpf_out = highPassFilter(lpf_out);
                int deriv_out = derivFilter(hpf_out);
                int sq_out = squaring(deriv_out);
                int mwi_out = movingWindowIntegration(sq_out);
                int peakDetection_out = peakDetection(mwi_out);
                int ifAsystole = checkAsystole(peakDetection_out);

//                uint32_t processingTime = HAL_GetTick() - startTime;
                enqueueMsg(hpf_out, peakDetection_out, ifAsystole);
            }

            totalSampleCount += SAMPLES_PER_PROCESS;
            adcReadIndex = (adcReadIndex + SAMPLES_PER_PROCESS) % ADC_BUFFER_SIZE;
        }

        if (tail != head) {
            SampleMsg msg = msgQueue[tail];
            tail = (tail + 1) % MSG_QUEUE_SIZE;

            char buf[64];
            int len = snprintf(buf, sizeof(buf), "%d,%d,%d\r\n",
                              msg.dataPoint, msg.peak, msg.asys);
            HAL_UART_Transmit(&huart1, (uint8_t*)buf, len, HAL_MAX_DELAY);
            HAL_UART_Transmit(&huart2, (uint8_t*)buf, len, HAL_MAX_DELAY);
        }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_28CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 8399;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 32;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 499;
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
  sConfigOC.Pulse = 250;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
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
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
