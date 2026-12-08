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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart6_tx;


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);

/* USER CODE BEGIN PV */
/* ---- Debug ---- */
static char msg[128];
int n;

/* ---- NRF / joystick ---- */
const uint8_t NRF_DIRECCION[5] = { 'A', 'U', 'T', 'O', '1' };
static Paquete_t paq;
static uint32_t paquetes = 0;               // paquetes NRF por segundo

static int16_t velocidad_motor_a = 0;       // -100..100, para el debug
static int16_t velocidad_motor_b = 0;

volatile uint8_t  flag_1s = 0;              // lo pone la ISR de TIM4
volatile uint16_t cnt_failsafe = 0;         // lo decrementa la ISR de TIM4

/* ---- Máquina de estados ---- */
typedef enum
{
    EST_INICIO = 0,     // arranque: motores frenados
    EST_SIN_SENAL,      // no llegan paquetes del Nano: frenado (failsafe)
    EST_MANUAL,         // manejo normal con el joystick
    EST_FRENO           // botón del joystick apretado: freno activo
} Estado_t;

static Estado_t estado = EST_INICIO;
static const char *nombre_estado[] = { "INICIO", "SIN_SENAL", "MANUAL", "FRENO" };
static uint8_t paquete_nuevo = 0;           // 1 si en esta vuelta del while llegó un paquete

/* ---- LiDAR ---- */
static uint8_t  lidar_dma[LIDAR_DMA_LEN];   // buffer circular que llena el DMA
static uint16_t lidar_tail = 0;             // hasta dónde ya procesamos

static uint8_t  pkt[10 + 3 * 255];          // paquete del LiDAR en armado
static uint16_t pkt_idx = 0;
static uint16_t pkt_len = 0;

static uint16_t dist_mm[LIDAR_PUNTOS];      // vuelta en construcción (0 = sin medida)
static uint8_t  trama_tx[TRAMA_LEN];        // vuelta completa lista para el ESP

static uint32_t vueltas = 0;                // vueltas por segundo
static uint32_t vueltas_env = 0;            // vueltas enviadas al ESP por segundo
static uint32_t errores_cs = 0;             // paquetes con checksum malo

/* ---- Prototipos (las funciones están en USER CODE 4) ---- */
static int16_t joystick_a_porcentaje(int16_t valor);
static void motor_set(TIM_HandleTypeDef *htim, uint32_t canal_adelante,
                      uint32_t canal_atras, int16_t velocidad, uint8_t invertir);
static void motores_frenar(void);
static void procesar_joystick(const Paquete_t *comando);
static void cambiar_estado(Estado_t nuevo);
static void lidar_iniciar(void);
static void lidar_procesar(void);

/* USER CODE END PV */


/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();

  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim4);              // tick de 1 ms con interrupción

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);   // PWM motores (duty 0 = frenados)
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

  if (nrf_init_rx())
      HAL_UART_Transmit(&huart2, (uint8_t *)"NRF OK\r\n", 8, 10);
  else
      HAL_UART_Transmit(&huart2, (uint8_t *)"NRF NO RESPONDE\r\n", 17, 10);

  lidar_iniciar();                            // DMA circular + comando de escaneo
  HAL_UART_Transmit(&huart2, (uint8_t *)"LIDAR iniciado\r\n", 16, 10);
  
  /* USER CODE END 2 */

  /* Infinite loop */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
  /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ==== Tareas que corren siempre, en cualquier estado ==== */

    /* LiDAR: procesa lo que trajo el DMA y manda cada vuelta al ESP */
    lidar_procesar();

    /* Entrada: ¿llegó un paquete del joystick? */
    paquete_nuevo = 0;
    if (nrf_hay_dato())
    {
        nrf_leer((uint8_t *)&paq, sizeof(paq));
        paquetes++;
        cnt_failsafe = 250;                   // 250 ms de margen
        paquete_nuevo = 1;
    }

    /* ==== Máquina de estados ==== */
    switch (estado)
    {
    case EST_INICIO:
        cambiar_estado(EST_SIN_SENAL);        // arranca frenado hasta que haya señal
        break;

    case EST_SIN_SENAL:
        if (paquete_nuevo)
            cambiar_estado(EST_MANUAL);
        break;

    case EST_MANUAL:
        if (cnt_failsafe == 0)
            cambiar_estado(EST_SIN_SENAL);
        else if (paq.boton)
            cambiar_estado(EST_FRENO);
        else if (paquete_nuevo)
            procesar_joystick(&paq);          // maneja con el joystick
        break;

    case EST_FRENO:
        if (cnt_failsafe == 0)
            cambiar_estado(EST_SIN_SENAL);
        else if (paquete_nuevo && !paq.boton)
            cambiar_estado(EST_MANUAL);       // soltó el botón
        break;

    default:
        cambiar_estado(EST_SIN_SENAL);        // estado inválido: lo más seguro
        break;
    }

    /* ==== Resumen por USB cada 1 s ==== */
    if (flag_1s)
    {
        flag_1s = 0;

        n = snprintf(msg, sizeof(msg),
                     "[%s] x=%d y=%d b=%u ma=%d mb=%d %lu pkt/s | LIDAR %lu v/s %lu env %lu err\r\n",
                     nombre_estado[estado], paq.x, paq.y, paq.boton,
                     velocidad_motor_a, velocidad_motor_b, paquetes,
                     vueltas, vueltas_env, errores_cs);
        if (n >= (int)sizeof(msg)) n = sizeof(msg) - 1;
        HAL_UART_Transmit(&huart2, (uint8_t *)msg, n, 20);

        paquetes = 0;
        vueltas = 0;
        vueltas_env = 0;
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  htim2.Init.Prescaler = TIM_PSC;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = PWM_ARR;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  htim3.Init.Prescaler = TIM_PSC;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = PWM_ARR;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = TIM_PSC;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = TICK_ARR;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  huart1.Init.BaudRate = _BAUDRATE;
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
  huart2.Init.BaudRate = _BAUDRATE_DEBUG;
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
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = _BAUDRATE;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : NRF_CE_Pin */
  GPIO_InitStruct.Pin = NRF_CE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(NRF_CE_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : NRF_CSN_Pin */
  GPIO_InitStruct.Pin = NRF_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(NRF_CSN_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ======================================================================
 *  MOTORES (L9110S) - misma lógica que el código probado con el Nano
 * ====================================================================== */

/* Joystick (-512..511) -> porcentaje (-100..100), con zona muerta */
static int16_t joystick_a_porcentaje(int16_t valor)
{
    int32_t limitado = valor;

    if (limitado > 511) limitado = 511;
    if (limitado < -512) limitado = -512;

    if ((limitado >= -JOYSTICK_DEADZONE) &&
        (limitado <= JOYSTICK_DEADZONE))
        return 0;

    if (limitado > 0)
        return (int16_t)(((limitado - JOYSTICK_DEADZONE) * 100) /
                         (511 - JOYSTICK_DEADZONE));

    return (int16_t)(((limitado + JOYSTICK_DEADZONE) * 100) /
                     (512 - JOYSTICK_DEADZONE));
}

/* velocidad -100..100: el signo da el sentido, el valor el duty */
static void motor_set(TIM_HandleTypeDef *htim, uint32_t canal_adelante,
                      uint32_t canal_atras, int16_t velocidad, uint8_t invertir)
{
    if (velocidad > 100) velocidad = 100;
    if (velocidad < -100) velocidad = -100;
    if (invertir) velocidad = -velocidad;

    if (velocidad > 0)
    {
        __HAL_TIM_SET_COMPARE(htim, canal_adelante, (uint16_t)velocidad);
        __HAL_TIM_SET_COMPARE(htim, canal_atras, 0);
    }
    else if (velocidad < 0)
    {
        __HAL_TIM_SET_COMPARE(htim, canal_adelante, 0);
        __HAL_TIM_SET_COMPARE(htim, canal_atras, (uint16_t)(-velocidad));
    }
    else                                          /* rueda libre */
    {
        __HAL_TIM_SET_COMPARE(htim, canal_adelante, 0);
        __HAL_TIM_SET_COMPARE(htim, canal_atras, 0);
    }
}

/* Freno activo: las dos entradas de cada motor en alto */
static void motores_frenar(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, MOTOR_BRAKE_DUTY);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, MOTOR_BRAKE_DUTY);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, MOTOR_BRAKE_DUTY);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, MOTOR_BRAKE_DUTY);
    velocidad_motor_a = 0;
    velocidad_motor_b = 0;
}

/* Mezcla diferencial: y = avance, x = giro. El botón lo maneja la máquina de estados. */
static void procesar_joystick(const Paquete_t *comando)
{
    int16_t avance;
    int16_t giro;
    int16_t motor_a;
    int16_t motor_b;
    int16_t maximo;

    avance = joystick_a_porcentaje(comando->y);
    giro = joystick_a_porcentaje(comando->x);

    if (JOYSTICK_Y_INVERT) avance = -avance;
    if (JOYSTICK_X_INVERT) giro = -giro;

    motor_a = avance + giro;
    motor_b = avance - giro;

    /* Si alguna pasa de 100, se escalan las dos para no perder el giro */
    maximo = (motor_a < 0) ? -motor_a : motor_a;
    if (((motor_b < 0) ? -motor_b : motor_b) > maximo)
        maximo = (motor_b < 0) ? -motor_b : motor_b;

    if (maximo > 100)
    {
        motor_a = (int16_t)(((int32_t)motor_a * 100) / maximo);
        motor_b = (int16_t)(((int32_t)motor_b * 100) / maximo);
    }

    velocidad_motor_a = motor_a;
    velocidad_motor_b = motor_b;

    motor_set(&htim2, TIM_CHANNEL_2, TIM_CHANNEL_3,
              velocidad_motor_a, MOTOR_A_INVERT);         /* Motor A: PB3 / PB10 */
    motor_set(&htim3, TIM_CHANNEL_1, TIM_CHANNEL_2,
              velocidad_motor_b, MOTOR_B_INVERT);         /* Motor B: PB4 / PB5  */
}

/* ======================================================================
 *  MAQUINA DE ESTADOS
 * ====================================================================== */

/* Cambia de estado y ejecuta la acción de ENTRADA del estado nuevo */
static void cambiar_estado(Estado_t nuevo)
{
    switch (nuevo)
    {
    case EST_SIN_SENAL:
    case EST_FRENO:
        motores_frenar();                     // al entrar, siempre frenado
        break;
    default:
        break;
    }

    n = snprintf(msg, sizeof(msg), ">> %s -> %s\r\n",
                 nombre_estado[estado], nombre_estado[nuevo]);
    HAL_UART_Transmit(&huart2, (uint8_t *)msg, n, 10);

    estado = nuevo;
}

/* ======================================================================
 *  LIDAR T-mini Plus
 *  Paquete: AA 55 | CT | LSN | FSA(2) | LSA(2) | CS(2) | LSN muestras de 3 bytes
 *  Muestra: intensidad, S2, S3 -> distancia = (S3 << 6) + (S2 >> 2) [mm]
 *  Angulo:  (FSA >> 1) / 64 [grados]
 * ====================================================================== */

static void lidar_iniciar(void)
{
    static const uint8_t cmd_stop[2]  = { 0xA5, 0x65 };
    static const uint8_t cmd_start[2] = { 0xA5, 0x60 };

    memset(dist_mm, 0, sizeof(dist_mm));
    lidar_tail = 0;
    pkt_idx = 0;

    /* El DMA (modo Circular en CubeMX) llena lidar_dma sin parar */
    HAL_UART_Receive_DMA(&huart1, lidar_dma, LIDAR_DMA_LEN);

    HAL_UART_Transmit(&huart1, (uint8_t *)cmd_stop, 2, 10);   // por si quedó escaneando
    HAL_Delay(100);
    HAL_UART_Transmit(&huart1, (uint8_t *)cmd_start, 2, 10);  // empieza a girar y medir
}

/* Vuelta completa: arma la trama y la manda al ESP por DMA */
static void lidar_vuelta_lista(void)
{
    vueltas++;

    /* Si el envío anterior no terminó, se descarta esta vuelta */
    if (huart6.gState == HAL_UART_STATE_READY)
    {
        uint8_t suma = 0;

        trama_tx[0] = TRAMA_H0;
        trama_tx[1] = TRAMA_H1;
        trama_tx[2] = LIDAR_PUNTOS & 0xFF;
        trama_tx[3] = LIDAR_PUNTOS >> 8;

        for (uint16_t i = 0; i < LIDAR_PUNTOS; i++)
        {
            uint8_t lo = dist_mm[i] & 0xFF;
            uint8_t hi = dist_mm[i] >> 8;
            trama_tx[4 + 2 * i]     = lo;
            trama_tx[4 + 2 * i + 1] = hi;
            suma += lo + hi;
        }
        trama_tx[TRAMA_LEN - 1] = suma;

        HAL_UART_Transmit_DMA(&huart6, trama_tx, TRAMA_LEN);
        vueltas_env++;
    }

    memset(dist_mm, 0, sizeof(dist_mm));         // empieza la vuelta nueva
}

/* Procesa un paquete completo que está en pkt[] */
static void lidar_paquete(void)
{
    uint8_t  ct  = pkt[2];
    uint8_t  lsn = pkt[3];
    uint16_t fsa = pkt[4] | (pkt[5] << 8);
    uint16_t lsa = pkt[6] | (pkt[7] << 8);
    uint16_t cs  = pkt[8] | (pkt[9] << 8);

    /* Checksum: XOR de palabras de 16 bits (muestras: intensidad y luego S3:S2) */
    uint16_t calc = 0x55AA ^ (uint16_t)(ct | (lsn << 8)) ^ fsa ^ lsa;
    for (uint8_t i = 0; i < lsn; i++)
    {
        const uint8_t *s = &pkt[10 + 3 * i];
        calc ^= s[0];
        calc ^= (uint16_t)(s[1] | (s[2] << 8));
    }
    if (calc != cs) { errores_cs++; return; }

    /* CT bit 0 = 1: arranca una vuelta nueva -> la anterior está completa */
    if (ct & 0x01) lidar_vuelta_lista();

    /* Angulos en unidades de 1/64 grado */
    int32_t a_ini = fsa >> 1;
    int32_t a_fin = lsa >> 1;
    int32_t dif   = a_fin - a_ini;
    if (dif < 0) dif += 360 * 64;                // cruza por 0°

    for (uint8_t i = 0; i < lsn; i++)
    {
        const uint8_t *s = &pkt[10 + 3 * i];
        uint16_t dist = ((uint16_t)s[2] << 6) + (s[1] >> 2);
        uint8_t  flag = s[1] & 0x03;             // 2 = reflejo, 3 = luz ambiente

        if (dist == 0 || flag >= 2) continue;    // punto no válido

        int32_t ang = a_ini;
        if (lsn > 1) ang += dif * i / (lsn - 1);

        uint16_t grado = (ang / 64) % LIDAR_PUNTOS;
        dist_mm[grado] = dist;
    }
}

/* Arma paquetes byte a byte: busca AA 55, lee el encabezado y las muestras */
static void lidar_byte(uint8_t b)
{
    if (pkt_idx == 0)
    {
        if (b == 0xAA) pkt[pkt_idx++] = b;
        return;
    }
    if (pkt_idx == 1)
    {
        if (b == 0x55) pkt[pkt_idx++] = b;
        else if (b != 0xAA) pkt_idx = 0;         // AA AA 55 también sirve
        return;
    }

    pkt[pkt_idx++] = b;

    if (pkt_idx == 10)                           // encabezado completo
    {
        uint8_t lsn = pkt[3];
        if (lsn == 0) { pkt_idx = 0; return; }
        pkt_len = 10 + 3 * lsn;
    }
    else if (pkt_idx > 10 && pkt_idx == pkt_len)
    {
        lidar_paquete();
        pkt_idx = 0;
    }
}

/* Lee del buffer circular todo lo que el DMA escribió desde la última vez */
static void lidar_procesar(void)
{
    uint16_t head = LIDAR_DMA_LEN - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
    if (head >= LIDAR_DMA_LEN) head = 0;

    while (lidar_tail != head)
    {
        lidar_byte(lidar_dma[lidar_tail]);
        if (++lidar_tail >= LIDAR_DMA_LEN) lidar_tail = 0;
    }
}

/* Si la UART del LiDAR da error (overrun, ruido), la HAL frena el DMA: se reinicia */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        lidar_tail = 0;
        pkt_idx = 0;
        HAL_UART_Receive_DMA(&huart1, lidar_dma, LIDAR_DMA_LEN);
    }
}

/* ======================================================================
 *  NRF24L01 (receptor)
 * ====================================================================== */

static void nrf_escribir_reg(uint8_t reg, uint8_t valor)
{
    uint8_t tx[2] = { CMD_W_REGISTER | reg, valor };
    CSN_LOW();
    HAL_SPI_Transmit(&hspi1, tx, 2, SPI_TIMEOUT);
    CSN_HIGH();
}

static void nrf_escribir_buf(uint8_t reg, const uint8_t *buf, uint8_t len)
{
    uint8_t cmd = CMD_W_REGISTER | reg;
    CSN_LOW();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, SPI_TIMEOUT);
    HAL_SPI_Transmit(&hspi1, (uint8_t *)buf, len, SPI_TIMEOUT);
    CSN_HIGH();
}

static void nrf_comando(uint8_t cmd)
{
    CSN_LOW();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, SPI_TIMEOUT);
    CSN_HIGH();
}

uint8_t nrf_leer_reg(uint8_t reg)
{
    uint8_t tx[2] = { CMD_R_REGISTER | reg, CMD_NOP };
    uint8_t rx[2] = { 0, 0 };
    CSN_LOW();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, SPI_TIMEOUT);
    CSN_HIGH();
    return rx[1];
}

uint8_t nrf_init_rx(void)
{
    CE_LOW();
    CSN_HIGH();
    HAL_Delay(100);                               // arranque del módulo (power-on reset)

    nrf_escribir_reg(REG_CONFIG,    0x0C);        // CRC 2 bytes, apagado mientras se configura
    nrf_escribir_reg(REG_EN_AA,     0x02);        // auto-ACK en pipe 1
    nrf_escribir_reg(REG_EN_RXADDR, 0x02);        // habilita pipe 1
    nrf_escribir_reg(REG_SETUP_AW,  0x03);        // direcciones de 5 bytes
    nrf_escribir_reg(REG_RF_CH,     NRF_CANAL);   // canal
    nrf_escribir_reg(REG_RF_SETUP,  0x06);        // 1 Mbps, 0 dBm
    nrf_escribir_reg(REG_DYNPD,     0x00);        // payload de largo fijo
    nrf_escribir_reg(REG_FEATURE,   0x00);
    nrf_escribir_buf(REG_RX_ADDR_P1, NRF_DIRECCION, 5);
    nrf_escribir_reg(REG_RX_PW_P1,  NRF_PAYLOAD_LEN);

    nrf_comando(CMD_FLUSH_RX);                    // vacía FIFOs
    nrf_comando(CMD_FLUSH_TX);
    nrf_escribir_reg(REG_STATUS,    0x70);        // limpia RX_DR, TX_DS, MAX_RT

    nrf_escribir_reg(REG_CONFIG,    0x0F);        // PWR_UP + PRIM_RX + CRC 2 bytes
    HAL_Delay(5);                                 // estabilización del oscilador
    CE_HIGH();                                    // empieza a escuchar

    /* Verificación: si se lee el canal que escribimos, el SPI funciona */
    return (nrf_leer_reg(REG_RF_CH) == NRF_CANAL);
}

uint8_t nrf_hay_dato(void)
{
    return !(nrf_leer_reg(REG_FIFO_STATUS) & 0x01);   // bit RX_EMPTY = 0 -> hay dato
}

void nrf_leer(uint8_t *buf, uint8_t len)
{
    uint8_t cmd = CMD_R_RX_PAYLOAD;
    CSN_LOW();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, SPI_TIMEOUT);
    HAL_SPI_Receive(&hspi1, buf, len, SPI_TIMEOUT);
    CSN_HIGH();
    nrf_escribir_reg(REG_STATUS, 0x40);               // limpia RX_DR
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
