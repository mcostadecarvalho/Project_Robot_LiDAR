/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* Private defines -----------------------------------------------------------*/

#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define NRF_CE_Pin GPIO_PIN_8
#define NRF_CE_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define NRF_CSN_Pin GPIO_PIN_6
#define NRF_CSN_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

#define TIM_PSC     15    // 16 MHz / (15+1) = 1 MHz
#define TICK_ARR    999   // 1 MHz / 1000 = 1 kHz (1 ms)
#define PWM_ARR     99    // 1 MHz / 100  = 10 kHz

#define _BAUDRATE 230400
#define _BAUDRATE_DEBUG 115200
#define _N 4
#define _TIMEOUT 100 // Tiempo máximo de espera para transmisión UART (100 ms)

/* ---- NRF24L01 ---- */
#define NRF_CANAL        100     // 2400 + 100 = 2.500 GHz (lejos del WiFi canal 1)
#define NRF_PAYLOAD_LEN  5       // sizeof(Paquete_t)

/* ---- Comandos SPI ---- */
#define CMD_R_REGISTER    0x00
#define CMD_W_REGISTER    0x20
#define CMD_R_RX_PAYLOAD  0x61
#define CMD_FLUSH_TX      0xE1
#define CMD_FLUSH_RX      0xE2
#define CMD_NOP           0xFF

/* ---- Registros ---- */
#define REG_CONFIG        0x00
#define REG_EN_AA         0x01
#define REG_EN_RXADDR     0x02
#define REG_SETUP_AW      0x03
#define REG_RF_CH         0x05
#define REG_RF_SETUP      0x06
#define REG_STATUS        0x07
#define REG_RX_ADDR_P1    0x0B
#define REG_RX_PW_P1      0x12
#define REG_FIFO_STATUS   0x17
#define REG_DYNPD         0x1C
#define REG_FEATURE       0x1D
#define REG_RPD           0x09

/* ---- Control de motores ---- */
#define JOYSTICK_DEADZONE 45      // zona muerta sobre el rango aproximado -512..511
#define JOYSTICK_X_INVERT 0       // cambiar a 1 si izquierda/derecha quedan invertidos
#define JOYSTICK_Y_INVERT 0       // cambiar a 1 si avance/retroceso quedan invertidos
#define MOTOR_A_INVERT    0       // cambiar a 1 si el motor A gira al revés
#define MOTOR_B_INVERT    0       // cambiar a 1 si el motor B gira al revés
#define MOTOR_BRAKE_DUTY  (PWM_ARR + 1U)   // 100 %: las dos entradas en alto = freno

/* ---- LiDAR T-mini Plus (USART1, 230400) ---- */
#define LIDAR_DMA_LEN     1024    // buffer circular del DMA (~44 ms de datos)
#define LIDAR_PUNTOS      360     // una distancia por grado

/* ---- Trama STM -> ESP -> PC (USART6) ----
 * AA 55 | N (2 bytes, LE) | N distancias uint16 en mm (LE) | suma de los 2N bytes (1 byte)
 */
#define TRAMA_H0          0xAA
#define TRAMA_H1          0x55
#define TRAMA_LEN         (4 + 2 * LIDAR_PUNTOS + 1)   // 725 bytes

/* ---- Pines ---- */
#define CSN_LOW()   HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_RESET)
#define CSN_HIGH()  HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET)
#define CE_LOW()    HAL_GPIO_WritePin(NRF_CE_GPIO_Port,  NRF_CE_Pin,  GPIO_PIN_RESET)
#define CE_HIGH()   HAL_GPIO_WritePin(NRF_CE_GPIO_Port,  NRF_CE_Pin,  GPIO_PIN_SET)

#define SPI_TIMEOUT 10

extern SPI_HandleTypeDef hspi1;

/* Paquete que manda el Nano */
typedef struct __attribute__((packed))
{
    int16_t x;       // -512 .. 511 aprox. (centrado en el Nano)
    int16_t y;       // -512 .. 511 aprox.
    uint8_t boton;   // 1 = apretado
} Paquete_t;

/* ---- Funciones ---- */
uint8_t nrf_init_rx(void);                    // 1 = OK, 0 = el módulo no responde por SPI
uint8_t nrf_hay_dato(void);                   // 1 si hay un paquete esperando
void    nrf_leer(uint8_t *buf, uint8_t len);  // lee un paquete y limpia la bandera
uint8_t nrf_leer_reg(uint8_t reg);            // para depurar

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
