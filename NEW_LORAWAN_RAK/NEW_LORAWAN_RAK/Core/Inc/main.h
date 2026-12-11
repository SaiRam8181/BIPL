/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32wlxx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_lorawan.h"
#include "usart.h"
#include "gpio.h"
#include <stdbool.h>
/* USER CODE END Includes */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
int32_t flash_write (uint32_t addr, uint8_t *buff, uint32_t len);
int32_t flash_read (uint32_t addr, uint8_t *buff, uint32_t len);
int32_t flash_erase(uint32_t addr, uint32_t len);
//int32_t selective_erase(uint32_t addr, uint32_t len);
int32_t uhal_flash_erase (uint32_t addr, uint32_t len);
bool compare_page_buff(uint32_t addr, uint8_t *buff,uint32_t len);
int _write(int file, char *data, int len);
int _read(int file, char *data, int len);
uint16_t GenerateRandomNumber(void);
void Radar_Init(void);
/* USER CODE END EFP */
/* Private defines -----------------------------------------------------------*/
#define RTC_PREDIV_A ((1<<(15-RTC_N_PREDIV_S))-1)
#define RTC_N_PREDIV_S 10
#define RTC_PREDIV_S ((1<<RTC_N_PREDIV_S)-1)
#define RS485_TX_Pin GPIO_PIN_6
#define RS485_TX_GPIO_Port GPIOB
#define RS485_RX_Pin GPIO_PIN_7
#define RS485_RX_GPIO_Port GPIOB
#define RF_SW_CTRL1_Pin GPIO_PIN_8
#define RF_SW_CTRL1_GPIO_Port GPIOB
#define RS485_DE_Pin GPIO_PIN_1
#define RS485_DE_GPIO_Port GPIOA
#define FREQ_HIGH_Pin GPIO_PIN_12
#define FREQ_HIGH_GPIO_Port GPIOB
#define RF_SW_CTRL2_Pin GPIO_PIN_13
#define RF_SW_CTRL2_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */
#define REGISTERS_SUPPORTED 5 // different register sets
#define INDEX_SUPPORTED 30 // indexes for each register set
#define MAX_METERS 10

#define BUFFER 255

#define BASEMETERLOC 500
#define DUTYCYCLELOC 3
#define P2P_NVMCONFIGLOC 7     //p2p_nvm
#define MTRCONFIGBITLOC 1
#define DEViCECONFIGBIT 2
#define BASEDEVICELOC 100
#define DEVUIDLOC 10
#define PAGECOUNT_LOC 14
#define DEV_Nounce_LOC 25
#define BAUDRATELOC 30
#define PARITYLOC 35
#define THRESHOULDLOC1 50
#define THRESHOULDLOC2 60
#define P2P_CMD 5
#define ACK_CMD 8
#define JOIN_FAIL_FLG_LOC 16
#define ADDMETER    1
//#define ADR    2  //yet need to be confirmed
#define DUTYCYCLE   2
#define ADDBAUDRATE 3
#define ADDPARITY 4
#define ADDMETERID  5
#define FLASHERASE  6
#define Lora_P2P 7
#define Set_threshould 8
#define Reboot 9


#define Buffer_size 254

#define FLASH_PAGE_ADDRESS 0x08037800//0x08027000 //STARTING FROM PAGE 78  //(0x08037800 Page 111 start address) // Allocate 5 pages FOR METER CONFIG (0x08027000 - 0x08029800)
//#define DEVICE_FLASH_PAGE_ADDRESS 0X08029800  //ALLOCATE 83 PAGE 3 PAGES (0x08029800 - 0x0802B000)
//#define BYTE_DATA_PAGE_ADDRESS  0x0802B000  //Allocate 86 pages (0x0802B000 - 0x0802C000)
//#define METADATA_PAGE_ADDRESS   0x0802C000 //Allocate 88TH page (0x0802C000 - 0x0802D000) (0x0802B000- 0x08000000) /0X800;
//#define Lora_P2P 9 //#07,01 =lorawan mode,#07,00= lora p2p mode
/* USER CODE END Private defines */
/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef struct registerConfig
{
  uint8_t mBusReadFunc;
  uint16_t registerAddr;
  uint8_t len;
  uint8_t indexLen;
  uint8_t indexes[INDEX_SUPPORTED];
}registerConfig;

typedef struct readInfo
{
  uint32_t meterID;
  uint8_t registerLen;
  registerConfig registers[REGISTERS_SUPPORTED];
}readInfo;

typedef struct mList
{
  uint8_t meterCount;
  readInfo metersInfo[MAX_METERS];
}mlist;

typedef struct meter
{
  uint32_t meterID;
  uint8_t  deviceID;
}meter;

typedef struct deviceIDList
{
  uint8_t meterCount;
  meter metersInfo[MAX_METERS];
}deviceIDList;
/* USER CODE END ET */
/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern mlist metersList;
extern deviceIDList dList;
extern uint8_t LoRa_p2p;
int main(void);
//extern IWDG_HandleTypeDef hiwdg;
/* USER CODE END EC */
#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
