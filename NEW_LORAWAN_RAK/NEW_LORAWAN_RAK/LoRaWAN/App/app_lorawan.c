/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app_lorawan.c
  * @author  MCD Application Team
  * @brief   Application of the LRWAN Middleware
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
#include "app_lorawan.h"
#include "lora_app.h"
#include "sys_app.h"
#include "stm32_seq.h"

/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include "main.h"
#include <stdio.h>
/* USER CODE END Includes */

/* External variables ---------------------------------------------------------*/
/* USER CODE BEGIN EV */
extern uint8_t Rcv_Data[BUFFER];
//volatile bool DataRcvFlag=false;
extern uint8_t r_count;
/* USER CODE END EV */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define Max_Count 3
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
 int count =0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Exported functions --------------------------------------------------------*/

void MX_LoRaWAN_Init(void)
{
  /* USER CODE BEGIN MX_LoRaWAN_Init_1 */

  /* USER CODE END MX_LoRaWAN_Init_1 */
  SystemApp_Init();
  /* USER CODE BEGIN MX_LoRaWAN_Init_2 */
  M_Config = RAK_getConfig();
  D_Config = RAK_getMeters();

  if( M_Config  == 1)
  {
	  RAK_getMeterData();
  }
  else{
	  APP_LOG(TS_ON,VLEVEL_L,"Nothing stored to display in Meter configuration location  \r\n");
  }
  if(D_Config == 1)
  {
	  RAK_getDeviceData();
  }
  else{
	  APP_LOG(TS_ON,VLEVEL_L,"Nothing stored to display in Device configuration location \r\n");
  }
  /* USER CODE END MX_LoRaWAN_Init_2 */
  LoRaWAN_Init();
  /* USER CODE BEGIN MX_LoRaWAN_Init_3 */

  /* USER CODE END MX_LoRaWAN_Init_3 */
}

void MX_LoRaWAN_Process(void)
{
  /* USER CODE BEGIN MX_LoRaWAN_Process_1 */

  /* USER CODE END MX_LoRaWAN_Process_1 */
  UTIL_SEQ_Run(UTIL_SEQ_DEFAULT);
  /* USER CODE BEGIN MX_LoRaWAN_Process_2 */
  if(DataRcvFlag==true)
  {
	  APP_LOG(TS_ON,VLEVEL_L,"Here DataRcvFlag:%d\r\n",DataRcvFlag);
	  APP_LOG(TS_ON,VLEVEL_L,"i was here\r\n");
	  recvdata_send(Rcv_Data,r_count);
	  DataRcvFlag=false;
	  recvdataprocess(Rcv_Data,r_count);
	  APP_LOG(TS_ON,VLEVEL_L,"i am out\r\n");
  }
  /* USER CODE END MX_LoRaWAN_Process_2 */
}

/* USER CODE BEGIN EF */

/* USER CODE END EF */

/* Private Functions Definition -----------------------------------------------*/
/* USER CODE BEGIN PrFD */
void MX_LoRaWAN_DEInit(void)
{

}
/* USER CODE END PrFD */
