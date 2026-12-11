/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lora_app.c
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
#include "platform.h"
#include "sys_app.h"
#include "lora_app.h"
#include "stm32_seq.h"
#include "stm32_timer.h"
#include "utilities_def.h"
#include "app_version.h"
#include "lorawan_version.h"
#include "subghz_phy_version.h"
#include "lora_info.h"
#include "LmHandler.h"
#include "adc_if.h"
#include "CayenneLpp.h"
#include "sys_sensors.h"
#include "flash_if.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "usart.h"
#include "main.h"
#include "secure-element.h"
#include "iwdg.h"
#include "rng.h"
#include "rtc.h"
/* USER CODE END Includes */

/* External variables ---------------------------------------------------------*/
/* USER CODE BEGIN EV */
uint32_t Index = 0;
extern uint8_t pages_written;
extern uint8_t Device_Id;
extern  uint8_t Mod_Data[BUFFER];
int M_Count = 0;
uint8_t Rcv_Data[BUFFER];

uint8_t r_count=0;
bool DataRcvFlag =false;
uint8_t M_Config = 0;
uint8_t D_Config = 0;

uint8_t MeterConfig = 1;

uint8_t DeviceConfig = 1;

uint16_t Dev_Nonce=0;
extern uint16_t dev_Nonce;
uint32_t modbus_data=0; // used only for radar
uint8_t Snd_ACK_Cnt=0;
//uint8_t LoRa_p2p=0;
/* USER CODE END EV */

/* Private typedef -----------------------------------------------------------*/
/**
  * @brief LoRa State Machine states
  */
typedef enum TxEventType_e
{
  /**
    * @brief Appdata Transmission issue based on timer every TxDutyCycleTime
    */
  TX_ON_TIMER,
  /**
    * @brief Appdata Transmission external event plugged on OnSendEvent( )
    */
  TX_ON_EVENT
  /* USER CODE BEGIN TxEventType_t */

  /* USER CODE END TxEventType_t */
} TxEventType_t;

/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/**
  * LEDs period value of the timer in ms
  */
#define LED_PERIOD_TIME 500

/**
  * Join switch period value of the timer in ms
  */
#define JOIN_TIME 2000

/*---------------------------------------------------------------------------*/
/*                             LoRaWAN NVM configuration                     */
/*---------------------------------------------------------------------------*/
/**
  * @brief LoRaWAN NVM Flash address
  * @note last 2 sector of a 128kBytes device
  */
#define LORAWAN_NVM_BASE_ADDRESS                   ((void *)0x0802C000UL) //((void *)0x0803F000UL)

/* USER CODE BEGIN PD */
#define reboot_time 86400000

#define JOIN_TIMEOUT_MS 300000  // 5 minutes in milliseconds

#define Feed_Time 10000

static const char *slotStrings[] = { "1", "2", "C", "C_MC", "P", "P_MC" };
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private function prototypes -----------------------------------------------*/
/**
  * @brief  LoRa End Node send request
  */
static void SendTxData(void);

/**
  * @brief  TX timer callback function
  * @param  context ptr of timer context
  */
static void OnTxTimerEvent(void *context);

/**
  * @brief  join event callback function
  * @param  joinParams status of join
  */
static void OnJoinRequest(LmHandlerJoinParams_t *joinParams);

/**
  * @brief callback when LoRaWAN application has sent a frame
  * @brief  tx event callback function
  * @param  params status of last Tx
  */
static void OnTxData(LmHandlerTxParams_t *params);

/**
  * @brief callback when LoRaWAN application has received a frame
  * @param appData data received in the last Rx
  * @param params status of last Rx
  */
static void OnRxData(LmHandlerAppData_t *appData, LmHandlerRxParams_t *params);

/**
  * @brief callback when LoRaWAN Beacon status is updated
  * @param params status of Last Beacon
  */
static void OnBeaconStatusChange(LmHandlerBeaconParams_t *params);

/**
  * @brief callback when system time has been updated
  */
static void OnSysTimeUpdate(void);

/**
  * @brief callback when LoRaWAN application Class is changed
  * @param deviceClass new class
  */
static void OnClassChange(DeviceClass_t deviceClass);

/**
  * @brief  LoRa store context in Non Volatile Memory
  */
static void StoreContext(void);

/**
  * @brief  stop current LoRa execution to switch into non default Activation mode
  */
static void StopJoin(void);

/**
  * @brief  Join switch timer callback function
  * @param  context ptr of Join switch context
  */
static void OnStopJoinTimerEvent(void *context);

/**
  * @brief  Notifies the upper layer that the NVM context has changed
  * @param  state Indicates if we are storing (true) or restoring (false) the NVM context
  */
static void OnNvmDataChange(LmHandlerNvmContextStates_t state);

/**
  * @brief  Store the NVM Data context to the Flash
  * @param  nvm ptr on nvm structure
  * @param  nvm_size number of data bytes which were stored
  */
static void OnStoreContextRequest(void *nvm, uint32_t nvm_size);

/**
  * @brief  Restore the NVM Data context from the Flash
  * @param  nvm ptr on nvm structure
  * @param  nvm_size number of data bytes which were restored
  */
static void OnRestoreContextRequest(void *nvm, uint32_t nvm_size);

/**
  * Will be called each time a Radio IRQ is handled by the MAC layer
  *
  */
static void OnMacProcessNotify(void);

/**
  * @brief Change the periodicity of the uplink frames
  * @param periodicity uplink frames period in ms
  * @note Compliance test protocol callbacks
  */
static void OnTxPeriodicityChanged(uint32_t periodicity);

/**
  * @brief Change the confirmation control of the uplink frames
  * @param isTxConfirmed Indicates if the uplink requires an acknowledgement
  * @note Compliance test protocol callbacks
  */
static void OnTxFrameCtrlChanged(LmHandlerMsgTypes_t isTxConfirmed);

/**
  * @brief Change the periodicity of the ping slot frames
  * @param pingSlotPeriodicity ping slot frames period in ms
  * @note Compliance test protocol callbacks
  */
static void OnPingSlotPeriodicityChanged(uint8_t pingSlotPeriodicity);

/**
  * @brief Will be called to reset the system
  * @note Compliance test protocol callbacks
  */
static void OnSystemReset(void);

/* USER CODE BEGIN PFP */

static void OnIwdgTrigger_Timer(void);

void IWDG_Reset(void);
/**
 * reboots the device every 24hrs
 */
static void reboottrigger_timer(void);

uint8_t getDeviceCont();


/* USER CODE END PFP */

/* Private variables ---------------------------------------------------------*/
/**
  * @brief LoRaWAN default activation type
  */
static ActivationType_t ActivationType = LORAWAN_DEFAULT_ACTIVATION_TYPE;

/**
  * @brief LoRaWAN force rejoin even if the NVM context is restored
  */
static bool ForceRejoin = LORAWAN_FORCE_REJOIN_AT_BOOT;

/**
  * @brief LoRaWAN handler Callbacks
  */
static LmHandlerCallbacks_t LmHandlerCallbacks =
{
  .GetBatteryLevel =              GetBatteryLevel,
  .GetTemperature =               GetTemperatureLevel,
  .GetUniqueId =                  GetUniqueId,
  .GetDevAddr =                   GetDevAddr,
  .OnRestoreContextRequest =      OnRestoreContextRequest,
  .OnStoreContextRequest =        OnStoreContextRequest,
  .OnMacProcess =                 OnMacProcessNotify,
  .OnNvmDataChange =              OnNvmDataChange,
  .OnJoinRequest =                OnJoinRequest,
  .OnTxData =                     OnTxData,
  .OnRxData =                     OnRxData,
  .OnBeaconStatusChange =         OnBeaconStatusChange,
  .OnSysTimeUpdate =              OnSysTimeUpdate,
  .OnClassChange =                OnClassChange,
  .OnTxPeriodicityChanged =       OnTxPeriodicityChanged,
  .OnTxFrameCtrlChanged =         OnTxFrameCtrlChanged,
  .OnPingSlotPeriodicityChanged = OnPingSlotPeriodicityChanged,
  .OnSystemReset =                OnSystemReset,
};

/**
  * @brief LoRaWAN handler parameters
  */
static LmHandlerParams_t LmHandlerParams =
{
  .ActiveRegion =             ACTIVE_REGION,
  .DefaultClass =             LORAWAN_DEFAULT_CLASS,
  .AdrEnable =                LORAWAN_ADR_STATE,
  .IsTxConfirmed =            LORAWAN_DEFAULT_CONFIRMED_MSG_STATE,
  .TxDatarate =               LORAWAN_DEFAULT_DATA_RATE,
  .TxPower =                  LORAWAN_DEFAULT_TX_POWER,
  .PingSlotPeriodicity =      LORAWAN_DEFAULT_PING_SLOT_PERIODICITY,
  .RxBCTimeout =              LORAWAN_DEFAULT_CLASS_B_C_RESP_TIMEOUT
};

/**
  * @brief Type of Event to generate application Tx
  */
static TxEventType_t EventType = TX_ON_TIMER;

/**
  * @brief Timer to handle the application Tx
  */
static UTIL_TIMER_Object_t TxTimer;

/**
  * @brief Tx Timer period
  */
static UTIL_TIMER_Time_t TxPeriodicity = APP_TX_DUTYCYCLE;

/**
  * @brief Join Timer period
  */
static UTIL_TIMER_Object_t StopJoinTimer;

/* USER CODE BEGIN PV */
/**
  * @brief User application buffer
  */
static uint8_t AppDataBuffer[LORAWAN_APP_DATA_BUFFER_MAX_SIZE];

/**
  * @brief User application data structure
  */
static LmHandlerAppData_t AppData = { 0, 0, AppDataBuffer };

/**
 *
 */
static UTIL_TIMER_Object_t Reboot_Timer;

/**
  * @brief Timer to handle the application Join Led to toggle
  */
//static UTIL_TIMER_Object_t JoinLedTimer;

static UTIL_TIMER_Object_t IWDG_feedTimer;

static uint32_t join_start_time = 0;

uint8_t join_fail_flg=0;
/* USER CODE END PV */

/* Exported functions ---------------------------------------------------------*/
/* USER CODE BEGIN EF */

/* USER CODE END EF */

void LoRaWAN_Init(void)
{
  /* USER CODE BEGIN LoRaWAN_Init_LV */
	  uint32_t feature_version = 2UL;
	  bool En;
  /* USER CODE END LoRaWAN_Init_LV */

  /* USER CODE BEGIN LoRaWAN_Init_1 */
	  APP_LOG(TS_OFF, VLEVEL_M, "APPLICATION_VERSION: V%X.%X.%X\r\n",
	          (uint8_t)(APP_VERSION_MAIN),
	          (uint8_t)(APP_VERSION_SUB1),
	          (uint8_t)(APP_VERSION_SUB2));

	  /* Get MW LoRaWAN info */
	  APP_LOG(TS_OFF, VLEVEL_M, "MW_LORAWAN_VERSION:  V%X.%X.%X\r\n",
	          (uint8_t)(LORAWAN_VERSION_MAIN),
	          (uint8_t)(LORAWAN_VERSION_SUB1),
	          (uint8_t)(LORAWAN_VERSION_SUB2));

	  /* Get MW SubGhz_Phy info */
	  APP_LOG(TS_OFF, VLEVEL_M, "MW_RADIO_VERSION:    V%X.%X.%X\r\n",
	          (uint8_t)(SUBGHZ_PHY_VERSION_MAIN),
	          (uint8_t)(SUBGHZ_PHY_VERSION_SUB1),
	          (uint8_t)(SUBGHZ_PHY_VERSION_SUB2));

	  /* Get LoRaWAN Link Layer info */
	    LmHandlerGetVersion(LORAMAC_HANDLER_L2_VERSION, &feature_version);
	    APP_LOG(TS_OFF, VLEVEL_M, "L2_SPEC_VERSION:     V%X.%X.%X\r\n",
	            (uint8_t)(feature_version >> 24),
	            (uint8_t)(feature_version >> 16),
	            (uint8_t)(feature_version >> 8));

	    /* Get LoRaWAN Regional Parameters info */
	    LmHandlerGetVersion(LORAMAC_HANDLER_REGION_VERSION, &feature_version);
	    APP_LOG(TS_OFF, VLEVEL_M, "RP_SPEC_VERSION:     V%X-%X.%X.%X\r\n",
	            (uint8_t)(feature_version >> 24),
	            (uint8_t)(feature_version >> 16),
	            (uint8_t)(feature_version >> 8),
	            (uint8_t)(feature_version));

  UTIL_TIMER_Create(&Reboot_Timer, reboot_time, UTIL_TIMER_ONESHOT,(void (*)(void *))reboottrigger_timer, NULL);
  UTIL_TIMER_Create(&IWDG_feedTimer, Feed_Time,UTIL_TIMER_PERIODIC, (void (*)(void *))OnIwdgTrigger_Timer, NULL);
  uint32_t period = RAK_getdutycycle();
  if(period >=0 && period < 255 )
  {
//	  TxPeriodicity = ((period*3590000) / 255) + 10000;
	  TxPeriodicity = (period*10*1000);
  }

  if (FLASH_IF_Init(NULL) != FLASH_IF_OK)
  {
    Error_Handler();
  }

  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_DAY_Reboot), UTIL_SEQ_RFU, reboottrigger_timer);
  /* USER CODE END LoRaWAN_Init_1 */

  UTIL_TIMER_Create(&StopJoinTimer, JOIN_TIME, UTIL_TIMER_ONESHOT, OnStopJoinTimerEvent, NULL);

  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LmHandlerProcess), UTIL_SEQ_RFU, LmHandlerProcess);
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_IwdgFeed), UTIL_SEQ_RFU, OnIwdgTrigger_Timer);
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent), UTIL_SEQ_RFU, SendTxData);
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LoRaStoreContextEvent), UTIL_SEQ_RFU, StoreContext);
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LoRaStopJoinEvent), UTIL_SEQ_RFU, StopJoin);

  /* Init Info table used by LmHandler*/
  LoraInfo_Init();

  /* Init the Lora Stack*/
  LmHandlerInit(&LmHandlerCallbacks, APP_VERSION);

  LmHandlerConfigure(&LmHandlerParams);

  /* USER CODE BEGIN LoRaWAN_Init_2 */
  UTIL_TIMER_Start(&Reboot_Timer);
  LmHandlerErrorStatus_t status = LmHandlerSetKey( APP_KEY,DerivedAppKey);
  if(status != LORAMAC_HANDLER_SUCCESS)
  {
	  APP_LOG(TS_OFF, VLEVEL_M,"Not able to set the app key, restarting the device..... \r\n");
 	 NVIC_SystemReset();

  }
  status = LmHandlerSetKey( NWK_KEY,DerivedAppKey);
  if(status != LORAMAC_HANDLER_SUCCESS)
  {
	 APP_LOG(TS_OFF, VLEVEL_M,"Not able to set the NWK key, restarting the device.....  \r\n");
 	 NVIC_SystemReset();
  }
  SecureElementPrintKeys();
  uint16_t RND = GenerateRandomNumber();
  status=LmHandlerGetAdrEnable(&En);
   if(status==LORAMAC_HANDLER_SUCCESS)
   {
	   APP_LOG(TS_OFF, VLEVEL_M,"ADR_Enabled:%u\r\n",En);
   }
   APP_LOG(TS_OFF, VLEVEL_M,"DUTYCYCLE of Transmission: %u (ms) \r\n",TxPeriodicity);

   join_start_time = HAL_GetTick();
   APP_LOG(TS_OFF, VLEVEL_M,"Current Tick: %u \r\n", HAL_GetTick());

    HAL_Delay(RND);

   // OnRestoreContextRequest((void *)&Dev_Nonce,sizeof(Dev_Nonce));
    flash_read((FLASH_PAGE_ADDRESS + DEV_Nounce_LOC),(uint8_t*)&Dev_Nonce,sizeof(Dev_Nonce));
    if(Dev_Nonce>=65532)
    {
    	Dev_Nonce=0;
    }
    APP_LOG(TS_OFF, VLEVEL_M,"Dev_Nonce:%u \r\n",Dev_Nonce);

    LmHandlerJoin(ActivationType, ForceRejoin);

    APP_LOG(TS_OFF, VLEVEL_M,"dev_Nonce:%u \r\n",dev_Nonce);
//    HAL_Delay(100);
//    sendACKstatus();

  /* USER CODE END LoRaWAN_Init_2 */

//  LmHandlerJoin(ActivationType, ForceRejoin);

  if (EventType == TX_ON_TIMER)
  {
    /* send every time timer elapses */
    UTIL_TIMER_Create(&TxTimer, TxPeriodicity, UTIL_TIMER_ONESHOT, OnTxTimerEvent, NULL);
    UTIL_TIMER_Start(&TxTimer);
  }
  else
  {
    /* USER CODE BEGIN LoRaWAN_Init_3 */

    /* USER CODE END LoRaWAN_Init_3 */
  }

  /* USER CODE BEGIN LoRaWAN_Init_Last */
   MX_IWDG_Init();
   UTIL_TIMER_Start(&IWDG_feedTimer);
  /* USER CODE END LoRaWAN_Init_Last */
}

/* USER CODE BEGIN PB_Callbacks */

#if 0 /* User should remove the #if 0 statement and adapt the below code according with his needs*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  switch (GPIO_Pin)
  {
    case  BUT1_Pin:
      /* Note: when "EventType == TX_ON_TIMER" this GPIO is not initialized */
      if (EventType == TX_ON_EVENT)
      {
        UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent), CFG_SEQ_Prio_0);
      }
      break;
    case  BUT2_Pin:
      UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaStopJoinEvent), CFG_SEQ_Prio_0);
      break;
    case  BUT3_Pin:
      UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaStoreContextEvent), CFG_SEQ_Prio_0);
      break;
    default:
      break;
  }
}
#endif

/* USER CODE END PB_Callbacks */

/* Private functions ---------------------------------------------------------*/
/* USER CODE BEGIN PrFD */

/* USER CODE END PrFD */

static void OnRxData(LmHandlerAppData_t *appData, LmHandlerRxParams_t *params)
{
  /* USER CODE BEGIN OnRxData_1 */
	  uint8_t RxPort = 0;

	  if (params != NULL)
	  {
//	    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET); /* LED_BLUE */

	//    UTIL_TIMER_Start(&RxLedTimer);

	    if (params->IsMcpsIndication)
	    {
	      if (appData != NULL)
	      {
	        RxPort = appData->Port;
	        if (appData->Buffer != NULL)
	        {
	          switch (appData->Port)
	          {
	            case LORAWAN_SWITCH_CLASS_PORT:
	              /*this port switches the class*/
	              if (appData->BufferSize == 1)
	              {
	                switch (appData->Buffer[0])
	                {
	                  case 0:
	                  {
	                    LmHandlerRequestClass(CLASS_A);
	                    break;
	                  }
	                  case 1:
	                  {
	                    LmHandlerRequestClass(CLASS_B);
	                    break;
	                  }
	                  case 2:
	                  {
	                    LmHandlerRequestClass(CLASS_C);
	                    break;
	                  }
	                  default:
	                    break;
	                }
	              }
	              break;
	            case LORAWAN_USER_APP_PORT:
	              if (appData->BufferSize == 1)
	              {
////	                AppLedStateOn = appData->Buffer[0] & 0x01;
//	                if (AppLedStateOn == RESET)
//	                {
////	                  APP_LOG(TS_OFF, VLEVEL_H, "LED OFF\r\n");
////	                  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET); /* LED_RED */
//	                }
//	                else
//	                {
////	                  APP_LOG(TS_OFF, VLEVEL_H, "LED ON\r\n");
////	                  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET); /* LED_RED */
//	                }
	              }
	              break;

	            default:

	              break;
	          }
	        }
	        /*recently added by santosh 25/11/24 for debug purpose*/
	        if (appData->Buffer != NULL && appData->BufferSize > 0)
	        {
	            printf("Received Payload: ");
	            for (int i = 0; i < appData->BufferSize; i++)
	            {
	                printf("%02X ", appData->Buffer[i]);
	                Rcv_Data[i]=appData->Buffer[i];

	            }
	            printf("\r\n");
	            DataRcvFlag = true;
	            r_count=appData->BufferSize;
	            for (int i = 0; i <r_count; i++) {
	              printf("%02X ", Rcv_Data[i]);
	            }
	            printf("\r\n");
	        }
	        else
	        {
	            printf("Empty payload received.\r\n");
	        }

	      }
	    }
	    if (params->RxSlot < RX_SLOT_NONE)
	    {
	      APP_LOG(TS_OFF, VLEVEL_H, "###### D/L FRAME:%04d | PORT:%d | DR:%d | SLOT:%s | RSSI:%d | SNR:%d\r\n",
	              params->DownlinkCounter, RxPort, params->Datarate, slotStrings[params->RxSlot],
	              params->Rssi, params->Snr);
	    }
	  }
  /* USER CODE END OnRxData_1 */
}
void sendACKstatus(void)
{
	  uint8_t ACK_STATUS=RAK_getslaveStatus();
	  UTIL_TIMER_Time_t ACKnextTxIn = 0;
	  if(ACK_STATUS != 0)
	  {
		  uint8_t s_index=0;

			if (LmHandlerIsBusy() == false)
		 	 {
				AppData.Port = LORAWAN_USER_APP_PORT;

				  AppData.Buffer[0]=s_index+1;
				  AppData.Buffer[s_index++]=ACK_STATUS;
				  AppData.BufferSize=s_index;

				int status_ack = LmHandlerSend(&AppData,LORAMAC_HANDLER_CONFIRMED_MSG,true);
				if (LORAMAC_HANDLER_SUCCESS == status_ack)
				{
					APP_LOG(TS_ON, VLEVEL_L, "SEND REQUEST\r\n");
					s_index=0;
				}
		 	 }
			else
			{
				APP_LOG(TS_ON, VLEVEL_L,"Unable to send the slave_ACK packet\r\n");

			}
			if (EventType == TX_ON_TIMER)
			{
				UTIL_TIMER_Stop(&TxTimer);
				UTIL_TIMER_SetPeriod(&TxTimer, MAX(ACKnextTxIn, TxPeriodicity));
				UTIL_TIMER_Start(&TxTimer);
			}
	  }
}
static void SendTxData(void)
{
  /* USER CODE BEGIN SendTxData_1 */
//	sensor_t sensorData;
//	EnvSensors_Read(&sensorData);
//	LmHandlerAppData_t AppData = { .Buffer = (uint8_t *)&sensorData,  .Port = LORAWAN_USER_APP_PORT,
//	.BufferSize = sizeof(sensorData) };
//	if( LmHandlerSend(&AppData, false, false) == LORAMAC_HANDLER_SUCCESS )
//	{
//	APP_LOG(TS_OFF, VLEVEL_M, "App: Send Sensor Data\r\n");
//	}
//	else
//	{
//	APP_LOG(TS_OFF, VLEVEL_M, "App: Send had a problem\r\n");
//	}
	  if(Snd_ACK_Cnt == 0)
	  {
		  sendACKstatus();
		  Snd_ACK_Cnt++;
		  return;
	  }
	  LmHandlerErrorStatus_t status = LORAMAC_HANDLER_ERROR;
	  UTIL_TIMER_Time_t nextTxIn = 0;
	  if (LmHandlerIsBusy() == false)
	  {
		  Index = 0;
		  if((M_Config == 1)&&( D_Config == 1))
		 	  {
		     	if(M_Count < getDeviceCont())
		     	{
		 	      meter_data(M_Count);
		     	}

		 		M_Count++;
		     	if(M_Count >= getDeviceCont())
		         {
		      	   M_Count=0;
		         }
		 	  }
		  AppData.Port = LORAWAN_USER_APP_PORT;

		  uint8_t M_STATUS=RAK_getslaveStatus();
		  if(M_STATUS != 0)
		  {
			  AppData.Buffer[2]= M_STATUS;
		  }
		  else
		  {
			  AppData.Buffer[2]= 00;
		  }

	      AppData.BufferSize = Index+3;
	      AppData.Buffer[1]= Index;
	      AppData.Buffer[0]= Device_Id;

	      status = LmHandlerSend(&AppData, LmHandlerParams.IsTxConfirmed, false);
	          if (LORAMAC_HANDLER_SUCCESS == status)
	          {
	            APP_LOG(TS_ON, VLEVEL_L, "SEND REQUEST\r\n");
	            Index=0;
	            send_cmd();
	          }
	          else if (LORAMAC_HANDLER_DUTYCYCLE_RESTRICTED == status)
	          {
	            nextTxIn = LmHandlerGetDutyCycleWaitTime();
	            if (nextTxIn > 0)
	            {
	              APP_LOG(TS_ON, VLEVEL_L, "Next Tx in  : ~%d second(s)\r\n", (nextTxIn / 1000));
	            }
	          }
	  }
	  if (EventType == TX_ON_TIMER)
	  {
	    UTIL_TIMER_Stop(&TxTimer);
	    UTIL_TIMER_SetPeriod(&TxTimer, MAX(nextTxIn, TxPeriodicity));
	    UTIL_TIMER_Start(&TxTimer);
	  }
  /* USER CODE END SendTxData_1 */
}

static void OnTxTimerEvent(void *context)
{
  /* USER CODE BEGIN OnTxTimerEvent_1 */
  uint16_t delay = GenerateRandomNumber();
  HAL_Delay(delay);
  /* USER CODE END OnTxTimerEvent_1 */
  UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent), CFG_SEQ_Prio_0);

  /*Wait for next tx slot*/
  UTIL_TIMER_Start(&TxTimer);
  /* USER CODE BEGIN OnTxTimerEvent_2 */

  /* USER CODE END OnTxTimerEvent_2 */
}

/* USER CODE BEGIN PrFD_LedEvents */
/*recently added by santosh 30/11/24 */
static void reboottrigger_timer(void)
{
	printf("System Rebooting...");
	NVIC_SystemReset();
}

void recvdata_send(uint8_t *Data ,uint8_t size)
{
	LmHandlerErrorStatus_t status = LORAMAC_HANDLER_ERROR;
	printf("Inside recvdataprocess\r\n");
	if(size>0)
	{
		Index=0;

		if (LmHandlerIsBusy() == false)
	 	 {
			AppData.Port = LORAWAN_USER_APP_PORT;
		/*-------debugging purpusoe begin-------*/
//			AppData.Buffer[1+(Index++)]='O';
//			AppData.Buffer[1+(Index++)]='K';
//			AppData.Buffer[1+(Index++)]='A';
//			AppData.Buffer[1+(Index++)]='C';
//			AppData.Buffer[1+(Index++)]='K';
//			AppData.BufferSize =Index+1;
//			AppData.Buffer[0]=Index;
	    /*-------debugging purpusoe end-------*/
			for(int i=0;i<size;i++)
			{
				AppData.Buffer[1+(i)]=Data[i];

			}

		    AppData.BufferSize =size+1;
		    AppData.Buffer[0]= size;


//			status = LmHandlerSend(&AppData, LmHandlerParams.IsTxConfirmed, true);
		    status = LmHandlerSend(&AppData, LORAMAC_HANDLER_CONFIRMED_MSG, true);
			if (LORAMAC_HANDLER_SUCCESS == status)
			{
				APP_LOG(TS_ON, VLEVEL_L, "SEND REQUEST\r\n");
				Index=0;
			}
	 	 }
		else{
			APP_LOG(TS_ON, VLEVEL_L,"Unable to send the recived packet\r\n");
		}
	}
}
//void Config_Serial(void){
//	APP_PRINTF("Enter Configuration:\r\n");
//
//}
void recvdataprocess(uint8_t *Data, uint8_t size)
{
	APP_LOG(TS_OFF, VLEVEL_M,"Transmitted Data:\r\n");
	for (int j = 0; j < size; j++) {
		APP_LOG(TS_OFF, VLEVEL_M," 0x%02X ", Data[j]);
	}
	APP_LOG(TS_OFF, VLEVEL_M,"\r\n");

	int i = 0;
	switch (Data[i])
	{
	case ADDMETER: {
		APP_LOG(TS_OFF, VLEVEL_L, "I'm here inside ADDMeter case\r\n");
		uint8_t meterCount = metersList.meterCount;
		bool update = false;
		i++;
		int meterAdd = Data[i];

		if (meterCount >= MAX_METERS) {
			APP_LOG(TS_OFF, VLEVEL_L,
					"Can't store anymore configs, maxconfig's reached\r\n");
		}
		if ((meterCount != 0) && (meterCount <= MAX_METERS)) {
			for (int m = 0; m < meterCount; m++) {
				if (metersList.metersInfo[m].meterID == meterAdd) {
					meterCount = m;
					update = true;
					break;
				}
			}
		}
		metersList.metersInfo[meterCount].meterID = meterAdd;
		APP_LOG(TS_OFF, VLEVEL_L, "Processing meter ID: %u \r\n",
				metersList.metersInfo[meterCount].meterID);
		i++;
		metersList.metersInfo[meterCount].registerLen = Data[i];
		uint8_t len = metersList.metersInfo[meterCount].registerLen;
		for (int r = 0; r < len; r++) {
			i++;
			metersList.metersInfo[meterCount].registers[r].mBusReadFunc = Data[i];
			i++;
			uint16_t addr = Data[i];
			addr = addr * 256;
			i++;
			addr = (addr + Data[i]);
			metersList.metersInfo[meterCount].registers[r].registerAddr = addr;
			i++;
			metersList.metersInfo[meterCount].registers[r].len = Data[i];
			i++;
			metersList.metersInfo[meterCount].registers[r].indexLen = (Data[i]);
			uint8_t indLen =
					metersList.metersInfo[meterCount].registers[r].indexLen;
			for (int j = 0; j < indLen; j++) {
				i++;
				metersList.metersInfo[meterCount].registers[r].indexes[j] =
						Data[i];
			}
		}
		if (!update)
			metersList.meterCount++;
		printConfigData();
		uint32_t size = sizeof(metersList);
		APP_LOG(TS_OFF, VLEVEL_L, "Size of struct: %u", size);
		int status_conf = flash_write((FLASH_PAGE_ADDRESS + BASEMETERLOC),(uint8_t*) &metersList, sizeof(metersList));
		if (status_conf == 0) {
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote configuration  in flash memory \r\n");

		} else {
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		int status_bit = flash_write((MTRCONFIGBITLOC + FLASH_PAGE_ADDRESS),&MeterConfig, sizeof(MeterConfig));
		if (status_bit == 0) {
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote Meter configuration bit  in flash memory \r\n");

		} else {
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		HAL_Delay(100);
//		uint8_t temp = RAK_getConfig();
		RAK_getMeterData();
		RAK_setpage_cnt();
		break;

	}
	case ADDMETERID: {
		printf("adding device id \r\n");
		i++;
		bool update = false;
		int deviceCount = dList.meterCount;
		int count = Data[i];

		if (deviceCount + count >= MAX_METERS) {
			APP_LOG(TS_OFF, VLEVEL_M,"Can't store anymore configs, MAX Device's Reached \r\n");
		}

		for (int j = 0; j < count; j++) {
			deviceCount = dList.meterCount;
			i++;

			int id = Data[i];

			if ((deviceCount != 0) && (deviceCount <= MAX_METERS)) {
				for (int m = 0; m < deviceCount; m++) {
					if (dList.metersInfo[m].deviceID == id) {
						deviceCount = m;
						update = true;
						break;
					}
				}
			}
			dList.metersInfo[deviceCount].deviceID = id;
			APP_LOG(TS_OFF, VLEVEL_M,"DEVICE_ID: %d \r\n", id);
			i++;
			int addr = Data[i];

			printf("METER_ID : %d \r\n", addr);
			dList.metersInfo[deviceCount].meterID = addr;
			APP_LOG(TS_OFF, VLEVEL_M,"i :%d", i);

			if (!update)
				dList.meterCount++;
			printMeterData();
			uint32_t size = sizeof(dList);
			APP_LOG(TS_OFF, VLEVEL_M,"Size of struct :%u", size);
//          api.system.flash.set(BASEDEVICELOC, (uint8_t *)&dList, size);
			int status_conf = flash_write((FLASH_PAGE_ADDRESS + BASEDEVICELOC),(uint8_t*) &dList, size);
			if (status_conf == 0) {
				APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote configuration  in flash memory \r\n");

			} else {
				APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
			}
//          api.system.flash.set(DEViCECONFIGBIT, &DeviceConfig, sizeof(DeviceConfig));
			status_conf = flash_write((FLASH_PAGE_ADDRESS + DEViCECONFIGBIT),(uint8_t*) &DeviceConfig, sizeof(DeviceConfig));
			if (status_conf == 0) {
				APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote Device configuration  in flash memory \r\n");

			} else {
				APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
			}
			HAL_Delay(100);
//			uint8_t temp = RAK_getMeters();


		}
		RAK_getDeviceData();
		RAK_setpage_cnt();
		break;
	}
	case DUTYCYCLE:{
		i++;
		uint8_t Tx_time=Data[i];
		int duty_t = flash_write((FLASH_PAGE_ADDRESS + DUTYCYCLELOC),(uint8_t*)&Tx_time,sizeof(Tx_time));
		if (duty_t == 0) {
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote dutycycle configuration  in flash memory \r\n");
			RAK_setpage_cnt();
		} else {
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
//		uint32_t period=(((Tx_time* 3590000) / 255) + 10000);
		uint32_t period=(Tx_time*10*1000);
		OnTxPeriodicityChanged(period);
		break;
	}
	case ADDBAUDRATE:{
		i++;
		uint8_t Baudrate_t = Data[i];

		int baud=flash_write((FLASH_PAGE_ADDRESS + BAUDRATELOC),(uint8_t*)&Baudrate_t,sizeof(Baudrate_t));
		if(baud==0)
		{
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote baudrate configuration in flash memory \r\n");
			RAK_setpage_cnt();
		}else{
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		NVIC_SystemReset();
		break;
	}
	case ADDPARITY:{
		i++;
		uint8_t Parity_t=Data[i];

		int parit_y= flash_write((FLASH_PAGE_ADDRESS + PARITYLOC),(uint8_t*)&Parity_t,sizeof(Parity_t));
		if(parit_y==0)
		{
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote parity configuration in flash memory \r\n");
			RAK_setpage_cnt();
		}else{
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		NVIC_SystemReset();
		break;
	}
	case FLASHERASE: {
//		i++;

	uint32_t length = RAK_getpage_cnt();
//    	  if(addr==DEViCECONFIGBIT)
//    	  {
//    		  length=sizeof(DeviceConfig);
//    	  }
//    	  else if(addr==BASEDEVICELOC)
//    	  {
//    		  length=sizeof(dList);
//    	  }
//    	  else if(addr==MTRCONFIGBITLOC)
//    	  {
//    		  length=sizeof(MeterConfig);
//    	  }
//    	  else if(addr==BASEMETERLOC)
//    	  {
//    		  length=sizeof(metersList);
//    	  }
//    	  else
//    	  {
//    		  printf("Invalid Size \r\n");
//    	  }
		int flash_conf = flash_erase((FLASH_PAGE_ADDRESS), length);
		if (flash_conf == 0) {
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully erased configuration  in flash memory \r\n");
		} else {
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to erase  flash memory \r\n");
		}
		pages_written = RAK_getpage_cnt();
		APP_LOG(TS_OFF, VLEVEL_L, "packet_cnt: %u \r\n", pages_written);
		int page_set = RAK_setpage_cnt();
		if (page_set == 0) {
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote page in flash memory \r\n");
//			RAK_setpage_cnt();
		} else {
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		APP_LOG(TS_OFF, VLEVEL_M,"Rebooting the Device and committing changes... \r\n");
//		printf("Rebooting System....");
		NVIC_SystemReset();
//		OnSystemReset();
		break;
	}
	case Lora_P2P:
	{
		i++;

		uint8_t lp2p_en=Data[i++];
		uint8_t switch_M=Data[i++];
		if(switch_M==111||switch_M==110)
		{
			RAK_Set_P2P_CMD(switch_M);
		}
		else
		{
			APP_LOG(TS_OFF,VLEVEL_M,"INVALID COMMAND,TRY AGAIN...\r\n");
			break;
		}
		int switch_p2p= flash_write((FLASH_PAGE_ADDRESS +P2P_NVMCONFIGLOC),(uint8_t*)&lp2p_en,sizeof(lp2p_en));
		if(switch_p2p==0)
		{
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote LP2P bit configuration in flash memory \r\n");
//			RAK_setpage_cnt();
		}else{
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		HAL_Delay(100);
		APP_LOG(TS_OFF, VLEVEL_M,"Initiating Device switching to LoRa P2P  \r\n");
//		LoRa_p2p=lp2p_en;
//		LoRaWAN_DeInit();
//		NVIC_SystemReset();
		LoRaWAN_DeInit();
		main();
		break;
	}
	case Set_threshould:
	{
		i++;
		uint8_t byte1=Data[i++];
		uint8_t byte2=Data[i++];
		uint8_t byte3=Data[i++];
		uint8_t byte4=Data[i++];

		uint16_t Max_Threshould = ((uint16_t) byte1<<8|byte2);
		uint16_t Min_Threshould = ((uint16_t) byte3<<8|byte4);
		APP_LOG(TS_OFF, VLEVEL_M, "Max_Threshould: %u \r\n",Max_Threshould);
		APP_LOG(TS_OFF, VLEVEL_M, "Min_Threshould: %u \r\n",Min_Threshould);
		int Max_t = flash_write((FLASH_PAGE_ADDRESS +THRESHOULDLOC1),(uint8_t*)&Max_Threshould,sizeof(Max_Threshould));
		if(Max_t==0)
		{
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote Max_Threshould configuration in flash memory \r\n");
		}
		else
		{
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		HAL_Delay(100);
		int Min_t = flash_write((FLASH_PAGE_ADDRESS +THRESHOULDLOC2),(uint8_t*)&Min_Threshould,sizeof(Min_Threshould));
		if(Min_t==0)
		{
			APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote Min_Threshould configuration in flash memory \r\n");
		}
		else
		{
			APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		}
		break;
	}
	case Reboot:
	{
		HAL_Delay(100);
//		printf("Rebooting the Device... \r\n");
		APP_LOG(TS_OFF, VLEVEL_M,"Rebooting the Device... \r\n");
		NVIC_SystemReset();
		break;
	}

	}
}

void printMeterData() {

	uint32_t size = sizeof(dList);
	APP_LOG(TS_OFF, VLEVEL_L, "Size of struct: %u \r\n", size);
	uint8_t meterCount = dList.meterCount;
	APP_LOG(TS_OFF, VLEVEL_L,"DeviceCount: %d \r\n",meterCount);
  for (int i = 0; i < meterCount; i++) {
	  APP_LOG(TS_OFF, VLEVEL_L,"Meter ID: %u \r\n", dList.metersInfo[i].meterID);
	  APP_LOG(TS_OFF, VLEVEL_L,"Device ID: %d \r\n", dList.metersInfo[i].deviceID);
  }
  APP_LOG(TS_OFF, VLEVEL_L,"\r\n");
}

void printConfigData() {
    // Assuming metersList is a global structure or has been passed to the function
	uint32_t size = sizeof(metersList);
	APP_LOG(TS_OFF, VLEVEL_L, "Size of struct: %u \r\n", size);
    uint8_t meterCount = metersList.meterCount;

    // Print the meter count
    APP_LOG(TS_OFF, VLEVEL_L, "meterCount: %d \r\n", meterCount);

    // Iterate over the meters
    for (int i = 0; i < meterCount; i++) {
        // Print Meter ID and register length
    	APP_LOG(TS_OFF, VLEVEL_L, "Meter ID: %u \r\n", metersList.metersInfo[i].meterID);
        uint8_t len = metersList.metersInfo[i].registerLen;
        APP_LOG(TS_OFF, VLEVEL_L,"len: %d\r\n", len);

        // Iterate over the registers
        for (int j = 0; j < len; j++) {
        	APP_LOG(TS_OFF, VLEVEL_L," Modbus_fucn_Register: %d\r\n", metersList.metersInfo[i].registers[j].mBusReadFunc);
        	APP_LOG(TS_OFF, VLEVEL_L,"Register Addr: %d\r\n", metersList.metersInfo[i].registers[j].registerAddr);
        	APP_LOG(TS_OFF, VLEVEL_L,"Length: %d\r\n", metersList.metersInfo[i].registers[j].len);
        	APP_LOG(TS_OFF, VLEVEL_L,"  Index Length: %d\r\n", metersList.metersInfo[i].registers[j].indexLen);
            // Iterate over the indexes
            for (int k = 0; k < metersList.metersInfo[i].registers[j].indexLen; k++) {

            	APP_LOG(TS_OFF, VLEVEL_L,"Index: %d\r\n", metersList.metersInfo[i].registers[j].indexes[k]);
            }
        }
    }
}
//void printConfigData(void) {
//    // Assuming metersList is a global structure or has been passed to the function
//	mlist mListRead;
//		uint8_t* dataPtr2 = (uint8_t*)&mListRead;
//		int dataSize2 = sizeof(mListRead);
////		int  rd_result = uhal_flash_read((FLASH_PAGE_ADDRESS+BASEMETERLOC), dataPtr2, dataSize2);
//		int  rd_result = flash_read((FLASH_PAGE_ADDRESS+BASEMETERLOC), dataPtr2, dataSize2);
//		if(rd_result==0)
//		{
//			printf("READ flash memory successfully \r\n");
//
//	    uint8_t meterCount = mListRead.meterCount;
//	    // Print the meter count
//	    printf("meterCount: %d\r\n", meterCount);
//
//
//    // Iterate over the meters
//    for (int i = 0; i < meterCount; i++) {
//        // Print Meter ID and register length
//    	printf("Meter ID: %lu \r\n", mListRead.metersInfo[i].meterID);
//        uint8_t Len = mListRead.metersInfo[i].registerLen;
//        printf("len: %d\r\n", Len);
//
//        // Iterate over the registers
//        for (int j = 0; j < Len; j++) {
//            // Print register information
//        	printf("  Modbus_fucn_Register: %u \r\n", mListRead.metersInfo[i].registers[j].mBusReadFunc);
//        	printf("  Register Addr: %d \r\n", mListRead.metersInfo[i].registers[j].registerAddr);
//        	printf("  Length: %u \r\n",mListRead.metersInfo[i].registers[j].len);
//        	printf("  Index Length: %u \r\n", mListRead.metersInfo[i].registers[j].indexLen);
//
//            // Iterate over the indexes
//            for (int k = 0; k <mListRead.metersInfo[i].registers[j].indexLen; k++) {
//                // Print each index
//            	printf("Index: %u \r\n", mListRead.metersInfo[i].registers[j].indexes[k]);
//            }
//            printf("\r\n");
//        }
//    }
//    printf("\r\n");
//    fflush(stdout);
//}
//		else{
//			printf("unable to READ flash memory \r\n");
//			fflush(stdout);
//		}
//		fflush(stdout);
//}
uint8_t RAK_setpage_cnt()
{

	uint8_t page_cnt=pages_written;
	int status_conf = flash_write((FLASH_PAGE_ADDRESS + PAGECOUNT_LOC),(uint8_t*) &page_cnt, sizeof(page_cnt));
	if (status_conf == 0) {
		return 1;
	} else {
		return 0;
	}

}
uint8_t RAK_setP2P_bit(uint8_t lp2p)
{
//	uint8_t lp2p=0;
	int switch_p2p= flash_write((FLASH_PAGE_ADDRESS +P2P_NVMCONFIGLOC),(uint8_t*)&lp2p,sizeof(lp2p));
	if(switch_p2p==0)
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote LP2P bit configuration in flash memory \r\n");
		return 1;
//			RAK_setpage_cnt();
	}else{
		APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to flash memory \r\n");
		return 0;
	}
	HAL_Delay(100);
}

uint8_t RAK_getdutycycle(){
	uint8_t period=0;
	flash_read((FLASH_PAGE_ADDRESS + DUTYCYCLELOC),(uint8_t*)&period, sizeof(period));
	APP_LOG(TS_OFF, VLEVEL_M,"Dutycycle: %u \r\n",period);
	return period;
}

uint8_t RAK_getpage_cnt(){
	uint8_t page_count=0;
	flash_read((FLASH_PAGE_ADDRESS + PAGECOUNT_LOC),(uint8_t*) &page_count, sizeof(page_count));
	if (page_count >= 255) {
		page_count = 0;
	}
	APP_LOG(TS_OFF, VLEVEL_L,"page_count: %d \r\n",page_count);

	return page_count;

}
uint8_t RAK_getConfig() {
  uint8_t config = 0;
  flash_read((FLASH_PAGE_ADDRESS+MTRCONFIGBITLOC), &config, sizeof(config));

  APP_LOG(TS_OFF, VLEVEL_M,"config: %u \r\n",config);
  return config;
}

uint16_t RAK_getSI() {
  uint8_t dutyCycle = 30;
  flash_read((FLASH_PAGE_ADDRESS+DUTYCYCLELOC), (uint8_t *)&dutyCycle, sizeof(dutyCycle));
  if (dutyCycle == 255) {
	  APP_LOG(TS_OFF, VLEVEL_M,"Theres nothing stored in dutycycle,falling back to default value \r\n");
    dutyCycle = 6;
  }
  APP_LOG(TS_OFF, VLEVEL_M,"dutyCycle:%u \r\n",dutyCycle);
  return dutyCycle;
}

uint8_t RAK_getMeters() {
  uint8_t Device_config = 0;
  flash_read((FLASH_PAGE_ADDRESS+DEViCECONFIGBIT), (uint8_t *)&Device_config, sizeof(Device_config));

  APP_LOG(TS_OFF, VLEVEL_M,"DEVICE_config:%u \r\n",Device_config);
  return Device_config;
}

void RAK_getMeterData() {
  uint32_t size = sizeof(metersList);
//  printf("Size of metersList :%lu",size);
  flash_read((FLASH_PAGE_ADDRESS+BASEMETERLOC), (uint8_t *)&metersList, size);

  printConfigData();
}

void RAK_getDeviceData() {
  uint32_t size = sizeof(dList);
//  printf("Size of dList : %lu \r\n",size);
  flash_read((FLASH_PAGE_ADDRESS+BASEDEVICELOC), (uint8_t *)&dList, size);

  printMeterData();
}

uint16_t RAK_getminThreshould()
{
	uint16_t min_limit=0;
	int Min_t = flash_read((FLASH_PAGE_ADDRESS +THRESHOULDLOC2),(uint8_t*)&min_limit,sizeof(min_limit));
	if(Min_t==0)
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Successfully read Min_Threshould from flash memory \r\n");
	}
	else
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Not able to read to flash memory \r\n");
	}
	HAL_Delay(100);
	if(min_limit == 65535)
	{
		min_limit=0;
	}
	return min_limit;
}

uint16_t RAK_getMaxThreshould(){
	uint16_t MAX_limit=0;
	int Max_t = flash_read((FLASH_PAGE_ADDRESS +THRESHOULDLOC1),(uint8_t*)&MAX_limit,sizeof(MAX_limit));
	if(Max_t==0)
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Successfully read Max_Threshould configuration from flash memory \r\n");
	}
	else
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Not able to read from flash memory \r\n");
	}
	HAL_Delay(100);
	if(MAX_limit == 65535)
	{
		MAX_limit=0;
	}
	return MAX_limit;
}
uint8_t RAK_getslaveStatus()
{
    uint8_t ACK_status=0;
    int Read_ACK=flash_read((FLASH_PAGE_ADDRESS + ACK_CMD),(uint8_t*)&ACK_status,sizeof(ACK_status));
    if(Read_ACK==0)
    {
    	APP_LOG(TS_OFF,VLEVEL_H,"Successfully able to store ONN ACKnowledgment in flash ");
    }
    else
    {
    	APP_LOG(TS_OFF,VLEVEL_H,"not able to store ONN ACKnowledgment in flash ");
    }
    if(ACK_status>220)
    {
    	ACK_status=0;
    }
    return ACK_status;
}
uint8_t RAK_get_P2P_CMD()
{
	uint8_t P2P_cmd=0;
	int cmd= flash_read((FLASH_PAGE_ADDRESS + P2P_CMD),(uint8_t*)&P2P_cmd,sizeof(P2P_cmd));
	if(cmd==0)
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Successfully read cmd bit from flash memory \r\n");
	}
	else
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Not able to read from flash memory \r\n");
	}
	HAL_Delay(100);
	return P2P_cmd;

}
uint8_t RAK_Set_P2P_CMD(uint8_t cmd)
{
	int cmd_t = flash_write((FLASH_PAGE_ADDRESS + P2P_CMD),(uint8_t*)&cmd,sizeof(cmd));
	if(cmd_t==0 && cmd==111)
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote on configuration to flash memory \r\n");
		HAL_Delay(100);
		return 1;
	}
	else if(cmd_t==0 && cmd==100)
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Successfully wrote off configuration to flash memory \r\n");
		HAL_Delay(100);
		return 1;
	}
	else
	{
		APP_LOG(TS_OFF, VLEVEL_M,"Not able to write to the flash memory \r\n");
		HAL_Delay(100);
		return 0;
	}

}
readInfo *getMeterConfig() {

  return metersList.metersInfo;
}
uint8_t getTotalMeters() {

  return dList.meterCount;
}
meter *getDeviceConfig() {

  return dList.metersInfo;
}

uint8_t getDeviceCont() {

  return dList.meterCount;
}
/*recently added by santosh 30/11/24 */
void prepareUpload(int index){
	uint8_t reg0, reg1 , reg2, reg3;
	reg0=Mod_Data[3 +index];
	index++;
	reg1=Mod_Data[3 +index];
	index++;
	reg2=Mod_Data[3 +index];
	index++;
	reg3=Mod_Data[3 +index];
	APP_LOG(TS_OFF, VLEVEL_L,"=0x%02X, 0x%02X, 0x%02X, 0x%02X \r\n",reg2,reg3,reg0,reg1);
	AppData.Buffer[3+(Index++)]=reg2;
	AppData.Buffer[3+(Index++)]=reg3;
	AppData.Buffer[3+(Index++)]=reg0;
	AppData.Buffer[3+(Index++)]=reg1;
	modbus_data= ((uint32_t)reg2 << 24) |
	                    ((uint32_t)reg3<< 16) |
	                    ((uint32_t)reg0<< 8)  |
	                    ((uint32_t)reg1);
//	float data=modbus_data;
	APP_LOG(TS_OFF,VLEVEL_L,"Modbus_Data:%u mm\r\n",modbus_data);
}

void send_cmd(void)
{
	uint16_t ON_trigger= RAK_getminThreshould();
	uint16_t OFF_trigger= RAK_getMaxThreshould();
	uint8_t status=RAK_getslaveStatus();
//	APP_LOG(TS_OFF,VLEVEL_M,"STATUS :%u\r\n",status);
	uint8_t cmd;
	if((modbus_data>ON_trigger)&&(status != 211))//&&(modbus_data<12000)&&(modbus_data>0))
	{
		//send ON cmd;
		cmd=111;
		RAK_Set_P2P_CMD(cmd);
		uint8_t switch_P =1;
		RAK_setP2P_bit(switch_P);
//		main();
		// set the bit to enter P2P mode

	}
	else if((modbus_data<OFF_trigger)&&(status != 200))//&&(modbus_data<12000)&&(modbus_data>0))
	{
		//send off cmd;
		cmd=100;
		RAK_Set_P2P_CMD(cmd);
		HAL_Delay(100);
		uint8_t switch_P2P = 1;
		RAK_setP2P_bit(switch_P2P);
		//set the bit to enter the P2P mode
	}
	else
	{
		APP_LOG(TS_OFF, VLEVEL_M, status == 200 ? "SLAVE DEVICE IS ALREADY OFF\r\n" : "SLAVE DEVICE IS ALREADY ON\r\n");
		APP_LOG(TS_OFF, VLEVEL_M,"continuing with LoRaWan and radar monitoring\r\n");
		return;
	}
	APP_LOG(TS_OFF, VLEVEL_M,"Initiating Device switching to LoRa P2P  \r\n");
	LoRaWAN_DeInit();
	HAL_Delay(1000);
//	 if(join_fail_flg==104)
//	 {
//
//		 NVIC_SystemReset();
//	 }
	 main();
}

void errorcodeupload(int index)
{
	uint8_t err0,err1,err2,err3;
	if(index==1)
	{
		err0 = 186;
		err1 = 220;
		err2 = 0;
		err3 = 12;
	}
	else if(index==2)
	{
		err0 = 222;
		err1 = 173;
		err2 = 190;
		err3 = 239;
	}
	else
	{
		printf("invalid option code \r\n");
		return;
	}
	printf("=0x%02X, 0x%02X, 0x%02X, 0x%02X",err0,err1,err2,err3);
	AppData.Buffer[3+(Index++)]=err0;
	AppData.Buffer[3+(Index++)]=err1;
	AppData.Buffer[3+(Index++)]=err2;
	AppData.Buffer[3+(Index++)]=err3;
}

static void OnIwdgTrigger_Timer(void)
{
	IWDG_Reset();
}

void IWDG_Reset(void)
{
	printf("feeding the watchdog \r\n");
	HAL_IWDG_Refresh(&hiwdg); //refreshing watch dog
}
/**
 * this function is too be called when switching to lora p2p to free the resources
 * utilized by lorawan
 */
void LoRaWAN_DeInit(void)
{
	APP_LOG(TS_OFF, VLEVEL_M,"inside LoRaWAN_DeInit ... \r\n");
    /* Stop and delete active timers */
    UTIL_TIMER_Stop(&Reboot_Timer);
//    UTIL_TIMER_Delete(&Reboot_Timer);

//    UTIL_TIMER_Stop(&IWDG_feedTimer);
//    UTIL_TIMER_Delete(&IWDG_feedTimer);

    UTIL_TIMER_Stop(&TxTimer);
//    UTIL_TIMER_Delete(&TxTimer);
//    UTIL_TIMER_DeInit();

    /* Unregister tasks from the scheduler */
    UTIL_SEQ_PauseTask((1 << CFG_SEQ_Task_DAY_Reboot));
//    UTIL_SEQ_PauseTask((1 << CFG_SEQ_Task_IwdgFeed));
    UTIL_SEQ_PauseTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent));
    UTIL_SEQ_PauseTask((1 << CFG_SEQ_Task_LoRaStoreContextEvent));
    UTIL_SEQ_PauseTask((1 << CFG_SEQ_Task_LoRaStopJoinEvent));
    LmHandlerDeInit();
	HAL_RNG_DeInit(&hrng);
	HAL_UART_DeInit(&huart1);
	HAL_UART_DeInit(&huart2);
	MX_GPIO_DeInit();
	HAL_DMA_DeInit(&hdma_usart1_tx);
	HAL_DMA_DeInit(&hdma_usart2_tx);
	HAL_RTC_DeInit(&hrtc);
	UTIL_TIMER_DeInit();
	HAL_DeInit();

    /* Deinitialize the LoRaWAN stack */


    /* Reset security keys if applicable */
    // SecureElementResetKeys();

    /* Deinitialize peripherals */
    // HAL_SPI_DeInit(&hspi);
    // HAL_GPIO_DeInit(GPIOx, GPIO_PIN_x);

    /* Reset application-specific variables */
    // Reset global variables and flags
}

/* USER CODE END PrFD_LedEvents */

static void OnTxData(LmHandlerTxParams_t *params)
{
  /* USER CODE BEGIN OnTxData_1 */
	  if ((params != NULL))
	  {
	    /* Process Tx event only if its a mcps response to prevent some internal events (mlme) */
	    if (params->IsMcpsConfirm != 0)
	    {
//	      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET); /* LED_GREEN */
	//      UTIL_TIMER_Start(&TxLedTimer);

	      APP_LOG(TS_OFF, VLEVEL_M, "\r\n###### ========== MCPS-Confirm =============\r\n");
	      APP_LOG(TS_OFF, VLEVEL_H, "###### U/L FRAME:%04d | PORT:%d | DR:%d | PWR:%d", params->UplinkCounter,
	              params->AppData.Port, params->Datarate, params->TxPower);

	      APP_LOG(TS_OFF, VLEVEL_H, " | MSG TYPE:");
	      if (params->MsgType == LORAMAC_HANDLER_CONFIRMED_MSG)
	      {
	        APP_LOG(TS_OFF, VLEVEL_H, "CONFIRMED [%s]\r\n", (params->AckReceived != 0) ? "ACK" : "NACK");
	      }
	      else
	      {
	        APP_LOG(TS_OFF, VLEVEL_H, "UNCONFIRMED\r\n");
	      }
	    }
	  }
  /* USER CODE END OnTxData_1 */
}

static void OnJoinRequest(LmHandlerJoinParams_t *joinParams)
{
  /* USER CODE BEGIN OnJoinRequest_1 */
	  if (joinParams != NULL)
	  {
	    if (joinParams->Status == LORAMAC_HANDLER_SUCCESS)
	    {
//	      UTIL_TIMER_Stop(&JoinLedTimer);
//	      HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET); /* LED_RED */
	      dev_Nonce=Dev_Nonce;
	      APP_LOG(TS_OFF, VLEVEL_M, "\r\n###### = JOINED = ");
	      if (joinParams->Mode == ACTIVATION_TYPE_ABP)
	      {
	        APP_LOG(TS_OFF, VLEVEL_M, "ABP ======================\r\n");
	      }
	      else
	      {
	        APP_LOG(TS_OFF, VLEVEL_M, "OTAA =====================\r\n");
	        HAL_Delay(100);
//	        sendACKstatus();
	      }
	      APP_LOG(TS_OFF, VLEVEL_H, "###### U/L FRAME:JOIN | DR:%d | PWR:%d\r\n", joinParams->Datarate, joinParams->TxPower);
	      int S_devnounce_t=flash_write((FLASH_PAGE_ADDRESS + DEV_Nounce_LOC),(uint8_t*)&dev_Nonce,sizeof(dev_Nonce));
	      if (S_devnounce_t==0)
	      {
	     	printf("Successfully wrote Devnounce in flash memory \r\n");
	     	APP_LOG(TS_OFF, VLEVEL_M, "stored Devnonce: %u \r\n",dev_Nonce);
	      }
	      else
	      {
	      	printf("Not able to write to flash memory \r\n");
	      }

	    }
	    else
	    {
	      APP_LOG(TS_OFF, VLEVEL_M, "\r\n###### = JOIN FAILED\r\n");
	      dev_Nonce=Dev_Nonce;
	      APP_LOG(TS_OFF, VLEVEL_H, "###### U/L FRAME:JOIN | DR:%d | PWR:%d\r\n", joinParams->Datarate, joinParams->TxPower);
	      UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaStoreContextEvent), CFG_SEQ_Prio_0);
//	      StoreContext();
	      /*----------------if it fails for more then 5 minutes restart begin ----------------------*/
	//      LmHandlerFlagStatus_t J_status = LmHandlerJoinStatus();
	//      APP_PRINTF("Join Status:%u \r\n",J_status);
	//      APP_PRINTF("Current Tick: %u \r\n", HAL_GetTick());
	      int F_devnounce_t=flash_write((FLASH_PAGE_ADDRESS + DEV_Nounce_LOC),(uint8_t*)&dev_Nonce,sizeof(dev_Nonce));
	      if (F_devnounce_t==0)
	      {
	     	printf("Successfully wrote Devnounce in flash memory \r\n");
	     	APP_LOG(TS_OFF, VLEVEL_M, "stored Devnonce: %u \r\n",dev_Nonce);
	      }
	      else
	      {
	      	printf("Not able to write to flash memory \r\n");
	      }

	      if((LmHandlerJoinStatus() != LORAMAC_HANDLER_SET) && ((HAL_GetTick() - join_start_time) > JOIN_TIMEOUT_MS) )
	      {

	          APP_PRINTF("Join process failed. Restarting device...\n");
	          NVIC_SystemReset();  // Perform a system reset
	     //     OnSystemReset();
	      }

		  if((M_Config == 1)&&( D_Config == 1))
		 	  {
		     	if(M_Count < getDeviceCont())
		     	{
		 	      meter_data(M_Count);
		     	}

		 		M_Count++;
		     	if(M_Count >= getDeviceCont())
		         {
		      	   M_Count=0;
		         }
		 	  }
//		  	  HAL_Delay(3000);
		  join_fail_flg=104;
		  int F_joinfail_t=flash_write((FLASH_PAGE_ADDRESS + JOIN_FAIL_FLG_LOC),(uint8_t*)&join_fail_flg,sizeof(join_fail_flg));
		  if (F_joinfail_t==0)
		  {
			printf("Successfully wrote join_fail_flg in flash memory \r\n");
			APP_LOG(TS_OFF, VLEVEL_M, "stored join_fail_flg: %u \r\n",join_fail_flg);
		  }
		  else
		  {
			printf("Not able to write to flash memory \r\n");
		  }
		  send_cmd();

	     /*----------------if it fails for more then 5 minutes restart end---------------------*/
	    }


	  }
  /* USER CODE END OnJoinRequest_1 */
}

static void OnBeaconStatusChange(LmHandlerBeaconParams_t *params)
{
  /* USER CODE BEGIN OnBeaconStatusChange_1 */
	  if (params != NULL)
	  {
	    switch (params->State)
	    {
	      default:
	      case LORAMAC_HANDLER_BEACON_LOST:
	      {
	        APP_LOG(TS_OFF, VLEVEL_M, "\r\n###### BEACON LOST\r\n");
	        break;
	      }
	      case LORAMAC_HANDLER_BEACON_RX:
	      {
	        APP_LOG(TS_OFF, VLEVEL_M,
	                "\r\n###### BEACON RECEIVED | DR:%d | RSSI:%d | SNR:%d | FQ:%d | TIME:%d | DESC:%d | "
	                "INFO:02X%02X%02X %02X%02X%02X\r\n",
	                params->Info.Datarate, params->Info.Rssi, params->Info.Snr, params->Info.Frequency,
	                params->Info.Time.Seconds, params->Info.GwSpecific.InfoDesc,
	                params->Info.GwSpecific.Info[0], params->Info.GwSpecific.Info[1],
	                params->Info.GwSpecific.Info[2], params->Info.GwSpecific.Info[3],
	                params->Info.GwSpecific.Info[4], params->Info.GwSpecific.Info[5]);
	        break;
	      }
	      case LORAMAC_HANDLER_BEACON_NRX:
	      {
	        APP_LOG(TS_OFF, VLEVEL_M, "\r\n###### BEACON NOT RECEIVED\r\n");
	        break;
	      }
	    }
	  }
  /* USER CODE END OnBeaconStatusChange_1 */
}

static void OnSysTimeUpdate(void)
{
  /* USER CODE BEGIN OnSysTimeUpdate_1 */

  /* USER CODE END OnSysTimeUpdate_1 */
}

static void OnClassChange(DeviceClass_t deviceClass)
{
  /* USER CODE BEGIN OnClassChange_1 */
 APP_LOG(TS_OFF, VLEVEL_M, "Switch to Class %c done\r\n", "ABC"[deviceClass]);
  /* USER CODE END OnClassChange_1 */
}

static void OnMacProcessNotify(void)
{
  /* USER CODE BEGIN OnMacProcessNotify_1 */

  /* USER CODE END OnMacProcessNotify_1 */
  UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LmHandlerProcess), CFG_SEQ_Prio_0);

  /* USER CODE BEGIN OnMacProcessNotify_2 */

  /* USER CODE END OnMacProcessNotify_2 */
}

static void OnTxPeriodicityChanged(uint32_t periodicity)
{
  /* USER CODE BEGIN OnTxPeriodicityChanged_1 */

  /* USER CODE END OnTxPeriodicityChanged_1 */
  TxPeriodicity = periodicity;

  if (TxPeriodicity == 0)
  {
    /* Revert to application default periodicity */
    TxPeriodicity = APP_TX_DUTYCYCLE;
  }

  /* Update timer periodicity */
  UTIL_TIMER_Stop(&TxTimer);
  UTIL_TIMER_SetPeriod(&TxTimer, TxPeriodicity);
  UTIL_TIMER_Start(&TxTimer);
  /* USER CODE BEGIN OnTxPeriodicityChanged_2 */

  /* USER CODE END OnTxPeriodicityChanged_2 */
}

static void OnTxFrameCtrlChanged(LmHandlerMsgTypes_t isTxConfirmed)
{
  /* USER CODE BEGIN OnTxFrameCtrlChanged_1 */

  /* USER CODE END OnTxFrameCtrlChanged_1 */
  LmHandlerParams.IsTxConfirmed = isTxConfirmed;
  /* USER CODE BEGIN OnTxFrameCtrlChanged_2 */

  /* USER CODE END OnTxFrameCtrlChanged_2 */
}

static void OnPingSlotPeriodicityChanged(uint8_t pingSlotPeriodicity)
{
  /* USER CODE BEGIN OnPingSlotPeriodicityChanged_1 */

  /* USER CODE END OnPingSlotPeriodicityChanged_1 */
  LmHandlerParams.PingSlotPeriodicity = pingSlotPeriodicity;
  /* USER CODE BEGIN OnPingSlotPeriodicityChanged_2 */

  /* USER CODE END OnPingSlotPeriodicityChanged_2 */
}

static void OnSystemReset(void)
{
  /* USER CODE BEGIN OnSystemReset_1 */

  /* USER CODE END OnSystemReset_1 */
  if ((LORAMAC_HANDLER_SUCCESS == LmHandlerHalt()) && (LmHandlerJoinStatus() == LORAMAC_HANDLER_SET))
  {
    NVIC_SystemReset();
  }
  /* USER CODE BEGIN OnSystemReset_Last */

  /* USER CODE END OnSystemReset_Last */
}

static void StopJoin(void)
{
  /* USER CODE BEGIN StopJoin_1 */

  /* USER CODE END StopJoin_1 */

  UTIL_TIMER_Stop(&TxTimer);
//  dev_Nonce=Dev_Nonce;

  if (LORAMAC_HANDLER_SUCCESS != LmHandlerStop())
  {
    APP_LOG(TS_OFF, VLEVEL_M, "LmHandler Stop on going ...\r\n");
  }
  else
  {
    APP_LOG(TS_OFF, VLEVEL_M, "LmHandler Stopped\r\n");
    if (LORAWAN_DEFAULT_ACTIVATION_TYPE == ACTIVATION_TYPE_ABP)
    {
      ActivationType = ACTIVATION_TYPE_OTAA;
      APP_LOG(TS_OFF, VLEVEL_M, "LmHandler switch to OTAA mode\r\n");
    }
    else
    {
      ActivationType = ACTIVATION_TYPE_ABP;
      APP_LOG(TS_OFF, VLEVEL_M, "LmHandler switch to ABP mode\r\n");
    }
    LmHandlerConfigure(&LmHandlerParams);
    LmHandlerJoin(ActivationType, true);
    UTIL_TIMER_Start(&TxTimer);
  }
  UTIL_TIMER_Start(&StopJoinTimer);
  /* USER CODE BEGIN StopJoin_Last */

  /* USER CODE END StopJoin_Last */
}

static void OnStopJoinTimerEvent(void *context)
{
  /* USER CODE BEGIN OnStopJoinTimerEvent_1 */

  /* USER CODE END OnStopJoinTimerEvent_1 */
  if (ActivationType == LORAWAN_DEFAULT_ACTIVATION_TYPE)
  {
    UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaStopJoinEvent), CFG_SEQ_Prio_0);
  }
  /* USER CODE BEGIN OnStopJoinTimerEvent_Last */

  /* USER CODE END OnStopJoinTimerEvent_Last */
}

static void StoreContext(void)
{
  LmHandlerErrorStatus_t status = LORAMAC_HANDLER_ERROR;

  /* USER CODE BEGIN StoreContext_1 */

  /* USER CODE END StoreContext_1 */
  status = LmHandlerNvmDataStore();

  if (status == LORAMAC_HANDLER_NVM_DATA_UP_TO_DATE)
  {
    APP_LOG(TS_OFF, VLEVEL_M, "NVM DATA UP TO DATE\r\n");
  }
  else if (status == LORAMAC_HANDLER_ERROR)
  {
    APP_LOG(TS_OFF, VLEVEL_M, "NVM DATA STORE FAILED\r\n");
  }
  /* USER CODE BEGIN StoreContext_Last */

  /* USER CODE END StoreContext_Last */
}

static void OnNvmDataChange(LmHandlerNvmContextStates_t state)
{
  /* USER CODE BEGIN OnNvmDataChange_1 */

  /* USER CODE END OnNvmDataChange_1 */
  if (state == LORAMAC_HANDLER_NVM_STORE)
  {
    APP_LOG(TS_OFF, VLEVEL_M, "NVM DATA STORED\r\n");
  }
  else
  {
    APP_LOG(TS_OFF, VLEVEL_M, "NVM DATA RESTORED\r\n");
  }
  /* USER CODE BEGIN OnNvmDataChange_Last */

  /* USER CODE END OnNvmDataChange_Last */
}

static void OnStoreContextRequest(void *nvm, uint32_t nvm_size)
{
  /* USER CODE BEGIN OnStoreContextRequest_1 */

  /* USER CODE END OnStoreContextRequest_1 */
  /* store nvm in flash */
  if (FLASH_IF_Erase(LORAWAN_NVM_BASE_ADDRESS, FLASH_PAGE_SIZE) == FLASH_IF_OK)
  {
    FLASH_IF_Write(LORAWAN_NVM_BASE_ADDRESS, (const void *)nvm, nvm_size);
  }
  /* USER CODE BEGIN OnStoreContextRequest_Last */

  /* USER CODE END OnStoreContextRequest_Last */
}

static void OnRestoreContextRequest(void *nvm, uint32_t nvm_size)
{
  /* USER CODE BEGIN OnRestoreContextRequest_1 */

  /* USER CODE END OnRestoreContextRequest_1 */
  FLASH_IF_Read(nvm, LORAWAN_NVM_BASE_ADDRESS, nvm_size);
  /* USER CODE BEGIN OnRestoreContextRequest_Last */

  /* USER CODE END OnRestoreContextRequest_Last */
}

