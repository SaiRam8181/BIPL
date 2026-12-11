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
#include "adc.h"
#include "dma.h"
#include "iwdg.h"
#include "app_lorawan.h"
#include "rng.h"
#include "rtc.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "modbus_crc.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "lora_app.h"
#include "app_subghz_phy.h"
#include "sys_app.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum _FLASH_RETURN_CODE
{
    RETURN_OK,
    BUFF_OVERFLOW,
	INTERNAL_ERR,
} FLASH_RETURN_CODE;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX_RANGE 9000
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
mlist metersList;
deviceIDList dList;
uint8_t RxData[BUFFER];
uint8_t TxData[BUFFER];
uint16_t Data[BUFFER];
uint16_t D_Buf=0;
uint8_t Device_Id;
uint8_t Mod_Data[BUFFER];
uint32_t page_size = 2048;
uint8_t pages_written=0;
static uint8_t page_buff[2048];
bool send_data =false;

//IWDG_HandleTypeDef hiwdg;
//RNG_HandleTypeDef hrng;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
int32_t uhal_flash_write (uint32_t addr, uint8_t *buff, uint32_t len);
int32_t uhal_flash_read (uint32_t addr, uint8_t *buff, uint32_t len);
int32_t uhal_flash_erase (uint32_t addr, uint32_t len);
void MX_IWDG_Init(void);
void TIM16_Init(void);
void TIM16_IRQHandler(void);
void MX_RNG_Init(void);
uint16_t GenerateRandomNumber(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *data, int len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)data, len, HAL_MAX_DELAY);
    return len;
}

int _read(int file, char *data, int len) {
    for (int i = 0; i < len; i++) {
        // Receive one byte at a time
        if (HAL_UART_Receive(&huart2, (uint8_t *)&data[i], 1, HAL_MAX_DELAY) != HAL_OK) {
            return i; // Return if an error occurs
        }

        // Stop reading on newline or carriage return
        if (data[i] == '\n' || data[i] == '\r') {
            data[i] = '\0'; // Null-terminate the string
            break;
        }
    }
    return strlen(data); // Return the length of the string received
}

int32_t uhal_flash_write (uint32_t addr, uint8_t *buff, uint32_t len) {
    /* Unlock the Flash to enable the flash control register access *************/
    HAL_FLASH_Unlock();

    /* Clear all error flags */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS);
//    printf("all flags cleared \r\n");
    uint32_t uhal_addr = addr;
    uint8_t* data = buff;
    while(uhal_addr < addr + len) {
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD , uhal_addr, *(uint64_t *)data) == HAL_OK) {
          uhal_addr += 8;
    	  data += 8;
      } else {
	  HAL_FLASH_Lock();
	  	  printf("unable to save in falsh memory\r\n");
          return INTERNAL_ERR;
      }
    }

    HAL_FLASH_Lock();
    printf("saved in flash successfully \r\n");
    return RETURN_OK;
}

int32_t uhal_flash_read (uint32_t addr, uint8_t *buff, uint32_t len) {

    memcpy(buff, (uint8_t*)(uintptr_t)addr, len);
    return RETURN_OK;
}

int32_t uhal_flash_erase (uint32_t addr, uint32_t len) {
    /* Unlock the Flash to enable the flash control register access *************/
    HAL_FLASH_Unlock();

    /* Clear all error flags */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS);

    uint32_t page_cnt = (len+2047) / page_size;
    uint32_t pageError = 0;

    static FLASH_EraseInitTypeDef EraseInitStruct;

    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Page      = (addr - 0x08000000) / page_size;
    EraseInitStruct.NbPages   = page_cnt;

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &pageError) != HAL_OK) {
      HAL_FLASH_Lock();
      return INTERNAL_ERR;
    }

    HAL_FLASH_Lock();
    printf("Erased all data successfully from flash \r\n");
   return RETURN_OK;
}

int32_t flash_write (uint32_t addr, uint8_t *buff, uint32_t len) {
//	printf("Inside (not uhal) Flash write \r\n");

    uint32_t actual_addr, actual_len, curr_page, remaining;
    uint8_t *buffp;

    if (page_size > 2048) {

        return BUFF_OVERFLOW;
    }

    if(compare_page_buff(addr,buff,len))
        return RETURN_OK;

    if (addr % page_size != 0) {
        actual_addr = (addr / page_size) * page_size;
    } else {
        actual_addr = addr;
    }

    if ((len + (addr - actual_addr)) % page_size != 0) {
        actual_len = (((len + (addr - actual_addr)) / page_size) + 1) * page_size;
    } else {
        actual_len = len + (addr - actual_addr);
    }

    buffp = buff;
    remaining = len;
    for (curr_page = 0 ; curr_page < (actual_len/page_size) ; curr_page++) {
        uhal_flash_read(actual_addr + page_size*curr_page, page_buff, page_size);
//        printf("exited uhal flash read\r\n");
        //handle the 1st page
        if (curr_page == 0) {
            if (len > (page_size - (addr - actual_addr))) {
                memcpy(page_buff+(addr - actual_addr), buffp, (page_size - (addr - actual_addr)));


                buffp += (page_size - (addr - actual_addr));
                remaining -= (page_size - (addr - actual_addr));
            } else {
                memcpy(page_buff+(addr - actual_addr), buffp, len);

                buffp += len;
                remaining -= len;
            }
        //handle the last page
        } else if ((curr_page) + 1 >= (actual_len/page_size) ) {
            memcpy(page_buff, buffp, remaining);

        } else {
            memcpy(page_buff, buffp, page_size);

            buffp += page_size;
            remaining -= page_size;
        }

        if (uhal_flash_erase(actual_addr + page_size*curr_page, page_size) != RETURN_OK) {
            return INTERNAL_ERR;
        }

        if (uhal_flash_write(actual_addr + page_size*curr_page, page_buff, page_size) != RETURN_OK) {
            return INTERNAL_ERR;
        }
        pages_written++;
    }
    printf("Total pages written: %u \r\n", pages_written);  // Print the number of pages written
//    printf("exited flash write\r\n");
//    RAK_setpage_cnt();
    return RETURN_OK;
}

int32_t flash_read (uint32_t addr, uint8_t *buff, uint32_t len) {
//	printf("entered flash read\r\n");
    uint32_t actual_addr, actual_len, curr_page, remaining;
    uint8_t *buffp;


    if (page_size > 2048) {

        return BUFF_OVERFLOW;
    }

    if (addr % page_size != 0) {
        actual_addr = (addr / page_size) * page_size;
    } else {
        actual_addr = addr;
    }

    if ((len + (addr - actual_addr)) % page_size != 0) {
        actual_len = (((len + (addr - actual_addr)) / page_size) + 1) * page_size;
    } else {
        actual_len = len + (addr - actual_addr);
    }

    buffp = buff;
    remaining = len;
    for (curr_page = 0 ; curr_page < (actual_len/page_size) ; curr_page++) {
        uhal_flash_read(actual_addr + page_size*curr_page, page_buff, page_size);
        //handle the 1st page
        if (curr_page == 0) {
            if (len > (page_size - (addr - actual_addr))) {
                memcpy(buffp, page_buff+(addr - actual_addr), (page_size - (addr - actual_addr)));
                buffp += (page_size - (addr - actual_addr));
                remaining -= (page_size - (addr - actual_addr));
            } else {
                memcpy(buffp, page_buff+(addr - actual_addr), len);
                buffp += len;
                remaining -= len;
            }
        //handle the last page
        } else if ((curr_page) + 1 >= (actual_len/page_size) ) {
            memcpy(buffp, page_buff, remaining);
        } else {
            memcpy(buffp, page_buff, page_size);
            buffp += page_size;
            remaining -= page_size;
        }
    }
//    printf("exited flash read\r\n");
    return RETURN_OK;
}

int32_t flash_erase(uint32_t addr, uint32_t len) {
	HAL_FLASH_Unlock();

    /* Clear all error flags */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS);

    uint32_t page_cnt = len;
    uint32_t pageError = 0;

    static FLASH_EraseInitTypeDef EraseInitStruct;

    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Page      = (addr - 0x08000000) / page_size;
    EraseInitStruct.NbPages   = page_cnt;

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &pageError) != HAL_OK) {
      HAL_FLASH_Lock();
      return INTERNAL_ERR;
    }

    HAL_FLASH_Lock();
//    printf("Erased all data successfully from flash \r\n");
   return RETURN_OK;
}

//int32_t selective_erase(uint32_t addr, uint32_t len)
//{
//    uint32_t page_size =2048;
//    uint32_t actual_addr;
//    if (addr % page_size != 0) {
//        actual_addr = (addr / page_size) * page_size;
//        // actual_addr = (len+2047) / page_size;
//    } else {
//        actual_addr = addr;
//    }
//    /* Unlock the Flash to enable the flash control register access *************/
//    HAL_FLASH_Unlock();
//
//    /* Clear all error flags */
//    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS);
//
//    uint32_t page_cnt = (len + page_size - 1) / page_size;
//    uint32_t pageError = 0;
//
//    static FLASH_EraseInitTypeDef EraseInitStruct;
//    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
//    // EraseInitStruct.Page      = (addr - 0x08000000) / page_size;
//    EraseInitStruct.Page      = (actual_addr - 0x08000000) / page_size;
//    EraseInitStruct.NbPages   = page_cnt;
//    pages_written=(pages_written- page_cnt);
//
//
//    if (HAL_FLASHEx_Erase(&EraseInitStruct, &pageError) != HAL_OK) {
//      HAL_FLASH_Lock();
//      return INTERNAL_ERR;
//    }
//
//    HAL_FLASH_Lock();
////    printf("Erased all data successfully from flash \r\n");
//   return RETURN_OK;
//}

bool compare_page_buff(uint32_t addr, uint8_t *buff,uint32_t len)
{
//    uint32_t page_size = udrv_flash_get_page_size();
    uint32_t buf_size = 1024;
//    uint8_t flag = 0;
    uint8_t tmp_buff[buf_size];
    for(uint8_t i = 0;i<page_size/buf_size;i++)
    {
        if(len >= buf_size)
        {
            flash_read(addr + buf_size*i,tmp_buff,buf_size);
            if(memcmp(tmp_buff,buff + buf_size*i,buf_size) != 0)
                return false;

        }
        else
        {
            flash_read(addr + buf_size*i,tmp_buff,len);
            if(memcmp(tmp_buff,buff + buf_size*i,len) != 0)
                return false;

            break;
        }
        len -= buf_size;
    }
    return true;
}

void sendData(uint8_t *data,int len_t)
{
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_1, GPIO_PIN_SET);
    HAL_UART_Transmit(&huart1, data, len_t, 1000);
    HAL_Delay(2); // Adjust delay as needed
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
}



void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{



	if (huart->Instance == USART1) {
		for (int i = 0; i < Size; i++) {
//			printf("0x%02X ", RxData[i]);
			Data[i]= RxData[i];
		}
		D_Buf = Size;
		for (int i = 0; i < sizeof(RxData); i++) {
		    RxData[i] = 0;
		}

		HAL_UARTEx_ReceiveToIdle_IT(huart, RxData, sizeof(RxData));

	}
}

void meter_data(int i){


uint8_t regtype , Len;
uint16_t regaddr;


		  printf("Total Meter Count: %u\r\n",metersList.meterCount);
		  printf("Total Device Count: %u\r\n",dList.meterCount);
		  uint32_t size2 =sizeof( metersList);
		  printf("Size of packet_t mListDataSize: %lu\r\n",size2);
		  printf("Device_meter_ID:%lu \r\n",dList.metersInfo[i].meterID);
		  Device_Id =dList.metersInfo[i].deviceID;
		  for (int j = 0; j < metersList.meterCount; j++)
		  {
//		      printf("mlist_Meter_ID: %lu\r\n", metersList.metersInfo[j].meterID);
//		      MeterID= metersList.metersInfo[j].meterID;

		      if(dList.metersInfo[i].meterID == metersList.metersInfo[j].meterID)
		      {
		    	  printf("dList_Meter ID:%lu \r\n",dList.metersInfo[i].meterID);
		    	  printf("mlist_Meter ID:%lu \r\n",metersList.metersInfo[j].meterID);

		    	  Device_Id =dList.metersInfo[i].deviceID;
		    	  printf("Device ID:%u \r\n",Device_Id);
		    	  uint8_t Reg_length = metersList.metersInfo[j].registerLen;
		    	  printf("Register set Length: %d \r\n",Reg_length);
		          if (Reg_length > 125)  // modbus master library cannot read more than 125 registers at once.
		          {

		            printf("Length is beyond acceptable limit \r\n");
		            break;
		          }
		      int l = 0;

		      for (int k = 0; k < Reg_length; k++)
		      {
		          printf("Register = %d, mBusReadFunc = %u, registerAddr = %d, length = %u, indexLen = %u",
		                 k,
		                 metersList.metersInfo[j].registers[k].mBusReadFunc,
		                 metersList.metersInfo[j].registers[k].registerAddr,
		                 metersList.metersInfo[j].registers[k].len,
		                 metersList.metersInfo[j].registers[k].indexLen);



		          regtype=metersList.metersInfo[j].registers[k].mBusReadFunc;
		          regaddr=metersList.metersInfo[j].registers[k].registerAddr;
		          Len=metersList.metersInfo[j].registers[k].len;

	//	          bool modbus_request_t(uint8_t regtype,uint8_t regaddr,uint8_t Len );
//		          	int n=0;
		          	TxData[0] = Device_Id; // Slave ID
		          	TxData[1] = regtype;
				    TxData[2] = (regaddr>> 8) & 0xFF; // Starting Address High
				  	TxData[3] = (regaddr & 0xFF);  // Starting Address Low
				    TxData[4] = 0; // Quantity of Registers High
				    TxData[5] = Len; // Quantity of Registers Low
				    uint16_t Cr_c = crc16(TxData, 6);
				    TxData[6] = Cr_c & 0xFF;         // CRC Low Byte
				    TxData[7] = (Cr_c >> 8) & 0xFF; // CRC High Byte
				    uint8_t length=8;
				    printf(" Sent Modbus Request :");
				    for(int m=0;m<8;m++)
				    {
				    	printf(" %d", TxData[m]);
				    }
				    sendData(TxData,length);
				    HAL_Delay(1000);
	//			    if(set_intrp==true)
	//			    {
	//			    	set_intrp=false;
	//			    }
				    printf("\r\n");


			    printf("Received modbus Data:");
			    if(D_Buf>5)
			    {
					for (int j = 0; j < D_Buf; j++) {
						printf(" 0x%02X ", Data[j]);
					}
					printf("\r\n");
					D_Buf=0;

					// Extract key Modbus parameters
			    	uint8_t slave_id=Data[0];
			    	uint8_t modbus_function=Data[1];
			    	uint16_t len =Data[2];
			    	uint8_t L_crc =Data[len+3];
			    	uint8_t H_crc =Data[len+4];
			    	uint16_t CRC_value = (H_crc << 8) | L_crc;

			    	printf("Slave Id: 0x%02X ,Modbus function: 0x%02X ,length: 0x%02X high_crc_bit:0x%02X low_crc_bit:0x%02X\r\n",slave_id,modbus_function,len,H_crc,L_crc);

			    	// Populate Mod_Data
			    	int mod_data_index=0;
			    	Mod_Data[mod_data_index++]=slave_id;
			    	Mod_Data[mod_data_index++]=modbus_function;
			    	Mod_Data[mod_data_index++]=len;

			    	// Print non-zero Mod_Buff values and update Mod_Data
			        printf("Mod_Buff: ");
			        for (int i = 0; i < len; i++)
			        {
			            uint8_t value = Data[3 + i];
			            if (value != 0) {
			                printf("0x%02X ", value);
			            }
			            Mod_Data[mod_data_index++] = value;
			        }
			        printf("\r\n");

			        // Print Mod_Data
			    	for(int i=0;i<mod_data_index;i++)
			    	{
			    		printf("0x%02X ", Mod_Data[i]);
			    	}
			        printf("\r\n");
	//		        uint16_t crc_calculated = crc16((uint8_t*)Data,(len+3));

			        // Calculate CRC for Mod_Data
			        uint16_t crc_calculated = crc16(Mod_Data,mod_data_index);
				    uint8_t crc_low_byte = crc_calculated & 0xFF;         // CRC Low Byte
				    uint8_t crc_high_byte = (crc_calculated >> 8) & 0xFF; // CRC High Byte
				    printf("calculated crc_hig_byte: 0x%02X ,calculated crc_low_byte: 0x%02X\r\n",crc_high_byte,crc_low_byte);

				    // Validate CRC
				    if(crc_calculated == CRC_value)
				    {
				    	printf("Sending data for packeting\r\n");
				        printf("indexes=");
					    for ( ; l < metersList.metersInfo[j].registers[k].indexLen; l++)
					    {
				              printf("%u", metersList.metersInfo[j].registers[k].indexes[l]);
				              int index = metersList.metersInfo[j].registers[k].indexes[l];
				              prepareUpload(index*2);
				         }
				         printf("\r\n");
				    }

				    else
				    {
				    	printf("CRC value didn't matched\r\n");
				    	int E=1;
				    	errorcodeupload(E);
				    	break;
				    }
	//		    	D_Buf=0;
	//		    	len=0;
			    }

			    else
			    {
			    	printf("invalid response \r\n");
			    	int R=2;
			    	errorcodeupload(R);
			    	break;
			    }

		      }
		      break;

		  }
		     else{
		    	  printf("Meter_Id not found,Don't Panic trying... \r\n");
		      }
		    printf("moving to next mlist_Meter_Id....\r\n");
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
  MX_RNG_Init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
//  MX_ADC_Init();
  MX_RTC_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
	  APP_LOG(TS_OFF, VLEVEL_M,"inside Main ... \r\n");
	  uint8_t Lp2p = 0;
	  flash_read((FLASH_PAGE_ADDRESS+P2P_NVMCONFIGLOC), (uint8_t *)&Lp2p , sizeof(Lp2p));
	  APP_LOG(TS_OFF, VLEVEL_L,"LP2P bit:%u\r\n",Lp2p);

	  if( (Lp2p != 1)) //(LoRa_p2p!=1) ||
	  {
		MX_LoRaWAN_Init();
	  }
	  else
	  {
		MX_SubGHz_Phy_Init();
	  }
	  HAL_Delay(3000);
	  MX_RNG_Init();

	  uint8_t page_cnt = RAK_getpage_cnt();
	  if(( page_cnt!= 0) && ( page_cnt != 255 ))
	  {
		  pages_written =  page_cnt;
	  }

	  HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_IT(&huart1, RxData, sizeof(RxData));
	  if (result == HAL_OK)
	  {
		  printf("Successfully started receiving data to idle %d\n",result);
	  } else if (result == HAL_BUSY) {
		  printf(" UART is busy, handle accordingly %d\n",result);
	  } else if (result == HAL_ERROR) {
		  printf("An error occurred, handle accordingly %d\n",result);
	  } else if (result == HAL_TIMEOUT) {
		  printf(" A timeout occurred, handle accordingly %d\n",result);
	  }
	  else {
		  printf("UART ReceiveToIdle failed! Status: %d\n", result);
	  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
if(( Lp2p != 1)) //LoRa_p2p!=1 ||
{
  Radar_Init();
  while (1)
  {
    /* USER CODE END WHILE */
    MX_LoRaWAN_Process();

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
else
{
  while (1)
  {
	/* USER CODE END WHILE */
	MX_SubGHz_Phy_Process();

	/* USER CODE BEGIN 3 */
  }
}
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_LSE
                              |RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_11;
  RCC_OscInitStruct.LSIDiv = RCC_LSI_DIV1;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the SYSCLKSource, HCLK, PCLK1 and PCLK2 clocks dividers
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK3|RCC_CLOCKTYPE_HCLK
                              |RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1
                              |RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.AHBCLK3Divider = RCC_SYSCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

///* USER CODE BEGIN 4 */
//void MX_IWDG_Init(void)
//{
//
//  /* USER CODE BEGIN IWDG_Init 0 */
//
//  /* USER CODE END IWDG_Init 0 */
//
//  /* USER CODE BEGIN IWDG_Init 1 */
//
//  /* USER CODE END IWDG_Init 1 */
//  hiwdg.Instance = IWDG;
//  hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
//  hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
//  hiwdg.Init.Reload = 3750;
//  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  /* USER CODE BEGIN IWDG_Init 2 */
//  /* USER CODE END IWDG_Init 2 */
//
//}

//void MX_RNG_Init(void)
//{
//	__HAL_RCC_RNG_CLK_ENABLE();
//
//    hrng.Instance = RNG;
//
//    if (HAL_RNG_Init(&hrng) != HAL_OK)
//    {
//        Error_Handler(); // Handle RNG initialization error
//       printf("Failed to initialize random number generator \r\n");
//    }
//}

uint16_t GenerateRandomNumber(void)
{
    uint32_t randomNumber=0;
    uint16_t RNG_Num=0;
    if (HAL_RNG_GenerateRandomNumber(&hrng, &randomNumber) == HAL_OK)
    {
        printf("Generated Random Number: %lu \r\n", randomNumber);
        RNG_Num = ((uint16_t)randomNumber % MAX_RANGE);
        printf("Generated Random Delay: %u \r\n", RNG_Num);
    }
    else
    {
        printf("Failed to generate random number \r\n");
    }
    // trigger IWDG here we will have 29s window  our watch dog bark
//    HAL_IWDG_Refresh(&hiwdg);
    return RNG_Num;
}

void Radar_Init(void)
{
	  printf("Setting Radar in query mode \r\n");
		TxData[0] = 83; // Slave ID
		TxData[1] = 48;
	    TxData[2] = 48; // Starting Address High
		TxData[3] = 48;  // Starting Address Low
	    TxData[4] = 64; // Quantity of Registers High
	    TxData[5] = 77;
	    TxData[6] = 111;
	    TxData[7] = 100;
	    TxData[8] = 101;
	    TxData[9] = 61;
	    TxData[10]= 49;// Quantity of Registers Low
	//    uint16_t Cr_c = crc16(TxData, 6);
	    TxData[11] = 13;     // CRC Low Byte
	    TxData[12] = 10; // CRC High Byte
	    printf(" Sent Modbus Request :");
	    for(int m=0;m<13;m++)
	    {
	  	  printf(" %d", TxData[m]);
	    }
	    printf("\r\n");
	    uint8_t len_t=13;
	    sendData(TxData,len_t);
	    HAL_Delay(50);

	    printf("Received modbus Data:");
	    if(D_Buf>5)
	    {
			for (int j = 0; j < D_Buf; j++)
			{
				printf(" 0x%02X ", Data[j]);
			}
			printf("\r\n");
			uint8_t D_len=D_Buf;
			D_Buf=0;
			int mod_data_index=0;
			 printf("Mod_Buff: ");
			for (int i = 0; i < D_len; i++)
			{
				uint8_t value = Data[i];
				printf("0x%02X ", value);
				Mod_Data[mod_data_index++] = value;
			}
			printf("\r\n");

			// Print Mod_Data
			for(int i=0;i<mod_data_index;i++)
			{
				printf("0x%02X ", Mod_Data[i]);
			}
			printf("\r\n");
	        uint8_t ACK_r[14]={65,48,48,49,35,77,111,100,101,45,79,75,13,10};
	        bool isequal=true;
		    // Validate CRC
	        for(int j=0;j<14;j++)
	        {
	        	if(Mod_Data[j]!=ACK_r[j])
	        	{
	        		printf("ack didn't matched \r\n ");
	        		isequal=false;
	        		break;
	        	}
	        	Mod_Data[j]=0;
	        }
		    if(isequal)
		    {
		    	printf("Radar ACK received and Matched, Config success \r\n");
		    }
		    else
		    {
		    	printf("Radar ACK didn't matched...retrying ,Config failed\r\n");
		    	NVIC_SystemReset();
		    }
	    }
	    else
	    {
	    	printf("invalid response\r\n");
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
