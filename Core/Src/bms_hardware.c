
#include <stdint.h>
#include "bms_hardware.h"
#include "spi.h"
#include "gpio.h"
//#include "stm32g0xx_ll_spi.h"

void cs_low(void)
{
 // output_low(pin);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
}

void cs_high(void)
{
  //output_high(pin);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
}

/*void delay_u(uint16_t micro)
{
	HAL_Delay(micro/1000);
}*/

void delay_ms(uint16_t milli)
{
  HAL_Delay(milli);
}
/*
Writes an array of bytes out of the SPI port

*/
uint16_t data1[15]={0};
uint8_t data[15];
uint8_t p;

void spi_write_array(uint8_t len, // Option: Number of bytes to be written on the SPI port
                     uint8_t data[] //Array of bytes to be written on the SPI port
                    )
{
	//while(HAL_SPI_GetState(&hspi1)!=HAL_SPI_STATE_READY)
	  HAL_Delay(1);
	  HAL_SPI_Transmit(&hspi1,data,len,5000);
} 

/*
 Writes and read a set number of bytes using the SPI port.

*/

void spi_write_read(uint8_t tx_Data[],//array of data to be written on SPI port
                    uint8_t tx_len, //length of the tx data arry
                    uint8_t rx_data[],//Input: array that will store the data read by the SPI port
                    uint8_t rx_len //Option: number of bytes to be read from the SPI port
                   )
{

	//while ((HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY))
	  HAL_Delay(1);
		HAL_SPI_Transmit(&hspi1,tx_Data,tx_len,5000);

	  HAL_SPI_Receive(&hspi1,rx_data,rx_len,5000);
  	//HAL_Delay(300);
}

uint8_t spi_read_byte(uint8_t tx_dat)
{
	uint16_t dataLen = 1;
  uint8_t rx_data[1];
  uint8_t data;
	
	HAL_SPI_TransmitReceive(&hspi1,&tx_dat,rx_data,dataLen,5000);
  return(rx_data[0]);
}
