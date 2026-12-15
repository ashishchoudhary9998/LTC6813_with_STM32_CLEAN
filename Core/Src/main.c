/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
//#include "stdint.h"
//#include "stdio.h"
//#include "stdbool.h"
#include <math.h>
#include "LTC681x.h"
#include "LTC6813.h"
#include "bms_hardware.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define ENABLED 1
#define DISABLED 0
#define DATALOG_ENABLED 1
#define DATALOG_DISABLED 0
#define PWM 1
#define SCTL 2
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
const uint8_t TOTAL_IC = 1;//!<number of ICs in the daisy chain

/*************************************************************************
 ADC Command Configurations. See LTC681x.h for options
**************************************************************************/
const uint8_t ADC_OPT = ADC_OPT_DISABLED; //!< ADC Mode option bit
const uint8_t ADC_CONVERSION_MODE =MD_7KHZ_3KHZ; //!< ADC Mode
const uint8_t ADC_DCP = DCP_DISABLED; //!< Discharge Permitted 
const uint8_t CELL_CH_TO_CONVERT =CELL_CH_ALL; //!< Channel Selection for ADC conversion
const uint8_t AUX_CH_TO_CONVERT = AUX_CH_ALL; //!< Channel Selection for ADC conversion
const uint8_t STAT_CH_TO_CONVERT = STAT_CH_ALL; //!< Channel Selection for ADC conversion
const uint8_t SEL_ALL_REG = REG_ALL; //!< Register Selection 
const uint8_t SEL_REG_A = REG_1; //!< Register Selection 
const uint8_t SEL_REG_B = REG_2; //!< Register Selection 

const uint16_t MEASUREMENT_LOOP_TIME = 500; //!< Loop Time in milliseconds(ms)

//Under Voltage and Over Voltage Thresholds
const uint16_t OV_THRESHOLD = 41000; //!< Over voltage threshold ADC Code. LSB = 0.0001 ---(4.1V)
const uint16_t UV_THRESHOLD = 30000; //!< Under voltage threshold ADC Code. LSB = 0.0001 ---(3V)

//Loop Measurement Setup. These Variables are ENABLED or DISABLED. Remember ALL CAPS
const uint8_t WRITE_CONFIG = DISABLED;  //!< This is to ENABLED or DISABLED writing into to configuration registers in a continuous loop
const uint8_t READ_CONFIG = DISABLED; //!< This is to ENABLED or DISABLED reading the configuration registers in a continuous loop
const uint8_t MEASURE_CELL = ENABLED; //!< This is to ENABLED or DISABLED measuring the cell voltages in a continuous loop
const uint8_t MEASURE_AUX = DISABLED; //!< This is to ENABLED or DISABLED reading the auxiliary registers in a continuous loop
const uint8_t MEASURE_STAT = DISABLED; //!< This is to ENABLED or DISABLED reading the status registers in a continuous loop
const uint8_t PRINT_PEC = DISABLED; //!< This is to ENABLED or DISABLED printing the PEC Error Count in a continuous loop
/************************************
  END SETUP
*************************************/

/*******************************************************
 Global Battery Variables received from 681x commands
 These variables store the results from the LTC6813
 register reads and the array lengths must be based
 on the number of ICs on the stack
 ******************************************************/

 cell_asic BMS_IC[TOTAL_IC];

/*************************************************************************
 Set configuration register. Reffer to the data sheet
**************************************************************************/

bool REFON = true; //!< Reference Powered Up Bit
bool ADCOPT = false; //!< ADC Mode option bit
bool GPIOBITS_A[5] = {false,false,true,true,true}; //!< GPIO Pin Control // Gpio 1,2,3,4,5
bool GPIOBITS_B[4] = {false,false,false,false}; //!< GPIO Pin Control // Gpio 6,7,8,9
uint16_t UV=UV_THRESHOLD; //!< Under voltage Comparison Voltage
uint16_t OV=OV_THRESHOLD; //!< Over voltage Comparison Voltage
bool DCCBITS_A[12] = {false,false,false,false,false,false,false,false,false,false,false,false}; //!< Discharge cell switch //Dcc 1,2,3,4,5,6,7,8,9,10,11,12
bool DCCBITS_B[7]= {false,false,false,false,false,false,false}; //!< Discharge cell switch //Dcc 0,13,14,15
bool DCTOBITS[4] = {true,false,true,false}; //!< Discharge time value //Dcto 0,1,2,3  // Programed for 4 min 
/*Ensure that Dcto bits are set according to the required discharge time. Refer to the data sheet */
bool FDRF = false; //!< Force Digital Redundancy Failure Bit
bool DTMEN = true; //!< Enable Discharge Timer Monitor
bool PSBITS[2]= {false,false}; //!< Digital Redundancy Path Selection//ps-0,1

uint16_t voltage[18];
uint8_t writereg[6];
uint8_t writeregb[6];
uint8_t readreg[8];
uint8_t readregb[8];
uint8_t SPI_write[6];
uint8_t SPI_read[8];
uint16_t GPIO_read[3];
float AUXL_Data1[6];
//uint8_t AUXL_Data2[6];
//uint32_t conv_time = 0;
//int8_t error = 0;
uint16_t u16Tempr1,u16Tempr2,U16Tempr3,u16oldtemperature,u16oldtemperature1,u16oldtemperature2,u16oldtemperature3,u16oldtemperature4;
uint16_t u16new_temprature,u16new_temprature1,Cell_Temp21;
uint16_t Cell_Temp1,Cell_Temp2,Cell_Temp3,Cell_Temp211;
int16_t  CellVoltDiff,High_Cell,MinCellVolt;
uint16_t u16Dischrging_Current;
int High_Cell_Index;
double currentTemperature = 0;
double rThermistor = 0;            // Holds thermistor resistance value

bool GetCellBalanceState;
/****************************************************/
float Ntc_Tmp;
float Ntc_Tmp_Raw;
uint16_t Ntc_R;
/* R1 resistance */
#define NTC_UP_R 10000.0f

/* constants of Steinhart-Hart equation */
#define A 0.0008736528f
#define B 0.000253893f
#define C 0.0000001816f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void measurement_loop(uint8_t datalog_en);
void Read_GPIO(void);
void Write_Read_Reg(void);
void Read_Reg(void);
void Cell_ADC_Measurement(void);
void Read_Cell_Voltage(void);
void Combined_Cell_Voltage(void);
void SPI_Communication(void);
void temp_cal(void);
void temp_cal1(void);
void Read_AUX(void);
void cell_balancing(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int t3_val;
int t4_val;
//int i=0;
uint8_t current_ic;
uint32_t i;
int cfg_peca;
int cfg_pecb;
int comm_pec;
uint32_t temp14;

int thermistor_adc_val;
double output_voltage, thermistor_resistance, therm_res_ln, temperature; 
int thermistor_adc_val1;
double output_voltage1, thermistor_resistance1, therm_res_ln1, temperature1; 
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
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  LTC6813_init_cfg(TOTAL_IC, BMS_IC);
  LTC6813_init_cfgb(TOTAL_IC,BMS_IC);
  for (uint8_t current_ic = 0; current_ic<TOTAL_IC;current_ic++) 
  {
    LTC6813_set_cfgr(current_ic,BMS_IC,REFON,ADCOPT,GPIOBITS_A,DCCBITS_A, DCTOBITS, UV, OV);
    LTC6813_set_cfgrb(current_ic,BMS_IC,FDRF,DTMEN,PSBITS,GPIOBITS_B,DCCBITS_B);   
  }   
  LTC6813_reset_crc_count(TOTAL_IC,BMS_IC);
  LTC6813_init_reg_limits(TOTAL_IC,BMS_IC);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	//	measurement_loop(DATALOG_ENABLED);
	  /*   wakeup_idle(TOTAL_IC);
       HAL_Delay(1);
       LTC6813_wrcfg(TOTAL_IC,BMS_IC);  // writes onto configuration register A
       LTC6813_wrcfgb(TOTAL_IC,BMS_IC); // writes onto configuration register B
       HAL_Delay(100);
		
		   LTC6813_rdcfg(TOTAL_IC,BMS_IC);
		   LTC6813_rdcfgb(TOTAL_IC,BMS_IC); 
		   HAL_Delay(100);
		
       LTC6813_adcv(ADC_CONVERSION_MODE,ADC_DCP,CELL_CH_TO_CONVERT);
       LTC6813_pollAdc();
		   HAL_Delay(100);
       
       //wakeup_idle(TOTAL_IC);
		   //LTC6813_rdcv(0, TOTAL_IC,BMS_IC);
       LTC6813_rdcv(SEL_ALL_REG,TOTAL_IC,BMS_IC);
       HAL_Delay(100);

        for (current_ic = 0 ; current_ic < TOTAL_IC; current_ic++)
        {
        for (i=0; i<BMS_IC[0].ic_reg.cell_channels; i++)
          {

            voltage[i] =(BMS_IC[current_ic].cells.c_codes[i]*0.0001);
            delay_ms(100);
          }
        }*/
			//measurement_loop(DATALOG_ENABLED);
			//Write_Read_Reg();
			//HAL_Delay(50);
			//Read_Reg();
			//HAL_Delay(50);
		//	Cell_ADC_Measurement();
		//	HAL_Delay(50);
			//Read_AUX();
			Read_GPIO();
			cell_balancing();
			//HAL_Delay(50);
			temp_cal();
			//temp_cal1();
			//HAL_Delay(50);
		//	SPI_Communication();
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV16;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void cell_balancing(void)
{
  High_Cell = voltage[0];
	MinCellVolt = voltage[0];

 for(int i=1;i<18;i++)
  {
  if(voltage[i]>High_Cell)
	  {
     High_Cell=voltage[i];
		 High_Cell_Index = i+1;
		}
  if(voltage[i]<MinCellVolt)
	  {
     MinCellVolt=voltage[i];
		}
  }
	//CellVoltDiff = voltage[17] - MinCellVolt;//CellVoltage[10]
	CellVoltDiff = High_Cell - MinCellVolt;
	if((CellVoltDiff > 30)&&(voltage[BMS_IC[0].ic_reg.cell_channels] >= 3600)&&(u16Dischrging_Current==0))
	{
	LTC6813_set_discharge(High_Cell_Index,TOTAL_IC,BMS_IC);
	}
	
	else
    {
      if (GetCellBalanceState == true) // 
      {
        if ((CellVoltDiff <= 10u) || (u16Dischrging_Current>10))  // if 
				 
        {
          LTC6813_clear_discharge(TOTAL_IC,BMS_IC);
        }
      }
			  
    }
}

void temp_cal(void)
{
	//thermistor_adc_val = GPIO_read[0]*100;
	/*thermistor_adc_val = GPIO_read[0];
  output_voltage = ( (thermistor_adc_val * 3.3) / 4095 );
  thermistor_resistance = ( ( 3.3 * ( 10.0 / output_voltage ) ) - 10 ); // Resistance in kilo ohms 
  thermistor_resistance = thermistor_resistance * 1000 ; // Resistance in ohms  
  therm_res_ln = log(thermistor_resistance);
	temperature = ( 1 / ( 0.001129148 + ( 0.000234125 * therm_res_ln ) + ( 0.0000000876741 * therm_res_ln * therm_res_ln * therm_res_ln ) ) );  //Temperature in Kelvin 
  temperature = 273.15 - temperature; // Temperature in degree Celsius */
	
	
	
/*	const int    SAMPLE_NUMBER      = 10;
  const double BALANCE_RESISTOR   = 9710.0;
	const double MAX_ADC            = 4095.0;
	const double BETA               = 3974.0;
	const double ROOM_TEMP          = 298.15;   // room temperature in Kelvin
	const double RESISTOR_ROOM_TEMP = 10000.0;
//	double rThermistor = 0;            // Holds thermistor resistance value
  double tKelvin     = 0;            // Holds calculated temperature
  double tCelsius    = 0;            // Hold temperature in celsius
  double adcAverage  = 0;            // Holds the average voltage measurement
  int    adcSamples[SAMPLE_NUMBER];  // Array to hold each voltage measurement
	
	for (int i = 0; i < SAMPLE_NUMBER; i++) 
  {
    adcSamples[i] = GPIO_read[0];  // read from pin and store
    HAL_Delay(10);        // wait 10 milliseconds
  }
	
	for (int i = 0; i < SAMPLE_NUMBER; i++) 
  {
    adcAverage += adcSamples[i];      // add all samples up . . .
  }
  adcAverage /= SAMPLE_NUMBER;        // . . . average it w/ divide

  rThermistor = BALANCE_RESISTOR * ( (MAX_ADC / adcAverage) - 1);
	
	tKelvin = (BETA * ROOM_TEMP) / 
            (BETA + (ROOM_TEMP * log(rThermistor / RESISTOR_ROOM_TEMP)));
	
	tCelsius = tKelvin - 273.15;  // convert kelvin to celsius 
  currentTemperature = tCelsius;*/
	
	/* calc. ntc resistance */
	Ntc_R = ((NTC_UP_R)/((4095.0/GPIO_read[0]) - 1));

	/* temp */
	float Ntc_Ln = log(Ntc_R);
	/* calc. temperature */
	Ntc_Tmp = (1.0/(A + B*Ntc_Ln + C*Ntc_Ln*Ntc_Ln*Ntc_Ln)) - 273.15;

	
}

void temp_cal1(void)
{
	thermistor_adc_val1 = GPIO_read[1]*100;
  output_voltage1 = ( (thermistor_adc_val1 * 3.3) / 4095 );
  thermistor_resistance1 = ( ( 3.3 * ( 10.0 / output_voltage1 ) ) - 10 ); // Resistance in kilo ohms 
  thermistor_resistance1= thermistor_resistance1 * 1000 ; // Resistance in ohms  
  therm_res_ln1 = log(thermistor_resistance1);
	temperature1 = ( 1 / ( 0.001129148 + ( 0.000234125 * therm_res_ln1 ) + ( 0.0000000876741 * therm_res_ln1 * therm_res_ln1 * therm_res_ln1 ) ) );  //Temperature in Kelvin 
  temperature1 = 273.15 - temperature1; // Temperature in degree Celsius 
}

void Write_Read_Reg(void)
{
	wakeup_sleep(TOTAL_IC);
  LTC6813_wrcfg(TOTAL_IC,BMS_IC); // Write into Configuration Register
  LTC6813_wrcfgb(TOTAL_IC,BMS_IC); // Write into Configuration Register B
  wakeup_idle(TOTAL_IC);
  LTC6813_rdcfg(TOTAL_IC,BMS_IC); // Read Configuration Register  
  LTC6813_rdcfgb(TOTAL_IC,BMS_IC); // Read Configuration Register B
	
	for (current_ic = 0 ; current_ic < TOTAL_IC; current_ic++)
        {
        for(int i = 0;i<6;i++)
          {
            writereg[i] =(BMS_IC[current_ic].config.tx_data[i]);
            //delay_ms(100);
          }
		cfg_peca = pec15_calc(6,&BMS_IC[current_ic].config.tx_data[0]);
				}
					
	for (current_ic = 0 ; current_ic < TOTAL_IC; current_ic++)
        {
        for(int i = 0;i<6;i++)
          {
            writeregb[i] =(BMS_IC[current_ic].configb.tx_data[i]);
            //delay_ms(100);
          }
		cfg_pecb = pec15_calc(6,&BMS_IC[current_ic].configb.tx_data[0]);
        }
}

void Read_Reg(void)
{
	wakeup_sleep(TOTAL_IC);
  LTC6813_rdcfg(TOTAL_IC,BMS_IC);
  LTC6813_rdcfgb(TOTAL_IC,BMS_IC);
  for (int current_ic=0; current_ic<TOTAL_IC; current_ic++)
  {
    for(int i = 0; i < 6; i++)
    {
      
      readreg[i] = (BMS_IC[current_ic].config.rx_data[i]);
    } 
		
		readreg[6] = BMS_IC[current_ic].config.rx_data[6];
		readreg[7] = BMS_IC[current_ic].config.rx_data[7];
	}
  
  for (int current_ic=0; current_ic<TOTAL_IC; current_ic++)
  {
    for(int i = 0; i < 6; i++)
    {
      readregb[i] = (BMS_IC[current_ic].configb.rx_data[i]);
    }
		readregb[6] = BMS_IC[current_ic].configb.rx_data[6];
		readregb[7] = BMS_IC[current_ic].configb.rx_data[7];
  }		

}

void Cell_ADC_Measurement(void)
{
	wakeup_sleep(TOTAL_IC);
  LTC6813_adcv(ADC_CONVERSION_MODE,ADC_DCP,CELL_CH_TO_CONVERT);
  LTC6813_pollAdc();
	wakeup_idle(TOTAL_IC);
  LTC6813_rdcv(0, TOTAL_IC,BMS_IC);
  for (int current_ic = 0 ; current_ic < TOTAL_IC; current_ic++) //Reading Cell Voltages
  {
    for (int i=0; i<BMS_IC[0].ic_reg.cell_channels; i++)
    {
     voltage[i] = (BMS_IC[current_ic].cells.c_codes[i]*0.0001); 
    } 
  }
}

void Read_AUX(void)
{
	wakeup_sleep(TOTAL_IC);
  LTC6813_adax(ADC_CONVERSION_MODE, AUX_CH_TO_CONVERT);
  LTC6813_pollAdc();
	wakeup_sleep(TOTAL_IC);
  LTC6813_rdaux(SEL_ALL_REG,TOTAL_IC,BMS_IC);
	for (int current_ic =0 ; current_ic < TOTAL_IC; current_ic++)
  {
		for (int i=0; i < 5; i++)
      {
       AUXL_Data1[i] = (BMS_IC[current_ic].aux.a_codes[i]*0.0001);
      }
		for (int i=6; i < 10; i++)
      {
//        AUXL_Data2[i] =(BMS_IC[current_ic].aux.a_codes[i]*0.0001);        
      }	
}
}

void Read_GPIO(void)
{   
	 wakeup_sleep(TOTAL_IC);
   LTC6813_adcvax(ADC_CONVERSION_MODE,ADC_DCP);
   LTC6813_pollAdc();
   wakeup_idle(TOTAL_IC);
   LTC6813_rdcv(SEL_ALL_REG, TOTAL_IC,BMS_IC); // Set to read back all cell voltage registers
 
   wakeup_idle(TOTAL_IC);
   LTC6813_rdaux(SEL_REG_A,TOTAL_IC,BMS_IC); // Set to read back aux register A  
   for (int current_ic =0 ; current_ic < TOTAL_IC; current_ic++)
  {
      for (int i=0; i <2; i++)
      {
        //GPIO_read[i] = (BMS_IC[current_ic].aux.a_codes[i]*0.0001);
				GPIO_read[i] = (BMS_IC[current_ic].aux.a_codes[i])/100;
      }
			
			for (int i=0; i<BMS_IC[0].ic_reg.cell_channels; i++)
      {
        //voltage[i] = (BMS_IC[current_ic].cells.c_codes[i]*0.0001); 
				voltage[i] = (BMS_IC[current_ic].cells.c_codes[i])/10; 
				//voltage[i] = voltage[i]/10; 
      }  
  }
	
}

void SPI_Communication(void)
{
	    for (uint8_t current_ic = 0; current_ic<TOTAL_IC;current_ic++) 
      {
        //Communication control bits and communication data bytes. Refer to the data sheet.
        BMS_IC[current_ic].com.tx_data[0]= 0x81; // Icom CSBM Low(8) + data D0 (0x11)
        BMS_IC[current_ic].com.tx_data[1]= 0x10; // Fcom CSBM Low(0) 
        BMS_IC[current_ic].com.tx_data[2]= 0xA2; // Icom CSBM Falling Edge (A) + data D1 (0x25)
        BMS_IC[current_ic].com.tx_data[3]= 0x50; // Fcom CSBM Low(0)    
        BMS_IC[current_ic].com.tx_data[4]= 0xA1; // Icom CSBM Falling Edge (A) + data D2 (0x17)
        BMS_IC[current_ic].com.tx_data[5]= 0x79; // Fcom CSBM High(9)
      }
      wakeup_sleep(TOTAL_IC);   
      LTC6813_wrcomm(TOTAL_IC,BMS_IC);               
      for (int current_ic = 0; current_ic<TOTAL_IC; current_ic++)
      {
        for(int i = 0; i < 6; i++)
        {
          SPI_write[i] = BMS_IC[current_ic].com.tx_data[i];
        }
        comm_pec = pec15_calc(6,&BMS_IC[current_ic].com.tx_data[0]);
      }
      wakeup_idle(TOTAL_IC);
      LTC6813_stcomm(3); 

      wakeup_idle(TOTAL_IC);
      LTC6813_rdcomm(TOTAL_IC,BMS_IC);                       
      for (int current_ic=0; current_ic<TOTAL_IC; current_ic++)
			{
			for(int i = 0; i < 6; i++)
				{
					
					SPI_read[i] = (BMS_IC[current_ic].com.rx_data[i]);
				}
				SPI_read[6]= BMS_IC[current_ic].com.rx_data[6];
				SPI_read[7]= BMS_IC[current_ic].com.rx_data[7];
			}
	
}

void measurement_loop(uint8_t datalog_en)
{
  //int8_t error = 0;
  //char input = 0;
  
      if (WRITE_CONFIG == ENABLED)
      {
        wakeup_idle(TOTAL_IC);
        LTC6813_wrcfg(TOTAL_IC,BMS_IC);
        LTC6813_wrcfgb(TOTAL_IC,BMS_IC);
    
      }
    
      if (READ_CONFIG == ENABLED)
      {
        wakeup_idle(TOTAL_IC);
        LTC6813_rdcfg(TOTAL_IC,BMS_IC);
       // check_error(error);
        LTC6813_rdcfgb(TOTAL_IC,BMS_IC); 
       // check_error(error);
    
      }
    
      if (MEASURE_CELL == ENABLED)
      {
        wakeup_idle(TOTAL_IC);
        LTC6813_adcv(ADC_CONVERSION_MODE,ADC_DCP,CELL_CH_TO_CONVERT);
        LTC6813_pollAdc();
        wakeup_idle(TOTAL_IC);
        LTC6813_rdcv(0, TOTAL_IC,BMS_IC);
       // check_error(error);
       
      }
    
      if (MEASURE_AUX == ENABLED)
      {
        wakeup_idle(TOTAL_IC);
        LTC6813_adax(ADC_CONVERSION_MODE , AUX_CH_ALL);
        LTC6813_pollAdc();
        wakeup_idle(TOTAL_IC);
        LTC6813_rdaux(0,TOTAL_IC,BMS_IC); // Set to read back all aux registers
       // check_error(error);
       
      }
    
      if (MEASURE_STAT == ENABLED)
      {
        wakeup_idle(TOTAL_IC);
        LTC6813_adstat(ADC_CONVERSION_MODE, STAT_CH_ALL);
        LTC6813_pollAdc();
        wakeup_idle(TOTAL_IC);
        LTC6813_rdstat(0,TOTAL_IC,BMS_IC); // Set to read back all aux registers
      //  check_error(error);
       
      }
       for (current_ic = 0 ; current_ic < TOTAL_IC; current_ic++)
        {
        for (i=0; i<BMS_IC[0].ic_reg.cell_channels; i++)
          {

            voltage[i] =(BMS_IC[current_ic].cells.c_codes[i]*0.0001);
//            delay_ms(100);
          }
        }
      
       HAL_Delay(MEASUREMENT_LOOP_TIME);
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
