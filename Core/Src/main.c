/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2022 STMicroelectronics.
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
#include "oled_ssd1306.h"
#include "buzzer.h"
#include "max6675.h"
//#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi1_tx;
DMA_HandleTypeDef hdma_spi2_rx;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
#define MENU_POS_COUNT 3 //number of menu items

//oled
extern uint8_t oledRefreshActiveFlag;

//USB
uint16_t MessageLength = 0;
uint8_t TxBuffer[40];
uint8_t RxBuffer[40];

uint8_t buf[32];
// temperatures
uint8_t readTemperatureFlag = 0;
double bedTemperature = 0;
double expectedBedTemperature = 90;
double pcbTemperature = 0;

//menu
int16_t menuPos = 1;
int16_t menuYPos = 0;
uint8_t menuActiveFlag = 1;

// AC set
double bedPower = 0;

//others
int16_t encoderPosition = 0;
uint8_t buttonFlag = 0;
uint8_t menuPosition[] = {0, 0, 0, 0, 0};
uint8_t menuLevel = 0;

typedef struct {
    double setpoint;
    int power;
    int windowCycles;
    int cycleIndex;
} HeaterControl;

HeaterControl preheater;
uint8_t preheater_active_flag = 0;

uint8_t fan1_flag = 0;

#define BUF_SIZE 20
double tempBuf[BUF_SIZE];
uint8_t bufIndex = 0;
uint8_t bufFilled = 0;
const double sampleTimeSec = 0.2;
double rate = 0;
static int32_t lastEncoderCount = 0;

int16_t testCounter = 0;
double correctedPCBTemp = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */
void click_callback(uint8_t direction);
void display_main_menu(void);
void display_preheat_start(void);
void display_preheat_set(void);
void preheater_init(void);
void preheater_deinit(void);
void read_bed_temperature(double *temperature);
void read_pcb_temperature(double *temperature);
void set_fan1(uint8_t on_flag);
void calc_power(void);
void addTemp(double newTemp);
double getTempRate(void);
int8_t encoder_getDelta(void);
double calc_pcb_temperature(double *raw_temperature);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if(htim->Instance == TIM1){
		oledRefreshActiveFlag = 1;
		oledRefreshAll(&hspi1);
	}
	if (htim->Instance == TIM4) {
		read_bed_temperature(&bedTemperature);
		addTemp(bedTemperature);
	    read_pcb_temperature(&pcbTemperature);
	    correctedPCBTemp = calc_pcb_temperature(&pcbTemperature);
	    calc_power();
    }
}

void calc_power(void) {
    double error = preheater.setpoint - bedTemperature;
    rate = getTempRate();

    if(error > 40.0) {
        preheater.power = preheater.windowCycles;
    } else if(error > 30.0) {
        preheater.power = (int)(0.8 * preheater.windowCycles);
    } else if(error > 20.0) {
        preheater.power = (int)(0.6 * preheater.windowCycles);
    } else if(error > 10.0) {
        preheater.power = (int)(0.3 * preheater.windowCycles);
    } else if(error > 2.0) {
        preheater.power = (int)(0.2 * preheater.windowCycles);
    } else {
        preheater.power = 0;
    }

    if(rate > 2.0) {
            preheater.power *= 0.05;
    } else if(rate > 1.5) {
        preheater.power *= 0.2;           // fast temp changes
    } else if(rate > 1.0) {
        preheater.power *= 0.5;           // middle temp changes
    } else if(rate < 0.3 && error > 10.0) {
        preheater.power += preheater.windowCycles * 0.3; // slow temp changes
    }

    if(bedTemperature > 200.0) { // temperature boost
		double boostFactor = 1.0 + (bedTemperature - 200.0)*2 / 100.0;
		preheater.power *= boostFactor;
	}

    if(preheater.power > preheater.windowCycles) preheater.power = preheater.windowCycles;
    if(preheater.power < 0) preheater.power = 0;
}

void addTemp(double newTemp) {
    tempBuf[bufIndex] = newTemp;
    bufIndex = (bufIndex + 1) % BUF_SIZE;
    if(bufFilled < BUF_SIZE) bufFilled++;
}

double getTempRate(void) {
    if(bufFilled < BUF_SIZE) return 0;
    uint8_t oldest = (bufIndex + 1) % BUF_SIZE;
    uint8_t newest = (bufIndex + BUF_SIZE - 1) % BUF_SIZE;
    double dT = tempBuf[newest] - tempBuf[oldest];
    return dT / (BUF_SIZE * sampleTimeSec);
}


void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi){
	oledRefreshAll(&hspi1);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if(GPIO_Pin == BUTTON_1_Pin){
		buttonFlag = 1;
		beep(500, 30);
	}
	else if(GPIO_Pin == AC_ZERO_Pin) {
	    if(preheater.cycleIndex < (int)preheater.power) {
	        HAL_GPIO_WritePin(AC_PWM1_GPIO_Port, AC_PWM1_Pin, 1);
	    } else {
	        HAL_GPIO_WritePin(AC_PWM1_GPIO_Port, AC_PWM1_Pin, 0);
	    }

	    preheater.cycleIndex++;
	    if(preheater.cycleIndex >= preheater.windowCycles) {
	        preheater.cycleIndex = 0;
	    }
	}
}

uint8_t station_init(void){
	uint8_t errorFlag = 0;
	char errorDescription[20];
	uint16_t bufTemp;

	uint8_t status = max6675_read_temperature(&hspi2, MAX6675_1_CS_GPIO_Port, MAX6675_1_CS_Pin, &bufTemp);
	if(status != 0){
		errorFlag = 1;
		sprintf(errorDescription, "temp sensor 1");
	}
    status = max6675_read_temperature(&hspi2, MAX6675_2_CS_GPIO_Port, MAX6675_2_CS_Pin, &bufTemp);
    if(status != 0){
		errorFlag = 1;
		sprintf(errorDescription, "temp sensor 2");
	}
    return errorFlag;
}

void read_bed_temperature(double *temperature){
	uint16_t bufTemp;

	max6675_read_temperature(&hspi2, MAX6675_2_CS_GPIO_Port, MAX6675_2_CS_Pin, &bufTemp);
	*temperature = (double)bufTemp;
}

void read_pcb_temperature(double *temperature){
	uint16_t bufTemp;

	max6675_read_temperature(&hspi2, MAX6675_1_CS_GPIO_Port, MAX6675_1_CS_Pin, &bufTemp);
	*temperature = (double)bufTemp;
}

double calc_pcb_temperature(double *raw_temperature){
	double temp;
	temp = (1.7325 * (*raw_temperature)) - 37.209;
	if(temp < 30){
		temp = *raw_temperature;
	}
	return temp;
}



void display_menu_line(int8_t x, int8_t y, const uint8_t *text){
	#define FONT_HEIGHT 18

	oledDispTxt(x, y, text, Font_11x18, 1);
	oledDrawHorizontalLine(y -1, 0);
	oledDrawHorizontalLine(y + FONT_HEIGHT + 1, 0);
}

//void display_main_menu(){
//	#define CENTER_POS (64/2) - (18/2) //displayHeight/2 - fontSize/2
//	#define SPACING 27
//	uint8_t xPos = 25;
//
//	oledDrawHorizontalBox((-menuPosition[0] * SPACING) + CENTER_POS - SPACING, 18, 0); //clear box
//	for(uint8_t i=28; i<33; i++){ //selected point
//		for(uint8_t q=0; q<3; q++){
//			oledDrawPoint(q, i, 1);
//		}
//	}
//	sprintf((char*)buf,"Solder  ");
//	if(menuPosition[0] == 0){xPos = 7;} else {xPos = 25;}
//	display_menu_line(xPos, (-menuPosition[0] * SPACING) + CENTER_POS, buf);
//	sprintf((char*)buf,"Preheat ");
//	if(menuPosition[0] == 1){xPos = 7;} else {xPos = 25;}
//	display_menu_line(xPos, (-menuPosition[0] * SPACING) + SPACING + CENTER_POS, buf);
//	sprintf((char*)buf,"Reflow  ");
//	if(menuPosition[0] == 2){xPos = 7;} else {xPos = 25;}
//	display_menu_line(xPos, (-menuPosition[0] * SPACING) + SPACING*2 + CENTER_POS, buf);
//	sprintf((char*)buf,"Settings");
//	if(menuPosition[0] == 3){xPos = 7;} else {xPos = 25;}
//	display_menu_line(xPos, (-menuPosition[0] * SPACING) + SPACING*3 + CENTER_POS, buf);
//	oledDrawHorizontalBox((-menuPosition[0] * SPACING) + SPACING*4 + CENTER_POS, 18, 0); //clear box
//
//	//button callback
//	if(encoderPosition != 0){
//		if(encoderPosition > 0){
//			if(menuPosition[0] < 3){
//				menuPosition[0]++;
//			}
//		}  else {
//			if(menuPosition[0] > 0){
//				menuPosition[0]--;
//			}
//		}
//		encoderPosition=0;
//	}
//	if(buttonFlag == 1){
//		menuLevel = 1;
//		oledDisplayCls(0);
//		buttonFlag = 0;
//	}
//}

void display_preheat_menu(){
	#define CENTER_POS (64/2) - (18/2) //displayHeight/2 - fontSize/2
	#define SPACING 27
	uint8_t xPos = 25;

	oledDrawHorizontalBox((-menuPosition[1] * SPACING) + CENTER_POS - SPACING, 18, 0); //clear box
		for(uint8_t i=28; i<33; i++){ //selected point
			for(uint8_t q=0; q<3; q++){
				oledDrawPoint(q, i, 1);
			}
		}
	sprintf((char*)buf,"Set temp  ");
	if(menuPosition[1] == 0){xPos = 7;} else {xPos = 25;}
	display_menu_line(xPos, (-menuPosition[1] * SPACING) + CENTER_POS, buf);
	sprintf((char*)buf,"Start     ");
	if(menuPosition[1] == 1){xPos = 7;} else {xPos = 25;}
	display_menu_line(xPos, (-menuPosition[1] * SPACING) + SPACING + CENTER_POS, buf);
	sprintf((char*)buf,"Back      ");
	if(menuPosition[1] == 2){xPos = 7;} else {xPos = 25;}
	display_menu_line(xPos, (-menuPosition[1] * SPACING) + SPACING*2 + CENTER_POS, buf);
	oledDrawHorizontalBox((-menuPosition[1] * SPACING) + SPACING*3 + CENTER_POS, 18, 0); //clear box

	//button callback
#define MENU_PREHEAT_MAX 2
	int8_t step = encoder_getDelta();
	if(step != 0){
	    menuPosition[1] += step;
	    if(menuPosition[1] > MENU_PREHEAT_MAX) menuPosition[1] = MENU_PREHEAT_MAX;
	    if(menuPosition[1] < 0) menuPosition[1] = 0;
	}
	if(buttonFlag == 1){
		if(menuPosition[1] == 2){
			menuLevel = 0;
			oledDisplayCls(0);
			menuPosition[1] = 0;
		} else {
			menuLevel = 2;
			oledDisplayCls(0);
		}
		buttonFlag = 0;
	}
}

void display_preheat_set(void){
    sprintf((char*)buf, "Set temp: ");
    oledDispTxt(0, 2, buf, Font_11x18, 1);

    if(bedTemperature < 100){
        sprintf((char*)buf," %.0f*C  ", expectedBedTemperature);
    } else {
        sprintf((char*)buf,"%.0f*C  ", expectedBedTemperature);
    }
    oledDispTxt(33, 35, buf, Font_11x18, 1);

    // enkoder
    int8_t step = encoder_getDelta();
    if(step != 0){
        expectedBedTemperature += step * 10;
        if(expectedBedTemperature < 20) expectedBedTemperature = 20;
        if(expectedBedTemperature > 400) expectedBedTemperature = 300;
    }

    if(buttonFlag == 1){
        menuLevel = 1;
        oledDisplayCls(0);
        buttonFlag = 0;
    }
}

void display_preheat_start(void){
	if(readTemperatureFlag == 0){
		readTemperatureFlag = 1;
	}
	sprintf((char*)buf, "Bed temp: ");
	oledDispTxt(0, 2, buf, Font_11x18, 1);
	if(bedTemperature < 100){
		sprintf((char*)buf," %.0f*C  ", bedTemperature);
	} else {
		sprintf((char*)buf,"%.0f*C  ", bedTemperature);
	}
	oledDispTxt(33, 35, buf, Font_11x18, 1);

	//button callback
	if(buttonFlag == 1){
		readTemperatureFlag = 0;
		menuLevel = 1;
		oledDisplayCls(0);
		buttonFlag = 0;
		preheater_deinit();
	}
}

void display_menu(void){
	if(menuLevel == 0){
		display_main_menu();
	} else if (menuLevel == 1){
		if(menuPosition[0] == 1){
			display_preheat_menu();
		}
	} else if (menuLevel == 2){
		if(menuPosition[0] == 1){
			if(menuPosition[1] == 0){
				display_preheat_set();
			} else if(menuPosition[1] == 1){
				preheater_init();
				display_preheat_start();
			}
		}
	}
}



void preheater_init(void) {
	if(preheater_active_flag == 0){
		preheater.setpoint = expectedBedTemperature;
		preheater.power = 0.0;
		preheater.windowCycles = 25;
		preheater.cycleIndex = 0;
		preheater_active_flag = 1;
	}
}

void preheater_deinit(void) {
	if(preheater_active_flag == 1){
		preheater.power = 0;
		preheater.setpoint = 0;
		preheater_active_flag = 0;
	}
}

void set_fan1(uint8_t on_flag){
	if(fan1_flag == 0 && on_flag==1){
		HAL_GPIO_WritePin(FAN1_GPIO_Port, FAN1_Pin, 1);
		fan1_flag = 1;
	} else if (fan1_flag == 1 && on_flag == 0){
		HAL_GPIO_WritePin(FAN1_GPIO_Port, FAN1_Pin, 0);
		fan1_flag = 0;
	}
}






void encoder_reset(void) {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    lastEncoderCount = 0;
}


int8_t encoder_getDelta(void) {
    int32_t count = __HAL_TIM_GET_COUNTER(&htim2);
    testCounter = count;
    int32_t delta = count - lastEncoderCount;

    if(delta > 32767) delta -= 65536;
    if(delta < -32768) delta += 65536;

    if(count != lastEncoderCount){
    	HAL_Delay(1);
    }

    lastEncoderCount = count;
    return (int8_t)(delta / 4);
}

void display_main_menu(void){
    #define CENTER_POS (64/2) - (18/2)
    #define SPACING 27
    uint8_t xPos = 25;

    oledDrawHorizontalBox((-menuPosition[0] * SPACING) + CENTER_POS - SPACING, 18, 0);

    for(uint8_t i=28; i<33; i++)
        for(uint8_t q=0; q<3; q++)
            oledDrawPoint(q, i, 1);

    sprintf((char*)buf,"Solder  ");
    xPos = (menuPosition[0] == 0) ? 7 : 25;
    display_menu_line(xPos, (-menuPosition[0] * SPACING) + CENTER_POS, buf);

    sprintf((char*)buf,"Preheat ");
    xPos = (menuPosition[0] == 1) ? 7 : 25;
    display_menu_line(xPos, (-menuPosition[0] * SPACING) + SPACING + CENTER_POS, buf);

    sprintf((char*)buf,"Reflow  ");
    xPos = (menuPosition[0] == 2) ? 7 : 25;
    display_menu_line(xPos, (-menuPosition[0] * SPACING) + SPACING*2 + CENTER_POS, buf);

    sprintf((char*)buf,"Settings");
    xPos = (menuPosition[0] == 3) ? 7 : 25;
    display_menu_line(xPos, (-menuPosition[0] * SPACING) + SPACING*3 + CENTER_POS, buf);

    oledDrawHorizontalBox((-menuPosition[0] * SPACING) + SPACING*4 + CENTER_POS, 18, 0);

#define MENU_MAX 3
	int8_t step = encoder_getDelta();
	if(step != 0){
	    menuPosition[0] += step;
	    if(menuPosition[0] > MENU_MAX) menuPosition[0] = MENU_MAX;
	    if(menuPosition[0] < 0) menuPosition[0] = 0;
	}

    if(buttonFlag == 1){
        menuLevel = 1;
        oledDisplayCls(0);
        buttonFlag = 0;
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
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  	HAL_GPIO_WritePin(MAX6675_1_CS_GPIO_Port, MAX6675_1_CS_Pin, 1);
  	HAL_GPIO_WritePin(MAX6675_2_CS_GPIO_Port, MAX6675_2_CS_Pin, 1);

  	HAL_TIM_Base_Start_IT(&htim1);

  	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

  	HAL_StatusTypeDef stat = HAL_TIM_Base_Start_IT(&htim4);
  	if(stat != HAL_OK){
  		HAL_Delay(10); //error
  	}

  	oledInit(&hspi1, 1);
  	sprintf((char*)buf,"HOT");
  	oledDispTxt(40, 0, buf, Font_16x26, 1);
  	sprintf((char*)buf,"PLATE");
  	oledDispTxt(20, 25, buf, Font_16x26, 1);
  	sprintf((char*)buf,"ver.1.0");
  	oledDispTxt(74, 54, buf, Font_7x10, 1);
  	oledRefreshActiveFlag = 1;
  	oledRefreshAll(&hspi1);

  	beep(1400, 20);
  	beep_callback(&htim3, TIM_CHANNEL_1);

  	station_init();
	HAL_Delay(200);
	oledDisplayCls(0);

//	//PID
//	bedTempPIDSetpoint = 0.0;
//	PID(&bedTempPID, &bedTemperature, &bedPower, &bedTempPIDSetpoint, 0.8, 0.7, 0.8, _PID_P_ON_E, _PID_CD_REVERSE);
//	PID_SetMode(&bedTempPID, _PID_MODE_AUTOMATIC);
//	PID_SetSampleTime(&bedTempPID, 1); //1ms refresh time
//	PID_SetOutputLimits(&bedTempPID, 11, 300);
//
//	PID_Compute(&PowerPID); //calculate PID - in timer

	/*
	 * pomiar pcb temp
	 * bed -> pcb -> ir temp
	 * 37 - 32 -
	 * 100 - 74 - 91
	 * 200 - 127 - 194
	 * 240 - 160 - 240
	 * */



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  display_menu();

	  HAL_Delay(100);
	  beep_callback(&htim3, TIM_CHANNEL_1);

	  if(bedTemperature > 120.0){
		  set_fan1(1);
	  }else if(bedTemperature < 100.0){
		  set_fan1(0);
	  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV2;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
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
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 9999;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 219;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 700;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 17;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  htim4.Init.Prescaler = 10000-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 1440;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, OLED_CS_Pin|OLED_RES_Pin|OLED_DC_Pin|MAX6675_1_CS_Pin
                          |AC_PWM1_Pin|AC_PWM2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, MAX6675_2_CS_Pin|FAN1_Pin|FAN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : AC_ZERO_Pin */
  GPIO_InitStruct.Pin = AC_ZERO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(AC_ZERO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BUTTON_1_Pin */
  GPIO_InitStruct.Pin = BUTTON_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BUTTON_1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : OLED_CS_Pin OLED_RES_Pin OLED_DC_Pin MAX6675_1_CS_Pin
                           AC_PWM1_Pin AC_PWM2_Pin */
  GPIO_InitStruct.Pin = OLED_CS_Pin|OLED_RES_Pin|OLED_DC_Pin|MAX6675_1_CS_Pin
                          |AC_PWM1_Pin|AC_PWM2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : MAX6675_2_CS_Pin FAN1_Pin FAN2_Pin */
  GPIO_InitStruct.Pin = MAX6675_2_CS_Pin|FAN1_Pin|FAN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_IRQn, 7, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 7, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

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
