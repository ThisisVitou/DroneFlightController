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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "math.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ICM20948_ADDR     (0x68 << 1)
#define AK09916_MAG_ADDR  (0x0C << 1)

// --- ICM-20948 Register Definitions (Bank 0) ---
#define REG_BANK_SEL      0x7F
#define REG_PWR_MGMT_1    0x06
#define REG_INT_PIN_CFG   0x0F
#define REG_ACCEL_XOUT_H  0x2D
#define REG_GYRO_XOUT_H   0x33
#define REG_USER_CTRL     0x03

#define REG_PWR_MGMT_2    0x07


// --- AK09916 Magnetometer Register Definitions ---
#define MAG_WIA2          0x01  // Who Am I (Should be 0x09)
#define MAG_ST1           0x10  // Status 1
#define MAG_HXL           0x11  // Data Start
#define MAG_CNTL2         0x31  // Control 2
#define MAG_ST2           0x18  // Status 2

#define GYRO_SENS 		  32.8 // Sensitivity Scale Factor
#define ACC_SENS          2048.0
#define MAG_SENS		  0.15

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// Global Variables

volatile int16_t Accel_X, Accel_Y, Accel_Z;
volatile int16_t Gyro_X, Gyro_Y, Gyro_Z;
volatile int16_t Mag_X, Mag_Y, Mag_Z;

volatile float Ax, Ay, Az;
volatile float Gx, Gy, Gz;
volatile float Mx, My, Mz;


// ---Calibration Variable
float gyro_x_cal, gyro_y_cal, gyro_z_cal = 0;
float acc_x_cal , acc_y_cal , acc_z_cal  = 0;

typedef struct {
    uint32_t magic_number;    // 0xCAFEBABE
    float mag_offset[3];      // Hard Iron (Bias)
    float mag_scale[3];       // Soft Iron (Scale)
} Mag_Calibration_t;

// STM32F411 Sector 7 Address (Safe for Black Pill)
#define FLASH_STORAGE_ADDR 0x08060000

// ---End Calibration Variable ---

uint8_t i2c_buff[14]; // Buffer for Accel+Gyro
uint8_t mag_buff[8];  // Buffer for Mag



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//--- Select User Bank (0-3) on ICM-20948
void ICM_SelectBank(uint8_t bank) {
    uint8_t data = (bank << 4);
    HAL_I2C_Mem_Write(&hi2c1, ICM20948_ADDR, REG_BANK_SEL, 1, &data, 1, 100);
}

//--- Sensor init
uint8_t Sensor_Init_Sequence() {
	uint8_t data;
	uint8_t check;

	// --- STEP 1: Soft Reset the ICM-20948 ---
	ICM_SelectBank(0);
	data = 0x41; // Reset bit set
	HAL_I2C_Mem_Write(&hi2c1, ICM20948_ADDR, REG_PWR_MGMT_1, 1, &data, 1, 100);
	HAL_Delay(100); // Wait for reset

	// --- STEP 2: Wake Up and Select Clock ---
	data = 0x01; // Auto select clock
	HAL_I2C_Mem_Write(&hi2c1, ICM20948_ADDR, REG_PWR_MGMT_1, 1, &data, 1, 100);
	HAL_Delay(50);

	// --- STEP 2. 5: Enable Accel and Gyro ---
	ICM_SelectBank(0);
	data = 0x00; // Enable accel and gyro (turn off sleep bits)
	HAL_I2C_Mem_Write(&hi2c1, ICM20948_ADDR, REG_PWR_MGMT_2, 1, &data, 1, 100);
	HAL_Delay(50);

	// --- STEP 3: Disable I2C Master Mode ---
	data = 0x00;
	HAL_I2C_Mem_Write(&hi2c1, ICM20948_ADDR, REG_USER_CTRL, 1, &data, 1, 100);
	HAL_Delay(20);

	// --- STEP 4: Enable Bypass Mode ---
	data = 0x02; // Bit 1 = BYPASS_EN
	HAL_I2C_Mem_Write(&hi2c1, ICM20948_ADDR, REG_INT_PIN_CFG, 1, &data, 1, 100);
	HAL_Delay(50);

	// --- STEP 5: Check Magnetometer (AK09916) ---
	HAL_I2C_Mem_Read(&hi2c1, AK09916_MAG_ADDR, MAG_WIA2, 1, &check, 1, 100);

	if (check != 0x09) {
	    return 0; // Fail - mag not detected
	}

	// --- STEP 6: Reset Magnetometer ---
	data = 0x01;
	HAL_I2C_Mem_Write(&hi2c1, AK09916_MAG_ADDR, 0x32, 1, &data, 1, 100); // CNTL3 reset
	HAL_Delay(100);

	// --- STEP 7: Set Magnetometer to Single Measurement Mode First ---
	// This "wakes up" the mag and ensures it's responsive
	data = 0x01; // Single measurement mode
	HAL_I2C_Mem_Write(&hi2c1, AK09916_MAG_ADDR, MAG_CNTL2, 1, &data, 1, 100);
	HAL_Delay(50);

	// Wait for first measurement to complete
	uint8_t status;
	uint8_t timeout = 100;
	do {
		HAL_I2C_Mem_Read(&hi2c1, AK09916_MAG_ADDR, MAG_ST1, 1, &status, 1, 100);
		HAL_Delay(10);
		timeout--;
	} while (!(status & 0x01) && timeout > 0); // Wait for DRDY bit

	if (timeout == 0) {
		return 0; // Timeout waiting for mag data
	}

	// --- STEP 8: Now Set to Continuous Mode 2 (100Hz) ---
	data = 0x08;
	HAL_I2C_Mem_Write(&hi2c1, AK09916_MAG_ADDR, MAG_CNTL2, 1, &data, 1, 100);
	HAL_Delay(50);

	return 1; // Success!
}

//--- Read data
void Read_Sensor_Data() {
    // --- 1. Read Accel & Gyro (Big Endian) ---
    ICM_SelectBank(0); // Ensure Bank 0
    // Burst read 12 bytes starting from ACCEL_XOUT_H (0x2D)
    // Order: Accel_X_H, L, Accel_Y_H, L, Accel_Z_H, L, Gyro_X_H, L...
    HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, REG_ACCEL_XOUT_H, 1, i2c_buff, 12, 100);

    // Combine bytes (Big Endian for ICM-20948)
    Accel_X = (int16_t)(i2c_buff[0] << 8 | i2c_buff[1]);
    Accel_Y = (int16_t)(i2c_buff[2] << 8 | i2c_buff[3]);
    Accel_Z = (int16_t)(i2c_buff[4] << 8 | i2c_buff[5]);

    Gyro_X  = (int16_t)(i2c_buff[6] << 8 | i2c_buff[7]);
    Gyro_Y  = (int16_t)(i2c_buff[8] << 8 | i2c_buff[9]);
    Gyro_Z  = (int16_t)(i2c_buff[10] << 8 | i2c_buff[11]);

    // --- 2. Read Magnetometer (Little Endian) ---
    // We must read ST1 first, then Data, then ST2 to trigger the next reading update
    uint8_t st1;
    HAL_I2C_Mem_Read(&hi2c1, AK09916_MAG_ADDR, MAG_ST1, 1, &st1, 1, 100);

    if (st1 & 0x01) { // Data Ready bit
            // Read HXL to ST2 (7 bytes) - Reading ST2 is required to release the data lock
            if(HAL_I2C_Mem_Read(&hi2c1, AK09916_MAG_ADDR, MAG_HXL, 1, mag_buff, 8, 10) == HAL_OK) {
                 // Check if Magnetic Sensor Overflow occurred (Bit 3 in ST2)
                if (!(mag_buff[7] & 0x08)) {
                    // Little Endian
                    Mag_X = (int16_t)(mag_buff[1] << 8 | mag_buff[0]);
                    Mag_Y = (int16_t)(mag_buff[3] << 8 | mag_buff[2]);
                    Mag_Z = (int16_t)(mag_buff[5] << 8 | mag_buff[4]);
                }
            }
        }
}
//--- End read

void IMU_Accel_Gyro_Cali(){
	ICM_SelectBank(0);

	for (int i = 0; i < 2000; i++)
	{
		HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, REG_ACCEL_XOUT_H, 1, i2c_buff, 12, 100);

		int16_t temp_ax  = (int16_t)(i2c_buff[0]  << 8 | i2c_buff[1]);
		int16_t temp_ay  = (int16_t)(i2c_buff[2]  << 8 | i2c_buff[3]);
		int16_t temp_az  = (int16_t)(i2c_buff[4]  << 8 | i2c_buff[5]);

		int16_t temp_gx  = (int16_t)(i2c_buff[6]  << 8 | i2c_buff[7]);
		int16_t temp_gy  = (int16_t)(i2c_buff[8]  << 8 | i2c_buff[9]);
		int16_t temp_gz  = (int16_t)(i2c_buff[10] << 8 | i2c_buff[11]);

		acc_x_cal  += temp_ax;
		acc_y_cal  += temp_ay;
		acc_z_cal  += temp_az;
		gyro_x_cal += temp_gx;
		gyro_y_cal += temp_gy;
		gyro_z_cal += temp_gz;

		HAL_Delay(1);
	}

	acc_x_cal	/= 2000.0;
	acc_y_cal	/= 2000.0;
	acc_z_cal	/= 2000.0;
	gyro_x_cal	/= 2000.0;
	gyro_y_cal	/= 2000.0;
	gyro_z_cal	/= 2000.0;

	HAL_Delay(1000);

	HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8);
	HAL_Delay(500);
	HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8);
	HAL_Delay(500);

	HAL_I2C_Mem_Read(&hi2c1, ICM20948_ADDR, REG_ACCEL_XOUT_H, 1, i2c_buff, 12, 0);
}

void IMU_Mag_Cali(Mag_Calibration_t *output_data){

	int16_t mag_min[3] = {32000, 32000, 32000};
	int16_t mag_max[3] = {-32000, -32000, -32000};


	// 1. Signal start of calibration (LED ON)
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET); // Assuming PC13 or PA8 is LED
	HAL_Delay(1000);

	for (int i = 0; i < 3000; i++){
		uint8_t st1;
		HAL_I2C_Mem_Read(&hi2c1, AK09916_MAG_ADDR, MAG_ST1, 1, &st1, 1, 100);

		if (st1 & 0x01) { // Data Ready bit
				// Read HXL to ST2 (7 bytes) - Reading ST2 is required to release the data lock
				if(HAL_I2C_Mem_Read(&hi2c1, AK09916_MAG_ADDR, MAG_HXL, 1, mag_buff, 8, 10) == HAL_OK) {
					 // Check if Magnetic Sensor Overflow occurred (Bit 3 in ST2)
					if (!(mag_buff[7] & 0x08)) {
						// Little Endian
						int16_t temp_Mag_X = (int16_t)(mag_buff[1] << 8 | mag_buff[0]);
						int16_t temp_Mag_Y = (int16_t)(mag_buff[3] << 8 | mag_buff[2]);
						int16_t temp_Mag_Z = (int16_t)(mag_buff[5] << 8 | mag_buff[4]);

						// --- CALIBRATION LOGIC START ---

	                    // Update X Min/Max
	                    if (temp_Mag_X < mag_min[0]) mag_min[0] = temp_Mag_X;
	                    if (temp_Mag_X > mag_max[0]) mag_max[0] = temp_Mag_X;

	                    // Update Y Min/Max
	                    if (temp_Mag_Y < mag_min[1]) mag_min[1] = temp_Mag_Y;
	                    if (temp_Mag_Y > mag_max[1]) mag_max[1] = temp_Mag_Y;

	                    // Update Z Min/Max
	                    if (temp_Mag_Z < mag_min[2]) mag_min[2] = temp_Mag_Z;
	                    if (temp_Mag_Z > mag_max[2]) mag_max[2] = temp_Mag_Z;

	                    // --- CALIBRATION LOGIC END ---
					}
				}
			}

		HAL_Delay(10); // 10ms delay -> ~30 seconds total
	} // end if

	// 3. Compute Offsets (Hard Iron)
    output_data->mag_offset[0] = (mag_max[0] + mag_min[0]) / 2.0f;
    output_data->mag_offset[1] = (mag_max[1] + mag_min[1]) / 2.0f;
    output_data->mag_offset[2] = (mag_max[2] + mag_min[2]) / 2.0f;

    // 4. Compute Scale (Soft Iron)
    float chord_x = ((float)(mag_max[0] - mag_min[0])) / 2.0f;
    float chord_y = ((float)(mag_max[1] - mag_min[1])) / 2.0f;
    float chord_z = ((float)(mag_max[2] - mag_min[2])) / 2.0f;

    float avg_rad = (chord_x + chord_y + chord_z) / 3.0f;

    output_data->mag_scale[0] = avg_rad / chord_x;
    output_data->mag_scale[1] = avg_rad / chord_y;
    output_data->mag_scale[2] = avg_rad / chord_z;

    output_data->magic_number = 0xCAFEBABE;

    // Signal End (Turn LED OFF)
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
}

void data_process(){
	Gx = Gyro_X / GYRO_SENS;
	Gy = Gyro_Y / GYRO_SENS;
	Gz = Gyro_Z / GYRO_SENS;

	Ax = Accel_X / ACC_SENS;
	Ay = Accel_Y / ACC_SENS;
	Az = Accel_Z / ACC_SENS;

	Mx = Mag_X * MAG_SENS;
	My = Mag_Y * MAG_SENS;
	Mz = Mag_Z * MAG_SENS;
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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  // Initializing Sensor
  if (Sensor_Init_Sequence() != 1) {
	  // Handle Error (e.g., Blink LED)
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
	  while(1);
  }

  IMU_Accel_Gyro_Cali();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);

  while (1)
  {
	Read_Sensor_Data();
	data_process();
	// Optional: Delay to match ODR (100Hz = 10ms)
	HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_15);
	HAL_Delay(10);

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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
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
