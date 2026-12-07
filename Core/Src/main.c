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
#include "dma.h"
#include "fatfs.h"
#include "i2c.h"
#include "sdio.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "BLE_ESP32-S3.h"
#include "ServoCalibration.h"
#include "walking.h"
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

/* USER CODE BEGIN PV */
uint8_t rx_buff[BUFSIZE] = {0,};
uint16_t bufferUART = 1;
uint16_t rx_buff_len;
uint8_t rxByte;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void UpdatePosition(int, float);
float getTheta(int, float, float, float);
void moveTOPS(float, float, float,
              float, float, float,
              float, float, float,
              float, float, float);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

typedef enum {
    ROBOT_WALKING = 0,
    ROBOT_CALIBRATION_WAIT,
    ROBOT_CALIBRATION_ACTIVE
} RobotMode;
static uint8_t calibrationExitPending = 0;

#define CAL_QUEUE_SIZE 16
#define CAL_QUEUE_MASK (CAL_QUEUE_SIZE - 1)

typedef struct {
    uint8_t command;
    uint8_t servo;
    int8_t delta;
} CalibrationQueueItem;

static CalibrationQueueItem calQueue[CAL_QUEUE_SIZE];
static volatile uint8_t calQueueHead = 0;
static volatile uint8_t calQueueTail = 0;

static RobotMode robotMode = ROBOT_WALKING;
static uint8_t calibrationSelectedServo = 0;

volatile uint32_t calibrationQueueOverflow = 0;
volatile uint8_t calibrationSaveStatus = 0;

void Calibration_PostCommand(uint8_t command, uint8_t servo, int8_t delta)
{
    uint8_t head = calQueueHead;
    uint8_t next = (head + 1U) & CAL_QUEUE_MASK;

    if (next == calQueueTail) {
        calibrationQueueOverflow++;
        return;
    }

    calQueue[head].command = command;
    calQueue[head].servo = servo;
    calQueue[head].delta = delta;

    __DMB();
    calQueueHead = next;
}

static uint8_t Calibration_GetCommand(CalibrationQueueItem *item)
{
    uint8_t tail = calQueueTail;

    if (tail == calQueueHead) return 0;

    __DMB();
    *item = calQueue[tail];
    __DMB();

    calQueueTail = (tail + 1U) & CAL_QUEUE_MASK;
    return 1;
}

static uint8_t Calibration_AdjustServo(uint8_t servo, int8_t delta)
{
    static const float minRel[3] = {40.0f, 0.0f, 60.0f};
    static const float maxRel[3] = {180.0f, 180.0f, 160.0f};

    if (servo >= 12 || (delta != 1 && delta != -1)) return 0;

    float baseAngle = getTheta(servo % 3, 35.0f, 10.0f, 140.0f);
    if (servoReverse[servo])
        baseAngle = 180.0f - baseAngle;

    if (baseAngle <= minRel[servo % 3] ||
        baseAngle >= maxRel[servo % 3]) return 0;

    float newOffset = servoOffset[servo] + (float)delta;
    float finalAngle = baseAngle + newOffset;

    if (finalAngle < 0.0f || finalAngle > 180.0f) return 0;

    servoOffset[servo] = newOffset;
    Walking_RefreshCalibrationPose();
    return 1;
}

static void Calibration_ProcessCommand(void)
{
    CalibrationQueueItem item;

    while (Calibration_GetCommand(&item)) {
        switch (item.command) {
            case CAL_CMD_ENTER:
            	calibrationExitPending = 0;
                if (robotMode == ROBOT_WALKING) {
                    Walking_RequestCalibration();
                    robotMode = ROBOT_CALIBRATION_WAIT;
                    calibrationSaveStatus = 0;
                }
                break;

            case CAL_CMD_SELECT:
                if (robotMode == ROBOT_CALIBRATION_ACTIVE && item.servo < 12)
                    calibrationSelectedServo = item.servo;
                break;

            case CAL_CMD_ADJUST:
                if (robotMode == ROBOT_CALIBRATION_ACTIVE &&
                    item.servo == calibrationSelectedServo) {
                    Calibration_AdjustServo(calibrationSelectedServo, item.delta);
                }
                break;

            case CAL_CMD_SAVE:
                if (robotMode == ROBOT_CALIBRATION_ACTIVE) {
                    FRESULT result = ServoCalibration_Save();
                    calibrationSaveStatus = (result == FR_OK) ? 1 : 2;
                }
                break;

            case CAL_CMD_EXIT:
            	if (robotMode == ROBOT_CALIBRATION_WAIT) {
            	        calibrationExitPending = 1;
            	    } else if (robotMode == ROBOT_CALIBRATION_ACTIVE) {
            	        Walking_ExitCalibration();
            	        robotMode = ROBOT_WALKING;
            	        calibrationSelectedServo = 0;
            	    }
            	    break;
            case CAL_CMD_REVERSE:
                if (robotMode == ROBOT_CALIBRATION_ACTIVE && item.servo < 12)
                {
                    servoReverse[item.servo] ^= 1U;
                    Walking_RefreshCalibrationPose();
                }
                break;
            default:
                break;
        }
    }
}


/*I2C1------------------------------------------------------------------------*/
#define PCA9685_ADDRESS 0x80
// Datasheet link --> https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf
#define PCA9685_MODE1         0x0         // as in the datasheet page no 10/52
#define PCA9685_PRE_SCALE     0xFE        // as in the datasheet page no 13/52
#define PCA9685_LED0_ON_L     0x6         // as in the datasheet page no 10/52
#define PCA9685_MODE1_SLEEP_BIT      4    // as in the datasheet page no 14/52
#define PCA9685_MODE1_AI_BIT         5    // as in the datasheet page no 14/52
#define PCA9685_MODE1_RESTART_BIT    7    // as in the datasheet page no 14/52

void PCA9685_SetBit(uint8_t Register, uint8_t Bit, uint8_t Value)
{
  uint8_t readValue;
  // Read all 8 bits and set only one bit to 0/1 and write all 8 bits back
  HAL_I2C_Mem_Read(&hi2c1, PCA9685_ADDRESS, Register, 1, &readValue, 1, 10);
  if (Value == 0) readValue &= ~(1 << Bit);
  else readValue |= (1 << Bit);
  HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDRESS, Register, 1, &readValue, 1, 10);
  HAL_Delay(1);
}

void PCA9685_SetPWMFrequency(uint16_t frequency)
{
  uint8_t prescale;
  if(frequency >= 1526) prescale = 0x03;
  else if(frequency <= 24) prescale = 0xFF;
  //  internal 25 MHz oscillator as in the datasheet page no 1/52
  else prescale = 25000000 / (4096 * frequency);
  // prescale changes 3 to 255 for 1526Hz to 24Hz as in the datasheet page no 1/52
  PCA9685_SetBit(PCA9685_MODE1, PCA9685_MODE1_SLEEP_BIT, 1);
  HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDRESS, PCA9685_PRE_SCALE, 1, &prescale, 1, 10);
  PCA9685_SetBit(PCA9685_MODE1, PCA9685_MODE1_SLEEP_BIT, 0);
  PCA9685_SetBit(PCA9685_MODE1, PCA9685_MODE1_RESTART_BIT, 1);
}

void PCA9685_Init(uint16_t frequency)
{
  PCA9685_SetPWMFrequency(frequency); // 50 Hz for servo
  PCA9685_SetBit(PCA9685_MODE1, PCA9685_MODE1_AI_BIT, 1);
}

void PCA9685_SetPWM(uint8_t Channel, uint16_t OnTime, uint16_t OffTime)
{
  uint8_t registerAddress;
  uint8_t pwm[4];
  registerAddress = PCA9685_LED0_ON_L + (4 * Channel);
  // See example 1 in the datasheet page no 18/52
  pwm[0] = OnTime & 0xFF;
  pwm[1] = OnTime>>8;
  pwm[2] = OffTime & 0xFF;
  pwm[3] = OffTime>>8;
  HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDRESS, registerAddress, 1, pwm, 4, 10);
}

void PCA9685_SetServoAngle(uint8_t Channel, float Angle)
{
  float Value;
  // 50 Hz servo then 4095 Value --> 20 milliseconds
  // 0 degree --> 0.5 ms(102.4 Value) and 180 degree --> 2.5 ms(511.9 Value)
  //Value = (Angle * (511.9f - 102.4f) / 180.0f) + 102.4f;
  Value = (Angle * 2.275f) + 102.4f;
  PCA9685_SetPWM(Channel, 0, (uint16_t)Value);
}
/*I2C1------------------------------------------------------------------------*/


/////////////////////////////////// не полный буфер ///////////////////////////////////////
void HAL_UART_IDLE_Callback(UART_HandleTypeDef *huart)
{
	if(huart == &huart1)
	{
		__HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);
		rx_buff_len = BUFSIZE - huart->RxXferCount;
		uint8_t res = HAL_UART_Transmit_IT(&huart1, (uint8_t*)rx_buff, rx_buff_len);
		if(res == HAL_ERROR) HAL_UART_Transmit(&huart1, (uint8_t*)"HAL_ERROR - rx_buff == NULL or rx_buff_len == 0\n", 48, 1000);
		else if(res == HAL_BUSY) HAL_UART_Transmit(&huart1, (uint8_t*)"HAL_BUSY\n", 9, 1000);
		HAL_UART_AbortReceive(&huart1);
		__HAL_UART_CLEAR_IDLEFLAG(&huart1);
		__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
		//ReciveToServo((uint8_t*)rx_buff);////////////////////////////////////////////////////////
	}
}
/////////////////////////////////// полный буфер ///////////////////////////////////////
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	  if(huart == &huart1)
	  {
		  __HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);
		  HAL_UART_Transmit_IT(&huart1, (uint8_t*)"Full buffer\n", 12);
		  HAL_UART_AbortReceive(&huart1);
		  __HAL_UART_CLEAR_IDLEFLAG(&huart1);
		  __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
		  //ReciveToServo((uint8_t*)rx_buff);////////////////////////////////////////////////////////
	  }
	  if (huart->Instance == USART2)
	  {
	      uart2LastByte = rxByte;
	      uart2RxCount++;
	      RobotControl_ProcessByte(rxByte);
	      HAL_UART_Receive_IT(&huart2, &rxByte, 1);
	  }
}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////// ErrorCallback //////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart == &huart1)
	{
		__HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);
		uint32_t er = HAL_UART_GetError(&huart1);
		HAL_UART_Abort_IT(&huart1);

		switch(er)
		{
			case HAL_UART_ERROR_PE:
				HAL_UART_Transmit(&huart1, (uint8_t*)"ERR_Callbck - Parity error\n", 27, 1000);
				__HAL_UART_CLEAR_PEFLAG(&huart1);
				huart->ErrorCode = HAL_UART_ERROR_NONE;
			break;

			case HAL_UART_ERROR_NE:
				HAL_UART_Transmit(&huart1, (uint8_t*)"ERR_Callbck - Noise error\n", 26, 1000);
				__HAL_UART_CLEAR_NEFLAG(&huart1);
				huart->ErrorCode = HAL_UART_ERROR_NONE;
			break;

			case HAL_UART_ERROR_FE:
				HAL_UART_Transmit(&huart1, (uint8_t*)"ERR_Callbck - Frame error\n", 26, 1000);
				__HAL_UART_CLEAR_FEFLAG(&huart1);
				huart->ErrorCode = HAL_UART_ERROR_NONE;
			break;

			case HAL_UART_ERROR_ORE:
				HAL_UART_Transmit(&huart1, (uint8_t*)"ERR_Callbck - Overrun error\n", 28, 1000);
				__HAL_UART_CLEAR_OREFLAG(huart);
				huart->ErrorCode = HAL_UART_ERROR_NONE;
			break;

			case HAL_UART_ERROR_DMA:
				HAL_UART_Transmit(&huart1, (uint8_t*)"ERR_Callbck - DMA transfer error\n", 33, 1000);
				huart->ErrorCode = HAL_UART_ERROR_NONE;
			break;

			default:
			break;
		}
	}

}

void moveTOPS(float X0, float Y0, float Z0,    //FL leg
              float X1, float Y1, float Z1,    //FR leg
              float X2, float Y2, float Z2,    //BL leg
              float X3, float Y3, float Z3)	   //BR leg
{
  float relPos = 0.0f;
  float pos[4][3] = { { X0, Y0, Z0 },    //FL leg
                      { X1, Y1, Z1 },    //FR leg
                      { X2, Y2, Z2 },    //BL leg
                      { X3, Y3, Z3 } };  //BR leg
  //move each actuator
  for (int leg = 0; leg < 4; leg++)
  {                                                  //cycle through each leg (FL, FR, BL, BR)
    for (int joint = 0; joint < 3; joint++)
    {
    	relPos = getTheta(joint, pos[leg][0], pos[leg][1], pos[leg][2]);
    	UpdatePosition(leg * 3 + joint, relPos);
    	//HAL_UART_Receive_DMA(&huart1, rx_buff, 1);
    }
  }
}


void UpdatePosition(int j, float relPos)
{
    static const float minRel[3] = {40.0f, 0.0f, 60.0f};
    static const float maxRel[3] = {180.0f, 180.0f, 160.0f};

    if (j < 0 || j >= 12)
        return;

    uint8_t joint = (uint8_t)(j % 3);

    if (relPos <= minRel[joint] || relPos >= maxRel[joint])
        return;

    float angle = servoReverse[j] ? (180.0f - relPos) : relPos;

    angle += servoOffset[j];

    if (angle < 0.0f || angle > 180.0f)
        return;

    PCA9685_SetServoAngle((uint8_t)j, angle);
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
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_USART2_UART_Init();
  MX_SDIO_SD_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */

  RobotControl_Init();
  MPU6050_Init(&hi2c2);
  FRESULT sdResult = ServoCalibration_Init();
  if (sdResult != FR_OK)
  	  {
      	  Error_Handler();
  	  }

  /*I2C1------------------------------------------------------------------------*/
  PCA9685_Init(50); // 50Hz for servo
  /*I2C1------------------------------------------------------------------------*/

  __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
  HAL_UART_Receive_DMA(&huart1, rx_buff, bufferUART);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
{
	  Calibration_ProcessCommand();

	      if (robotMode != ROBOT_CALIBRATION_ACTIVE)
	          step();

	      if (robotMode == ROBOT_CALIBRATION_WAIT && Walking_IsCalibrationReady())
	      {
	          if (calibrationExitPending)
	          {
	              Walking_ExitCalibration();
	              robotMode = ROBOT_WALKING;
	              calibrationExitPending = 0;
	              calibrationSelectedServo = 0;
	          }
	          else
	          {
	              robotMode = ROBOT_CALIBRATION_ACTIVE;
	              calibrationSelectedServo = 0;
	          }
	      }
	//angles_sensors_Read_All();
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 50;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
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
