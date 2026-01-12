/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (IMPROVED VERSION)
  ******************************************************************************
  * IMPROVEMENTS:
  * 1. Added mutex protection for shared variables
  * 2. Using message queue for display updates
  * 3. Game starts only when board is tilted (not auto-start)
  * 4. Better thread synchronization
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "stm32f429i_discovery.h"
#include "stm32f429i_discovery_lcd.h"
#include "stm32f429i_discovery_sdram.h"
#include "stm32f429i_discovery_gyroscope.h"

#include "usbd_cdc_if.h"
#include "FreeRTOSConfig.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    GAME_READY,      // Waiting for first tilt to start
    GAME_PLAYING,    // Active gameplay
    GAME_OVER        // Game ended, press button to restart
} GameState_t;

// Message structure for display queue
typedef struct {
    float ball_x;
    float ball_y;
    uint16_t radius;
    int score;
    GameState_t state;
} DisplayMessage_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LCD_WIDTH       240
#define LCD_HEIGHT      320
#define CENTER_X        120
#define CENTER_Y        160

#define START_X         120
#define START_Y         160
#define TOP_MARGIN      35

#define MIN_RADIUS      12
#define MAX_RADIUS      80

#define GYRO_THRESHOLD      3500.0f
#define GYRO_FILTER_ALPHA   0.25f
#define GYRO_DEADZONE       2000.0f
#define GYRO_HIT_THRESHOLD  8000.0f
#define GYRO_TILT_START_THRESHOLD 5000.0f  // Threshold to start game

#define CONTROL_SENSITIVITY 0.00020f
#define MAX_SPEED_XY    5.0f

#define LOGIC_DELAY     10
#define DISPLAY_DELAY   15
#define USB_DELAY   200
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* Definitions for gyroTask */
osThreadId_t gyroTaskHandle;
const osThreadAttr_t gyroTask_attributes = {
  .name = "gyroTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for gameData */
osThreadId_t gameDataHandle;
const osThreadAttr_t gameData_attributes = {
  .name = "gameData",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LCDTask */
osThreadId_t LCDTaskHandle;
const osThreadAttr_t LCDTask_attributes = {
  .name = "LCDTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};
/* Definitions for USBTask */
osThreadId_t USBTaskHandle;
const osThreadAttr_t USBTask_attributes = {
  .name = "USBTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for LCDQueueHandle */
osMessageQueueId_t LCDQueueHandleHandle;
const osMessageQueueAttr_t LCDQueueHandle_attributes = {
  .name = "LCDQueueHandle"
};
/* Definitions for spiMutexHandle */
osMutexId_t spiMutexHandleHandle;
const osMutexAttr_t spiMutexHandle_attributes = {
  .name = "spiMutexHandle"
};
/* Definitions for gameStateMutexHandle */
osMutexId_t gameStateMutexHandleHandle;
const osMutexAttr_t gameStateMutexHandle_attributes = {
  .name = "gameStateMutexHandle"
};
/* USER CODE BEGIN PV */

// --- Game Variables (Protected by mutex) ---
float ball_height = 50.0f;
float ball_x = START_X;
float ball_y = START_Y;

float v_z = 0.0f;  // Start stationary
float v_x = 0.0f;
float v_y = 0.0f;

const float gravity = 0.18f;
const float bounce_force = 7.5f;
const float friction = 0.98f;

uint16_t current_radius = MIN_RADIUS;
int score = 0;
GameState_t current_state = GAME_READY;  // Wait for tilt to start

// --- Gyro Variables (Protected by spiMutex) ---
float gyro_raw_data[3];
float gyro_filtered_data[3] = {0.0f, 0.0f, 0.0f};
float gyro_history[2][3] = {{0}};
float gyro_offset[3] = {0.0f, 0.0f, 0.0f};

uint8_t is_hitting = 0;
uint8_t is_calibrated = 0;
uint8_t first_tilt_detected = 0;

char usb_buffer[64];

// Mutex for game state variables
osMutexId_t gameStateMutexHandle;
const osMutexAttr_t gameStateMutex_attributes = {
  .name = "gameStateMutex",
  .attr_bits = osMutexRecursive | osMutexPrioInherit,
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void startSensorTask(void *argument);
void startGameTask(void *argument);
void startDisplayTask(void *argument);
void startUSBTask(void *argument);
void displayReady();
void displayGameOver(char score_str[], int score, int *last_score);
/* USER CODE BEGIN PFP */
float median3(float a, float b, float c);
void Calibrate_Gyro(uint16_t samples);
void SendDisplayUpdate(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
float median3(float a, float b, float c)
{
  if (a > b) {
    if (b > c)
    	return b;
    else if (a > c)
    	return c;
    else
    	return a;
  }
  else {
    if (a > c)
    	return a;
    else if (b > c)
    	return c;
    else
    	return b;
  }
}

void Calibrate_Gyro(uint16_t samples) {
	gyro_offset[0] = 0.0f;
	gyro_offset[1] = 0.0f;
	gyro_offset[2] = 0.0f;

	BSP_LCD_DisplayStringAt(0, LINE(5), (uint8_t*)"Calibrating !", LEFT_MODE);
	BSP_LCD_DisplayStringAt(0, LINE(8), (uint8_t*)"Keep still!", LEFT_MODE);
	for (uint16_t i = 0; i < samples; i++)
	{
		osMutexAcquire(spiMutexHandleHandle, osWaitForever);
		BSP_GYRO_GetXYZ(gyro_raw_data);
		osMutexRelease(spiMutexHandleHandle);

		for (uint16_t j = 0; j < 3; j++)
			gyro_offset[j] += gyro_raw_data[j];
		HAL_Delay(10);
	}

	for (uint16_t i = 0; i < 3; i++)
		gyro_offset[i] /= samples;

	BSP_LCD_DisplayStringAt(0, LINE(10), (uint8_t*)"Calibration Complete!", LEFT_MODE);
}

void SendDisplayUpdate(void) {
	DisplayMessage_t msg;

	// Lock mutex to read game state
	if (osMutexAcquire(gameStateMutexHandleHandle, 10) == osOK) {
		//HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_13 );
		msg.ball_x = ball_x;
		msg.ball_y = ball_y;
		msg.radius = current_radius;
		msg.score = score;
		msg.state = current_state;
		osMutexRelease(gameStateMutexHandleHandle);

		// Send to display queue (non-blocking)
		osMessageQueuePut(LCDQueueHandleHandle, &msg, 0, 0);
	}
}

void displayReady()
{
    osMutexAcquire(spiMutexHandleHandle, osWaitForever);
    BSP_LCD_SetTextColor(LCD_COLOR_BLUE);
    BSP_LCD_SetFont(&Font24);
    BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2 - 40, (uint8_t*)"START", CENTER_MODE);

    BSP_LCD_SetTextColor(LCD_COLOR_DARKGRAY);
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2, (uint8_t*)"Tilt the board", CENTER_MODE);
    BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2 + 20, (uint8_t*)"in any direction", CENTER_MODE);
    BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2 + 40, (uint8_t*)"to begin game", CENTER_MODE);
    osMutexRelease(spiMutexHandleHandle);
}

void displayGameOver(char score_str[], int score, int *last_score)
{
    if (score != *last_score) {
        osMutexAcquire(spiMutexHandleHandle, osWaitForever);

        BSP_LCD_SetTextColor(LCD_COLOR_RED);
        BSP_LCD_SetFont(&Font24);
        BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2 - 40, (uint8_t*)"GAME OVER", CENTER_MODE);

        BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
        BSP_LCD_SetFont(&Font20);
        sprintf(score_str, "Final Score: %d", score);
        BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2, (uint8_t*)score_str, CENTER_MODE);

        BSP_LCD_SetTextColor(LCD_COLOR_BLUE);
        BSP_LCD_SetFont(&Font16);
        BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2 + 40, (uint8_t*)"Press Reset button", CENTER_MODE);
        BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2 + 60, (uint8_t*)"to Restart", CENTER_MODE);

        *last_score = score;
        osMutexRelease(spiMutexHandleHandle);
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
  /* USER CODE BEGIN 2 */
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  BSP_SDRAM_Init();
  BSP_LCD_Init();
  BSP_LCD_LayerDefaultInit(1, SDRAM_DEVICE_ADDR);
  BSP_LCD_SelectLayer(1);
  BSP_LCD_DisplayOn();
  BSP_LCD_Clear(LCD_COLOR_WHITE);
  BSP_LCD_SetBackColor(LCD_COLOR_WHITE);
  BSP_LCD_SetTextColor(LCD_COLOR_BLACK);

  if (BSP_GYRO_Init() != GYRO_OK) {
      BSP_LCD_DisplayStringAtLine(0, (uint8_t*)"GYRO ERROR!");
  }
  else {
	  //BSP_LCD_DisplayStringAtLine(0, (uint8_t*)"GYRO Initialized.");
  }

  //HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13 | GPIO_PIN_14, GPIO_PIN_RESET);
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of spiMutexHandle */
  spiMutexHandleHandle = osMutexNew(&spiMutexHandle_attributes);

  /* creation of gameStateMutexHandle */
  gameStateMutexHandleHandle = osMutexNew(&gameStateMutexHandle_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* Create the mutex(es) */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of LCDQueueHandle */
  LCDQueueHandleHandle = osMessageQueueNew (16, sizeof(DisplayMessage_t), &LCDQueueHandle_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of gyroTask */
  gyroTaskHandle = osThreadNew(startSensorTask, NULL, &gyroTask_attributes);

  /* creation of gameData */
  gameDataHandle = osThreadNew(startGameTask, NULL, &gameData_attributes);

  /* creation of LCDTask */
  LCDTaskHandle = osThreadNew(startDisplayTask, NULL, &LCDTask_attributes);

  /* creation of USBTask */
  USBTaskHandle = osThreadNew(startUSBTask, NULL, &USBTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13|GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pins : PG13 PG14 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_startSensorTask */
/**
  * @brief  Function implementing the sensorTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_startSensorTask */
void startSensorTask(void *argument)
{
  /* init code for USB_DEVICE */
  //MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 5 */
  Calibrate_Gyro(400);
  is_calibrated = 1;
  //HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_13 );
  /* Infinite loop */
  for(;;)
  {
	    // Lock SPI mutex for gyro reading
	    osMutexAcquire(spiMutexHandleHandle, osWaitForever);
	    BSP_GYRO_GetXYZ(gyro_raw_data);
	    osMutexRelease(spiMutexHandleHandle);

	    // Subtract Offset
	    gyro_raw_data[0] -= gyro_offset[0];
	    gyro_raw_data[1] -= gyro_offset[1];
	    gyro_raw_data[2] -= gyro_offset[2];

	    // Median Filter
	    float pitch_median = median3(gyro_raw_data[0], gyro_history[0][0], gyro_history[1][0]);
	    float roll_median  = median3(gyro_raw_data[1], gyro_history[0][1], gyro_history[1][1]);
	    float yaw_median   = median3(gyro_raw_data[2], gyro_history[0][2], gyro_history[1][2]);

	    // Update history
	    gyro_history[1][0] = gyro_history[0][0]; gyro_history[0][0] = gyro_raw_data[0];
	    gyro_history[1][1] = gyro_history[0][1]; gyro_history[0][1] = gyro_raw_data[1];
	    gyro_history[1][2] = gyro_history[0][2]; gyro_history[0][2] = gyro_raw_data[2];

	    // Low Pass Filter
	    gyro_filtered_data[0] = (pitch_median * GYRO_FILTER_ALPHA) + (gyro_filtered_data[0] * (1.0f - GYRO_FILTER_ALPHA));
	    gyro_filtered_data[1] = (roll_median  * GYRO_FILTER_ALPHA) + (gyro_filtered_data[1] * (1.0f - GYRO_FILTER_ALPHA));
	    gyro_filtered_data[2] = (yaw_median   * GYRO_FILTER_ALPHA) + (gyro_filtered_data[2] * (1.0f - GYRO_FILTER_ALPHA));

	    // Hit detection (using raw data)
	    if (fabs(gyro_raw_data[0]) > GYRO_HIT_THRESHOLD || fabs(gyro_raw_data[1]) > GYRO_HIT_THRESHOLD) {
	        is_hitting = 1;
	    } else {
	        is_hitting = 0;
	    }

	    // Detect first tilt to start game (using filtered data for stability)
	    if (!first_tilt_detected) {
	    	//HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_13 );
	        if (fabs(gyro_filtered_data[0]) > GYRO_TILT_START_THRESHOLD ||
	            fabs(gyro_filtered_data[1]) > GYRO_TILT_START_THRESHOLD) {
	            first_tilt_detected = 1;

	        }
	    }

    osDelay(10);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_startGameTask */
/**
* @brief Function implementing the gameTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startGameTask */
void startGameTask(void *argument)
{
  /* USER CODE BEGIN startGameTask */
  while(!is_calibrated) osDelay(100);
  //HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_13 );
  /* Infinite loop */
  for(;;)
  {
	    // Lock game state mutex
	    osMutexAcquire(gameStateMutexHandleHandle, osWaitForever);

	    if (current_state == GAME_READY) {
	    	//HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_13 );
	        // Wait for first tilt to start
	        if (first_tilt_detected) {
	            // Start the game with initial upward velocity
	            v_z = 5.0f;
	            current_state = GAME_PLAYING;

	        }
	        osMutexRelease(gameStateMutexHandleHandle);
	        SendDisplayUpdate();
	        osDelay(LOGIC_DELAY);
	        continue;
	    }

	    if (current_state == GAME_PLAYING) {
	        // --- 1. Physics ---
	        v_z -= gravity;
	        ball_height += v_z;

	        ball_x += v_x;
	        ball_y += v_y;
	        v_x *= friction;
	        v_y *= friction;

	        // --- 2. Wall Collision ---
	        if (ball_x <= current_radius) {
	            ball_x = current_radius + 1.0f;
	            v_x = -v_x * 0.8f;
	        }
	        //If ball hits right wall
	        else if (ball_x >= LCD_WIDTH - current_radius) {
	            ball_x = LCD_WIDTH - current_radius - 1.0f;
	            v_x = -v_x * 0.8f;
	        }
	        //If ball hits top wall
	        if (ball_y <= current_radius + TOP_MARGIN) {
	            ball_y = current_radius + TOP_MARGIN + 1.0f;
	            v_y = -v_y * 0.8f;
	        }
	        //If ball hits bottom wall
	        else if (ball_y >= LCD_HEIGHT - current_radius) {
	            ball_y = LCD_HEIGHT - current_radius - 1.0f;
	            v_y = -v_y * 0.8f;
	        }

	        // --- 3. Ground Collision ---
	        if (ball_height <= 0 && v_z < 0) {
	            if (is_hitting) {
	                // SUCCESS
	                v_z = bounce_force;
	                score++;

	                // Use filtered gyro data for control
	                float tilt_x = gyro_filtered_data[1]; // Roll
	                float tilt_y = gyro_filtered_data[0]; // Pitch

	                // Deadzone
	                if (fabs(tilt_x) < GYRO_DEADZONE) tilt_x = 0;
	                if (fabs(tilt_y) < GYRO_DEADZONE) tilt_y = 0;

	                // Add velocity
	                v_x += tilt_x * CONTROL_SENSITIVITY;
	                v_y += tilt_y * CONTROL_SENSITIVITY;

	                // Clamp speed
	                if(v_x > MAX_SPEED_XY) v_x = MAX_SPEED_XY;
	                if(v_x < -MAX_SPEED_XY) v_x = -MAX_SPEED_XY;
	                if(v_y > MAX_SPEED_XY) v_y = MAX_SPEED_XY;
	                if(v_y < -MAX_SPEED_XY) v_y = -MAX_SPEED_XY;

	                ball_height = 0.5f;
	                HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, GPIO_PIN_SET);
	            } else {
	                // MISS
	                ball_height = 0;
	                v_z = 0; v_x = 0; v_y = 0;
	                current_state = GAME_OVER;
	                HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, GPIO_PIN_SET);
	            }
	        }
	        // Light will only flash briefly on hit
	        if (ball_height > 20.0f) {
	             HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, GPIO_PIN_RESET);
	        }
	        // --- 4. Update Ball Size ---
	        current_radius = MIN_RADIUS + (uint16_t)(ball_height * 0.5f);
	        if (current_radius > MAX_RADIUS) current_radius = MAX_RADIUS;
	        if (current_radius < MIN_RADIUS) current_radius = MIN_RADIUS;
	    }
	    else if (current_state == GAME_OVER) {
	        // Wait for button press to restart
	    	// Potential issue: button bounce, will add simple debounce later
	        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) {
	            ball_height = 50.0f;
	            ball_x = CENTER_X;
	            ball_y = CENTER_Y;
	            v_z = 0.0f; v_x = 0; v_y = 0;  // Start stationary
	            score = 0;
	            current_radius = MIN_RADIUS;
	            current_state = GAME_READY;
	            first_tilt_detected = 0;  // Reset tilt detection
	            HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, GPIO_PIN_RESET);
	            osMutexRelease(gameStateMutexHandleHandle);
	            osDelay(500);  // Debounce
	            continue;
	        }
	    }

	    osMutexRelease(gameStateMutexHandleHandle);

	    // Send display update via queue
	    SendDisplayUpdate();

	    osDelay(LOGIC_DELAY);
  }
  /* USER CODE END startGameTask */
}

/* USER CODE BEGIN Header_startDisplayTask */
/**
* @brief Function implementing the displayTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startDisplayTask */
void startDisplayTask(void *argument)
{
  /* USER CODE BEGIN startDisplayTask */
	char score_str[30];
	DisplayMessage_t msg;

	static int16_t last_drawn_x = -1;
	static int16_t last_drawn_y = -1;
	static uint16_t last_drawn_r = 0;

	static int last_score = -1;
	static GameState_t last_state = GAME_OVER;

	osMutexAcquire(spiMutexHandleHandle, osWaitForever);
	BSP_LCD_Clear(LCD_COLOR_WHITE);
	osMutexRelease(spiMutexHandleHandle);

  /* Infinite loop */
  for(;;)
  {
	  // Wait for message from queue (blocking with timeout)
	  if (osMessageQueueGet(LCDQueueHandleHandle, &msg, NULL, DISPLAY_DELAY) == osOK) {

	      if (!is_calibrated) {
	          osMutexAcquire(spiMutexHandleHandle, osWaitForever);
	          BSP_LCD_Clear(LCD_COLOR_WHITE);
	          BSP_LCD_SetTextColor(LCD_COLOR_RED);
	          BSP_LCD_DisplayStringAt(0, LCD_HEIGHT/2, (uint8_t*)"CALIBRATING...", CENTER_MODE);
	          osMutexRelease(spiMutexHandleHandle);
	          continue;
	      }

	      // Check for state change
	      if (msg.state != last_state) {
	          osMutexAcquire(spiMutexHandleHandle, osWaitForever);
	          BSP_LCD_Clear(LCD_COLOR_BLUE);
	          osMutexRelease(spiMutexHandleHandle);
	          last_state = msg.state;
	          last_score = -1;
	          last_drawn_x = -1;

	      }
	      //HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_13 );
	      // Show state-specific display
	      if (msg.state == GAME_READY) {
	    	  	 displayReady();
	      }
	      else if (msg.state == GAME_PLAYING) {
	          int16_t draw_x = (int16_t)msg.ball_x;
	          int16_t draw_y = (int16_t)msg.ball_y;

	          if(draw_x < 0) draw_x = 0;
	          if(draw_y < 0) draw_y = 0;

	          osMutexAcquire(spiMutexHandleHandle, osWaitForever);

	          // Clear old ball
	          if (last_drawn_x != -1) {
	               if (draw_x != last_drawn_x || draw_y != last_drawn_y || msg.radius != last_drawn_r) {
	                   BSP_LCD_SetTextColor(LCD_COLOR_BLUE);
	                   BSP_LCD_FillCircle(last_drawn_x, last_drawn_y, last_drawn_r + 1);
	               }
	          }

	          // Draw new ball
	          BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
	          BSP_LCD_FillCircle(draw_x, draw_y, msg.radius);

	          last_drawn_x = draw_x;
	          last_drawn_y = draw_y;
	          last_drawn_r = msg.radius;

	          // Update score if changed
	          if (msg.score != last_score) {
	              sprintf(score_str, "Score: %d", msg.score);
	              BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
	              BSP_LCD_SetBackColor(LCD_COLOR_WHITE);
	              BSP_LCD_SetFont(&Font20);
	              BSP_LCD_DisplayStringAtLine(0, (uint8_t*)score_str);
	              last_score = msg.score;
	          }

	          osMutexRelease(spiMutexHandleHandle);
	      }
	      else if (msg.state == GAME_OVER) {
	    	  displayGameOver(score_str, msg.score, &last_score);
	      }
	  }
	  osDelay(DISPLAY_DELAY);
  }
  /* USER CODE END startDisplayTask */
}

/* USER CODE BEGIN Header_startUSBTask */
/**
* @brief Function implementing the USBTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startUSBTask */
void startUSBTask(void *argument)
{
  /* USER CODE BEGIN startUSBTask */
  GameState_t temp_state;
  if (osMutexAcquire(gameStateMutexHandleHandle, 10) == osOK)
  {
	  temp_state = current_state;
	  osMutexRelease(gameStateMutexHandleHandle);
  }
  else
  {
	  temp_state = GAME_READY;
  }
  /* Infinite loop */
  for(;;)
  {
//	  char *test_msg = "USB Alive!\r\n";
//  	  CDC_Transmit_HS((uint8_t*)test_msg, strlen(test_msg));

	  // Increase reading speed for more responsive data
	  if (temp_state == GAME_PLAYING) {
	      sprintf(usb_buffer, "Height:%d|Score:%d|GX:%d|GY:%d\r\n",
	                  (int)ball_height, score,
	                  (int)gyro_filtered_data[0], (int)gyro_filtered_data[1]);
	       CDC_Transmit_HS((uint8_t*)usb_buffer, strlen(usb_buffer));
	  }
  }
  osDelay(USB_DELAY);
  /* USER CODE END startUSBTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
