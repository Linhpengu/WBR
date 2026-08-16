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
#include "cmsis_os.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include "cybergear.h"
#include "cybergear_defs.h"
#include "bno055.h"  
#include "bno055_stm32.h"
#include "ina226.h"
#include <stdio.h>
#include <string.h>
#include "sd_logger.h"
#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "queue.h"
#include "event_groups.h"
#include "helpers.h"
#include "params.h"
#include "kinematics.h"
#include "controllers.h"
#include "robstride_05.h"
#include "sysid.h"

#include "wip_ekf.h"
#include "yaw_ekf.h"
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
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;
CAN_HandleTypeDef hcan3;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for emergencyTask */
osThreadId_t emergencyTaskHandle;
const osThreadAttr_t emergencyTask_attributes = {
  .name = "emergencyTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for imuProcessTask */
osThreadId_t imuProcessTaskHandle;
const osThreadAttr_t imuProcessTask_attributes = {
  .name = "imuProcessTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,  //osPriorityHigh
};
/* Definitions for robotControlTas */
osThreadId_t robotControlTasHandle;
const osThreadAttr_t robotControlTas_attributes = {
  .name = "robotControlTas",
  .stack_size = 4096 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for dataLoggingTask */
osThreadId_t dataLoggingTaskHandle;
const osThreadAttr_t dataLoggingTask_attributes = {
  .name = "dataLoggingTask",
  .stack_size = 4096 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for teleopTask */
osThreadId_t teleopTaskHandle;
const osThreadAttr_t teleopTask_attributes = {
  .name = "teleopTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for cmdMailBox */
osMessageQueueId_t cmdMailBoxHandle;
const osMessageQueueAttr_t cmdMailBox_attributes = {
  .name = "cmdMailBox"
};
/* Definitions for imuMailBox */
osMessageQueueId_t imuMailBoxHandle;
const osMessageQueueAttr_t imuMailBox_attributes = {
  .name = "imuMailBox"
};
/* Definitions for setpointMailBox */
osMessageQueueId_t setpointMailBoxHandle;
const osMessageQueueAttr_t setpointMailBox_attributes = {
  .name = "setpointMailBox"
};
/* Definitions for emergencyEvent */
osEventFlagsId_t emergencyEventHandle;
const osEventFlagsAttr_t emergencyEvent_attributes = {
  .name = "emergencyEvent"
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_CAN1_Init(void);
static void MX_CAN2_Init(void);
static void MX_CAN3_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
static void MX_DMA_Init(void);

void StartDefaultTask(void *argument);
void StartEmergencyTask(void *argument);
void StartImuProcessTask(void *argument);
void StartRobotControl(void *argument);
void StartDataLogging(void *argument);
void StartTeleopTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
CyberGear_Handle left_thigh_motor;
CyberGear_Handle right_thigh_motor;
uint8_t LEFT_THIGH_MOTOR_ID  = 0x7F;  // Motor - 127
uint8_t RIGHT_THIGH_MOTOR_ID = 0x01;  // Motor - 1

RS05_Motor_t left_wheel_motor;
RS05_Motor_t right_wheel_motor;

uint8_t LEFT_WHEEL_MOTOR_ID  = 0x02;  // Motor - 
uint8_t RIGHT_WHEEL_MOTOR_ID = 0x7F;  // Motor - 1

uint8_t ESP32_ID = 0x12;  // ESP32 - 12
PS4_DataPacket uart_rx_buffer;
PS4_DataPacket current_teleop;
RobotSetpoint_t current_setpoints;

// Variable to store our 3D orientation
bno055_vector_t 						current_orientation;
bno055_calibration_state_t  cal_status;
bno055_calibration_data_t   saved_calib_data;
bno055_vector_t  					  accel_t, linear_accel_t;
bno055_vector_t 						current_gyro;
bno055_vector_t							current_quadternion;

typedef struct {
	float r;        // Roll
	float p;        // Pitch
	float y;        // Yaw
	float r_rate;   // Roll Rate
	float p_rate;   // Pitch Rate
	float y_rate;   // Yaw Rate
} IMU_Data_t;


// INA 226 
INA226_HandleTypeDef hina226; // The global sensor object

// Define your battery limits (Example: 6S LiPo Battery)
#define BATTERY_WARN_VOLTAGE 21.5f 
#define BATTERY_CRIT_VOLTAGE 19.8f
 
float current_voltage = 0.0f;
float current_amps	  = 0.0f;
float current_power 	= 0.0f;
// Add to defaultTask to monitor stack high-water marks

// Robot Initialization
typedef struct{
	float left_thigh_pos;
	float right_thigh_pos; 
	float left_thigh_hw_pos;
	float right_thigh_hw_pos;
	float left_wheel_pos;
	float right_wheel_pos;
	float left_thigh_vel;
	float right_thigh_vel;
	float left_wheel_vel;
	float right_wheel_vel;
} MotorData_t;

typedef struct{
	IMU_Data_t  imu; 
	MotorData_t motor;
} SensorData_t;

typedef struct {
    float raw_pitch;
    float raw_pitch_rate;
    float raw_pos;
    float raw_vel;
		float pitch;
    float pitch_rate;
    float pos;
    float vel;
} KalmanState_t;

typedef enum{
	IDLE,   		// 0
	INIT,   		// 1
	BALANCING,  // 2
	FAULT,      // 3
	EKF_INIT,           // 4 - EKF converging, motors 0
	WAITING_FOR_STAND,  // 5 - EKF ready, waiting for vertical
	EKF_AIRBONE,        // 6 - Picked up, EKF bias frozen
	EKF_FALLEN,         // 7 - Tipped over, motors killed
} RobotMode_t;

typedef struct{
	LegKinematicsResult_t left_leg;
	LegKinematicsResult_t right_leg;
	GlobalCOG_t						cog;
} RobotKinematics_t;

typedef enum {
    FAULT_NONE = 0,
    FAULT_CAN3_TIMEOUT = 1,       // 20ms watchdog tripped
    FAULT_CAN3_BUS_ERROR = 2,     // Hardware wiring issue / Bus-Off
    FAULT_LOW_BATTERY = 3
} FaultReason_t;


typedef struct {
    SensorData_t          sensors;
    KalmanState_t         ekf;
		RobotKinematics_t     kinematics;
		float cog_deg;
	  RobotMode_t           mode;   
    uint32_t              timestamp_ms;
		uint32_t 							state_timer;
		FaultReason_t         fault_reason;
		uint32_t              can3_last_rx_ms;
} RobotState_t;

IMU_Data_t    current_imu_data;
RobotParams_t robot_params = ROBOT_PARAMS_DEFAULT;
RobotState_t  robot_state;
LegRollController_t leg_roll_controller;

float left_motor_cmd  	= 0.0f;
float right_motor_cmd 	= 0.0f;
float wheel_torque_cmd  = 0.0f;
float prev_left_wheel_angle 				= 0.0f;
float continuous_left_wheel_angle 	= 0.0f;
float prev_right_wheel_angle 				= 0.0f;
float continuous_right_wheel_angle 	= 0.0f;
float pos_error, vel_error, yaw_error, pitch_error;
static float yaw_integral = 0.0f;
float yaw_torque_cmd = 0.0f; // Default to zero
float pos_integral = 0.0f;
float estimated_thigh_torque;

PID_Controller_t pitch_pid = {
    .Kp = 15.0f,    // START LOW: Increase until it oscillates, then halve it
    .Ki = 0.0f,     // Keep 0 for initial testing
    .Kd = 0.5f,     // Adds damping
    .integral = 0.0f,
    .prev_error = 0.0f,
    .output_limit = 5.0f // Matches RS05 max torque of 5.5 N.m
};
 
LqrGains_t active_robot_gains;
// 1. Create the EKF Instance
static WipEKF_t robot_ekf;
static YawEKF_t yaw_ekf;

// 2. Variables to remember the torque applied in the LAST loop
static float prev_tau_x = 0.0f;
static float prev_tau_theta = 0.0f;
static float target_wheel_pos = 0.0f;
static float target_yaw = 0.0f;
static float clean_yaw = 0.0f,clean_yaw_rate = 0.0f, yaw_bias= 0.0f;
// Arrays to hold I/O for the filter
float32_t Z_measurements[4] = {0};
float32_t X_filtered[5] = {0};

static float yaw_offset_rad  = 0.0f;
static float roll_offset_rad = 0.0f;
float yaw_torque_integral;
float diff_integral = 0.0f; 
static float actual_wheel_diff = 0.0f; 

// roll
float roll, roll_rate; 

// Filter States and raw states
float f_x, f_xdot, f_theta, f_theta_dot, f_theta_bias;
float v_right_standard, v_left_standard, gyro_z_standard, yaw_standard;

// Covariance measurements
float P_x, P_x_dot,P_theta,P_theta_dot,P_theta_bias;
float P_yaw, P_yaw_bias, P_yaw_dot;

// Innovation Measurements
float V_x, V_x_dot, V_theta, V_theta_dot, V_theta_bias;
float V_yaw, V_yaw_dot, V_yaw_bias;

// ==========================================================
// DATA LOGGING QUEUE STRUCTURE
// ==========================================================
typedef struct {
    uint32_t tick;
    uint8_t  mode;
    float    volts;
	
		// LQR data
    float    x;
    float    xdot;
    float    theta;
    float    thetadot;
		float    theta_bias;
		float    wheel_torque_cmd;
	
		// Yaw Controller data
		float    yaw;
	  float    yaw_dot; 
		float    yaw_bias;
		float    yaw_torque_cmd; 
		float    diff_integral;
	
		// Roll Controller Data
		float 	 roll;
	  float    roll_rate; 
		float    cog_roll; 
		float    left_thigh_pos; 
		float    right_thigh_pos; 
		
		// Final control data 
		float    left_cmd;
    float    right_cmd;
		
		// Raw data 
    float    raw_x;
    float    raw_theta;
		float    raw_theta_dot; 
		float    raw_xdot;
    float    raw_yaw;
    float    raw_yaw_dot;
    
} LogPacket_t;
LogPacket_t pkt;

osMessageQueueId_t logQueueHandle; // The chute
volatile uint8_t is_recording = 0; // Flag to tell the controller to send data
uint32_t balancing_start_time = 0;
uint8_t bias_learning_active  = 0;

// WARINING VOLTAGE: 21.0V
// ==========================================================
// SYSID TELEMETRY (Exposed to ST-Link / MCU-Viewer)
// ==========================================================
typedef struct {
	uint32_t tick_ms;
	float    torque_fb;
	float    vel_rad_s;
	uint8_t  state;
} SysID_Telemetry_t;

volatile SysID_Telemetry_t sysid_telem = {0};

typedef enum {
	SYSID_IDLE = 0,
	SYSID_SPIN_UP,
	SYSID_COAST_DOWN,
	SYSID_DONE
} SysIdState_t;

SysIdState_t sysid_state   = SYSID_IDLE;
uint32_t sysid_start_tick  = 0;
const float TEST_TORQUE_NM = 1.0f; // Commanded Step Torque
		
LogChirp_t sysid_chirp;
PRBS_t sysid_prbs;

float validation_time = 0.0f;
float r_excitation = 0.0f;
// 2. State machine flags to trigger experiments via the PS4 Controller
uint8_t run_identification = 0;
uint8_t run_validation = 0;

void SysID_Metrology_Update(void){
	static SysIdState_t sysid_state = SYSID_IDLE;
	static uint32_t sysid_start_tick = 0;

	const float TEST_TORQUE_NM = 0.25f; 

	// 1. Fetch latest telemetry from CAN3 RX Buffer
	float current_vel = left_wheel_motor.rx_data.speed;  // rad/s
	float current_iq  = left_wheel_motor.rx_data.torque; // Amps or Nm

	switch(sysid_state) {
		
		case SYSID_IDLE:
			RS05_Motion_Control(&left_wheel_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
			
			if (current_teleop.buttons & 0x0020) { // R1 Pressed
				sysid_start_tick = osKernelGetTickCount();
				sysid_state = SYSID_SPIN_UP;
			}
			break;

		case SYSID_SPIN_UP:
			RS05_Motion_Control(&left_wheel_motor, TEST_TORQUE_NM, 0.0f, 0.0f, 0.0f, 0.0f);

			if (current_vel > 42.0f || (osKernelGetTickCount() - sysid_start_tick) > 1200) {
				sysid_start_tick = osKernelGetTickCount();
				sysid_state = SYSID_COAST_DOWN;
			}
			break;

		case SYSID_COAST_DOWN:
			RS05_Motion_Control(&left_wheel_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

			if (current_vel <= 0.1f || (osKernelGetTickCount() - sysid_start_tick) > 2500) {
				sysid_state = SYSID_DONE;
			}
			break;

		case SYSID_DONE:
			RS05_Motion_Control(&left_wheel_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
			
			if ((current_teleop.buttons & 0x0020) == 0) {
				sysid_state = SYSID_IDLE;
			}
			break;
	}

	// 2. WRITE DIRECTLY TO SRAM (Takes ~0.0001 ms of CPU time)
	sysid_telem.tick_ms   = osKernelGetTickCount();
	sysid_telem.torque_fb = current_iq;
	sysid_telem.vel_rad_s = current_vel;
	sysid_telem.state     = (uint8_t)sysid_state;
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void){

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
  MX_CAN1_Init();
  MX_FATFS_Init();
  MX_CAN2_Init();
  MX_CAN3_Init();
  MX_I2C1_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */
	// 1. CANBus Begin
	CAN_FilterTypeDef filter;
	filter.FilterBank 					= 0;
	filter.FilterMode 					= CAN_FILTERMODE_IDMASK;
	filter.FilterScale 					= CAN_FILTERSCALE_32BIT;
	filter.FilterIdHigh 				= 0x0000;
	filter.FilterIdLow 					= 0x0000;
	filter.FilterMaskIdHigh 		= 0x0000;
	filter.FilterMaskIdLow 			= 0x0000;
	filter.FilterFIFOAssignment = CAN_RX_FIFO0;
	filter.FilterActivation 		= ENABLE;
	filter.SlaveStartFilterBank = 14;

	if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) {
			Error_Handler();
	}

	if (HAL_CAN_Start(&hcan1) != HAL_OK)
	{
		Error_Handler();
	}
	
	// Activate Receive AND Error Interrupts for CAN1
	if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE) != HAL_OK) {
			Error_Handler();
	}
	
	filter.FilterBank = 14; // FIX: CAN2 must use a bank >= SlaveStartFilterBank!
	if (HAL_CAN_ConfigFilter(&hcan2, &filter) != HAL_OK) {
			Error_Handler();
	}

	if (HAL_CAN_Start(&hcan2) != HAL_OK)
	{
		Error_Handler();
	}
	// Do the same for CAN2
	if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE) != HAL_OK) {
			Error_Handler();
	}
	
	filter.FilterBank = 0;
	if (HAL_CAN_ConfigFilter(&hcan3, &filter) != HAL_OK) {
			Error_Handler();
	}

	if (HAL_CAN_Start(&hcan3) != HAL_OK)
	{
		Error_Handler();
	}
	// Do the same for CAN2
	if (HAL_CAN_ActivateNotification(&hcan3, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE) != HAL_OK) {
			Error_Handler();
	}
		
//	---- USE THESE WHENEVER GENERATED CODE AGAIN ----
//	cmdMailBoxHandle = osMessageQueueNew (1, sizeof(PS4_DataPacket), &cmdMailBox_attributes);
//	setpointMailBoxHandle = osMessageQueueNew (1,  sizeof(RobotSetpoint_t), &setpointMailBox_attributes);
	
  /* USER CODE END 2 */
  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of cmdMailBox */
  cmdMailBoxHandle = osMessageQueueNew (5, sizeof(PS4_DataPacket), &cmdMailBox_attributes);

  /* creation of imuMailBox */
  imuMailBoxHandle = osMessageQueueNew (1, sizeof(current_imu_data), &imuMailBox_attributes);

  /* creation of setpointMailBox */
  setpointMailBoxHandle = osMessageQueueNew (1,  sizeof(RobotSetpoint_t), &setpointMailBox_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
	/* creation of logQueue */
  logQueueHandle = osMessageQueueNew(256, sizeof(LogPacket_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of emergencyTask */
  emergencyTaskHandle = osThreadNew(StartEmergencyTask, NULL, &emergencyTask_attributes);

  /* creation of imuProcessTask */
  imuProcessTaskHandle = osThreadNew(StartImuProcessTask, NULL, &imuProcessTask_attributes);

  /* creation of robotControlTas */
  robotControlTasHandle = osThreadNew(StartRobotControl, NULL, &robotControlTas_attributes);

  /* creation of dataLoggingTask */
  dataLoggingTaskHandle = osThreadNew(StartDataLogging, NULL, &dataLoggingTask_attributes);

  /* creation of teleopTask */
  teleopTaskHandle = osThreadNew(StartTeleopTask, NULL, &teleopTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Create the event(s) */
  /* creation of emergencyEvent */
  emergencyEventHandle = osEventFlagsNew(&emergencyEvent_attributes);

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
void SystemClock_Config(void){
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 216;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 9;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void){

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_14TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void){

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 3;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_14TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = ENABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = ENABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

}

/**
  * @brief CAN3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN3_Init(void){

  /* USER CODE BEGIN CAN3_Init 0 */

  /* USER CODE END CAN3_Init 0 */

  /* USER CODE BEGIN CAN3_Init 1 */

  /* USER CODE END CAN3_Init 1 */
  hcan3.Instance = CAN3;
  hcan3.Init.Prescaler = 3;
  hcan3.Init.Mode = CAN_MODE_NORMAL;
  hcan3.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan3.Init.TimeSeg1 = CAN_BS1_14TQ;
  hcan3.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan3.Init.TimeTriggeredMode = DISABLE;
  hcan3.Init.AutoBusOff = ENABLE;
  hcan3.Init.AutoWakeUp = DISABLE;
  hcan3.Init.AutoRetransmission = DISABLE;
  hcan3.Init.ReceiveFifoLocked  = DISABLE;
  hcan3.Init.TransmitFifoPriority = DISABLE;
	
  if (HAL_CAN_Init(&hcan3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN3_Init 2 */

  /* USER CODE END CAN3_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void){

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x6000030D;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void){

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x6000030D;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/** 
  * Enable DMA controller clock and initialize streams
  */
static void MX_DMA_Init(void) {
    /* DMA controller clock enable */
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* DMA interrupt init */
    /* SPI1_RX: DMA2_Stream0_IRQn interrupt configuration */
    // Priority MUST be >= 5 (FreeRTOS max syscall priority) to prevent crashes
    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0); 
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
    
    /* SPI1_TX: DMA2_Stream3_IRQn interrupt configuration */
    HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
}

/**
  * @brief SPI1 Initialization Function
  */
static void MX_SPI1_Init(void){
    /* SPI1 parameter configuration */
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; // Fast 13.5 MHz clock
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;
    hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }

    /* ------------------------------------------------------------------ */
    /* MANUALLY LINK DMA TO SPI1                                          */
    /* ------------------------------------------------------------------ */
    
    /* SPI1 RX DMA Init */
    hdma_spi1_rx.Instance = DMA2_Stream0;
    hdma_spi1_rx.Init.Channel = DMA_CHANNEL_3;
    hdma_spi1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_spi1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_spi1_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_spi1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_spi1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_spi1_rx.Init.Mode = DMA_NORMAL;
    hdma_spi1_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_spi1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_spi1_rx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&hspi1, hdmarx, hdma_spi1_rx);

    /* SPI1 TX DMA Init */
    hdma_spi1_tx.Instance = DMA2_Stream3;
    hdma_spi1_tx.Init.Channel = DMA_CHANNEL_3;
    hdma_spi1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_spi1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_spi1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_spi1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_spi1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_spi1_tx.Init.Mode = DMA_NORMAL;
    hdma_spi1_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_spi1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_spi1_tx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&hspi1, hdmatx, hdma_spi1_tx);
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void){
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PG6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SD_CS_Pin */
  GPIO_InitStruct.Pin = SD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(SD_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA9 */
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}
/* USER CODE BEGIN 4 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8];
    
    // 1. Pull the data off the physical line safely first
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK) {
        
        // --------------------------------------------------
        // ROUTE TO CAN1 PROCESSING (XIAOMI CYBERGEAR)
        // --------------------------------------------------
        if (hcan->Instance == CAN1) {
            CyberGear_ProcessMessage(&left_thigh_motor, &rxHeader, rxData);
            CyberGear_ProcessMessage(&right_thigh_motor, &rxHeader, rxData);
        }
        
        // --------------------------------------------------
        // ROUTE TO CAN2 PROCESSING (ESP32 JOYSTICK TELEOP)
        // --------------------------------------------------
        else if (hcan->Instance == CAN2) {
            // Reconstruct Frame 1: Sticks
            if (rxHeader.StdId == 0x200) { // Changed to match your smaller IDs (< 0x7F)
                memcpy(&uart_rx_buffer.left_x,  &rxData[0], 2);
                memcpy(&uart_rx_buffer.left_y,  &rxData[2], 2);
                memcpy(&uart_rx_buffer.right_x, &rxData[4], 2);
                memcpy(&uart_rx_buffer.right_y, &rxData[6], 2);
            }
            // Reconstruct Frame 2: Triggers & Buttons
            else if (rxHeader.StdId == 0x201) {
                memcpy(&uart_rx_buffer.l2_trigger, &rxData[0], 2);
                memcpy(&uart_rx_buffer.r2_trigger, &rxData[2], 2);
                memcpy(&uart_rx_buffer.buttons,    &rxData[4], 2);
                uart_rx_buffer.dpad = rxData[6];
                
                // Once Frame 2 arrives, the data structure is fully complete.
                // Safely offload it to the Teleop Task handler queue.
               osMessageQueuePut(cmdMailBoxHandle, &uart_rx_buffer, 0U, 0U);
            }
        }
				// --------------------------------------------------
        // ROUTE TO CAN3 PROCESSING (RobStride Motors )
        // --------------------------------------------------
				 else if (hcan->Instance == CAN3){
					 // Automatically grab the correct ID regardless of how the motor formats its reply
//            uint32_t active_id = (rxHeader.IDE == CAN_ID_EXT) ? rxHeader.ExtId : rxHeader.StdId;
//            
//            RS05_Decode_Feedback(&left_wheel_motor, active_id, rxData);
//            RS05_Decode_Feedback(&right_wheel_motor, active_id, rxData);
					 
						uint32_t active_id = (rxHeader.IDE == CAN_ID_EXT) ? rxHeader.ExtId : rxHeader.StdId;
            
            RS05_Decode_Feedback(&left_wheel_motor, active_id, rxData);
            RS05_Decode_Feedback(&right_wheel_motor, active_id, rxData);
            
            // CRITICAL ADDITION: Record exact timestamp of valid CAN3 reception
            robot_state.can3_last_rx_ms = osKernelGetTickCount();
				 } 
    }
}

// Add this below your HAL_CAN_RxFifo0MsgPendingCallback

//static void Reapply_CAN_Filters(CAN_HandleTypeDef *hcan) {
//    CAN_FilterTypeDef filter = {0};
//    filter.FilterMode = CAN_FILTERMODE_IDMASK;
//    filter.FilterScale = CAN_FILTERSCALE_32BIT;
//    filter.FilterIdHigh = 0x0000;
//    filter.FilterIdLow = 0x0000;
//    filter.FilterMaskIdHigh = 0x0000;
//    filter.FilterMaskIdLow = 0x0000;
//    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
//    filter.FilterActivation = ENABLE;

//    if (hcan->Instance == CAN1) {
//        filter.FilterBank = 0;
//        filter.SlaveStartFilterBank = 14;
//    } else if (hcan->Instance == CAN2) {
//        filter.FilterBank = 14;
//        filter.SlaveStartFilterBank = 14;
//    } else if (hcan->Instance == CAN3) {
//        filter.FilterBank = 0; // CAN3 is completely isolated
//    }
//    HAL_CAN_ConfigFilter(hcan, &filter);
//}

//volatile uint32_t can3_error_count = 0;
//volatile uint32_t can3_busoff_count = 0;

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan) {
    uint32_t error = HAL_CAN_GetError(hcan);

// --------------------------------------------------
    // CAN3 (WHEEL MOTORS) ERROR TRAP
    // --------------------------------------------------
//    if (hcan->Instance == CAN3) {
//        // Check for Bus-Off (BOF), Error Passive (EPV), or Error Warning (EWG)
//        if (error & HAL_CAN_ERROR_BOF) {
////            robot_state.fault_reason = FAULT_CAN3_BUS_ERROR; // Tell us why!
////            // 1. Instantly trip the robot into FAULT mode so motors shut down
////            robot_state.mode = FAULT;
//            
//            // 2. Perform a hard hardware reset on CAN3
//            HAL_CAN_Stop(hcan);
//            HAL_CAN_DeInit(hcan);
//            
//            __HAL_RCC_CAN3_FORCE_RESET();
//            __HAL_RCC_CAN3_RELEASE_RESET();
//            
//            HAL_CAN_Init(hcan);
//            
//            // 3. Re-apply CAN3 Filters (Required after DeInit)
//            CAN_FilterTypeDef filter = {0};
//            filter.FilterMode = CAN_FILTERMODE_IDMASK;
//            filter.FilterScale = CAN_FILTERSCALE_32BIT;
//            filter.FilterIdHigh = 0x0000;
//            filter.FilterIdLow = 0x0000;
//            filter.FilterMaskIdHigh = 0x0000;
//            filter.FilterMaskIdLow = 0x0000;
//            filter.FilterFIFOAssignment = CAN_RX_FIFO0;
//            filter.FilterActivation = ENABLE;
//            filter.FilterBank = 0; // CAN3 has its own isolated filter banks
//            HAL_CAN_ConfigFilter(hcan, &filter);
//            
//            // 4. Restart CAN3 and re-enable interrupts
//            HAL_CAN_Start(hcan);
//            HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING | 
//                                               CAN_IT_ERROR | 
//                                               CAN_IT_BUSOFF | 
//                                               CAN_IT_LAST_ERROR_CODE);
//        }
//    }
    
    // 1. Clear the hardware error flags
    HAL_CAN_ResetError(hcan);
    
		
    // 2. CRITICAL FIX: The HAL latches into an ERROR state. 
    if (hcan->State == HAL_CAN_STATE_ERROR) {
        hcan->State = HAL_CAN_STATE_READY; //HAL_CAN_STATE_LISTENING
    }
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument){
  /* USER CODE BEGIN 5 */
  /* Infinite loop */	
  for(;;)
  {
		UBaseType_t hwm_control = uxTaskGetStackHighWaterMark(robotControlTasHandle);
		UBaseType_t hwm_imu     = uxTaskGetStackHighWaterMark(imuProcessTaskHandle);
		UBaseType_t hwm_log     = uxTaskGetStackHighWaterMark(dataLoggingTaskHandle);
		UBaseType_t hwm_teleop  = uxTaskGetStackHighWaterMark(teleopTaskHandle);   // ADD
    UBaseType_t hwm_default = uxTaskGetStackHighWaterMark(defaultTaskHandle);  //
    osDelay(1000);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartEmergencyTask */
/**
* @brief Function implementing the emergencyTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartEmergencyTask */
void StartEmergencyTask(void *argument){
  /* USER CODE BEGIN StartEmergencyTask */
  /* Infinite loop */
	// 1. Initialize the INA226 using I2C3
  INA226_Init(&hina226, &hi2c3, INA226_ADDRESS_DEFAULT);
  
  // Give the sensor a few milliseconds to boot up
  osDelay(50); 
  
  // 2. Configure for a 0.001 Ohm shunt resistor
  INA226_Config_001R(&hina226);


  for(;;)
  {
   // 3. Read the live data
      current_voltage = INA226_GetBusVoltage(&hina226);
      current_amps    = INA226_GetCurrent(&hina226);
      current_power   = INA226_GetPower(&hina226);

      // 4. LOW BATTERY PROTECTION LOGIC
      if (current_voltage < BATTERY_CRIT_VOLTAGE) {
          
          // EMERGENCY SHUTDOWN
          // The battery is critically empty. Instantly kill power to the motors 
          // to prevent cell damage or brownout crashes.
          CyberGear_Stop(&left_thigh_motor);
          CyberGear_Stop(&right_thigh_motor);

          // Optional: Turn on a red LED, trigger a buzzer, or send an error over UART
          // HAL_GPIO_WritePin(GPIOB, LED_RED_Pin, GPIO_PIN_SET);
          
          // Trap the system here so the motors cannot be restarted until reboot
          while(1) {
              osDelay(1000); 
          }
      } 
      else if (current_voltage < BATTERY_WARN_VOLTAGE) {
          // WARNING STATE
          // The battery is getting low. 
          // Optional: Flash an LED or limit the maximum speed of the robot
      }

      // 5. Sleep for 500ms (We only need to check the battery twice a second)
      osDelay(500);
  }
  /* USER CODE END StartEmergencyTask */
}

/* USER CODE BEGIN Header_StartImuProcessTask */
/**
* @brief Function implementing the imuProcessTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartImuProcessTask */
void StartImuProcessTask(void *argument){
  /* USER CODE BEGIN StartImuProcessTask */
  /* Infinite loop */
  extern void MX_I2C1_Init(void); 

  bno055_assignI2C(&hi2c1);
  bno055_setup();

  // --- 1. APPLY AXIS MAP ---
  bno055_axis_map_t axis_map = {
      BNO055_AXIS_X, BNO055_AXIS_SIGN_POSITIVE,
      BNO055_AXIS_Y, BNO055_AXIS_SIGN_POSITIVE,
      BNO055_AXIS_Z, BNO055_AXIS_SIGN_POSITIVE
  };
	
  bno055_setAxisMap(axis_map);

  // --- 2. INJECT SAVED CALIBRATION DATA ---
  bno055_calibration_data_t my_calib;
  // Replace these zeroes with the exact numbers you extracted from the debugger!
  my_calib.offset.accel.x = -19;   my_calib.offset.accel.y = 104;   my_calib.offset.accel.z = -37;
  my_calib.offset.mag.x   = 129;   my_calib.offset.mag.y   = -92;   my_calib.offset.mag.z   = -112;
  my_calib.offset.gyro.x  = -4;    my_calib.offset.gyro.y  = 2;   	my_calib.offset.gyro.z  = 2;
  my_calib.radius.accel   = 1000;
  my_calib.radius.mag     = 488;

  bno055_setCalibrationData(my_calib);
  // --- 3. START IMU ---
//	bno055_setOperationMode(BNO055_OPERATION_MODE_IMU);
	bno055_setOperationMode(BNO055_OPERATION_MODE_NDOF);
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xPeriodTicks = 3; 
  uint8_t i2c_error_count = 0;

  for(;;)
  {
      if (bno055_checkConnection() == true) {
          i2c_error_count = 0;  
          current_orientation = bno055_getVectorEuler();
					current_gyro        = bno055_getVectorGyroscope();
					current_quadternion = bno055_getVectorQuaternion();
					
          current_imu_data.y = current_orientation.x;  // Yaw (Heading)
          current_imu_data.r = current_orientation.z - 9.75f;  // Roll
          current_imu_data.p = current_orientation.y ; // Pitch

          current_imu_data.p_rate = -current_gyro.y;   // Pitch Rate 
          current_imu_data.r_rate = current_gyro.z;   // Roll Rate
          current_imu_data.y_rate = current_gyro.x;   // Yaw Rate
        
          // Push the new structured data into the MailBox
					IMU_Data_t dummy_imu;
					osMessageQueueGet(imuMailBoxHandle, &dummy_imu, NULL, 0U);
					osMessageQueuePut(imuMailBoxHandle, &current_imu_data, 0U, 0U);
          
      } else {
          i2c_error_count++;
      }

      // Auto-Recovery
      if (i2c_error_count >= 5) {
          HAL_I2C_DeInit(&hi2c1);
          osDelay(5);
          MX_I2C1_Init(); 
          osDelay(5);
          
          bno055_setup();
          bno055_setAxisMap(axis_map);
          bno055_setCalibrationData(my_calib); // Re-inject calibration after reset
//					bno055_setOperationMode(BNO055_OPERATION_MODE_IMU);
          bno055_setOperationMode(BNO055_OPERATION_MODE_NDOF);

          i2c_error_count = 0; 
      }
      
      vTaskDelayUntil(&xLastWakeTime, xPeriodTicks);
  }
  /* USER CODE END StartImuProcessTask */
}

/* USER CODE BEGIN Header_StartRobotControl */
/**
* @brief Function implementing the robotControlTas thread.
* @param argument: Not used
* @retval None
*/

float delta_target_left, delta_target_right;
/* USER CODE END Header_StartRobotControl */
void StartRobotControl(void *argument){
  /* USER CODE BEGIN StartRobotControl */
			osDelay(3000);
		// ==========================================================
    // PHASE 0: START MOTORS 
    // ==========================================================		
	    const float MATH_START_POS = -1.168f;  // Initial angle is: -66.93 degree - The thigh angle is: -34.7 degree
			// 1. Core Structure Allocation
			CyberGear_Init(&left_thigh_motor, &hcan1, 0x00,  LEFT_THIGH_MOTOR_ID);
			CyberGear_Init(&right_thigh_motor, &hcan1, 0x00, RIGHT_THIGH_MOTOR_ID);
			 
			// 2. Safe Mode Switching (Guaranteed delivery now)
			CyberGear_InitMotor(&left_thigh_motor, MODE_MOTION);
			CyberGear_InitMotor(&right_thigh_motor,MODE_MOTION);
			osDelay(20); // Give motor microcontrollers a moment to cycle internal state machines
			
			// 3. True Position Read Handshake
			left_thigh_motor.status.position  = -999.0f; 
			right_thigh_motor.status.position = -999.0f;

			while(left_thigh_motor.status.position == -999.0f || right_thigh_motor.status.position == -999.0f) {
					CyberGear_RequestStatus(&left_thigh_motor);
					osDelay(5);
					CyberGear_RequestStatus(&right_thigh_motor);
					osDelay(5);
			}

			robot_state.sensors.motor.left_thigh_hw_pos   = left_thigh_motor.status.position;
			robot_state.sensors.motor.right_thigh_hw_pos  = right_thigh_motor.status.position;
			
			// 4. Set Operational Safeguards
			CyberGear_SetLimitSpeed(&left_thigh_motor,    1.0f);
			CyberGear_SetLimitSpeed(&right_thigh_motor,   1.0f);
			CyberGear_SetLimitCurrent(&left_thigh_motor,  3.0f); 
			CyberGear_SetLimitCurrent(&right_thigh_motor, 3.0f);
			osDelay(10);

			// 5. Arm Both Systems Simultaneously
			CyberGear_Enable(&left_thigh_motor);
			CyberGear_Enable(&right_thigh_motor);
			osDelay(10); 
			
			// Command them to hold initial positions
			CyberGear_SendMotionControl(&left_thigh_motor,  robot_state.sensors.motor.left_thigh_hw_pos,  0.0f, 0.0f, 100.0f, 1.0f); 
			CyberGear_SendMotionControl(&right_thigh_motor, robot_state.sensors.motor.right_thigh_hw_pos, 0.0f, 0.0f, 0.4f,  0.3f); 
			osDelay(500); 
			
			// ROBSTRIDE MOTORS
			RS05_Init(&left_wheel_motor, LEFT_WHEEL_MOTOR_ID, 0x00);
			RS05_Init(&right_wheel_motor, RIGHT_WHEEL_MOTOR_ID, 0x00);
			
			// Force the motor into Motion Mode (Mode 0) before starting control
			RS05_Change_Mode(&left_wheel_motor, RS05_MODE_MOTION);
			RS05_Change_Mode(&right_wheel_motor, RS05_MODE_MOTION);
			osDelay(20); // Give the motor time to switch

			// Wake them up!
			RS05_Enable(&left_wheel_motor);
			osDelay(100);
			RS05_Enable(&right_wheel_motor);
			osDelay(100);		
	
		  RS05_Motion_Control(&left_wheel_motor,0.0f,0.0f,0.0f,0.0f,0.0f);
			RS05_Motion_Control(&right_wheel_motor,0.0f,0.0f,0.0f,0.0f,0.0f);
			osDelay(500);
			
			RS05_Set_Zero(&left_wheel_motor);
			osDelay(100);
			RS05_Set_Zero(&right_wheel_motor);
			osDelay(100);
		// ==========================================================
    // PHASE 1: IDLE (Wait for the user to press L1)
    // ==========================================================
    robot_state.mode = IDLE;
    while (robot_state.mode == IDLE) {
        // We do absolutely nothing here except wait.
        // We sleep for 10ms to yield the CPU to the Teleop and IMU tasks.
        osDelay(10); 
    }
		// ==========================================================
    // PHASE 2: INITIALIZATION (Runs exactly ONCE)
    // ==========================================================
		if (robot_state.mode == INIT) {
				// Intialize all states
			
				// Offset is the bridge between hardware reality and math theory
				robot_state.sensors.motor.left_thigh_pos  	 = MATH_START_POS;
				robot_state.sensors.motor.right_thigh_pos 	 = MATH_START_POS;
				robot_state.sensors.motor.left_thigh_vel     = 0.0f;
				robot_state.sensors.motor.right_thigh_vel    = 0.0f;
				robot_state.sensors.motor.left_wheel_pos  	 = 0.0f;
				robot_state.sensors.motor.left_wheel_vel     = 0.0f;
				robot_state.sensors.motor.right_wheel_pos    = 0.0f;
				robot_state.sensors.motor.right_wheel_vel    = 0.0f;
				robot_state.sensors.motor.left_wheel_pos     = left_wheel_motor.rx_data.angle;
				robot_state.sensors.motor.right_wheel_pos    = right_wheel_motor.rx_data.angle;
				robot_state.sensors.motor.left_wheel_vel     = left_wheel_motor.rx_data.speed; 
				robot_state.sensors.motor.right_wheel_vel    = right_wheel_motor.rx_data.speed;
				robot_state.sensors.imu 									 	 = current_imu_data;
				
			  // RAW Robot States
				robot_state.ekf.raw_pitch 			= current_imu_data.p * TO_RAD;
				robot_state.ekf.raw_pitch_rate 	= current_imu_data.p_rate* TO_RAD;
				robot_state.ekf.raw_pos					= (robot_state.sensors.motor.right_wheel_pos - robot_state.sensors.motor.left_wheel_pos)*0.5;
				robot_state.ekf.raw_vel 				= (robot_state.sensors.motor.right_wheel_vel - robot_state.sensors.motor.left_wheel_vel)*0.5;
			
				leg_roll_controller.Kp = 0.6f;
				leg_roll_controller.Kd = 0.05f;
				leg_roll_controller.Ki = 0.02f;
				leg_roll_controller.L_track = robot_params.L_track;
				leg_roll_controller.thigh_alpha = 0.3f;
				leg_roll_controller.control_dt  = 0.003f; // 3ms loop time

				leg_kinematics(robot_state.sensors.motor.left_thigh_pos, robot_state.sensors.imu.p * TO_RAD,&robot_params,&robot_state.kinematics.left_leg);
				leg_kinematics(robot_state.sensors.motor.right_thigh_pos, robot_state.sensors.imu.p* TO_RAD,&robot_params,&robot_state.kinematics.right_leg);
				solve_global_cog(&robot_state.kinematics.left_leg, &robot_state.kinematics.right_leg, &robot_params, &robot_state.kinematics.cog);
				// Initialize the EKF matrices (Q, R, P, etc.)
				
				WipEKF_Init(&robot_ekf);
				YawEKF_Init(&yaw_ekf, robot_params.L_track, 0.056f);
				Update_LQR_Gains(robot_state.sensors.motor.left_thigh_pos, &active_robot_gains);
				// Also seed the state from current sensors so EKF doesn't start from zero
				robot_ekf.X_data[0] = robot_state.ekf.raw_pos;
				robot_ekf.X_data[1] = robot_state.ekf.raw_vel;
				robot_ekf.X_data[2] = robot_state.kinematics.cog.cog_pitch - active_robot_gains.pitch_offset;
				robot_ekf.X_data[3] = robot_state.ekf.raw_pitch_rate;
				robot_ekf.X_data[4] = 0.0f;   // theta bias
				// Zero the torque memory
				// Add these 4 lines to safely seed the continuous angle unwrappers!
				// 1. Wake up and enable the motors FIRST
				prev_left_wheel_angle        = left_wheel_motor.rx_data.angle;
				prev_right_wheel_angle       = right_wheel_motor.rx_data.angle;
				continuous_left_wheel_angle  = 0.0f;
				continuous_right_wheel_angle = 0.0f;
				
				yaw_ekf.X_data[0] = current_imu_data.y* TO_RAD;
				yaw_ekf.X_data[1] = current_imu_data.y_rate* TO_RAD;
				yaw_ekf.X_data[2] = 0.0f; // yaw_bias
				
				prev_tau_x     = 0.0f;
				prev_tau_theta = 0.0f;
				
				RS05_Change_Mode(&left_wheel_motor, RS05_MODE_MOTION);
        RS05_Change_Mode(&right_wheel_motor, RS05_MODE_MOTION);
        osDelay(5);
        RS05_Enable(&left_wheel_motor);
        RS05_Enable(&right_wheel_motor);
				
				robot_state.can3_last_rx_ms = osKernelGetTickCount();
				robot_state.mode = EKF_INIT;
			}
	
		// ==========================================================
    // PHASE 3: LIVE CONTROL (The Infinite Loop)
    // ==========================================================
		RobotSetpoint_t active_setpoints = {0};    
		IMU_Data_t latest_imu = {0}; // 1. Create a local cache for the IMU data
		
		// --- VARIABLES FOR THE SETPOINT FILTER ---
    float current_filtered_height = 0.0f;
    float smoothed_target_left    = 0.0f;
		float smoothed_target_right   = 0.0f;
		const float filter_alpha      = 0.3f;
    TickType_t xLastWakeTime      = xTaskGetTickCount(); 
    const TickType_t xPeriodTicks = 3; 
		
    for(;;)
    {	
			
			if (robot_state.mode == BALANCING        || robot_state.mode == EKF_INIT    ||
					robot_state.mode == WAITING_FOR_STAND|| robot_state.mode == EKF_AIRBONE ||
					robot_state.mode == EKF_FALLEN) {
				// 0. Receive Command Data.
				osMessageQueueGet(setpointMailBoxHandle, &active_setpoints, NULL, 0U);
				// 1. Handle Data 
				// ---------------------------------------------------------
				// 1.1 Fresh IMU Data
				// ---------------------------------------------------------
				if (osMessageQueueGet(imuMailBoxHandle, &latest_imu, NULL, 0U) == osOK) {
						// Optional: Store it into your global Master Struct for logging/telemetry
						robot_state.sensors.imu  = latest_imu;
						robot_state.timestamp_ms = osKernelGetTickCount();
				}
			
				// 1.2 Fresh Motor Data (thigh and wheel motors)
				CyberGear_RequestStatus(&left_thigh_motor);
				CyberGear_RequestStatus(&right_thigh_motor);

				float hw_left_pos  				= left_thigh_motor.status.position;
				float hw_right_pos 				= right_thigh_motor.status.position;
				
				// 1. Unwrap Left Wheel
				float current_left_rx = left_wheel_motor.rx_data.angle;
				float delta_left = current_left_rx - prev_left_wheel_angle;
				while (delta_left > M_PI)  delta_left -= 2.0f * M_PI; // Catch positive wraps
				while (delta_left < -M_PI) delta_left += 2.0f * M_PI; // Catch negative wraps
				continuous_left_wheel_angle += delta_left;
				prev_left_wheel_angle = current_left_rx;

				// 2. Unwrap Right Wheel
				float current_right_rx = right_wheel_motor.rx_data.angle;
				float delta_right = current_right_rx - prev_right_wheel_angle;
				while (delta_right > M_PI)  delta_right -= 2.0f * M_PI;
				while (delta_right < -M_PI) delta_right += 2.0f * M_PI;
				continuous_right_wheel_angle += delta_right;
				prev_right_wheel_angle = current_right_rx;
				
				// 3. Apply to standard State logic
				robot_state.sensors.motor.left_wheel_pos   = continuous_left_wheel_angle    *0.056f;
				robot_state.sensors.motor.right_wheel_pos  = continuous_right_wheel_angle   *0.056f;
				robot_state.sensors.motor.left_wheel_vel   = left_wheel_motor.rx_data.speed *0.056f; 
				robot_state.sensors.motor.right_wheel_vel  = right_wheel_motor.rx_data.speed*0.056f;
				
				// 1.3 Kinematics Computation
				leg_kinematics(robot_state.sensors.motor.left_thigh_pos, robot_state.sensors.imu.p * TO_RAD,&robot_params,&robot_state.kinematics.left_leg);
				leg_kinematics(robot_state.sensors.motor.right_thigh_pos,robot_state.sensors.imu.p * TO_RAD,&robot_params,&robot_state.kinematics.right_leg);
				solve_global_cog(&robot_state.kinematics.left_leg,&robot_state.kinematics.right_leg,&robot_params,&robot_state.kinematics.cog);
				robot_state.cog_deg = robot_state.kinematics.cog.cog_pitch*(180/M_PI);
				
				Update_LQR_Gains(robot_state.sensors.motor.left_thigh_pos, &active_robot_gains);		
				if (isnan(active_robot_gains.pitch_offset) || active_robot_gains.pitch_offset == 0.0f){active_robot_gains.pitch_offset = 0.20f;}
					
				robot_state.ekf.raw_pitch      = robot_state.kinematics.cog.cog_pitch - active_robot_gains.pitch_offset; 
				robot_state.ekf.raw_pitch_rate = robot_state.sensors.imu.p_rate*TO_RAD;
				robot_state.ekf.raw_pos 			 = (robot_state.sensors.motor.right_wheel_pos - robot_state.sensors.motor.left_wheel_pos)*0.5;
				robot_state.ekf.raw_vel 			 = (robot_state.sensors.motor.right_wheel_vel - robot_state.sensors.motor.left_wheel_vel)*0.5;
				
				// 1.4 Kalman Filter Computation 
				Z_measurements[0] = robot_state.ekf.raw_pos;           // x (Encoder)
				Z_measurements[1] = robot_state.ekf.raw_vel;           // x_dot (Encoder)
				Z_measurements[2] = robot_state.ekf.raw_pitch;         // COG Pitch
				Z_measurements[3] = robot_state.ekf.raw_pitch_rate;    // theta_dot (IMU)
				
				// ==========================================================
				// 1.4 EKF AIRBORNE PROTECTION (Freeze the bias!)
				// ==========================================================				
				if (robot_state.mode == BALANCING) {
						if (!bias_learning_active && (osKernelGetTickCount() - balancing_start_time > 3000)) {bias_learning_active = 1;}
						if (bias_learning_active) {robot_ekf.Q_data[24] = 1e-7f;}
						else {robot_ekf.Q_data[24] = 0.0f;}
				} 
				else {
						// If INIT, AIRBORNE, FALLEN, or FAULT -> immediately lock the bias
						robot_ekf.Q_data[24] = 0.0f;
						robot_ekf.X_data[4]  = 0.0f;   // reset value of theta bias					
						bias_learning_active = 0;
				}
				
				WipEKF_Update(&robot_ekf, 
											0.003f,               									 // dt
											prev_tau_x,           									 // Last known linear force
											prev_tau_theta,       									 // Last known pitch torque
											robot_state.kinematics.cog.rod_length,   // Current l
											Z_measurements,      									   // Raw sensor array
											X_filtered);          									 // Output array
				
				// Filtered data
				f_x 				 = X_filtered[0]; 
				f_xdot 			 = X_filtered[1]; 
				f_theta 		 = X_filtered[2]; 
				f_theta_dot  = X_filtered[3]; 
				f_theta_bias = X_filtered[4];
				
				// Covariance
				P_x          = robot_ekf.P_data[0]; 
				P_x_dot      = robot_ekf.P_data[6]; 
				P_theta      = robot_ekf.P_data[12]; 
				P_theta_dot  = robot_ekf.P_data[18];
				P_theta_bias = robot_ekf.P_data[24];
				
				// WipEKF Innovations (4 measurements)
				V_x          = robot_ekf.V_data[0]; // Error in position measurement
				V_x_dot      = robot_ekf.V_data[1]; // Error in velocity measurement
				V_theta      = robot_ekf.V_data[2]; // Error in pitch measurement
				V_theta_dot  = robot_ekf.V_data[3]; // Error in gyro measurement
				
				// --- NEW: Standardize wheel speeds (Positive = Forward) ---
				 v_right_standard =  right_wheel_motor.rx_data.speed;
				 v_left_standard  = -left_wheel_motor.rx_data.speed; // Flip the mirrored motor
				 gyro_z_standard  = -(robot_state.sensors.imu.y_rate * TO_RAD);
				 yaw_standard     = -(robot_state.sensors.imu.y * TO_RAD);
	
				if (robot_state.mode == BALANCING && (osKernelGetTickCount() - balancing_start_time) > 4000) {
					YawEKF_Update(&yaw_ekf, 
												0.003f,           // dt
												f_xdot, 					// wip: fxdot
												v_left_standard,  // left wheel vel
												v_right_standard, // right wheel vel
												gyro_z_standard,  // yaw rate 
												yaw_standard);    // true yaw
				}
				
				// Covariance
				P_yaw        = yaw_ekf.P_data[0]; 
				P_yaw_dot    = yaw_ekf.P_data[4]; 
				P_yaw_bias   = yaw_ekf.P_data[8];
				
				// Innovation
				V_yaw_dot    = yaw_ekf.V_data[2]; // Error in IMU gyro z
				V_yaw        = yaw_ekf.V_data[3]; // Error in Absolute BNO055 Yaw
				
				// ==========================================================
				// 1.5 STATE MACHINE & MOTOR TORQUE CALCULATIONS
				// ==========================================================
				switch (robot_state.mode) {
					case EKF_INIT:
							if ((osKernelGetTickCount() - robot_state.state_timer) > 2000) {
									robot_state.mode = WAITING_FOR_STAND;
							}
							break;

					case WAITING_FOR_STAND:
							if (fabs(f_theta) < (5.0f * TO_RAD)) {
									target_wheel_pos     					   = f_x;  			// Stay exactly where you are
									target_yaw       		 						 = 0.0f; 			// Keep current heading
									active_setpoints.target_velocity = 0.0f;
									prev_tau_x     			 						 = 0.0f;
									prev_tau_theta 			 						 = 0.0f;
									balancing_start_time 					   = osKernelGetTickCount();
									bias_learning_active 					   = 0; 		// Ensure learning is off initially
									diff_integral 			 						 = 0.0f;  // FIX 1: Wipe the memory before balancing starts!
									yaw_torque_integral 						 = 0.0f;
									robot_state.mode     						 = BALANCING;
								}
							break;

					case BALANCING:
							// === LQR BALANCE CONTROLLER ===
							if (fabs(active_setpoints.target_velocity) < 0.01f) {
							// We want to stop. 
							// If the robot is still physically moving (coasting/braking), 
							// force the target position to track the actual position. 
							// This prevents the LQR from accumulating position error during the stop.
							if (fabs(f_xdot) > 0.05f) { // If moving faster than 5 cm/s
									target_wheel_pos = f_x; 
							} 
							else {
									// Once physical momentum has stopped, gently lock into a standard idle hold
									target_wheel_pos += (f_x - target_wheel_pos) * 0.05f; 
							}
							} else {
									// Normal user driving
									target_wheel_pos += active_setpoints.target_velocity * 0.003f;
							}
							pos_error 			 = f_x - target_wheel_pos;
							vel_error        = f_xdot - active_setpoints.target_velocity;
							wheel_torque_cmd = -(active_robot_gains.K[0] * pos_error   + 
																	 active_robot_gains.K[1] * vel_error   + 
																	 active_robot_gains.K[2] * f_theta     + 
																	 active_robot_gains.K[3] * f_theta_dot ); 

							// === DIFFERENTIAL DRIVE YAW CONTROLLER ===
							// 1. Robot Physical Parameters
							const float W_TRACK = robot_params.L_track;   // Distance between wheel centers in meters
							const float R_WHEEL = 0.056f;                 // Radius of the wheel in meters

							// 2. Extract clean data from your 3-State Yaw EKF
							clean_yaw      = yaw_ekf.X_data[0];
							clean_yaw_rate = yaw_ekf.X_data[1];
							yaw_bias       = yaw_ekf.X_data[2];
											
							// ==========================================================
							// 3. STARTUP TRANSIENT LOCKOUT (6 Second Gate)
							// ==========================================================
							if ((osKernelGetTickCount() - balancing_start_time) < 6000) {
									target_yaw          = clean_yaw; // Silently track to prevent snap on unlock
									diff_integral       = 0.0f;
									yaw_torque_cmd      = 0.0f;
							} 
							
							else {
									// Phase 2: Active Steering
									// --- STEP 1: CALCULATE SHORTEST PATH ERROR FIRST ---
									float yaw_error = target_yaw - clean_yaw;
									while (yaw_error >  M_PI) yaw_error -= 2.0f * M_PI;
									while (yaw_error < -M_PI) yaw_error += 2.0f * M_PI;

									// --- STEP 2: LEAKY HOLD OR USER STEER ---
									if (fabsf(active_setpoints.target_yaw_rate) < 0.01f) {
											// Leak using the WRAPPED error!
											// If the error is positive, we decrease target_yaw to pull it toward clean_yaw
											target_yaw -= yaw_error * 0.005f; 
									} else {
											// User is driving
											target_yaw += active_setpoints.target_yaw_rate * 0.003f;
									}

									// --- STEP 3: WRAP TARGET YAW ---
									// Prevent target_yaw from winding up to infinity
									while (target_yaw >  M_PI) target_yaw -= 2.0f * M_PI;
									while (target_yaw < -M_PI) target_yaw += 2.0f * M_PI;

									// --- STEP 4: RECALCULATE FINAL ERROR FOR PI CONTROLLER ---
									yaw_error = target_yaw - clean_yaw;
									while (yaw_error >  M_PI) yaw_error -= 2.0f * M_PI;
									while (yaw_error < -M_PI) yaw_error += 2.0f * M_PI;

									float Kp_yaw = 1.0f; float kff_yaw = 0.8f;
									float target_yaw_rate = (Kp_yaw * yaw_error) + (kff_yaw * active_setpoints.target_yaw_rate);

									// Clamp rotation speed for safety
									if (target_yaw_rate >  1.0f) target_yaw_rate =  1.0f;
									if (target_yaw_rate < -1.0f) target_yaw_rate = -1.0f;

									// Kinematic Level: Map to Differential Wheel Speeds
									float target_wheel_diff = target_yaw_rate * (W_TRACK / R_WHEEL);

									// === SMOOTH PI CONTROL ===
									float raw_wheel_diff = v_right_standard - v_left_standard;
									actual_wheel_diff = (0.2f * raw_wheel_diff) + (0.8f * actual_wheel_diff); 
									float diff_error = target_wheel_diff - actual_wheel_diff;

									// Normal Active Steering (Always running)
									if (fabsf(f_theta) <= (25.0f * TO_RAD)) {
											diff_integral += diff_error * 0.003f;
											if (diff_integral >  1.0f) diff_integral =  1.0f; 
											if (diff_integral < -1.0f) diff_integral = -1.0f;
									} else {
											diff_integral *= 0.90f; 
									}
									float Kp_diff = 0.2f;  
									float Ki_diff = 0.05f;
									yaw_torque_cmd = (Kp_diff * diff_error) + (Ki_diff * diff_integral);
							}
						// === DYNAMIC CLAMPING & MIXING ===
						const float MAX_TORQUE = 3.0f;
						
						// Normalize the pitch error (e.g., if it hits 10 degrees, yaw is completely muted)
						float balance_effort = fabsf(f_theta) / (20.0f * TO_RAD); 

						// Clamp between 0.0 (perfectly vertical) and 1.0 (leaning hard)
						if (balance_effort > 1.0f) balance_effort = 1.0f;
	
						// If it's leaning hard, yaw_scale approaches 0.0
						float yaw_scale = 1.0f - balance_effort;
						yaw_torque_cmd *= yaw_scale;
						
						if (wheel_torque_cmd >  MAX_TORQUE) wheel_torque_cmd =  MAX_TORQUE;
						if (wheel_torque_cmd < -MAX_TORQUE) wheel_torque_cmd = -MAX_TORQUE;

						float torque_headroom = MAX_TORQUE - fabsf(wheel_torque_cmd);
						if (yaw_torque_cmd >  torque_headroom) yaw_torque_cmd =  torque_headroom;
						if (yaw_torque_cmd < -torque_headroom) yaw_torque_cmd = -torque_headroom;

						left_motor_cmd  = -wheel_torque_cmd + yaw_torque_cmd;
						right_motor_cmd =  wheel_torque_cmd + yaw_torque_cmd;
						
						// === SYSTEM ID INJECTION ===
//						r_excitation = 0.0f;
//						if ((current_teleop.buttons & PS4_BTN_TRIANGLE) && !run_identification && !run_validation) {
//								Chirp_Init(&sysid_chirp, 0.05f, 12.0f, 120.0f, 0.3f, 0.003f);
//								run_identification = 1;
//						}
//						if ((current_teleop.buttons & PS4_BTN_CIRCLE) && !run_identification && !run_validation) {
//								validation_time = 0.0f;
//								run_validation = 1;
//						}
//						if (run_identification) {
//								r_excitation = Chirp_Update(&sysid_chirp);
//								if (!sysid_chirp.active) run_identification = 0;
//						} 
//						else if (run_validation) {
//								r_excitation = SquareWave_Update(0.2f, 0.2f, validation_time, 20.0f);
//								validation_time += 0.003f;
//								if (validation_time > 20.0f) run_validation = 0;
//						}
//							
//						left_motor_cmd  += r_excitation;
//						right_motor_cmd += r_excitation;

						// === SAFETY DETECTIONS ===
						// Airborne: Wheels spinning fast (> 1.5m/s) but IMU is completely still (< 0.5 rad/s)
						if (fabs(f_xdot) > 1.5f && fabs(f_theta_dot) < 0.5f) {
								robot_state.mode = EKF_AIRBONE;
						}
						// Fallen: Pitch exceeds 40 degrees
						else if (fabs(f_theta) > (40.0f * TO_RAD)) {
								robot_state.mode = EKF_FALLEN;
								robot_state.state_timer = osKernelGetTickCount();
						}

						RS05_Motion_Control(&left_wheel_motor,  left_motor_cmd , 0.0f, 0.0f, 0.0f, 0.0f);
						RS05_Motion_Control(&right_wheel_motor, right_motor_cmd, 0.0f, 0.0f, 0.0f, 0.0f);
						break;

				case EKF_AIRBONE:
						// Motors OFF. Wait until wheels stop spinning and robot is held vertical again
						RS05_Motion_Control(&left_wheel_motor,  0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
						RS05_Motion_Control(&right_wheel_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
						if (fabs(f_xdot) < 0.2f && fabs(f_theta) < (5.0f * TO_RAD)) {
								robot_state.mode = WAITING_FOR_STAND;
						}
						break;

				case EKF_FALLEN:
						// Motors OFF. Force the user to pick it up. Wait 1 second minimum to prevent bounce triggers.
						RS05_Motion_Control(&left_wheel_motor,  0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
						RS05_Motion_Control(&right_wheel_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
						if ((osKernelGetTickCount() - robot_state.state_timer) > 1000) {robot_state.mode = WAITING_FOR_STAND;}
						break;
						
				default:
						RS05_Motion_Control(&left_wheel_motor,  0.0f,0.0f,0.0f,0.0f,0.0f);
						RS05_Motion_Control(&right_wheel_motor, 0.0f,0.0f,0.0f,0.0f,0.0f);
						break;
			}

			// ==========================================================
			// 1.6 EKF MEMORY FOR NEXT LOOP
			// ==========================================================
			if (robot_state.mode == BALANCING) {
					prev_tau_theta = -2.0f * wheel_torque_cmd;
					prev_tau_x     = (2.0f * wheel_torque_cmd) / 0.056f;
			} else {
					prev_tau_theta = 0.0f;
					prev_tau_x     = 0.0f;
			}
			
			// ==========================================================
			// 1.7 LEG ROLL & HEIGHT CONTROLLER
			// ==========================================================
			if (robot_state.mode == BALANCING) {
				
				roll = robot_state.sensors.imu.r*TO_RAD;
				roll_rate = robot_state.sensors.imu.r_rate*TO_RAD;
				
				LegRollController_Update(&leg_roll_controller,
																  roll,
                                  roll_rate,
                                  robot_state.kinematics.cog.cog_roll);
					// Keep legs locked for the first 3 seconds of balancing to stabilize
					if ((osKernelGetTickCount() - balancing_start_time) < 8000) {
							leg_roll_controller.roll_command = 0.0f;
					}
				} 
				else {
						// Safe default for WAITING, AIRBORNE, and FALLEN
						leg_roll_controller.roll_command = 0.0f; 
				}
				
				float raw_delta_left  = -active_setpoints.target_height + leg_roll_controller.roll_command;
				float raw_delta_right = -active_setpoints.target_height - leg_roll_controller.roll_command;

				// ==========================================================
				// 2. CLAMP THE DELTAS (Protect the physical joints)
				// ==========================================================
				delta_target_left  = CLAMP(raw_delta_left,  -0.52f, 0.267f);
				delta_target_right = CLAMP(raw_delta_right, -0.52f, 0.267f);

				// ==========================================================
				// 3. SMOOTH THE DELTAS (Remove IMU jitter)
				// ==========================================================
				smoothed_target_left  = (filter_alpha * delta_target_left)  + ((1.0f - filter_alpha) * smoothed_target_left);
				smoothed_target_right = (filter_alpha * delta_target_right) + ((1.0f - filter_alpha) * smoothed_target_right);
				
				// ==========================================================
				// 4. UPDATE MATH KINEMATICS (What the CPU thinks is happening)
				// ==========================================================
				// Notice both legs cleanly ADD the smoothed delta to the start position!
				robot_state.sensors.motor.left_thigh_pos  = MATH_START_POS + smoothed_target_left;
				robot_state.sensors.motor.right_thigh_pos = MATH_START_POS + smoothed_target_right;
			
				float final_hw_target_left  = robot_state.sensors.motor.left_thigh_hw_pos  - smoothed_target_left;
				float final_hw_target_right = robot_state.sensors.motor.right_thigh_hw_pos + smoothed_target_right;
				CyberGear_SendMotionControl(&left_thigh_motor,  final_hw_target_left,  0.0f, 0.0f, 120.0f, 1.5f); 
				CyberGear_SendMotionControl(&right_thigh_motor, final_hw_target_right, 0.0f, 0.0f, 10.0f, 0.5f);

        // ==========================================================
        // HIGH-SPEED QUEUE INJECTION
        // ==========================================================
//        if (is_recording) {
//					
//				if (osMessageQueuePut(logQueueHandle, &pkt, 0U, 0U) != osOK) {
//        // Optional: Increment a "dropped_packets" counter here for debugging
//						pkt.tick       		 		= osKernelGetTickCount();
//            pkt.mode       		 		= robot_state.mode;
//            pkt.volts      		 		= current_voltage;
//	
//						// LQR data
//						pkt.x 						 		= f_x;
//            pkt.xdot           		= f_xdot;
//						pkt.theta          		= f_theta;
//					  pkt.thetadot       		= f_theta_dot;
//						pkt.theta_bias     		= f_theta_bias;
//						pkt.wheel_torque_cmd 	= wheel_torque_cmd;
//	
//						// Yaw Controller data
//						pkt.yaw 							= clean_yaw;
//						pkt.yaw_dot 					= clean_yaw_rate; 
//						pkt.yaw_bias 					= yaw_bias;
//						pkt.yaw_torque_cmd 		= yaw_torque_cmd; 
//						pkt.diff_integral 		= diff_integral;
//					
//						// Roll Controller Data
//						pkt.roll 							= robot_state.sensors.imu.r;
//						pkt.roll_rate 				= robot_state.sensors.imu.r_rate; 
//						pkt.cog_roll   				= robot_state.kinematics.cog.cog_roll; 
//						pkt.left_thigh_pos    = robot_state.sensors.motor.left_thigh_pos; 
//						pkt.right_thigh_pos   = robot_state.sensors.motor.right_thigh_pos;  
//				
//						// Final control data 
//						pkt.left_cmd          = left_motor_cmd;
//						pkt.right_cmd         = right_motor_cmd;
//				
//						// Raw data 
//						pkt.raw_x							= robot_state.ekf.raw_pos;
//						pkt.raw_theta 				= robot_state.ekf.raw_pitch;
//						pkt.raw_theta_dot     = robot_state.ekf.raw_pitch_rate; 
//						pkt.raw_xdot					= robot_state.ekf.raw_vel;
//						pkt.raw_yaw           = robot_state.sensors.imu.y;
//						pkt.raw_yaw_dot       = robot_state.sensors.imu.y_rate;
//   
//            // Push to queue. Timeout 0U ensures it NEVER blocks the 3ms control loop!
//            osMessageQueuePut(logQueueHandle, &pkt, 0U, 0U);
//				}
//            
//        }

        vTaskDelayUntil(&xLastWakeTime, xPeriodTicks);					
				}
		
				else if (robot_state.mode == FAULT) {
						// If the battery dies or kinematics fail, drop into this state
						CyberGear_SendMotionControl(&left_thigh_motor,  robot_state.sensors.motor.left_thigh_hw_pos, 0.0f, 0.0f, 0.0f, 0.0f); 
						CyberGear_SendMotionControl(&right_thigh_motor, robot_state.sensors.motor.right_thigh_hw_pos,0.0f, 0.0f, 0.0f, 0.0f);
						RS05_Motion_Control(&left_wheel_motor,  0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
						RS05_Motion_Control(&right_wheel_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
					  vTaskDelayUntil(&xLastWakeTime, xPeriodTicks);
				}
				else{
					    // IDLE or INIT — just yield
						xLastWakeTime = xTaskGetTickCount();             // ← reset timer when idle
						osDelay(10);
				}
    }
  /* USER CODE END StartRobotControl */
}

/* USER CODE BEGIN Header_StartDataLogging */
/**
* @brief Function implementing the dataLoggingTask thread.
* @param argument: Not used
* @retval None
*/
//void StartDataLogging(void *argument)
//{
//  /* USER CODE BEGIN StartDataLogging */
//  
//  char logBuffer[256];      
//  uint8_t was_square_pressed = 0; 
//  
//  FIL logFile;
//  uint8_t sync_counter = 0;
//  LogPacket_t rx_pkt; // Box to hold the received queue data

//  #define SCALE_F32(x) ((long)((x) * 1000.0f))

//  /* Infinite loop */
//  for(;;)
//  {
//      // ==========================================================
//      // 1. TOGGLE BUTTON LOGIC
//      // ==========================================================
//      if ((current_teleop.buttons & PS4_BTN_SQUARE) && was_square_pressed == 0) {
//          was_square_pressed = 1; 
//          
//          if (!is_recording) {
//              // --- START LOGGING ---
//              if (f_mount(&SD_FatFs, "0:", 1) == FR_OK) {
//                  if (f_open(&logFile, "robotlog.csv", FA_OPEN_APPEND | FA_WRITE) == FR_OK) {
//                      f_puts("Tick,Mode,Volts,X,Xdot,Theta,ThetaDot,RawPos,RawPitch,LeftHwThigh,RightHwThigh,LeftCmd,RightCmd\r\n", &logFile);
//                      f_sync(&logFile); 
//                      
//                      osMessageQueueReset(logQueueHandle); // Wipe old garbage data
//                      is_recording = 1; // Signal the 333Hz controller to start pushing!
//                  } else {
//                      f_mount(NULL, "0:", 0); 
//                  }
//              }
//          } 
//          else {
//              // --- STOP LOGGING ---
//              is_recording = 0; // Tell controller to stop pushing
//              
//              // Wait 10ms to let any in-flight packets arrive, then flush queue
//              osDelay(10); 
//              while(osMessageQueueGet(logQueueHandle, &rx_pkt, NULL, 0U) == osOK) {}
//              
//              f_close(&logFile);      
//              f_mount(NULL, "0:", 0); 
//          }
//      }
//      else if ((current_teleop.buttons & PS4_BTN_SQUARE) == 0) {
//          was_square_pressed = 0; 
//      }

//      // ==========================================================
//      // 2. PROCESS QUEUE (As fast as physically possible)
//      // ==========================================================
//      if (is_recording) {
//          
//          // Wait up to 10ms for a new packet to arrive from the controller
//          if (osMessageQueueGet(logQueueHandle, &rx_pkt, NULL, 10U) == osOK) {
//              
//              // Format the data exactly as it was at the millisecond the controller ran
//              sprintf(logBuffer, "%lu,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n", 
//                    (unsigned long) rx_pkt.tick,
//                     rx_pkt.mode,
//                     SCALE_F32(rx_pkt.volts),
//                     SCALE_F32(rx_pkt.x),                           
//                     SCALE_F32(rx_pkt.xdot),                        
//                     SCALE_F32(rx_pkt.theta),                       
//                     SCALE_F32(rx_pkt.thetadot),                   
//                     SCALE_F32(rx_pkt.raw_pos),       
//                     SCALE_F32(rx_pkt.raw_pitch),     
//                     SCALE_F32(rx_pkt.left_hw_thigh),
//                     SCALE_F32(rx_pkt.right_hw_thigh),
//                     SCALE_F32(rx_pkt.left_cmd),
//                     SCALE_F32(rx_pkt.right_cmd));
//              
//              f_puts(logBuffer, &logFile);

//              // Sync to physical SD card every 100 packets (approx. 0.3 seconds at 333Hz)
//              sync_counter++;
//              if (sync_counter >= 100) { 
//                  f_sync(&logFile);
//                  sync_counter = 0;
//              }
//          }
//      } 
//      else {
//          // If not recording, sleep to save CPU power
//          osDelay(20);
//      }
//  }
//  /* USER CODE END StartDataLogging */
//}

/* USER CODE BEGIN Header_StartDataLogging */
/**
* @brief Function implementing the dataLoggingTask thread.
* @param argument: Not used
* @retval None
*/
void StartDataLogging(void *argument){
  /* USER CODE BEGIN StartDataLogging */
  
  // 1. STATIC 4KB BUFFER: Keeps the massive array off the FreeRTOS stack to prevent Hard Faults
  #define WRITE_BUF_SIZE 4096
  static char write_buffer[WRITE_BUF_SIZE];
  uint32_t buf_len = 0;
  UINT bytes_written;
  
  uint8_t was_square_pressed = 0; 
  FIL logFile;
  uint32_t last_sync_time = 0;
  LogPacket_t rx_pkt; 
  
  char current_filename[32]; 
  static uint16_t file_index = 0; // Remembers the last file number across button presses
  static FILINFO fno;

  #define SCALE_F32(x) ((long)((x) * 1000.0f))

  /* Infinite loop */
  for(;;)
  {
      // ==========================================================
      // 1. TOGGLE BUTTON LOGIC (Dynamic Filename & Initialization)
      // ==========================================================
      if ((current_teleop.buttons & PS4_BTN_SQUARE) && was_square_pressed == 0) {
          was_square_pressed = 1; 
          
          if (!is_recording) {
              if (f_mount(&SD_FatFs, "0:", 1) == FR_OK) {
                  
                  // Find the next available filename without freezing the CPU
                  for (; file_index < 9999; file_index++) {
                      sprintf(current_filename, "log_%04u.csv", file_index);
                      if (f_stat(current_filename, &fno) != FR_OK) {
                          break; // Unused filename found
                      }
                      osDelay(1); // Yield to control loop during search
                  }

                  if (f_open(&logFile, current_filename, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK) {
                      // UPDATED HEADER FOR ALL 27 VARIABLES
                      f_puts("Tick,Mode,Volts,X,Xdot,Theta,ThetaDot,ThetaBias,WheelTorque,Yaw,YawDot,YawBias,YawTorque,DiffIntegral,Roll,RollRate,CogRoll,LeftThighPos,RightThighPos,LeftCmd,RightCmd,RawX,RawTheta,RawThetaDot,RawXdot,RawYaw,RawYawDot\r\n", &logFile);
                      f_sync(&logFile); 
                      
                      osMessageQueueReset(logQueueHandle); // Clear stale data from previous runs
                      buf_len = 0;
                      last_sync_time = osKernelGetTickCount();
                      is_recording = 1; 
                  } else {
                      f_mount(NULL, "0:", 0); 
                  }
              }
          } 
          else {
              // STOP RECORDING
              is_recording = 0; 
              osDelay(15); // Wait for any in-flight packets to arrive
              while(osMessageQueueGet(logQueueHandle, &rx_pkt, NULL, 0U) == osOK) { /* Flush queue */ }
              
              // Write any remaining data still sitting in the RAM buffer
              if (buf_len > 0) {
                  f_write(&logFile, write_buffer, buf_len, &bytes_written);
              }
              f_sync(&logFile);
              f_close(&logFile);      
              f_mount(NULL, "0:", 0); 
          }
      }
      else if ((current_teleop.buttons & PS4_BTN_SQUARE) == 0) { 
          was_square_pressed = 0; 
      }

      // ==========================================================
      // 2. HIGH-SPEED QUEUE PROCESSING (Chunked RAM Batching)
      // ==========================================================
      if (is_recording) {
          uint8_t packets_processed = 0;
          
          // Process a maximum of 15 packets per loop to ensure we yield back to the main control task
          while (osMessageQueueGet(logQueueHandle, &rx_pkt, NULL, 0U) == osOK) {
              
              // Write formatted string directly to RAM buffer, NOT to the physical SD card yet
              // Expanded to handle 1 uint32, 1 uint8, and 25 scaled floats
              int chars_added = snprintf(write_buffer + buf_len, WRITE_BUF_SIZE - buf_len, 
                    "%lu,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n", 
                    (unsigned long) rx_pkt.tick, 
                    rx_pkt.mode,
                    SCALE_F32(rx_pkt.volts), 
                    SCALE_F32(rx_pkt.x),                            
                    SCALE_F32(rx_pkt.xdot), 
                    SCALE_F32(rx_pkt.theta),                        
                    SCALE_F32(rx_pkt.thetadot), 
                    SCALE_F32(rx_pkt.theta_bias),       
                    SCALE_F32(rx_pkt.wheel_torque_cmd), 
                    SCALE_F32(rx_pkt.yaw),
                    SCALE_F32(rx_pkt.yaw_dot), 
                    SCALE_F32(rx_pkt.yaw_bias),
                    SCALE_F32(rx_pkt.yaw_torque_cmd), 
                    SCALE_F32(rx_pkt.diff_integral),
                    SCALE_F32(rx_pkt.roll), 
                    SCALE_F32(rx_pkt.roll_rate),
                    SCALE_F32(rx_pkt.cog_roll), 
                    SCALE_F32(rx_pkt.left_thigh_pos),
                    SCALE_F32(rx_pkt.right_thigh_pos), 
                    SCALE_F32(rx_pkt.left_cmd),
                    SCALE_F32(rx_pkt.right_cmd),
                    SCALE_F32(rx_pkt.raw_x), 
                    SCALE_F32(rx_pkt.raw_theta),
                    SCALE_F32(rx_pkt.raw_theta_dot), 
                    SCALE_F32(rx_pkt.raw_xdot),
                    SCALE_F32(rx_pkt.raw_yaw), 
                    SCALE_F32(rx_pkt.raw_yaw_dot));
              
              if (chars_added > 0 && chars_added < (WRITE_BUF_SIZE - buf_len)) {
                  buf_len += chars_added;
              }

              // INCREASED HEADROOM: Since the line is much longer now, leave 300 bytes of headroom 
              // instead of 200 to guarantee snprintf never overflows the array bounds.
              if (buf_len > (WRITE_BUF_SIZE - 300)) {
                  f_write(&logFile, write_buffer, buf_len, &bytes_written);
                  buf_len = 0; 
              }
              
              packets_processed++;
              if (packets_processed >= 15) {
                  break; // Force loop exit so FreeRTOS can switch back to the motor loops
              }
          }

          // Time-based sync: Only force the FAT table to physically update once per second
          if ((osKernelGetTickCount() - last_sync_time) > 1000) {
              if (buf_len > 0) {
                  f_write(&logFile, write_buffer, buf_len, &bytes_written);
                  buf_len = 0;
              }
              f_sync(&logFile);
              last_sync_time = osKernelGetTickCount();
          }

          osDelay(5); // Yield the CPU so the rest of the robot can run!
      } 
      else {
          osDelay(20);
      }
  }
  /* USER CODE END StartDataLogging */
}

/* USER CODE BEGIN Header_StartTeleopTask */
/**
* @brief Function implementing the teleopTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTeleopTask */
void StartTeleopTask(void *argument){
  /* USER CODE BEGIN StartTeleopTask */
  /* Infinite loop */
	// Set a default starting height -> currently use the value of angles
   current_setpoints.target_height = 0.0f;
	 static uint8_t stop_button_pressed = 0;
  for(;;) {
			// Wait forever until the UART interrupt pushes a valid packet
			if (osMessageQueueGet(cmdMailBoxHandle, &current_teleop, NULL, osWaitForever) == osOK) {	
				// 1. THE LAUNCH TRIGGER (Only works if we are currently IDLE)
					if ((current_teleop.buttons & PS4_BTN_L1) && (robot_state.mode == IDLE)) {
							robot_state.mode = INIT; 
					}
					
					if ((robot_state.mode == BALANCING) && (current_teleop.buttons & 0x0040)) {
					if (!stop_button_pressed) {
								// Reset controller memory
								target_wheel_pos 				= robot_state.ekf.raw_pos;
								target_yaw       				= robot_state.sensors.imu.y * TO_RAD;
								osMessageQueueReset(setpointMailBoxHandle);
								robot_state.state_timer = osKernelGetTickCount();
								robot_state.mode        = EKF_INIT;   // ← warm restart, not cold INIT
								stop_button_pressed 		= 1;
							}
					}
					else {
                stop_button_pressed 		= 0; // Release latch when button released
           }
						
						
					if (robot_state.mode == BALANCING){
							// Safety Constraint: "Must Holding R1 then the robot is allowed to move"
							// (Assuming Bluepad32 standard bitmask for R1 is 0x0020)
							if (current_teleop.buttons & 0x0020) { 
									// === ROBOT IS ARMED ===			
									// 1. Forward/Backward Mapping
									current_setpoints.target_velocity = (float)current_teleop.right_y / 512.0f; 
									current_setpoints.target_yaw_rate = -(float)current_teleop.left_x / 512.0f;
								
								// 3. Height Adjustment
								// At 100Hz packet rate, this equals a smooth 10 degrees per second.
								const float HEIGHT_ADJUST_STEP = 0.1f * (M_PI / 180.0f); 
								// 3. Height Adjustment
								if (current_teleop.dpad == 0x01) {      // D-pad UP
										
										current_setpoints.target_height += HEIGHT_ADJUST_STEP;
										
										if (current_setpoints.target_height > 0.384f) {
												current_setpoints.target_height = 0.384f;
										}
										
								} else if (current_teleop.dpad == 0x02) { // D-pad DOWN
										current_setpoints.target_height -= HEIGHT_ADJUST_STEP;
										if (current_setpoints.target_height < -0.52f) {
												current_setpoints.target_height = -0.52f;
										}
								}
									// (Pass these values to your state estimator / LQR controller)
							} else {
									// === SAFETY LOCK: R1 IS RELEASED ===
								current_setpoints.target_velocity = 0.0f;
								current_setpoints.target_yaw_rate = 0.0f;
							}
						}
				
				// Push the processed targets to the 300Hz control task.
				// Timeout is 0. If the queue is somehow full, we just drop this specific frame.
				RobotSetpoint_t dummy_setpoint;
				osMessageQueueGet(setpointMailBoxHandle, &dummy_setpoint, NULL, 0U); 
				osMessageQueuePut(setpointMailBoxHandle, &current_setpoints, 0U, 0U);
			}
    }
  /* USER CODE END StartTeleopTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void){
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
