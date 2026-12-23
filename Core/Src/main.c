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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h> // library for printf function
#include <stdlib.h>
#include <math.h> // libraty for complex math functions like trigonometry
#include <stdbool.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct __attribute__((packed)) {
    uint8_t  header;     // optional sync byte
    float    data[15];
    uint8_t  crc;        // optional checksum
} TxPacket;

typedef struct{
	int16_t Pitch_Gyro_data;
	int16_t Pitch_Set_point;
	int16_t Pitch_out;
	int16_t Pitch_prev;
}LogSamples;

typedef struct{
	float kp, ki, kd;
	float integrator;
	float mesurment_prev;
	float d_alpha;
	float d_filtered;
	float i_limit;
	float out_limit;
}pid_ctrl_t;

typedef struct{
	float b0, b1, b2, a1, a2;
	float z1, z2;
}biquad_t;

typedef struct{
    float par_t1, par_t2, par_t3;
    float par_p1, par_p2, par_p3, par_p4, par_p5, par_p6, par_p7, par_p8, par_p9, par_p10, par_p11;
    float t_lin;
}BMP390_Calib_t;

typedef struct{
	uint16_t T1;
	uint16_t T2;
	int8_t   T3;
	int16_t  P1;
	int16_t  P2;
	int8_t	 P3;
	int8_t   P4;
	uint16_t P5;
	uint16_t P6;
	int8_t   P7;
	int8_t   P8;
	int16_t  P9;
	int8_t   P10;
	int8_t   P11;
}BMP390_NVM_t;

typedef struct{
	uint16_t Hold_throttle;
	float Hold_alt;
	float Hold_vel;
	bool Hold;
}BMP390_Hold_t;

typedef struct {
    float alt, vel, bias;          // states
    float k1, k2, k3;              // gains, from tau
    float baro_alt;                // latest accepted baro altitude
    float p0;                      // reference pressure captured at arming (Pa)
    uint8_t rejects;
} AltFilter_t;

typedef struct {
	uint8_t type;
	uint8_t len;
	volatile int32_t value;
} sens_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/*--------------------
  TUNABLE DEFINITIONS
  --------------------*/
#define Loop_speed                  400.0f  //Variable loop rate (400hz, loops per second)
#define ICM20948_GYRO_500ds 		0x03	//gyro configuration register value to be set for 500ds max range and 65.5 per degree per second
#define ICM20948_ACC_8g 			0x05	//accelerometer configuration register value to be set for 8g max range and 4096 per g
#define MAX_STARTUP_TILT			20      //degrees tilt acceptable while starting up
#define ESC_MAX_PULSE  				2000	//Maximum pulse length accepted by the esc
#define ESC_MIN_PULSE				1000	//Minimum pulse length accepted by the esc
#define ESC_MIN_PULSE_ARMED			1100    //Minimum pulse while armed
#define MAG_DATA_READ_LENGTH		9		//Bytes to read from magnetometer
#define CALIB_COUNT					6000.00f
#define THROTTLE_HIGH			 	1050	//Highest acceptable Throttle at startup
#define THROTTLE_LOW				950		//Lowest acceptable Throttle at startup
#define YAW_LOW						1400	//Lowest acceptable yaw at startup (used for arming)
#define YAW_HIGH 					1600	//Highest acceptable Throttle at startup (used for disarming)
#define DEAD_BAND					3		//Deadband to allow for some stick measurment error and ease of flight
#define STICK_SENSITIVITY			0.333f  //us to degree conversion ratio, 1us stick movement * STICK_SENSITITY = deg of movement
#define ANGLE_SENSITIVITY			0.333f
#define MAX_GYRO_DISTURBANCE		100.0f
#define BMP390_POLL_RATE			50.0f
#define ICM20948_MAG_POLL_RATE		100.0f
#define TAU							2.0f
#define INITIAL_BIAS				0.0f
#define SU							USART6
#define SENS_COUNT 					3

/*--------------------
  FIXED DEFINITIONS
  --------------------*/
#define GPIO_RESET_BIT_SHIFT        16		//Bits to shift to reset a set pin
#define LOAD_HIGH_BYTE_BIT_SHIFT    8		//Bits to shift for loading the next byte
#define ADC_TO_VOLTAGE_CON_FACTOR   0.003153f//Conversion factor to convert raw ADC reading to voltage
#define TIMER_COUNT_TO_DT           0.000001f	//Conversion factor for raw to timer count to dt in milliseconds
#define AX							0
#define AY							1
#define AZ							2
#define GX							3
#define GY							4
#define GZ							5
#define TEMP						6
#define X							0
#define Y							1
#define Z							2
#define ROLL						0
#define PITCH						1
#define YAW							2
#define GRAVITY                     9.78f
#define BMP390_POLL_DT				((1.000f)/(BMP390_POLL_RATE))
#define ICM20948_MAG_POLL_DT		((1.000f)/(ICM20948_MAG_POLL_RATE))
#define ROLL_C 						0
#define PITCH_C 					1
#define THROTTLE_C 					2
#define YAW_C 						3
#define LP_C 						4
#define RP_C 						5
#define LSS_C 						6
#define LLS_C 						7
#define RLS_C 						8
#define RSS_C 						9
#define WQ							0
#define XQ							1
#define YQ							2
#define ZQ							3

//ICM20948 register addresses
#define ICM20948_WHO_AM_I       	0x00	//WHO am I register contains the I2C address of the ICM20948
#define ICM20948_I2C_ADDRESS        0xEA	//The value of who am i register expected for ICM20948
#define ICM20948_USER_CONTROL   	0x03	//User control register contains the I2C disable bit
#define ICM20948_PWR_MGMT_1      	0x06	//Power management register 1 contains sleep bit
#define ICM20948_PWR_MGMT_2      	0x07	//Power management register 2 nothing to change
#define ICM20948_ACC_DATA      		0x2D	//Accelerometer data starting address
#define ICM20948_GYRO_DATA      	0x33	//Gyroscope data starting address
#define ICM20948_TEMP_DATA      	0x39	//Temperature data starting address
#define ICM20948_PLL_CLOCK_ERROR 	0x28	//Contains the error value of the internal clock
#define ICM20948_GYRO_CONFIG        0x01	//Address to configure the gyro sensitivity and range
#define ICM20948_ACC_CONFIG         0x14	//Address to configure the accelerometer sensitivity and range
#define ICM20948_I2C_MST_CTRL       0x01
#define ICM20948_I2C_SLV0_ADDR      0x03
#define ICM20948_I2C_SLV0_REG       0x04
#define ICM20948_I2C_SLV0_CTRL      0x05
#define ICM20948_I2C_DATA_OUT       0x06
#define ICM20948_USER_BANK          0x7F	//Register to select the bank to read or write
#define ICM20948_EXT_SLV_DATA_0     0x3B
#define BARO_GATE_M      			2.0f    // reject baro samples this far from the estimate
#define BARO_MAX_REJECTS 			25      // ~0.5 s at 50 Hz, then accept it as a real change
#define BIAS_LIMIT       			0.5f

// Magnetometer definitions
#define ICM20948_MAG_ADDRESS        0x0C
#define ICM20948_MAG_WHO_I_AM_ID    0x09
#define ICM20948_MAG_DATA_READY     0x01
#define ICM20948_MAG_WHO_I_AM_REG   0x01
#define ICM20948_MAG_CTRL_REG_3     0x32
#define ICM20948_MAG_CTRL_REG_2     0x31
#define ICM20948_MAG_ST1_REG        0x10
#define ICM20948_MAG_DATA_START_REG 0x11

// Magnetometer bits to set
#define ICM20948_MAG_RESET          0x01
#define ICM20948_MAG_CON_4_100HZ    0x08

// ICM20948 definition of bits to be set
#define ICM20948_RESET_DEVICE       0x80    //reset all register of device to default values
#define ICM20948_I2C_SLAVE_DISABLE  0x10	//value to disable I2C
#define ICM20948_I2C_MASTER_ENABLE  0x20    //enable i2c master mode to communicate with magnetometer
#define ICM20948_I2C_READ_ENABLE    0x80
#define ICM20948_SET_PLL_CLOCK      0x01    //set clock source to PLL if ready
#define ICM20948_I2C_400Khz         0x07
#define ICM20948_WAKE				0x00	//value to reset sleep bit
#define ICM20948_BANK_0 			0x00	//user bank register value to access bank 0
#define ICM20948_BANK_1 			0x10	//user bank register value to access bank 1
#define ICM20948_BANK_2 			0x20	//user bank register value to access bank 2
#define ICM20948_BANK_3 			0x30	//user bank register value to access bank 3

//BMP390 Register adresses
#define BMP390_CHIP_ID_ADDRESS		0x00
#define BMP390_CHIP_ID				0x60
#define BMP390_STATUS_REG			0x03
#define BMP390_PWR_MNG_REG			0x1B
#define BMP390_OSR					0x1C
#define BMP390_IIR					0x1F
#define BMP390_ODR					0x1D
#define BMP390_TRIM_COEFF_REG_START 0x31
#define BMP390_TRIM_COEFF_LEN		21

//BMP390 definition of bits to be set
#define BMP390_PRESS_EN				0x01
#define BMP390_TEMP_EN				0x02
#define BMP390_NORMAL_MODE			0x30
#define BMP390_PRESS_OSR			0x03 //x8 oversampling
#define BMP390_TEMP_OSR				0x00 //x1 oversampling (no oversampling)
#define BMP390_IIR_COEFF			0x04 //IIR coeff 3
#define BMP390_ODR_SEL				0x02 //50Hz
#define BMP390_PRESS_READY			0x20
#define BMP390_TEMP_READY			0x40

// SPI read bit to be OR with any byte to be read
#define SPI_READ_BIT         		0x80	//7th bit needs to be set in register address to read form that register

#define IBUS_BUFFER_SIZE 64

#define ACC_CALL true
#define NOT_ACC_CALL false

#define OFF		0
#define ON		1
#define RED		1
#define GREEN   2
#define BLUE    4

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

#define YELLOW  (RED + GREEN)
#define MAGENTA (RED + BLUE)
#define CYAN    (GREEN + BLUE)
#define WHITE   (RED + GREEN + BLUE)

#define DEG_TO_RAD 0.0174532925f
#define RAD_TO_DEG 57.2957795f

#define TIM3_preset (((1000000) / (Loop_speed)) - (1))
#define TONE_LEN(t) (sizeof(t) / sizeof((t)[0]))

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */

/*--------------------
  TUNABLE VARIABLES
  --------------------*/

//PID tuning enable
bool Tune_roll_P = false, Tune_roll_I = false, Tune_roll_D = false, Tune_pitch_P = false, Tune_pitch_I = false, Tune_pitch_D = false, Tune_pitch_acc_offset = false, Tune_roll_acc_offset = false;

//Data collected boolean
bool Blackbox_Data = false;

// P, I, D tuning max and min (temporary only used while PID tuning)
const float P_roll_max = 3.0f,  P_roll_min = 0.8f;
const float I_roll_max = 0.4f,  I_roll_min = 0.1f;
const float D_roll_max = 30.0f, D_roll_min = 5.0f;

const float P_pitch_max = 1.5f,  P_pitch_min = 0.5f;
const float I_pitch_max = 0.4f,  I_pitch_min = 0.1f;
const float D_pitch_max = 12.0f, D_pitch_min = 3.0f;

// PID Gains
// Pitch
pid_ctrl_t Pitch_Rate_PID = {
	.kp = 1.2f, .ki = 0.015f, .kd = 10.0f,
	.d_alpha = 0.7f,
	.i_limit = 200.0f, .out_limit = 400.0f
};

pid_ctrl_t Pitch_Angle_PID = {
	.kp = 2.0f, .ki = 0.020f, .kd = 0.0f,
	.i_limit = 50.0f, .out_limit = 250.0f
};

//Roll
pid_ctrl_t Roll_Rate_PID = {
	.kp = 1.2f, .ki = 0.015f, .kd = 10.0f,
	.d_alpha = 0.7f,
	.i_limit = 200.0f, .out_limit = 400.0f
};

pid_ctrl_t Roll_Angle_PID = {
	.kp = 2.0f, .ki = 0.020f, .kd = 0.0f,
	.i_limit = 50.0f, .out_limit = 250.0f
};

// Yaw
pid_ctrl_t Yaw_Rate_PID = {
	.kp = 4.0f, .ki = 0.02f, .kd = 10.0f,
	.d_alpha = 0.7f,
	.i_limit = 200.0f, .out_limit = 400.0f
};
pid_ctrl_t Yaw_Angle_PID = {
	.kp = 0.0f, .ki = 0.0f, .kd = 0.0f,
	.d_alpha = 0.0f,
	.i_limit = 50.0f, .out_limit = 250.0f
};

//Altitude
pid_ctrl_t Altitude_PID = {
	.kp = 0.5f, .ki = 0.0f, .kd = 0.0f,
	.d_alpha = 0.0f,
	.i_limit = 0.0, .out_limit = 1.5f
};

pid_ctrl_t Velocity_PID = {
	.kp = 80.0f, .ki = 1.0f, .kd = 0.0f,
	.d_alpha = 0.0f,
	.i_limit = 80.0f, .out_limit = 150.0f
};

//notch filter
//Gyro biquad holders
biquad_t Gyro_notch_pitch;
biquad_t Gyro_notch_roll;
biquad_t Gyro_notch_yaw;

//notch pitch parameters
const float Gyro_pitch_notch_peak = 85.0f;
const float Gyro_pitch_notch_Q = 2.0f;

//notch roll parameters
const float Gyro_roll_notch_peak = 85.0f;
const float Gyro_roll_notch_Q = 2.0f;

//notch yaw parameters
const float Gyro_yaw_notch_peak = 85.0f;
const float Gyro_yaw_notch_Q = 2.0f;

//lowpass filter
//Gyro biquad holders
biquad_t Gyro_lowpass_pitch;
biquad_t Gyro_lowpass_roll;
biquad_t Gyro_lowpass_yaw;

//lowpass pitch parameters
const float Gyro_pitch_lowpass_cutoff = 90.0f;
const float Gyro_pitch_lowpass_Q = 0.7071f;

//lowpass pitch parameters
const float Gyro_roll_lowpass_cutoff = 90.0f;
const float Gyro_roll_lowpass_Q = 0.7071f;

//lowpass yaw parameters
const float Gyro_yaw_lowpass_cutoff = 90.0f;
const float Gyro_yaw_lowpass_Q = 0.7071f;

//notch filter
//Acc biquad holders
biquad_t Acc_notch_pitch;
biquad_t Acc_notch_roll;
biquad_t Acc_notch_yaw;

//notch pitch parameters
const float Acc_pitch_notch_peak = 85.0f;
const float Acc_pitch_notch_Q = 2.0f;

//notch roll parameters
const float Acc_roll_notch_peak = 85.0f;
const float Acc_roll_notch_Q = 2.0f;

//notch yaw parameters
const float Acc_yaw_notch_peak = 85.0f;
const float Acc_yaw_notch_Q = 2.0f;

//lowpass filter
//Acc biquad holders
biquad_t Acc_lowpass_pitch;
biquad_t Acc_lowpass_roll;
biquad_t Acc_lowpass_yaw;

//lowpass pitch parameters
const float Acc_pitch_lowpass_cutoff = 90.0f;
const float Acc_pitch_lowpass_Q = 0.7071f;

//lowpass pitch parameters
const float Acc_roll_lowpass_cutoff = 90.0f;
const float Acc_roll_lowpass_Q = 0.7071f;

//lowpass yaw parameters
const float Acc_yaw_lowpass_cutoff = 90.0f;
const float Acc_yaw_lowpass_Q = 0.7071f;

// Alpha and filter
const float D_gain_Alpha_roll = 0.7f, D_gain_Alpha_pitch = 0.7f;
const float Gyro_comp_Alpha = 0.7f;
const float Voltage_comp_Alpha = 0.8f;
const float kp_acc = 0.5f; // Mahony filter acc trust
const float kp_mag = 0.00001f;

// Gyro sensitivity and range
const float Gyro_unit = (1.0f/65.5f);

// Accelerometer offset angle in degrees
const float Acc_roll_offset_min = -2.00f, Acc_pitch_offset_min = 0.00f;
const float Acc_roll_offset_max = -6.00f, Acc_pitch_offset_max = 2.00f;
float Acc_roll_offset = -3.80f, Acc_pitch_offset = 0.89f;
const float Acc_offset[3] = {-38.1355f, -110.7465f, -4.2175f};
const float Acc_scale[3] = {(GRAVITY/4095.3115f), (GRAVITY/4097.5555f), (GRAVITY/4109.9435f)};
const float Acc_LSB_to_ms = (GRAVITY/4100.9368f); //0.00238245687

/*--------------------
  GENERAL VARIABLES
  --------------------*/
uint16_t loop_counter = 0;
uint8_t  toggle = 0;
uint8_t  Start = 0;
float dtt = 0;
uint8_t doonce = 0;
uint16_t counter;
static LogSamples blackbox[10000];
uint32_t head = 0;
volatile uint32_t last_rx_ms = 0;

/*--------------------
  VOLTAGE VARIABLES
  --------------------*/
const float voltage_max = 12.6f, voltage_min = 10.0f;
float       Com_Voltage = 0;

/*--------------------
  SPI VARIABLES
  --------------------*/
uint8_t Current_Bank;	//variable to store the current bank value

/*--------------------
  UART VARIABLES
  --------------------*/
// Uart 1
uint8_t ibus_buffer[IBUS_BUFFER_SIZE]; // Circular buffer for DMA reception

// Uart 2
volatile uint8_t tx_ready = 1;

// Uart 6
sens_t  sens[SENS_COUNT] = {

    { 0x01, 2, 400  },
    { 0x08, 2, 0   },
    { 0x03, 2, 0 },
};

static uint8_t rx[4], rxi;
static uint8_t tx_buf[8], tx_len, tx_idx, echo_left;
/*--------------------
  TIMER VARIABLES
  --------------------*/
// Timer 2
uint32_t Timer2 = 0, Timer2_prev = 0;
uint16_t loop_timer = 0;
uint16_t Time_delta = 0;

/*--------------------
  RECIEVER CHANNEL VARIABLES
  --------------------*/
volatile uint16_t Channel[14] = {0};

/*--------------------
  IMU VARIABLES
  --------------------*/
// Gyroscope
float GyroX_Cal = 0,   GyroY_Cal = 0,  GyroZ_Cal = 0;	//variable to store gyroscope calibration data

// Accelerometer
float Acc_Vertical_Cal = 0;
float a_up;


//Magnetometer
float mx = 0 , my = 0, mz = 0;

float alpha_yaw = 0.9f;

//Barometer
BMP390_Calib_t BMP390_Calib;
BMP390_NVM_t BMP390_NVM;
BMP390_Hold_t BMP390_Hold;
AltFilter_t AltFilter;
float avg_acc[3] = {0};

	//Mag calibration data
float magx_max = 508; //508 363 360 368 363
float magy_max = 509; //509 458 451 448 508
float magz_max = 509; //493 509 444 409 500

float magx_min = -256; //-255 -231 -256 -218 -253
float magy_min = -256; //-256 -253 -244 -177 -254
float magz_min = -256; //-252 -143 -256 -166 -255

/*--------------------
  Buzzer sounds
  --------------------*/
const uint16_t Startup_tone[10][2] = {{ON, 100}, {OFF, 100}, {ON, 100}, {OFF, 100}, {ON, 500}, {OFF, 200}, {ON, 100}, {OFF, 100}, {ON, 100}, {OFF, 1}};
//Barometer

// IMU calculations
float q[4] = {1.0f, 0.0f, 0.0f, 0.0f}; //initialize level quaternions

// PID calculation
float Pitch_Out = 0, Roll_Out = 0, Yaw_Out = 0;
float Pitch_P_Out = 0, Pitch_I_Out = 0, Pitch_D_Out = 0;
float Pitch_Offset = 0, Roll_Offset = 0, Yaw_Offset = 0;
float AL_Pitch = 0, AL_Roll = 0;

//Other variables
float spare_var[10];
float spare_vara[3];
volatile uint8_t reg_read[10] = {0};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */

void SPI_Write(uint16_t Module, uint8_t Bank, uint8_t Reg, uint8_t Data);	//SPI write function single byte
void SPI_Read(uint16_t Module, uint8_t Bank, uint8_t Reg, uint8_t size, uint8_t* Data);
void Find_ICM20948(void);	//function to find gyro using who am I
void Find_BMP390(void);
void ICM20948_Gyro_Acc_Setup(void);	//setup function for ICM20948 to set gyro and acc sensitivity and range
void ICM20948_Mag_Setup(void);
void BMP390_Setup(void);
void Find_ICM20948_Mag(void);
bool Read_Mag_Data(int16_t *mag_raw);
static inline void Calibrate_Mag_Data(float *mag);
static inline void Filter_Mag_Data(int16_t *mag_raw, float *mag);
bool BMP390_Read_Data(float *temp, float *press);
void BMP390_Load_Trim_Coef_From_Sensor(BMP390_NVM_t *n);
void BMP390_Load_Trim_Coef_into_Float(BMP390_NVM_t *n, BMP390_Calib_t *c);
static float BMP390_Compensate_Temperature(uint32_t uncomp_temp, BMP390_Calib_t *calib_data);
static float BMP390_Compensate_Pressure(uint32_t uncomp_press, BMP390_Calib_t *calib_data);
void ICM20948_Mag_Write(uint8_t Address, uint8_t Data);
void ICM20948_Mag_Read(uint8_t Address, uint8_t Bytes);
void IMU_calibration(void);	//function to calibrate the gyroscope with 2000 reads
float Get_dt_since_last_call();
void Receive_IMU_Data(int16_t *data);
static inline void Gyro_Calib_And_Convert_To_Deg(int16_t *imu, float *gyro);
static inline void Acc_Calib_And_Convert_To_ms2(int16_t *imu, float *acc);
static inline void Filter_Gyro_And_Get_Rate(float *gyro_rate, float *gyro);
static inline void Filter_Acc(float *acc);
static inline void Get_Acc_Angle(float *acc_angle, float *acc);
static inline void Normalize_Acc(float *norm_acc, float *acc);
static inline void Rotate_Quaternion_to_Drone_Frame(float *acc_angle);
static inline void Acc_Gyro_Mahony_filter(float *acc, float *gyro);
static inline void Mag_Gyro_Mahony_filter(float *mag, float *gyro);
static inline void Set_Quaternions(float *gyro, float time_delta);
static inline void Get_IMU_Angle(float *angle);
void Set_ESC_Pulse(uint8_t channel, uint16_t pulse_us);
uint8_t Capture_Position(float avg[3]);
static float World_Z_Accel(const float q[4], const float a[3]);
static inline float Read_voltage(void);
float update_pid(pid_ctrl_t *p, float setpoint, float measurment);
static inline float update_biquad(biquad_t *f, float in);
static inline void reset_biquad(biquad_t *f);
static inline void Set_LED_Colour(uint8_t colour);
static inline void Beep_Buzzer(uint8_t state, uint8_t period);
static inline void Beep_Tone(const uint16_t tone[][2], uint16_t size);
static float Pressure_To_Alt(float p, float p0);
void AltFilter_NewBaro(AltFilter_t *f, float pressure_pa);
void AltFilter_Init(AltFilter_t *f, float tau, float p0, float bias0);
void AltFilter_Update(AltFilter_t *f, float a_up, float dt);
void biquad_set_notch(biquad_t *f, float fs, float f0, float Q);
void biquad_set_lowpass(biquad_t *f, float fs, float fc, float Q);
void Check_IMU_Output(void);
void Check_Receiver_Output(void);
void Rotate_IMU_Frame(float *rx);
static uint8_t finish(uint8_t n);
static void handle_poll(const uint8_t *p);
void sens_irq(void);
void Receiver_to_quaternion(float *ch, float *qr);
void Multiply_quaternions(float *qa, float *qb, float *qx);
void Calculate_axial_error_in_degrees(float *qe, float *error);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//forwards the printf to uart
//int _write(int file, char *ptr, int len){
//
//    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
//    return len;
//}

void SPI_Write(uint16_t Module, uint8_t Bank, uint8_t Reg, uint8_t Data){

	if(Bank != Current_Bank && Module == ICM20948_CS_Pin){

		uint8_t Bank_reg = ICM20948_USER_BANK;
		Current_Bank = Bank;

		GPIOA->BSRR = Module << GPIO_RESET_BIT_SHIFT;
		HAL_SPI_Transmit(&hspi1, &Bank_reg, 1, HAL_MAX_DELAY);
		HAL_SPI_Transmit(&hspi1, &Current_Bank, 1, HAL_MAX_DELAY);
		GPIOA->BSRR = Module;
	}

	GPIOA->BSRR = Module << GPIO_RESET_BIT_SHIFT;
	HAL_SPI_Transmit(&hspi1, &Reg, 1, HAL_MAX_DELAY);
	HAL_SPI_Transmit(&hspi1, &Data, 1, HAL_MAX_DELAY);
	GPIOA->BSRR = Module;
}

void SPI_Read(uint16_t Module, uint8_t Bank, uint8_t Reg, uint8_t size, uint8_t* Data){

	Reg = (Reg|SPI_READ_BIT);

	if(Bank != Current_Bank && Module == ICM20948_CS_Pin){

		uint8_t Bank_reg = ICM20948_USER_BANK;
		Current_Bank = Bank;

		GPIOA->BSRR = Module << GPIO_RESET_BIT_SHIFT;
		HAL_SPI_Transmit(&hspi1, &Bank_reg, 1, HAL_MAX_DELAY);
		HAL_SPI_Transmit(&hspi1, &Current_Bank, 1, HAL_MAX_DELAY);
		GPIOA->BSRR = Module;
	}

	GPIOA->BSRR = Module << GPIO_RESET_BIT_SHIFT;
	HAL_SPI_Transmit(&hspi1, &Reg, 1, HAL_MAX_DELAY);
	if(Module == BMP390_CS_Pin){
	    uint8_t dummy;
	    HAL_SPI_Receive(&hspi1, &dummy, 1, HAL_MAX_DELAY);
	}
	HAL_SPI_Receive(&hspi1, Data, size, HAL_MAX_DELAY);
	GPIOA->BSRR = Module;
}

static inline float Read_voltage(void){

	 HAL_ADC_Start(&hadc1);
	 uint16_t reading = HAL_ADC_GetValue(&hadc1);
	 float voltage = (float)reading * ADC_TO_VOLTAGE_CON_FACTOR;
	 return voltage;
}

float update_pid(pid_ctrl_t *p, float setpoint, float measurment){

	float error = setpoint - measurment;

	float p_term = p->kp * error;

	p->integrator += p->ki * error;
	if(p->integrator >  p->i_limit) p->integrator =  p->i_limit;
	if(p->integrator < -p->i_limit) p->integrator = -p->i_limit;
	float i_term = p->integrator;

	float d_raw = -p->kd * (measurment - p->mesurment_prev);
	p->mesurment_prev = measurment;

	p->d_filtered = (p->d_filtered * p->d_alpha) + (d_raw * (1.0f - p->d_alpha));
	float d_term = p->d_filtered;

	float out = p_term + i_term + d_term;
	if(out >  p->out_limit) out =  p->out_limit;
	if(out < -p->out_limit) out = -p->out_limit;
	return out;
}

static inline float update_biquad(biquad_t *f, float in){

	float out = f->b0 * in + f->z1;
	f->z1 = f->b1 * in - f->a1 * out + f->z2;
	f->z2 = f->b2 * in - f->a2 * out;
	return out;
}

static inline void reset_biquad(biquad_t *f){
	f->z1 = 0.0f;
	f->z2 = 0.0f;
}

static inline void Set_LED_Colour(uint8_t colour){

	  uint8_t Red = !(1 & colour);
	  uint8_t Green = !(2 & colour);
	  uint8_t Blue = !(4 & colour);

	  HAL_GPIO_WritePin(RED_GPIO_Port, RED_Pin, Red);
	  HAL_GPIO_WritePin(GREEN_GPIO_Port, GREEN_Pin, Green);
	  HAL_GPIO_WritePin(BLUE_GPIO_Port, BLUE_Pin, Blue);
}

static inline void Beep_Buzzer(uint8_t state, uint8_t period){

	counter++;

	if(period != 0 && counter >= (Loop_speed/period)){

		counter = 0;
		HAL_GPIO_TogglePin(Buzzer_GPIO_Port, Buzzer_Pin);
	}
	else if(period == 0){

		HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, state);
	}

}

static inline void Beep_Tone(const uint16_t tone[][2], uint16_t size){

	  for(int i = 0; i < size; i++){
		  Beep_Buzzer(tone[i][0], 0);
		  HAL_Delay(tone[i][1]);
	  }

	  Beep_Buzzer(OFF, 0);
}

static float Pressure_To_Alt(float p, float p0){
    return 44330.0f * (1.0f - powf(p / p0, 0.1903f));
}

void AltFilter_Init(AltFilter_t *f, float tau, float p0, float bias0){
    f->k1 = 3.0f / tau;
    f->k2 = 3.0f / (tau * tau);
    f->k3 = 1.0f / (tau * tau * tau);
    f->p0 = p0;
    f->alt = 0.0f;  f->vel = 0.0f;  f->bias = bias0;
    f->baro_alt = 0.0f;
    f->rejects = 0;
}

void AltFilter_NewBaro(AltFilter_t *f, float pressure_pa){

	if(f->p0 <= 0.0f || pressure_pa <= 0.0f) return;

    float new_alt = Pressure_To_Alt(pressure_pa, f->p0);

    if(fabsf(new_alt - f->alt) > BARO_GATE_M){
        if(f->rejects < BARO_MAX_REJECTS){
            f->rejects++;          // probably a spike (prop wash), ignore it
            return;
        }
        f->alt = new_alt;          // persisted, so treat it as real and snap to it
    }
    f->rejects = 0;
    f->baro_alt = new_alt;
}

void AltFilter_Update(AltFilter_t *f, float a_up, float dt){

	if(f->p0 <= 0.0f) return;

    float err = f->baro_alt - f->alt;       // held between baro samples

    f->alt  += (f->vel + f->k1 * err) * dt;                 // uses the old vel
    f->vel  += (a_up - f->bias + f->k2 * err) * dt;         // bias subtracted here
    f->bias -= f->k3 * err * dt;

    if(f->bias >  BIAS_LIMIT) f->bias =  BIAS_LIMIT;
    if(f->bias < -BIAS_LIMIT) f->bias = -BIAS_LIMIT;
}

void biquad_set_notch(biquad_t *f, float fs, float f0, float Q){

	float w0 = 2.0f * (float)M_PI * f0 / fs;
	float cosw0 = cosf(w0);
	float sinw0 = sinf(w0);
	float alpha = sinw0 / (2.0f * Q);

	float a0 = 1.0f + alpha;
	f->b0 = 1.0f / a0;
	f->b1 = (-2.0f * cosw0) / a0;
	f->b2 = 1.0f / a0;
	f->a1 = (-2.0f * cosw0) / a0;
	f->a2 = (1.0f - alpha) / a0;
}

void biquad_set_lowpass(biquad_t *f, float fs, float fc, float Q){
	float w0 = 2.0f * (float)M_PI * fc / fs;
	float cosw0 = cosf(w0);
	float sinw0 = sinf(w0);
	float alpha = sinw0 / (2.0f * Q);

	float a0 = 1.0f + alpha;
	f->b0 = ((1.0f - cosw0) / 2.0f) / a0;
	f->b1 = (1.0f - cosw0) / a0;
	f->b2 = ((1.0f - cosw0) / 2.0f) / a0;
	f->a1 = (-2.0f * cosw0) / a0;
	f->a2 = (1.0f - alpha) / a0;
}

void Set_ESC_Pulse(uint8_t channel, uint16_t pulse_us){
    // Clamp pulse width to safe range
    if (pulse_us < ESC_MIN_PULSE) pulse_us = ESC_MIN_PULSE;
    if (pulse_us > ESC_MAX_PULSE) pulse_us = ESC_MAX_PULSE;

    // Set the compare register for the specified channel
    switch (channel)
    {
        case 1:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pulse_us);
            break;
        case 2:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pulse_us);
            break;
        case 3:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse_us);
            break;
        case 4:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pulse_us);
            break;
        default:
            // Invalid channel
            break;
    }
}

void Find_ICM20948(void){

	uint8_t rx_value = 0;
	SPI_Read(ICM20948_CS_Pin, ICM20948_BANK_0, ICM20948_WHO_AM_I, 1, &rx_value);

	if(rx_value != ICM20948_I2C_ADDRESS){

		while(1){

			Set_LED_Colour(MAGENTA);
			HAL_Delay(500);
			Set_LED_Colour(OFF);
			HAL_Delay(500);
		}
	}

	HAL_Delay(10);
}

void Find_BMP390(void){

	uint8_t rx_value = 0;
	uint8_t dummy_byte = 0;
	SPI_Read(BMP390_CS_Pin, 0, BMP390_CHIP_ID_ADDRESS, 1, &dummy_byte);
	HAL_Delay(10);
	SPI_Read(BMP390_CS_Pin, 0, BMP390_CHIP_ID_ADDRESS, 1, &rx_value);

	if(rx_value != BMP390_CHIP_ID){

		while(1){

			Set_LED_Colour(RED);
			HAL_Delay(500);
			Set_LED_Colour(OFF);
			HAL_Delay(500);
		}
	}

	HAL_Delay(10);
}

void ICM20948_Gyro_Acc_Setup(void){

	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_0, ICM20948_PWR_MGMT_1, ICM20948_RESET_DEVICE);
	HAL_Delay(10);
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_0, ICM20948_PWR_MGMT_1, (ICM20948_WAKE|ICM20948_SET_PLL_CLOCK));
	HAL_Delay(50);
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_0, ICM20948_USER_CONTROL, (ICM20948_I2C_SLAVE_DISABLE|ICM20948_I2C_MASTER_ENABLE));
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_2, ICM20948_GYRO_CONFIG, ICM20948_GYRO_500ds);
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_2, ICM20948_ACC_CONFIG, ICM20948_ACC_8g);

	HAL_Delay(50);
}

void BMP390_Setup(void){

	SPI_Write(BMP390_CS_Pin, 0, BMP390_OSR, (BMP390_PRESS_OSR|BMP390_TEMP_OSR));
	HAL_Delay(10);
	SPI_Write(BMP390_CS_Pin, 0, BMP390_IIR, BMP390_IIR_COEFF);
	HAL_Delay(10);
	SPI_Write(BMP390_CS_Pin, 0, BMP390_ODR, BMP390_ODR_SEL);
	HAL_Delay(10);
	SPI_Write(BMP390_CS_Pin, 0, BMP390_PWR_MNG_REG, (BMP390_NORMAL_MODE|BMP390_TEMP_EN|BMP390_PRESS_EN));
	HAL_Delay(10);
}

void ICM20948_Mag_Setup(void){
	//setup I2C at 400Khz
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_MST_CTRL, ICM20948_I2C_400Khz);
	HAL_Delay(10);
	ICM20948_Mag_Read(ICM20948_MAG_WHO_I_AM_REG, 1);
	HAL_Delay(10);
	ICM20948_Mag_Write(ICM20948_MAG_CTRL_REG_3, ICM20948_MAG_RESET);
	HAL_Delay(10);
	ICM20948_Mag_Write(ICM20948_MAG_CTRL_REG_2, ICM20948_MAG_CON_4_100HZ);
	HAL_Delay(10);

}

void ICM20948_Mag_Write(uint8_t Address, uint8_t Data){

	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_SLV0_ADDR, ICM20948_MAG_ADDRESS);
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_SLV0_REG , Address);
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_DATA_OUT , Data);
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_SLV0_CTRL, 0x80 | 1);               // enable, 1 byte
	HAL_Delay(10);                                                                               // let it execute
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_SLV0_CTRL, 0x00);
}

void ICM20948_Mag_Read(uint8_t Address, uint8_t Bytes){

	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_SLV0_ADDR, (ICM20948_MAG_ADDRESS|SPI_READ_BIT));
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_SLV0_REG , Address);
	SPI_Write(ICM20948_CS_Pin, ICM20948_BANK_3, ICM20948_I2C_SLV0_CTRL, (ICM20948_I2C_READ_ENABLE | Bytes));
}

bool BMP390_Read_Data(float *temp, float *press){

	uint8_t Data_Array[7] = {0};
	uint32_t Raw_Pressure, Raw_Temperature;

	SPI_Read(BMP390_CS_Pin, 0, BMP390_STATUS_REG, sizeof(Data_Array), Data_Array);

	if((Data_Array[0] & (BMP390_TEMP_READY|BMP390_PRESS_READY)) == (BMP390_TEMP_READY|BMP390_PRESS_READY)){

		Raw_Pressure = Data_Array[3] << 16 | Data_Array[2] << 8 | Data_Array[1];
		Raw_Temperature = Data_Array[6] << 16 | Data_Array[5] << 8 | Data_Array[4];

		*temp = BMP390_Compensate_Temperature(Raw_Temperature, &BMP390_Calib);
		*press = BMP390_Compensate_Pressure(Raw_Pressure, &BMP390_Calib);

		return true;
	}

	return false;
}

void BMP390_Load_Trim_Coef_From_Sensor(BMP390_NVM_t *n){

	uint8_t Data_Array[BMP390_TRIM_COEFF_LEN]; //21 bytes

	SPI_Read(BMP390_CS_Pin, 0, BMP390_TRIM_COEFF_REG_START/*0x31*/, sizeof(Data_Array), Data_Array);

	n->T1  = Data_Array[1] << 8 | Data_Array[0];
	n->T2  = Data_Array[3] << 8 | Data_Array[2];
	n->T3  = Data_Array[4];
	n->P1  = Data_Array[6] << 8 | Data_Array[5];
	n->P2  = Data_Array[8] << 8 | Data_Array[7];
	n->P3  = Data_Array[9];
	n->P4  = Data_Array[10];
	n->P5  = Data_Array[12] << 8 | Data_Array[11];
	n->P6  = Data_Array[14] << 8 | Data_Array[13];
	n->P7  = Data_Array[15];
	n->P8  = Data_Array[16];
	n->P9  = Data_Array[18] << 8 | Data_Array[17];
	n->P10 = Data_Array[19];
	n->P11 = Data_Array[20];
}

void BMP390_Load_Trim_Coef_into_Float(BMP390_NVM_t *n, BMP390_Calib_t *c){

	c->par_t1 = (float)n->T1 / 0x1p-8f;
	c->par_t2 = (float)n->T2 / 0x1p30f;
	c->par_t3 = (float)n->T3 / 0x1p48f;
	c->par_p1 = ((float)n->P1 - 0x1p14f) / 0x1p20f;
	c->par_p2 = ((float)n->P2 - 0x1p14f) / 0x1p29f;
	c->par_p3 = (float)n->P3 / 0x1p32f;
	c->par_p4 = (float)n->P4 / 0x1p37f;
	c->par_p5 = (float)n->P5 / 0x1p-3f;
	c->par_p6 = (float)n->P6 / 0x1p6f;
	c->par_p7 = (float)n->P7 / 0x1p8f;
	c->par_p8 = (float)n->P8 / 0x1p15f;
	c->par_p9 = (float)n->P9 / 0x1p48f;
	c->par_p10 = (float)n->P10 / 0x1p48f;
	c->par_p11 = (float)n->P11 / 0x1p65f;
}

static float BMP390_Compensate_Temperature(uint32_t uncomp_temp, BMP390_Calib_t *calib_data){

	float partial_data1;
	float partial_data2;

	partial_data1 = (float)(uncomp_temp - calib_data->par_t1);
	partial_data2 = (float)(partial_data1 * calib_data->par_t2);

	calib_data->t_lin = partial_data2 + (partial_data1 * partial_data1) * calib_data->par_t3;

	return calib_data->t_lin;
}

static float BMP390_Compensate_Pressure(uint32_t uncomp_press, BMP390_Calib_t *calib_data){

	float comp_press;

	float partial_data1;
	float partial_data2;
	float partial_data3;
	float partial_data4;
	float partial_out1;
	float partial_out2;

	partial_data1 = calib_data->par_p6 * calib_data->t_lin;
	partial_data2 = calib_data->par_p7 * (calib_data->t_lin * calib_data->t_lin);
	partial_data3 = calib_data->par_p8 * (calib_data->t_lin * calib_data->t_lin * calib_data->t_lin);
	partial_out1 = calib_data->par_p5 + partial_data1 + partial_data2 + partial_data3;
	partial_data1 = calib_data->par_p2 * calib_data->t_lin;
	partial_data2 = calib_data->par_p3 * (calib_data->t_lin * calib_data->t_lin);
	partial_data3 = calib_data->par_p4 * (calib_data->t_lin * calib_data->t_lin * calib_data->t_lin);
	partial_out2 = (float)uncomp_press * (calib_data->par_p1 + partial_data1 + partial_data2 + partial_data3);
	partial_data1 = (float)uncomp_press * (float)uncomp_press;
	partial_data2 = calib_data->par_p9 + calib_data->par_p10 * calib_data->t_lin;
	partial_data3 = partial_data1 * partial_data2;
	partial_data4 = partial_data3 + ((float)uncomp_press * (float)uncomp_press * (float)uncomp_press) * calib_data->par_p11;
	comp_press = partial_out1 + partial_out2 + partial_data4;

	return comp_press;
}

void Find_ICM20948_Mag(void){

	uint8_t rx_byte = 0;

	ICM20948_Mag_Read(ICM20948_MAG_WHO_I_AM_REG, 1);   // programs ADDR, REG, CTRL
	HAL_Delay(10);
	SPI_Read(ICM20948_CS_Pin, ICM20948_BANK_0, ICM20948_EXT_SLV_DATA_0, 1, &rx_byte);

	if(rx_byte != ICM20948_MAG_WHO_I_AM_ID){

		while(1){
			Set_LED_Colour(YELLOW);
			HAL_Delay(100);
			Set_LED_Colour(OFF);
			HAL_Delay(100);
		}
	}

	ICM20948_Mag_Read(ICM20948_MAG_ST1_REG, MAG_DATA_READ_LENGTH);
	HAL_Delay(100);
}

bool Read_Mag_Data(int16_t *mag_raw){

	uint8_t Mag_data[MAG_DATA_READ_LENGTH];

	SPI_Read(ICM20948_CS_Pin, ICM20948_BANK_0, ICM20948_EXT_SLV_DATA_0, sizeof(Mag_data), Mag_data);

	if(Mag_data[0] & 0x01){

		mag_raw[X] = Mag_data[2] << LOAD_HIGH_BYTE_BIT_SHIFT | Mag_data[1];
		mag_raw[Y] = Mag_data[4] << LOAD_HIGH_BYTE_BIT_SHIFT | Mag_data[3];
		mag_raw[Z] = Mag_data[6] << LOAD_HIGH_BYTE_BIT_SHIFT | Mag_data[5];

		return true;
	}

	return false;
}

static inline void Filter_Mag_Data(int16_t *mag_raw, float *mag){

		mag[X] = mag[X]*alpha_yaw + (float)mag_raw[X]*(1 - alpha_yaw);
		mag[Y] = mag[Y]*alpha_yaw + (float)mag_raw[Y]*(1 - alpha_yaw);
		mag[Z] = mag[Z]*alpha_yaw + (float)mag_raw[Z]*(1 - alpha_yaw);
}

static inline void Calibrate_Mag_Data(float *mag){

		mag[X] -= ((magx_max + magx_min) / 2);
		mag[Y] -= ((magy_max + magy_min) / 2);
		mag[Z] -= ((magz_max + magz_min) / 2);
}

void IMU_calibration(void){

	bool Returner = false;

	do{
		Returner = false;
		uint16_t Colour_Counter = 0;
		int16_t IMU[6] = {0};
		int16_t Mag_raw[3] = {0};
		float G[3] = {0};
		float Acc[3] = {0}, Norm_Acc[3] = {0}, A[3] = {0};
		float Mag[3] = {0};
		float Acc_angle[2] = {0};
		float Gmax[3] = {-32768, -32768, -32768};
		float Gmin[3] = { 32767,  32767,  32767};

		GyroX_Cal = 0;
		GyroY_Cal = 0;
		GyroZ_Cal = 0;
		Acc_Vertical_Cal = 0;
		 //float dt = Get_dt_since_last_call();

		 Receive_IMU_Data(IMU);
		 Read_Mag_Data(Mag_raw);

		 //Gyro_Calib_And_Convert_To_Deg(IMU, Gyro);
		 Acc_Calib_And_Convert_To_ms2(IMU, Acc);
		 Filter_Mag_Data(Mag_raw, Mag);

		 Rotate_IMU_Frame(Acc);
		 Rotate_IMU_Frame(Mag);

		 //Filter_Gyro_And_Get_Rate(Rate, Gyro);
		 Filter_Acc(Acc);
		 Calibrate_Mag_Data(Mag);

		 //Rotate_IMU_Frame(Gyro);

		 for(int i = 0; i < 3; i++) A[i] = Acc[i];

		 Normalize_Acc(Norm_Acc, Acc);
		 Get_Acc_Angle(Acc_angle, Norm_Acc);

		 //Acc_Gyro_Mahony_filter(Norm_Acc, Gyro);
		 //Mag_Gyro_Mahony_filter(Mag, Gyro);
		 //Set_Quaternions(Gyro, dt);
		 //Get_IMU_Angle(Angle);

		 Rotate_Quaternion_to_Drone_Frame(Acc_angle);

		for(int i = 0; i < CALIB_COUNT; i++){

			 Receive_IMU_Data(IMU);
			 Acc_Calib_And_Convert_To_ms2(IMU, Acc);
			 Filter_Acc(Acc);
			 Rotate_IMU_Frame(Acc);
			 for(int i = 0; i < 3; i++) A[i] = Acc[i];

			 G[X] = IMU[GX];
			 G[Y] = IMU[GY];
			 G[Z] = IMU[GZ];

			 for(int i = 0; i < 3; i++){
				 if(G[i] > Gmax[i]) Gmax[i] = G[i];
				 if(G[i] < Gmin[i]) Gmin[i] = G[i];
			 }

			 GyroX_Cal += G[X];
			 GyroY_Cal += G[Y];
			 GyroZ_Cal += G[Z];

			 Acc_Vertical_Cal += World_Z_Accel(q, A);

			 if(i % 100 == 0){

				 Colour_Counter++;
				 if(Colour_Counter == 8) Colour_Counter = 1;
				 Set_LED_Colour(Colour_Counter);
			 }

			 HAL_Delay(2);
		 }

		 GyroX_Cal /= CALIB_COUNT;
		 GyroY_Cal /= CALIB_COUNT;
		 GyroZ_Cal /= CALIB_COUNT;

		 Acc_Vertical_Cal /= (float)CALIB_COUNT;

		 for(int i = 0; i < 3; i++){
			 if(((Gmax[i] - Gmin[i]) * Gyro_unit) > MAX_GYRO_DISTURBANCE){
				Beep_Buzzer(ON, 0);
				Set_LED_Colour(RED);
				HAL_Delay(2000);
				Beep_Buzzer(OFF, 0);
				Returner = true;
			 }
		 }

	}while(Returner);


	Set_LED_Colour(YELLOW);

}

float Get_dt_since_last_call(){

	Timer2 = TIM2->CNT;
	loop_timer = Timer2- Timer2_prev;
	Timer2_prev = Timer2;
	return((float)loop_timer*TIMER_COUNT_TO_DT);
}

void Receive_IMU_Data(int16_t *data){

	uint8_t Data_Array[12];		//array to store all the data from accelerometer (6 bytes) gyroscope (6 bytes)

	SPI_Read(ICM20948_CS_Pin, ICM20948_BANK_0, ICM20948_ACC_DATA, sizeof(Data_Array), Data_Array);

	data[AX] = -(Data_Array[0] << LOAD_HIGH_BYTE_BIT_SHIFT | Data_Array[1]);
	data[AY] = Data_Array[2] << LOAD_HIGH_BYTE_BIT_SHIFT | Data_Array[3];
	data[AZ] = Data_Array[4] << LOAD_HIGH_BYTE_BIT_SHIFT | Data_Array[5];

	data[GX] = Data_Array[6]  << LOAD_HIGH_BYTE_BIT_SHIFT | Data_Array[7];
	data[GY] = -(Data_Array[8]  << LOAD_HIGH_BYTE_BIT_SHIFT | Data_Array[9]);
	data[GZ] = -(Data_Array[10] << LOAD_HIGH_BYTE_BIT_SHIFT | Data_Array[11]);
}

static inline void Gyro_Calib_And_Convert_To_Deg(int16_t *imu, float *gyro){

	gyro[X] = (float)imu[GX] - GyroX_Cal;
	gyro[Y] = (float)imu[GY] - GyroY_Cal;
	gyro[Z] = (float)imu[GZ] - GyroZ_Cal;

	gyro[X] = (gyro[X] * Gyro_unit) * DEG_TO_RAD;
	gyro[Y] = (gyro[Y] * Gyro_unit) * DEG_TO_RAD;
	gyro[Z] = (gyro[Z] * Gyro_unit) * DEG_TO_RAD;
}

static inline void Acc_Calib_And_Convert_To_ms2(int16_t *imu, float *acc){

	acc[X] = (float)imu[AX];
	acc[Y] = (float)imu[AY];
	acc[Z] = (float)imu[AZ];

	for(int i = 0; i < 3; i++) acc[i] = (acc[i] - Acc_offset[i]) * Acc_scale[i];
}

static inline void Filter_Gyro_And_Get_Rate(float *gyro_rate, float *gyro){

	float gx_notched = update_biquad(&Gyro_notch_roll, gyro[X]);
	float gy_notched = update_biquad(&Gyro_notch_pitch, gyro[Y]);
	float gz_notched = update_biquad(&Gyro_notch_yaw, gyro[Z]);

	gyro_rate[ROLL]  = update_biquad(&Gyro_lowpass_roll, gx_notched);
	gyro_rate[PITCH] = update_biquad(&Gyro_lowpass_pitch, gy_notched);
	gyro_rate[YAW]   = update_biquad(&Gyro_lowpass_yaw, gz_notched);
}

static inline void Filter_Acc(float *acc){

	acc[X] = update_biquad(&Acc_notch_roll, acc[X]);
	acc[Y] = update_biquad(&Acc_notch_pitch, acc[Y]);
	acc[Z] = update_biquad(&Acc_notch_yaw, acc[Z]);

	acc[X] = update_biquad(&Acc_lowpass_roll, acc[X]);
	acc[Y] = update_biquad(&Acc_lowpass_pitch, acc[Y]);
	acc[Z] = update_biquad(&Acc_lowpass_yaw, acc[Z]);
}

static inline void Normalize_Acc(float *norm_acc, float *acc){

	float norm = sqrtf(acc[X]*acc[X] + acc[Y]*acc[Y] + acc[Z]*acc[Z]);
	if (norm < 1e-6f) return;

	for(int i = 0; i < 3; i++){

		norm_acc[i] = acc[i];
		norm_acc[i] /= norm;
	}
}

static inline void Get_Acc_Angle(float *acc_angle, float *acc){

    acc_angle[ROLL]  =  atan2f(acc[Y], acc[Z]);
    acc_angle[PITCH] = -asinf(fmaxf(-1.0f, fminf(1.0f, acc[X])));
}

static inline void Rotate_Quaternion_to_Drone_Frame(float *acc_angle){

    float cr = cosf(acc_angle[ROLL]  * 0.5f);
    float sr = sinf(acc_angle[ROLL]  * 0.5f);
    float cp = cosf(acc_angle[PITCH] * 0.5f);
    float sp = sinf(acc_angle[PITCH] * 0.5f);

    q[WQ] =  cr*cp;   // w
    q[XQ] =  sr*cp;   // x
    q[YQ] =  cr*sp;   // y
    q[ZQ] = -sr*sp;   // z

}

static inline void Acc_Gyro_Mahony_filter(float *acc, float *gyro){

    float vx = 2*(q[XQ]*q[ZQ] - q[WQ]*q[YQ]);
    float vy = 2*(q[WQ]*q[XQ] + q[YQ]*q[3]);
    float vz =    q[WQ]*q[WQ] - q[XQ]*q[XQ] - q[YQ]*q[YQ] + q[ZQ]*q[ZQ];

    float ex = ((acc[Y]*vz) - (acc[Z]*vy));
    float ey = ((acc[Z]*vx) - (acc[X]*vz));
    float ez = ((acc[X]*vy) - (acc[Y]*vx));

    gyro[X] += kp_acc*ex;
    gyro[Y] += kp_acc*ey;
    gyro[Z] += kp_acc*ez;
}

static inline void Mag_Gyro_Mahony_filter(float *mag, float *gyro){

    float hx = 2.0f * mag[X] * (0.5f - q[YQ]*q[YQ] - q[3]*q[3])
             + 2.0f * mag[Y] * (q[XQ]*q[YQ] - q[WQ]*q[3])
             + 2.0f * mag[Z] * (q[XQ]*q[3] + q[WQ]*q[YQ]);

    float hy = 2.0f * mag[X] * (q[XQ]*q[YQ] + q[WQ]*q[3])
             + 2.0f * mag[Y] * (0.5f - q[XQ]*q[XQ] - q[3]*q[3])
             + 2.0f * mag[Z] * (q[2]*q[3] - q[WQ]*q[XQ]);

    float bx = sqrtf(hx*hx + hy*hy);

    float bz = 2.0f * mag[X] * (       q[XQ]*q[ZQ] - q[WQ]*q[YQ])
             + 2.0f * mag[Y] * (       q[YQ]*q[ZQ] + q[WQ]*q[XQ])
             + 2.0f * mag[Z] * (0.5f - q[XQ]*q[XQ] - q[YQ]*q[YQ]);

    float wx = 2.0f * bx * (0.5f - q[YQ]*q[YQ] - q[ZQ]*q[ZQ])
             + 2.0f * bz * (       q[XQ]*q[ZQ] - q[WQ]*q[YQ]);

    float wy = 2.0f * bx * (q[XQ]*q[YQ] - q[WQ]*q[ZQ])
             + 2.0f * bz * (q[WQ]*q[XQ] + q[YQ]*q[ZQ]);

    float wz = 2.0f * bx * (       q[WQ]*q[YQ] + q[XQ]*q[ZQ])
             + 2.0f * bz * (0.5f - q[XQ]*q[XQ] - q[YQ]*q[YQ]);

    float emx = (mag[Y]*wz - mag[Z]*wy);
    float emy = (mag[Z]*wx - mag[X]*wz);
    float emz = (mag[X]*wy - mag[Y]*wx);

    gyro[X] += kp_mag*emx;
    gyro[Y] += kp_mag*emy;
    gyro[Z] += kp_mag*emz;
}

static inline void Set_Quaternions(float *gyro, float time_delta){

    float half_dt = 0.5f * time_delta;

    float qw = q[WQ];
    float qx = q[XQ];
    float qy = q[YQ];
    float qz = q[ZQ];

    q[WQ] += half_dt * (- qx*gyro[X] - qy*gyro[Y] - qz*gyro[Z]);
    q[XQ] += half_dt * (  qw*gyro[X] + qy*gyro[Z] - qz*gyro[Y]);
    q[YQ] += half_dt * (  qw*gyro[Y] + qz*gyro[X] - qx*gyro[Z]);
    q[ZQ] += half_dt * (  qw*gyro[Z] + qx*gyro[Y] - qy*gyro[X]);

    float norm2 = sqrtf(q[WQ]*q[WQ] + q[XQ]*q[XQ] + q[YQ]*q[YQ] + q[ZQ]*q[ZQ]);

    q[0] /= norm2;
    q[1] /= norm2;
    q[2] /= norm2;
    q[3] /= norm2;
}

static inline void Get_IMU_Angle(float *angle){

    angle[ROLL]  = (atan2f(2    * (q[WQ]*q[XQ] + q[YQ]*q[ZQ]), 1 - 2*(q[XQ]*q[XQ] + q[YQ]*q[YQ]))) * RAD_TO_DEG;
    angle[PITCH] = (asinf (2.0f * (q[WQ]*q[YQ] - q[ZQ]*q[XQ])))                                    * RAD_TO_DEG;
    angle[YAW]   = (atan2f(2    * (q[WQ]*q[ZQ] + q[XQ]*q[YQ]), 1 - 2*(q[YQ]*q[YQ] + q[ZQ]*q[ZQ]))) * RAD_TO_DEG;
}

// returns 1 on success
uint8_t Capture_Position(float avg[3]){
    float sum[3] = {0};
    int16_t raw_data[6] = {0};
    for(int i = 0; i < 1000; i++){
        Receive_IMU_Data(raw_data);// bias-corrected, deg/s
        //float g2 = raw_data[3]*raw_data[3] + raw_data[4]*raw_data[4] + raw_data[5]*raw_data[5];
        //if(g2 > 4.0f) return 0;           // moved (above ~2 deg/s), abort and redo
        sum[0] += raw_data[0]; sum[1] += raw_data[1]; sum[2] += raw_data[2];
        HAL_Delay(2);
    }
    for(int k = 0; k < 3; k++) avg[k] = sum[k] / 1000.0f;
    return 1;
}

void Rotate_IMU_Frame(float *r){

	static bool init = false;
	static float cr, sr, cp, sp;

	if(!init){

		cr = cosf(Acc_roll_offset  * DEG_TO_RAD);
		sr = sinf(Acc_roll_offset  * DEG_TO_RAD);
		cp = cosf(Acc_pitch_offset * DEG_TO_RAD);
		sp = sinf(Acc_pitch_offset * DEG_TO_RAD);

		init = true;
	}

	float rx2 =  cp*r[X] + sp*r[Z];
	float ry2 =  sr*sp*r[X] + cr*r[Y] - sr*cp*r[Z];
	float rz2 = -cr*sp*r[X] + sr*r[Y] + cr*cp*r[Z];

	r[X] = rx2;
	r[Y] = ry2;
	r[Z] = rz2;
}

static float World_Z_Accel(const float q[4], const float a[3]){

    float r20 = 2.0f        * (q[XQ]*q[ZQ] - q[WQ]*q[YQ]);
    float r21 = 2.0f        * (q[YQ]*q[ZQ] + q[WQ]*q[XQ]);
    float r22 = 1.0f - 2.0f * (q[XQ]*q[XQ] + q[YQ]*q[YQ]);
    return r20*a[0] + r21*a[1] + r22*a[2];
}

void Check_IMU_Output(void){

	float dt = 0;
	int16_t IMU[6] = {0};
	int16_t Mag_raw[3] = {0};
	float Gyro[3] = {0};
	float Acc[3] = {0}, Norm_Acc[3] = {0};
	float Mag[3] = {0};
	float Rate[3] = {0}, Acc_angle[2] = {0}, Angle[3] = {0};

	 dt = Get_dt_since_last_call();

	 Receive_IMU_Data(IMU);
	 Read_Mag_Data(Mag_raw);

	 Gyro_Calib_And_Convert_To_Deg(IMU, Gyro);
	 Acc_Calib_And_Convert_To_ms2(IMU, Acc);
	 Filter_Mag_Data(Mag_raw, Mag);

	 Rotate_IMU_Frame(Gyro);
	 Rotate_IMU_Frame(Acc);
	 Rotate_IMU_Frame(Mag);

	 Filter_Gyro_And_Get_Rate(Rate, Gyro);
	 Filter_Acc(Acc);
	 Calibrate_Mag_Data(Mag);

	 Normalize_Acc(Norm_Acc, Acc);
	 Get_Acc_Angle(Acc_angle, Norm_Acc);

	 Acc_Gyro_Mahony_filter(Norm_Acc, Gyro);
	 //Mag_Gyro_Mahony_filter(Mag, Gyro);
	 Set_Quaternions(Gyro, dt);
	 Get_IMU_Angle(Angle);

	while(Angle[PITCH] < -(MAX_STARTUP_TILT) || Angle[PITCH] > MAX_STARTUP_TILT || Angle[PITCH] == 0 || Angle[ROLL] < -(MAX_STARTUP_TILT) || Angle[ROLL] > MAX_STARTUP_TILT || Angle[ROLL] == 0 || Rate[YAW] < -1 || Rate[YAW] > 1 || Rate[YAW] == 0){

		Set_LED_Colour(MAGENTA);
		HAL_Delay(100);
		Set_LED_Colour(OFF);
		HAL_Delay(100);
	}

	Set_LED_Colour(YELLOW);
}

void Check_Receiver_Output(void){

	while(Channel[THROTTLE_C] < THROTTLE_LOW || Channel[THROTTLE_C] > THROTTLE_HIGH || Channel[YAW_C] < YAW_LOW){

		Set_LED_Colour(CYAN);
		HAL_Delay(100);
		Set_LED_Colour(OFF);
		HAL_Delay(100);
	}
	Set_LED_Colour(YELLOW);
}

TxPacket txPkt;

void prepare_packet(const float *data_packet){

	txPkt.header = 0xAA;

    for (int i = 0; i < 15; i++) {
        txPkt.data[i] = data_packet[i];
    }

    txPkt.crc = 0;
}

void send_packet(void){

    if (tx_ready) {
        tx_ready = 0;   // lock
        HAL_UART_Transmit_DMA(
            &huart2,
            (uint8_t*)&txPkt,
            sizeof(txPkt)
        );
    }
}

static uint8_t finish(uint8_t n){

    uint16_t sum = 0xFFFF;
    for (uint8_t i = 0; i < n; i++) sum -= tx_buf[i];
    tx_buf[n]     = sum & 0xFF;
    tx_buf[n + 1] = sum >> 8;
    return n + 2;
}

static void handle_poll(const uint8_t *p){

    uint8_t cmd  = p[1] & 0xF0;
    uint8_t addr = p[1] & 0x0F;

    if (addr < 1 || addr > SENS_COUNT) return;

    const sens_t *s = &sens[addr - 1];
    uint8_t n;

    switch (cmd) {
    case 0x80:                                  // discover: echo packet
        memcpy(tx_buf, p, 4); n = 4; break;
    case 0x90:                                  // type query
        tx_buf[0] = 6; tx_buf[1] = p[1];
        tx_buf[2] = s->type; tx_buf[3] = s->len;
        n = finish(4); break;
    case 0xA0: {                                // measurement
        int32_t v = s->value;
        tx_buf[0] = 4 + s->len; tx_buf[1] = p[1];
        for (uint8_t i = 0; i < s->len; i++) tx_buf[2 + i] = (v >> (8 * i)) & 0xFF;
        n = finish(2 + s->len); break; }
    default: return;
    }
    tx_len = n; tx_idx = 0; echo_left = n;
    SU->CR1 |= USART_CR1_TXEIE;
}

void sens_irq(void){

    uint32_t sr = SU->SR;

    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        (void)SU->DR;                           // SR then DR read clears the flag
        rxi = 0;
        return;
    }
    if (sr & USART_SR_RXNE) {
        uint8_t b = SU->DR;
        if (echo_left) { echo_left--; return; } // discard our own echo
        if (rxi == 0 && b != 0x04) return;
        rx[rxi++] = b;
        if (rxi == 4) {
            rxi = 0;
            uint16_t sum = 0xFFFF - rx[0] - rx[1];
            if (sum == (uint16_t)(rx[2] | (rx[3] << 8))) handle_poll(rx);
        }
    }
    if ((sr & USART_SR_TXE) && (SU->CR1 & USART_CR1_TXEIE)) {
        SU->DR = tx_buf[tx_idx++];
        if (tx_idx == tx_len) SU->CR1 &= ~USART_CR1_TXEIE;
    }
}

void Receiver_to_quaternion(float *ch, float *qr){

	float cr = cosf(ch[ROLL]  * 0.5f);
	float cp = cosf(ch[PITCH] * 0.5f);
	float cy = cosf(ch[YAW]   * 0.5f);
	float sr = sinf(ch[ROLL]  * 0.5f);
	float sp = sinf(ch[PITCH] * 0.5f);
	float sy = sinf(ch[YAW]   * 0.5f);

	qr[WQ] = cr*cp*cy + sr*sp*sy;
	qr[XQ] = sr*cp*cy - cr*sp*sy;
	qr[YQ] = cr*sp*cy + sr*cp*sy;
	qr[ZQ] = cr*cp*sy - sr*sp*cy;
}

void Multiply_quaternions(float *qa, float *qb, float *qx){

	qx[WQ] = qa[WQ]*qb[WQ] - qa[XQ]*qb[XQ] - qa[YQ]*qb[YQ] - qa[ZQ]*qb[ZQ];
	qx[XQ] = qa[WQ]*qb[XQ] + qa[XQ]*qb[WQ] + qa[YQ]*qb[ZQ] - qa[ZQ]*qb[YQ];
	qx[YQ] = qa[WQ]*qb[YQ] - qa[XQ]*qb[ZQ] + qa[YQ]*qb[WQ] + qa[ZQ]*qb[XQ];
	qx[ZQ] = qa[WQ]*qb[ZQ] + qa[XQ]*qb[YQ] - qa[YQ]*qb[XQ] + qa[ZQ]*qb[WQ];
}

void Calculate_axial_error_in_degrees(float *qe, float *error){

	float v = sqrtf(qe[XQ]*qe[XQ] + qe[YQ]*qe[YQ] + qe[ZQ]*qe[ZQ]);
	float theta = 2 * atan2f(v, qe[WQ]);

	error[XQ] = (theta * (qe[XQ]/v)) * RAD_TO_DEG;
	error[YQ] = (theta * (qe[YQ]/v)) * RAD_TO_DEG;
	error[ZQ] = (theta * (qe[ZQ]/v)) * RAD_TO_DEG;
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
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_Base_Start(&htim3);
  HAL_TIM_Base_Start(&htim2);
  HAL_UART_Receive_DMA(&huart1, ibus_buffer, IBUS_BUFFER_SIZE);
  __HAL_UART_ENABLE_IT(&huart6, UART_IT_RXNE);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);  // ESC 1
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);  // ESC 2
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);  // ESC 3
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);  // ESC 4

  Set_ESC_Pulse(1, 1000);
  Set_ESC_Pulse(2, 1000);
  Set_ESC_Pulse(3, 1000);
  Set_ESC_Pulse(4, 1000);

  Set_LED_Colour(WHITE);
  HAL_Delay(500);
  Beep_Tone(Startup_tone, TONE_LEN(Startup_tone));

  HAL_Delay(100);
  biquad_set_notch(&Gyro_notch_pitch, (float)Loop_speed, Gyro_pitch_notch_peak, Gyro_pitch_notch_Q);
  biquad_set_notch(&Gyro_notch_roll, (float)Loop_speed, Gyro_roll_notch_peak, Gyro_roll_notch_Q);
  biquad_set_notch(&Gyro_notch_yaw, (float)Loop_speed, Gyro_yaw_notch_peak, Gyro_yaw_notch_Q);
  biquad_set_lowpass(&Gyro_lowpass_pitch, (float)Loop_speed, Gyro_pitch_lowpass_cutoff, Gyro_pitch_lowpass_Q);
  biquad_set_lowpass(&Gyro_lowpass_roll, (float)Loop_speed, Gyro_roll_lowpass_cutoff, Gyro_roll_lowpass_Q);
  biquad_set_lowpass(&Gyro_lowpass_yaw, (float)Loop_speed, Gyro_yaw_lowpass_cutoff, Gyro_yaw_lowpass_Q);
  biquad_set_notch(&Acc_notch_pitch, (float)Loop_speed, Acc_pitch_notch_peak, Acc_pitch_notch_Q);
  biquad_set_notch(&Acc_notch_roll, (float)Loop_speed, Acc_roll_notch_peak, Acc_roll_notch_Q);
  biquad_set_notch(&Acc_notch_yaw, (float)Loop_speed, Acc_yaw_notch_peak, Acc_yaw_notch_Q);
  biquad_set_lowpass(&Acc_lowpass_pitch, (float)Loop_speed, Acc_pitch_lowpass_cutoff, Acc_pitch_lowpass_Q);
  biquad_set_lowpass(&Acc_lowpass_roll, (float)Loop_speed, Acc_roll_lowpass_cutoff, Acc_roll_lowpass_Q);
  biquad_set_lowpass(&Acc_lowpass_yaw, (float)Loop_speed, Acc_yaw_lowpass_cutoff, Acc_yaw_lowpass_Q);
  HAL_Delay(10);
  Find_ICM20948();
  HAL_Delay(10);
  Find_BMP390();
  HAL_Delay(10);
  ICM20948_Gyro_Acc_Setup();
  HAL_Delay(10);
  ICM20948_Mag_Setup();
  HAL_Delay(10);
  BMP390_Setup();
  HAL_Delay(10);
  BMP390_Load_Trim_Coef_From_Sensor(&BMP390_NVM);
  HAL_Delay(10);
  BMP390_Load_Trim_Coef_into_Float(&BMP390_NVM, &BMP390_Calib);
  HAL_Delay(10);
  Find_ICM20948_Mag();
  HAL_Delay(10);
  IMU_calibration();
  HAL_Delay(10);
  Check_IMU_Output();
  HAL_Delay(10);
  Check_Receiver_Output();
  HAL_Delay(10);
  Read_voltage();
  HAL_Delay(10);
  Com_Voltage = Read_voltage();
  HAL_Delay(10);
  Beep_Buzzer(ON, 0);
  HAL_Delay(1000);
  Beep_Buzzer(OFF, 0);
  HAL_Delay(100);
  Get_dt_since_last_call();
  HAL_Delay(2);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1){

	  while (!(TIM3->SR & TIM_SR_UIF)) {}
	  TIM3->SR &= ~TIM_SR_UIF;

	  static float dt = 0;
	  int16_t IMU[6] = {0};
	  static int16_t Mag_raw[3] = {0};
	  static float Gyro[3] = {0};
	  float Acc[3] = {0}, Norm_Acc[3] = {0}, A[3] = {0};
	  static float Mag[3] = {0};
	  static float BMP_temp = {0}, BMP_press = {0};
	  static float Rate[3] = {0}, Acc_angle[2] = {0}, Angle[3] = {0};
	  static float mag_dt = 0;
	  static float bmp_dt = 0;
	  static float Receiver_quaternion[4] = {0};
	  static float Channel_angle_euler[3] = {0};
	  static float q_error[4] = {0};
	  static float Error[4] = {0};
//	  static float time_in_sec = 0;

	  dt = Get_dt_since_last_call();

	  Receive_IMU_Data(IMU);

	  mag_dt += dt;
	  if(mag_dt >= ICM20948_MAG_POLL_DT) if(Read_Mag_Data(Mag_raw)) mag_dt = 0;

	  bmp_dt += dt;
	  if(bmp_dt >= BMP390_POLL_DT) if(BMP390_Read_Data(&BMP_temp, &BMP_press)){
		  AltFilter_NewBaro(&AltFilter, BMP_press);
		  bmp_dt = 0;
	  }

	  Gyro_Calib_And_Convert_To_Deg(IMU, Gyro);
	  Acc_Calib_And_Convert_To_ms2(IMU, Acc);
	  Filter_Mag_Data(Mag_raw, Mag);

	  Rotate_IMU_Frame(Gyro);
	  Rotate_IMU_Frame(Acc);
	  Rotate_IMU_Frame(Mag);

	  Filter_Gyro_And_Get_Rate(Rate, Gyro);
	  Filter_Acc(Acc);
	  Calibrate_Mag_Data(Mag);

	  for(int i = 0; i < 3; i++) A[i] = Acc[i];

	  Normalize_Acc(Norm_Acc, Acc);
	  Get_Acc_Angle(Acc_angle, Norm_Acc);

	  //Acc_angle[ROLL] *= RAD_TO_DEG;
	  //Acc_angle[PITCH] *= RAD_TO_DEG;

	  Rate[ROLL] *= RAD_TO_DEG;
	  Rate[PITCH] *= RAD_TO_DEG;
	  Rate[YAW] *= RAD_TO_DEG;

	  Acc_Gyro_Mahony_filter(Norm_Acc, Gyro);
	  //Mag_Gyro_Mahony_filter(Mag, Gyro);

	  Set_Quaternions(Gyro, dt);
	  Get_IMU_Angle(Angle);

//	  time_in_sec += dt;
//
//	  if(time_in_sec >= 5 && time_in_sec <= 5.1){
//		  Channel[THROTTLE_C] = 1000;
//		  Channel[YAW_C] = 1000;
//	  }
//	  else if(time_in_sec >= 7 && time_in_sec <= 7.1){
//		  Channel[THROTTLE_C] = 1000;
//		  Channel[YAW_C] = 1500;
//	  }
//	  else{
//		  //Channel[THROTTLE_C] = 1000;
//		  Channel[PITCH_C] = 1500;
//		  Channel[ROLL_C] = 1500;
//		  //Channel[YAW_C]= 1500;
//	  }
//
//	  if(time_in_sec >= 20){
//		  Channel[THROTTLE_C] = 1300;
//		  Channel[LLS_C] = 2000;
//	  }

//	  if (magx_max < Magx){
//		  magx_max = Magx;
//	  }
//	  if (magy_max < Magy){
//		  magy_max = Magy;
//	  }
//	  if (magz_max < Magz){
//		  magz_max = Magz;
//	  }
//	  if (magx_min > Magx){
//		  magx_min = Magx;
//	  }
//	  if (magy_min > Magy){
//		  magy_min = Magy;
//	  }
//	  if (magz_min > Magz){
//		  magz_min = Magz;
//	  }

//	  uint8_t read = 0;
//
//	  if(!dtt && Channel[RLS] > 1100){
//
//		  dtt = 1;
//		  read = Capture_Position(avg_acc);
//	  }

	  if (Channel[RSS_C] < 1100 && Channel[RSS_C] > 900){

		  float data[15] = {spare_var[4], spare_var[3], q_error[YQ], q_error[ZQ], Rate[PITCH], Rate[YAW], AltFilter.alt, Channel[LSS_C], Channel[RLS_C], Channel[RSS_C], Acc[Z], Acc_Vertical_Cal, Yaw_Out};

		  if (tx_ready) {
		          prepare_packet(data);
		          send_packet();
		      }
	  }
	  else if (Channel[RSS_C] < 1600 && Channel[RSS_C] > 1400){
		  blackbox[head].Pitch_Gyro_data = (int16_t)(spare_var[0] * 100.0f);
		  blackbox[head].Pitch_out = (int16_t)(spare_var[2] * 100.0f);
		  blackbox[head].Pitch_prev = (int16_t)(Channel[THROTTLE_C]);
		  head++;

		  if (head >= (sizeof(blackbox)/sizeof(blackbox[0]) - 1)){
			  Blackbox_Data = true;
			  Set_LED_Colour(MAGENTA);
			  head = ((sizeof(blackbox)/sizeof(blackbox[0])) - 1);
		  }

	  }
	  else if (Channel[RSS_C] < 2100 && Channel[RSS_C] > 1900 && Start == 0 && head > 10){
		  bool blink = false;
		  Set_LED_Colour(WHITE);

		  for(int i = 0; i < head; i++){
			  float data[15] = {blackbox[i].Pitch_Gyro_data, blackbox[i].Pitch_Set_point, blackbox[i].Pitch_out, blackbox[i].Pitch_prev, 4286, 0, 0, 0, 0, 0, 0, 0, 0, 0};

			  if(i % 100 == 0) {
				  if(!blink){
					 Set_LED_Colour(CYAN);
					 blink = true;
				  }

				  else if(blink){
			  		  Set_LED_Colour(WHITE);
			  		  blink = false;
			  	  }
			  }

			  while(!tx_ready);

			  prepare_packet(data);
			  send_packet();

			  HAL_Delay(4);
		  }
		  head = 0;
		  Set_LED_Colour(OFF);
	  }

	  a_up = World_Z_Accel(q, A) - Acc_Vertical_Cal;
	  AltFilter_Update(&AltFilter, a_up, dt);

	  if (Start == 0 && Channel[YAW_C] < 1050 && Channel[THROTTLE_C] < THROTTLE_HIGH && Channel[THROTTLE_C] > THROTTLE_LOW){
		  Start = 1;
		  AltFilter_Init(&AltFilter, TAU, BMP_press, INITIAL_BIAS);
		  Set_LED_Colour(BLUE);
	  }

	  if (Start == 1 && Channel[YAW_C] < 1520 && Channel[YAW_C] > 1480 && Channel[THROTTLE_C] < THROTTLE_HIGH){
		  Start = 2;

		  Pitch_Rate_PID.mesurment_prev = 0;
		  Roll_Rate_PID.mesurment_prev = 0;
		  Yaw_Rate_PID.mesurment_prev = 0;

		  Pitch_Angle_PID.mesurment_prev = 0;
		  Roll_Angle_PID.mesurment_prev = 0;
		  Yaw_Angle_PID.mesurment_prev = 0;

		  Pitch_Rate_PID.integrator = 0;
		  Roll_Rate_PID.integrator = 0;
		  Yaw_Rate_PID.integrator = 0;

		  Pitch_Angle_PID.integrator = 0;
		  Roll_Angle_PID.integrator = 0;
		  Yaw_Angle_PID.integrator = 0;

		  Pitch_Rate_PID.d_filtered = 0;
		  Roll_Rate_PID.d_filtered = 0;
		  Yaw_Rate_PID.d_filtered = 0;

		  Pitch_Angle_PID.d_filtered = 0;
		  Roll_Angle_PID.d_filtered = 0;
		  Yaw_Angle_PID.d_filtered = 0;

		  reset_biquad(&Gyro_notch_pitch);
		  reset_biquad(&Gyro_notch_roll);
		  reset_biquad(&Gyro_notch_yaw);

		  reset_biquad(&Acc_notch_pitch);
		  reset_biquad(&Acc_notch_roll);
		  reset_biquad(&Acc_notch_yaw);

		  reset_biquad(&Gyro_lowpass_pitch);
		  reset_biquad(&Gyro_lowpass_roll);
		  reset_biquad(&Gyro_lowpass_yaw);

		  reset_biquad(&Acc_lowpass_pitch);
		  reset_biquad(&Acc_lowpass_roll);
		  reset_biquad(&Acc_lowpass_yaw);

		  Pitch_Out = 0;
		  Roll_Out = 0;
		  Yaw_Out = 0;

		  //Rotate_Quaternion_to_Drone_Frame(Acc_angle);
		  //Get_IMU_Angle(Angle);
		  Set_LED_Colour(GREEN);
	  }

	  if (Channel[YAW_C] > 1950 && Channel[THROTTLE_C] < 1050){
		  Start = 0;
		  Set_LED_Colour(YELLOW);
		  Beep_Buzzer(OFF, 0);
	  }

	  if(HAL_GetTick() - last_rx_ms > 2000) {
		  Start = 0;
		  Set_LED_Colour(YELLOW);
	  }

	  if(Tune_roll_P){
		  float pot_roll_P = (float)(Channel[LP_C] - 1000) / 1000.0f;
		  Roll_Rate_PID.kp = P_roll_min + pot_roll_P * (P_roll_max - P_roll_min);
	  }
	  if(Tune_roll_I){
		  float pot_roll_I = (float)(Channel[LP_C] - 1000) / 1000.0f;
		  Roll_Rate_PID.ki = I_roll_min + pot_roll_I * (I_roll_max - I_roll_min);
	  }
	  if(Tune_roll_D){
		  float pot_roll_D = (float)(Channel[LP_C] - 1000) / 1000.0f;
		  Roll_Rate_PID.kd = D_roll_min + pot_roll_D * (D_roll_max - D_roll_min);
	  }

	  if(Tune_pitch_P){
		  float pot_pitch_P = (float)(Channel[LP_C] - 1000) / 1000.0f;
		  Pitch_Rate_PID.kp = P_pitch_min + pot_pitch_P * (P_pitch_max - P_pitch_min);
	  }
	  if(Tune_pitch_I){
		  float pot_pitch_I = (float)(Channel[LP_C] - 1000) / 1000.0f;
		  Pitch_Rate_PID.ki = I_pitch_min + pot_pitch_I * (I_pitch_max - I_pitch_min);
	  }
	  if(Tune_pitch_D){
		  float pot_pitch_D = (float)(Channel[LP_C] - 1000) / 1000.0f;
		  Pitch_Rate_PID.kd = D_pitch_min + pot_pitch_D * (D_pitch_max - D_pitch_min);
	  }
	  if(Tune_pitch_acc_offset){
		  float pot_pitch_acc_offset = (float)(Channel[LP_C] - 1000) / 1000.0f;
		  Acc_pitch_offset = Acc_pitch_offset_min + pot_pitch_acc_offset * (Acc_pitch_offset_max - Acc_pitch_offset_min);
	  }
	  if(Tune_roll_acc_offset){
		  float pot_roll_acc_offset = (float)(Channel[RP_C] - 1000) / 1000.0f;
		  Acc_roll_offset = Acc_roll_offset_min + pot_roll_acc_offset * (Acc_roll_offset_max - Acc_roll_offset_min);
	  }

	  bool acro_mode;
	  bool altitude_hold;

	  if(Channel[LSS_C] <= 1500){
		  acro_mode = false;
	  }
	  else{
		  acro_mode = true;
	  }

	  if(Channel[LLS_C] <= 1500){
	      BMP390_Hold.Hold = false;
	      altitude_hold = BMP390_Hold.Hold;
	  }
	  else{
	      if(!BMP390_Hold.Hold && BMP_press > 0.0f){   // don't engage on an invalid reading
	          BMP390_Hold.Hold_throttle = Channel[THROTTLE_C];
	          BMP390_Hold.Hold_alt = Pressure_To_Alt(BMP_press, AltFilter.p0);   // was BMP_temp, which stored temperature
	          BMP390_Hold.Hold_vel = 0;
	          Altitude_PID.mesurment_prev = BMP_press; // no D-term spike on the first call
	          Altitude_PID.integrator = 0;
	          Altitude_PID.d_filtered = 0;
	          BMP390_Hold.Hold = true;
	      }
	      altitude_hold = BMP390_Hold.Hold;
	  }

	  Pitch_Offset = 0;
	  if(Channel[PITCH_C] > (1500 + DEAD_BAND))Pitch_Offset = (Channel[PITCH_C] - (1500 + DEAD_BAND))*STICK_SENSITIVITY;
	  else if(Channel[PITCH_C] < (1500 - DEAD_BAND))Pitch_Offset = (Channel[PITCH_C] - (1500 - DEAD_BAND))*STICK_SENSITIVITY;

	  Roll_Offset = 0;
	  if(Channel[ROLL_C] > (1500 + DEAD_BAND))Roll_Offset = (Channel[ROLL_C] - (1500 + DEAD_BAND))*STICK_SENSITIVITY;
	  else if(Channel[ROLL_C] < (1500 - DEAD_BAND))Roll_Offset = (Channel[ROLL_C] - (1500 - DEAD_BAND))*STICK_SENSITIVITY;

	  if(Channel[THROTTLE_C] < 1050) Yaw_Offset = 0;
	  else{
		  Yaw_Offset = 0;
		  if(Channel[YAW_C] > (1500 + DEAD_BAND))Yaw_Offset = (Channel[YAW_C] - (1500 + DEAD_BAND))*STICK_SENSITIVITY;
		  else if(Channel[YAW_C] < (1500 - DEAD_BAND))Yaw_Offset = (Channel[YAW_C] - (1500 - DEAD_BAND))*STICK_SENSITIVITY;
	  }

	  float Pitch_desired, Roll_desired;

	  Channel_angle_euler[ROLL]  = (Roll_Offset*ANGLE_SENSITIVITY)  * DEG_TO_RAD;
	  Channel_angle_euler[PITCH] = (Pitch_Offset*ANGLE_SENSITIVITY) * DEG_TO_RAD;
	  Channel_angle_euler[YAW]   = (Yaw_Offset*ANGLE_SENSITIVITY)   * DEG_TO_RAD;

	  Receiver_to_quaternion(Channel_angle_euler, Receiver_quaternion);

	  float q_inverse[4] = {0};

	  q_inverse[WQ] =  q[WQ];
	  q_inverse[XQ] = -q[XQ];
	  q_inverse[YQ] = -q[YQ];
	  q_inverse[ZQ] = -q[ZQ];

	  Multiply_quaternions(Receiver_quaternion, q_inverse, q_error);

	  if(q_error[WQ] < 0) for(int i = 0; i < 4; i++) q_error[i] = -q_error[i];

	  Calculate_axial_error_in_degrees(q_error, Error);

	  if(acro_mode){
		  Pitch_desired = Pitch_Offset;
		  Roll_desired = Roll_Offset;
	  }
	  else{
		  Pitch_desired = update_pid(&Pitch_Angle_PID, Error[YQ], 0);
		  Roll_desired = update_pid(&Roll_Angle_PID, Error[XQ], 0);
	  }

	  spare_var[3] = Pitch_desired;
	  spare_var[4] = Roll_desired;

	  uint16_t Throttle_Out = 0;
	  float Target_vel = 0;

	  if(altitude_hold){
		  Target_vel = update_pid(&Altitude_PID, BMP390_Hold.Hold_alt, AltFilter.alt);
		  spare_var[1] = Target_vel;
		  spare_var[2] = update_pid(&Velocity_PID, Target_vel, AltFilter.vel);
		  Throttle_Out = Channel[THROTTLE_C] + spare_var[2];
	  }
	  else{
		  Throttle_Out = Channel[THROTTLE_C];
	  }

	  spare_var[0] = Throttle_Out;

	  Pitch_Out = update_pid(&Pitch_Rate_PID, Pitch_desired, Rate[PITCH]);
	  Roll_Out = update_pid(&Roll_Rate_PID, Roll_desired, Rate[ROLL]);
	  Yaw_Out = update_pid(&Yaw_Rate_PID, Yaw_Offset, Rate[YAW]);

	  sens[0].value = (int32_t)(AltFilter.alt * 10.0f) + 400;
	  sens[1].value = (int32_t)(Angle[YAW]);
	  sens[2].value = (int32_t)(Com_Voltage * 100.0f);

	  if(Start == 2){

		  if(Throttle_Out > 1800) Throttle_Out = 1800;

		  float esc1 = Throttle_Out + Pitch_Out + Roll_Out + Yaw_Out; //front left CCW
		  float esc2 = Throttle_Out + Pitch_Out - Roll_Out - Yaw_Out; //front right CW
		  float esc3 = Throttle_Out - Pitch_Out - Roll_Out + Yaw_Out; //rear left CW
		  float esc4 = Throttle_Out - Pitch_Out + Roll_Out - Yaw_Out; //rear right CCW

		  Com_Voltage = Com_Voltage * Voltage_comp_Alpha + Read_voltage() * (1 - Voltage_comp_Alpha);
		  float correction_factor = voltage_max/Com_Voltage;

		  if (correction_factor > 1.26f) correction_factor = 1.26f;
		  else if (correction_factor < 1.0f) correction_factor = 1.0f;

		  if (Com_Voltage > voltage_min && !Blackbox_Data){
			  Set_LED_Colour(GREEN);
			  Beep_Buzzer(OFF, 0);
		  }
		  else if (Com_Voltage <= voltage_min && !Blackbox_Data){
			  Set_LED_Colour(RED);
			  Beep_Buzzer(ON, 10);
		  }

		  esc1 *= correction_factor;
		  esc2 *= correction_factor;
		  esc3 *= correction_factor;
		  esc4 *= correction_factor;

		  if(esc1 > ESC_MAX_PULSE) esc1 = ESC_MAX_PULSE;
		  if(esc2 > ESC_MAX_PULSE) esc2 = ESC_MAX_PULSE;
		  if(esc3 > ESC_MAX_PULSE) esc3 = ESC_MAX_PULSE;
		  if(esc4 > ESC_MAX_PULSE) esc4 = ESC_MAX_PULSE;

		  if(esc1 < ESC_MIN_PULSE_ARMED) esc1 = ESC_MIN_PULSE_ARMED;
		  if(esc2 < ESC_MIN_PULSE_ARMED) esc2 = ESC_MIN_PULSE_ARMED;
		  if(esc3 < ESC_MIN_PULSE_ARMED) esc3 = ESC_MIN_PULSE_ARMED;
		  if(esc4 < ESC_MIN_PULSE_ARMED) esc4 = ESC_MIN_PULSE_ARMED;

		  uint16_t ESC_1_Pulse = esc1;
		  uint16_t ESC_2_Pulse = esc2;
		  uint16_t ESC_3_Pulse = esc3;
		  uint16_t ESC_4_Pulse = esc4;

		  Set_ESC_Pulse(1, ESC_1_Pulse);
		  Set_ESC_Pulse(2, ESC_2_Pulse);
		  Set_ESC_Pulse(3, ESC_3_Pulse);
		  Set_ESC_Pulse(4, ESC_4_Pulse);

	  }
	  else{
		  Set_ESC_Pulse(1, ESC_MIN_PULSE);
		  Set_ESC_Pulse(2, ESC_MIN_PULSE);
		  Set_ESC_Pulse(3, ESC_MIN_PULSE);
		  Set_ESC_Pulse(4, ESC_MIN_PULSE);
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
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 400;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 99;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 99;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = TIM3_preset;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 460800;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, ICM20948_CS_Pin|BMP390_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, BLUE_Pin|GREEN_Pin|RED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : Buzzer_Pin */
  GPIO_InitStruct.Pin = Buzzer_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Buzzer_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ICM20948_CS_Pin BMP390_CS_Pin */
  GPIO_InitStruct.Pin = ICM20948_CS_Pin|BMP390_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BLUE_Pin GREEN_Pin RED_Pin */
  GPIO_InitStruct.Pin = BLUE_Pin|GREEN_Pin|RED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1){
		uint8_t index = 0;
		for (int i = 0; i < 32; i++){
			if (ibus_buffer[i] == 0x20 && ibus_buffer[(i+1) % 32] == 0x40){
				index = i;
			}
		}

		for(int i = 0; i < 10; i++){
			Channel[i] = ibus_buffer[(index + (i * 2) + 3) % 32] << 8 | ibus_buffer[(index + (i * 2) + 2)  % 32];
		}

		last_rx_ms = HAL_GetTick();
	}
}

// DMA Transfer Complete Callback
// Called when DMA has filled the entire buffer
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1){
		uint8_t index = 0;
		for (int i = 32; i < 64; i++){
			if (ibus_buffer[i] == 0x20 && ibus_buffer[((i+1) % 32) + 32] == 0x40){
				index = i - 32;
			}
		}

		for(int i = 0; i < 10; i++){
			Channel[i] = ibus_buffer[((index + (i * 2) + 3)  % 32) + 32] << 8 | ibus_buffer[((index + (i * 2) + 2)  % 32) + 32];
		}

		last_rx_ms = HAL_GetTick();
	}
}

// DMA Error Callback
// Called if DMA encounters an error during transfer
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART1)  // Check if error is from UART1
    {
       // printf("UART1 DMA Error\r\n");
        HAL_UART_Receive_DMA(&huart1, ibus_buffer, IBUS_BUFFER_SIZE);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        tx_ready = 1;   // unlock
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
