/*************************************************************************
* Project           	       : shakti devt board
* Name of the file	       : mpu6050.c
* Brief Description of file   : Contains the driver routines to configure and read mpu6050.
* Name of Author              : Kotteeswaran
* Email ID                    : kottee.1@gmail.com

Copyright (C) 2020  IIT Madras. All rights reserved.

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <https://www.gnu.org/licenses/>.
***************************************************************************/
/**
@file   mpu6050.c
@brief  Contains the driver routines to write and read all locations of mpu6050.
@detail I2C based routines to write and read all locations of mpu6050.
*/

#include <stdint.h>//Includes the definitions of standard input/output functions//
#include "i2c.h"
#include "log.h"
#include "uart.h"
#include <stdbool.h>

#include <stddef.h>
#include "clint_driver.h"
#include <math.h>
#include <stdlib.h>

#include "traps.h"
#include "platform.h"
#include "plic_driver.h"
#include "log.h"
#include "defines.h"
#include "gpiov2.h"
#include "pinmux.h"
#include "uart.h"
#include "gpt.h"

#include <stddef.h>
#include "clint_driver.h"

// for esc 
#define GPIO_OUTPUTS GPIO7
#define INTERRUPT_1 (GPIO4 | GPIO7 | GPIO8 | GPIO14)
double sec;

#define YAW_DEADBAND 10  
#define DELAY1 10
#define DELAY2 50


#define DELAY_VALUE 900
#if 1
#define PRESCALER_COUNT 24
#define SCLK_COUNT 9
#else
#define PRESCALER_COUNT 8
#define SCLK_COUNT 6
#endif
#define I2C i2c_instance[0]
#define RD_DATA_CNT 14

#define MPU6050_SLAVE_ADDRESS 0xD0
#define MPU_6050_OUTPUT_BEGIN 0x3B
#define MPU6050_DLPF_CFG 0x20
#define MPU6050_SMPL_DIV 0x19
#define MPU6050_ADDRESS   0x68
#define DEV_IDENTITY  0X68
#define DEV_IDENTITY_DATA_REG 0X75
#define MPU6050_REG_PWR_MGMT 0X6B
#define MPU6050_RESET         0x80
#define MPU6050_ACC_SENS_2G         0x00
#define MPU6050_ACC_SENS_4G         0x08
#define MPU6050_ACC_SENS_8G         0x10
#define MPU6050_REG_GYRO_CONFIG      0x1B // Gyroscope Configuration
#define MPU6050_REG_ACCEL_CONFIG     0x1C // Accelerometer Configuration
#define MPU6050_GYRO_SENS_500D       0x08


//new defines
#define CONFIG 0x1A
#define PI 3.141592654

char readbuf[RD_DATA_CNT];
int AccX,AccY,AccZ;
int accAngleX, accAngleY, GyroAngleX, GyroAngleY, GyroAngleZ;
// int roll, pitch, yaw;
int AccErrorX, AccErrorY, GyroErrorX, GyroErrorY, GyroErrorZ;
int AccErrorX,AccErrory;
int GyroX, GyroY, GyroZ;
int c = 0;
//int i=0;
//global variables to store the raw data read from the sensor

int16_t acc_x,acc_y,acc_z;
int16_t gyro_roll, gyro_pitch, gyro_yaw;
int16_t manual_acc_pitch_cal = 0;
int16_t manual_acc_roll_cal = 0;
int16_t manual_gyro_roll_cal = 0;
int16_t manual_gyro_pitch_cal = 0;
int16_t manual_gyro_yaw_cal = 0;

int32_t cal_gyro_roll = 0;
int32_t cal_gyro_pitch = 0;
int32_t cal_gyro_yaw = 0;
int16_t cal_int;
bool manual_calibration = true;

float roll_level_adjust, pitch_level_adjust;
float I_roll, roll_setpoint, gyro_roll_in, pid_roll, prev_roll_error;
float I_pitch, pitch_setpoint, gyro_pitch_in, pid_pitch, prev_pitch_error; 
float I_yaw, yaw_setpoint, gyro_yaw_in, pid_yaw, prev_yaw_error;
float roll, pitch, yaw = 0;
float acc_pitch, acc_roll;
uint32_t acc_total;
uint8_t start=0;

float Kp_roll = 5;
float Ki_roll = 0;
float Kd_roll = 0;
int roll_max = 400;
int8_t temp;
float Kp_pitch = 5;
float Ki_pitch = 0;
float Kd_pitch = 0;
int pitch_max = 400;

float Kp_yaw = 5;
float Ki_yaw = 0;
float Kd_yaw = 0;
int yaw_max = 400;

int16_t manual_takeoff_channel_3 = 0;
int16_t idle_speed = 0;

uint8_t led;
uint8_t error, error_counter, error_led;

int32_t esc_1, esc_2, esc_3, esc_4;
int32_t throttle;
int16_t i;


// Channel 1 - Right horizontal - Roll
// Channel 2 - Right vertical - Pitch
// Channel 3 - Left verticcal - Throttle
// Channel 4 - Left horizontal - Yaw
int32_t channel_1_start, channel_1;
int32_t channel_2_start, channel_2;
int32_t channel_3_start, channel_3;
int32_t channel_4_start, channel_4;
int32_t channel_5_start, channel_5;
int32_t channel_6_start, channel_6;

uint32_t error_timer;

int16_t acc_x, acc_y, acc_z;
int16_t temperature;
int16_t cal_int;
// int16_t manual_acc_pitch_cal = 0;
// int16_t manual_acc_roll_cal = 0;
// int16_t manual_gyro_roll_cal = 0;
// int16_t manual_gyro_pitch_cal = 0;
// int16_t manual_gyro_yaw_cal = 0;

// int32_t cal_gyro_roll = 0;
// int32_t cal_gyro_pitch = 0;
// int32_t cal_gyro_yaw = 0;
// bool manual_calibration = false;

// float roll, pitch, yaw = 0;
int16_t gyro_roll, gyro_pitch, gyro_yaw;  // dont use float
float acc_pitch, acc_roll;

uint32_t loop_timer;
uint32_t last_rx_time = 0;
uint32_t acc_total;

float roll_level_adjust, pitch_level_adjust;
float I_roll, roll_setpoint, gyro_roll_in, pid_roll, prev_roll_error;
float I_pitch, pitch_setpoint, gyro_pitch_in, pid_pitch, prev_pitch_error; 
float I_yaw, yaw_setpoint, gyro_yaw_in, pid_yaw, prev_yaw_error;
uint8_t error =0;


//for esc
//gpt_instances
uint8_t module0 = 0;
uint8_t module1 = 1;
uint8_t module2 = 2;
uint8_t module3 = 3;

gpt_struct* instance0 = NULL;
gpt_struct* instance1 = NULL;
gpt_struct* instance2 = NULL;
gpt_struct* instance3 = NULL;

// gpio 
//GPIO4
volatile uint64_t gpio4_start = 0;
volatile uint32_t gpio4_period = 0;
volatile uint8_t gpio4_rise = 1;

// GPIO7
volatile uint64_t gpio7_start = 0;
volatile uint32_t gpio7_period = 0;
volatile uint8_t gpio7_rise = 1;


/* GPIO8 */
volatile uint64_t gpio8_start = 0;
volatile uint32_t gpio8_period = 0;
volatile uint8_t  gpio8_rise = 1;

// /* GPIO10 */
// volatile uint64_t gpio10_start = 0;
// volatile uint32_t gpio10_period = 0;
// volatile uint8_t  gpio10_rise = 1;

// /* GPIO12 */
// volatile uint64_t gpio15_start = 0;
// volatile uint32_t gpio15_period = 0;
// volatile uint8_t  gpio15_rise = 1;

/* GPIO14 */
volatile uint64_t gpio14_start = 0;
volatile uint32_t gpio14_period = 0;
volatile uint8_t  gpio14_rise = 1;


// get value of the channel
double ch1=0;
double ch2=0;
double ch3=0;
double ch4=0;
bool auto_level = true;




int read_mpu6050_register(i2c_struct * i2c_instance, unsigned int reg_offset, unsigned char *read_data, unsigned char length, unsigned long delay)
{
	unsigned char read_buf[4] = {'\0'};
	int i = 0, j = 0,  k = 0, status=0;
	unsigned char temp = 0;

//Writes the slave address for write
	i2c_send_slave_address(i2c_instance, MPU6050_SLAVE_ADDRESS, I2C_WRITE, 800);
//Writes the pointer to address that needs to be read
	i2c_write_data(i2c_instance, reg_offset, delay);
//Restarts the I2C transaction to start reading the temperature value.
	i2c_instance->control = I2C_REPSTART;
	delay_loop(DELAY1, DELAY2);
//Writes the slave address for read
	i2c_write_data(i2c_instance, MPU6050_SLAVE_ADDRESS | I2C_READ, delay);
/* Make a dummy read as per spec of the I2C controller */
	i2c_instance->control = I2C_NACK;
	i2c_read_data(i2c_instance, &temp, delay);
//	printf("\n Reading the data");

	i2c_read_data_nack(i2c_instance, &temp, delay);
	*read_data = temp;
//	delay_loop(DELAY1, DELAY2);
	i2c_instance->control = I2C_STOP;
	delay_loop(DELAY1, DELAY2);
	return 0;
}

/** @fn int read_mpu6050_registers(i2c_struct * i2c_instance, unsigned int reg_offset, unsigned int *readTemp, unsigned char length, unsigned long delay)
* @brief Reads the ADC value from PCF8591
* @details Reads 4 ADC values from PCF8591 over I2C interface
* @param i2c_struct*
* @param reg_offset
* @param *readTemp
* @param length
* @param delay
* @return read status (zero on success)
*/
int read_mpu6050_registers(i2c_struct * i2c_instance, unsigned int reg_offset, unsigned char *readTemp, unsigned char length, unsigned long delay)
{
//	unsigned char read_buf[4] = {'\0'};
	int i = 0, j = 0,  k = 0, status=0;
	unsigned char temp = 0;

//Writes the slave address for write
	i2c_send_slave_address(i2c_instance, MPU6050_SLAVE_ADDRESS, I2C_WRITE, delay);
//Writes the pointer to address that needs to be read
	i2c_write_data(i2c_instance, reg_offset, delay);
//	delay_loop(DELAY1, DELAY2);
//Stops the I2C transaction to start reading the temperature value.
	i2c_instance->control = I2C_REPSTART;
	delay_loop(DELAY1, DELAY2);

//Writes the slave address for read
	i2c_write_data(i2c_instance, MPU6050_SLAVE_ADDRESS + I2C_READ, delay);
//	i2c_send_slave_address(i2c_instance, MPU6050_SLAVE_ADDRESS, I2C_READ, delay);

/* Make a dummy read as per spec of the I2C controller */
	i2c_read_data(i2c_instance, &temp, delay);

//Reads the MSB Byte of temperature [D9 - D1]
	for(i = 0; i < length; i++)
	{
		if(i == (length) )
		{
			log_debug("\nSending nack");
			i2c_instance->control = I2C_NACK;
//			i2c_read_data_nack(i2c_instance, &temp, delay);
			i2c_read_data(i2c_instance, &temp, delay);
			break;
			}
		else
		{
			i2c_read_data(i2c_instance, &temp, delay);
		}
		log_debug("\n read data[%x]: %x", i, temp);
		*readTemp = temp;
		*readTemp++;
	}
	
	log_debug("\n Sending Stop condition");
	i2c_instance->control = I2C_STOP;
	return 0;
}




/** @fn int write_pcf8591_registers(i2c_struct * i2c_instance, unsigned int reg_offset, unsigned int *write_value, unsigned char length, unsigned long delay)
* @brief WRites into PCF8591 Register
* @details WRites the passed value into passed PCF8591 Register (address) over I2C interface.
* @param i2c_struct*
* @param reg_offset
* @param write_value
* @param length
* @param delay
* @return Write status (Zero on success)
*/
int write_mpu6050_register(i2c_struct * i2c_instance, unsigned int reg_offset, unsigned int *write_value, unsigned long delay)
{
	i2c_instance->control = I2C_IDLE;
	delay_loop(DELAY1, DELAY2);
	i2c_send_slave_address(i2c_instance, MPU6050_SLAVE_ADDRESS, I2C_WRITE, delay);
//	delay_loop(DELAY1, DELAY2);
	i2c_write_data(i2c_instance, reg_offset, delay);
//	delay_loop(DELAY1, DELAY2);
	log_debug("\n write value: %x", *write_value);
	i2c_write_data(i2c_instance,  ( *write_value & 0xff), delay);
	//Stops the I2C transaction to start reading the temperature value.
//	delay_loop(DELAY1, DELAY2);
	i2c_instance->control = I2C_STOP;
	delay_loop(DELAY1, DELAY2);

}



/** @fn int write_pcf8591_registers(i2c_struct * i2c_instance, unsigned int reg_offset, unsigned int *write_value, unsigned char length, unsigned long delay)
* @brief WRites into PCF8591 Register
* @details WRites the passed value into passed PCF8591 Register (address) over I2C interface.
* @param i2c_struct*
* @param reg_offset
* @param write_value
* @param length
* @param delay
* @return Write status (Zero on success)
*/
int write_mpu6050_registers(i2c_struct * i2c_instance, unsigned int reg_offset, unsigned int *write_value, unsigned char length, unsigned long delay)
{
	int i = 0, j = 0,  k = 0, status=0;
	unsigned int temp = 0;
	
	i2c_send_slave_address(i2c_instance, MPU6050_SLAVE_ADDRESS, I2C_WRITE, delay);
	i2c_write_data(i2c_instance, reg_offset, delay);
	delay_loop(DELAY1, DELAY2);
	
	if(1 == length)
	{
		i2c_write_data(i2c_instance,  ( *write_value	& 0xff), delay);
	}
	else
	{
		for(i = 0; i < length; i++)
		{
			i2c_write_data(i2c_instance, (*write_value++ & 0xff), delay);

		}
	}

//Stops the I2C transaction to start reading the temperature value.
	i2c_instance->control = I2C_STOP;
	delay_loop(DELAY1, DELAY2);
	return 0;
}

/*
soft float library need to be added, if hardfloat not there
//  */
// void measuring_value(unsigned long delay)
// {
// 	// read accelerometer data
// 	read_mpu6050_registers(I2C, MPU_6050_OUTPUT_BEGIN, readbuf, RD_DATA_CNT, delay);
// 	printf("\n Read Buf: { ");
// 	for(i = 0; i < RD_DATA_CNT; i++)
// 	{
// 		log_info(" %x, ", readbuf[i] );
// 		}
// 	log_info(" }\n" ); 
// 	AccX = (readbuf[0]<<8 |readbuf[1]) / 4096; //16-bit X-axis data
// 	AccY = (readbuf[2]<<8 |readbuf[3]) / 4096; //16-bit Y-axis data
// 	AccZ = (readbuf[4]<<8 |readbuf[5]) / 4096; //16-bit Z-axis data

// 	GyroX = (readbuf[8]<<8 |readbuf[9]) /65.5 ; //
// 	GyroY = (readbuf[10]<<8 |readbuf[11]) / 65.5; //
// 	GyroZ = (readbuf[12]<<8 |readbuf[13]) / 65.5;

// 	// // Correct the outputs with the calculated error values
// 	// GyroX = GyroX + GyroErrorX ; // GyroErrorX
// 	// GyroY = GyroY - GyroErrorY; // GyroErrorY
// 	// GyroZ = GyroZ + GyroErrorZ; // GyroErrorZ

// }


// void calculate_imu_error(unsigned long delay)
// {
// 	int c=0;
// 	int yaw;
// 	float accAngleX, accAngleY, GyroAngleX, GyroAngleY, GyroAngleZ;

// 	while(c<200)
// 	{
// 		//
// 		// measuring_value(delay);

// 		AccErrorX = AccErrorX + (atan(AccY / sqrt(pow(AccX, 2)) + pow(AccZ, 2)))* 180 / PI;
// 		AccErrorY = AccErrorY + (atan(AccY / sqrt(pow(AccX, 2)) + pow(AccZ, 2)))* 180 / PI;

// 		GyroErrorX = GyroErrorX + (GyroX / 65.5);
// 		GyroErrorY = GyroErrorY + (GyroY / 65.5);
// 		GyroErrorZ = GyroErrorZ + (GyroZ / 65.5);
// 		c++;
// 	}
// 	c=0;
// 	AccErrorX = AccErrorX / 200;
// 	AccErrorY = AccErrorY / 200;

// 	accAngleX = (atan(AccY / sqrt(pow(AccX, 2) + pow(AccZ, 2))) * 180 / PI) - AccErrorX; // AccErrorX
// 	accAngleY = (atan(-1 * AccX / sqrt(pow(AccY, 2) + pow(AccZ, 2))) * 180 / PI) - AccErrorY; // AccErrory
// 	// sum all reading
// 	GyroErrorX = GyroErrorX / 200;
// 	GyroErrorY = GyroErrorY / 200;
// 	GyroErrorZ = GyroErrorZ / 200;

// 	GyroX = GyroX - GyroErrorX ; // GyroErrorX
// 	GyroY = GyroY - GyroErrorY; // GyroErrorY
// 	GyroZ = GyroZ - GyroErrorZ; // GyroErrorZ
// }

unsigned char CheckForDeviceId(unsigned long delay)
{
	unsigned char readBuf = 0xFF;
	read_mpu6050_register(I2C, DEV_IDENTITY_DATA_REG, &readBuf, 1, delay);
	log_debug("\n Read Buf Value: %x", readBuf);
	return readBuf;
}


int mpu6050_check(){
    unsigned char i = 0;
	int timeout;
	unsigned long delay = 10;
	unsigned int write_buf[7] = {0x00};
	unsigned char length = 0;

	log_debug("\tI2C: MPU6050 - ACC test\n");


	i2c_init();

	if(config_i2c(I2C, PRESCALER_COUNT, SCLK_COUNT))
	{
			log_error("\tSomething Wrong In Initialization\n");
			return -1;
	}
	else
		log_info("\tIntilization Happened Fine\n");

	if(DEV_IDENTITY == CheckForDeviceId(delay))
	{
		log_info("Device ID Check Success");
	}
	else
	{
		log_error("Could not verify Device identity");
		return -1;
	}
		return 0;
}


int mpu6050_init(){
	unsigned char i = 0;
	int timeout;
	unsigned long delay = 10;
	unsigned int write_buf[7] = {0x00};
	unsigned char length = 0;

	log_debug("\tI2C: MPU6050 - ACC test\n");


	i2c_init();

	if(config_i2c(I2C, PRESCALER_COUNT, SCLK_COUNT))
	{
			log_error("\tSomething Wrong In Initialization\n");
			return -1;
	}
	else
		log_info("\tIntilization Happened Fine\n");

		if(DEV_IDENTITY == CheckForDeviceId(delay))
		{
			log_info("Device ID Check Success");
		}
		else
		{
			log_error("Could not verify Device identity");
		}
		write_buf[0] = 0x00;
		write_mpu6050_register(I2C, MPU6050_REG_PWR_MGMT, &write_buf[0],  delay);
		write_buf[0] = 0x03;
		write_mpu6050_register(I2C, CONFIG, &write_buf[0],  delay);
		write_buf[0] = 0x10;
		write_mpu6050_register(I2C, 0x1C, &write_buf[0], delay);
		write_buf[0] = MPU6050_GYRO_SENS_500D;
		write_mpu6050_register(I2C, MPU6050_REG_GYRO_CONFIG, &write_buf[0], delay);
		// write_buf[0] = 0x01;
		// write_mpu6050_register(I2C, 0x1B, &write_buf[0], delay);
		
		// write_buf[0] = 0x01;
		// write_mpu6050_register(I2C, 0x6B, &write_buf[0], delay);

}

void mpu6050_calibrate()
{
	// ---------------------------------------------------
	// Manual calibration enabled
	// ---------------------------------------------------
	if(manual_calibration)
	{
		printf("\nStarting Gyro Calibration.");
		printf("\nKeep the MPU6050 completely still...\n");

		cal_gyro_roll  = 0;
		cal_gyro_pitch = 0;
		cal_gyro_yaw   = 0;

		// Take 2000 samples
		for(cal_int = 0; cal_int < 2000; cal_int++)
		{
			read_gyro(0);

			cal_gyro_roll  += gyro_roll;
			cal_gyro_pitch += gyro_pitch;
			cal_gyro_yaw   += gyro_yaw;

		}

		// Average offsets
		cal_gyro_roll  /= 2000.0;
		cal_gyro_pitch /= 2000.0;
		cal_gyro_yaw   /= 2000.0;

		// Store calibration values
		manual_gyro_roll_cal  = cal_gyro_roll;
		manual_gyro_pitch_cal = cal_gyro_pitch;
		manual_gyro_yaw_cal   = cal_gyro_yaw;

		printf("\nGyro Calibration Completed");
		printf("\nRoll Offset  : %d", manual_gyro_roll_cal);
		printf("\nPitch Offset : %d", manual_gyro_pitch_cal);
		printf("\nYaw Offset   : %d\n", manual_gyro_yaw_cal);
	}
	else
	{
		// Use default calibration values
		manual_gyro_roll_cal  = 0;
		manual_gyro_pitch_cal = 0;
		manual_gyro_yaw_cal   = 0;

		printf("\nManual calibration disabled.");
		printf("\nUsing default gyro offsets.\n");
	}
}


void read_gyro(unsigned long delay){


	// read accelerometer data
	read_mpu6050_registers(I2C, MPU_6050_OUTPUT_BEGIN, readbuf, RD_DATA_CNT, delay);
	// printf("\n Read Buf: { ");
	// for(i = 0; i < RD_DATA_CNT; i++)
	// {
	// 	log_info(" %x, ", readbuf[i] );
	// 	}
	// log_info(" }\n" ); 
	acc_x = (int16_t)((readbuf[0] << 8) | readbuf[1]);
	acc_y = (int16_t)((readbuf[2] << 8) | readbuf[3]);
	acc_z = (int16_t)((readbuf[4] << 8) | readbuf[5]);
	gyro_roll  = (int16_t)((readbuf[8]  << 8) | readbuf[9]);
	gyro_pitch = (int16_t)((readbuf[10] << 8) | readbuf[11]);
	gyro_yaw   = (int16_t)((readbuf[12] << 8) | readbuf[13]);
	gyro_pitch *= -1;
	gyro_yaw *= -1;

	acc_x -= manual_acc_pitch_cal;
	acc_y -= manual_acc_roll_cal;
	gyro_roll -= manual_gyro_roll_cal;
	gyro_pitch -= manual_gyro_pitch_cal;
	gyro_yaw -= manual_gyro_yaw_cal;
	// printf("\n Acc X: %d", acc_x);
	// printf("\n Acc Y: %d", acc_y);
	// printf("\n Acc Z: %d", acc_z);
	// printf("\n Gyro Roll: %d", gyro_roll);
	// printf("\n Gyro Pitch: %d", gyro_pitch);
	// printf("\n Gyro Yaw: %d", gyro_yaw);
	waitfor(1000);
}


void calculate_pid(void) {
  // Roll PID
  error = gyro_roll_in - roll_setpoint;
  I_roll += Ki_roll * error;
  if(I_roll > roll_max) I_roll = roll_max;
  else if (I_roll < roll_max * -1) I_roll = roll_max * -1;

  pid_roll = Kp_roll * error + I_roll + Kd_roll * (error - prev_roll_error);
  if (pid_roll > roll_max) pid_roll = roll_max;
  else if (pid_roll < roll_max * -1) pid_roll = roll_max * -1;

  prev_roll_error = error;

  // Pitch PID
  error = gyro_pitch_in - pitch_setpoint;
  I_pitch += Ki_pitch * error;
  if (I_pitch > pitch_max) I_pitch = pitch_max;
  else if (I_pitch < pitch_max * -1) I_pitch = pitch_max * -1;

  pid_pitch = Kp_pitch * error + I_pitch + Kd_pitch * (error - prev_pitch_error);
  if (pid_pitch > pitch_max) pid_pitch = pitch_max;
  else if (pid_pitch < pitch_max * -1) pid_pitch = pitch_max * -1;

  prev_pitch_error = error;

  // Yaw PID
  error = gyro_yaw_in - yaw_setpoint;
  I_yaw += Ki_yaw * error;
  if (I_yaw > yaw_max) I_yaw = yaw_max;
  else if (I_yaw < yaw_max * -1) I_yaw = yaw_max * -1;

  pid_yaw = Kp_yaw * error + I_yaw + Kd_yaw * (error - prev_yaw_error);
  if (pid_yaw > yaw_max) pid_yaw = yaw_max;
  else if (pid_yaw < yaw_max * -1) pid_yaw = yaw_max * -1;

  prev_yaw_error = error; 
}



void print_angle(){
	// log_info("\n Roll: %f", roll);
	// log_info("\n Pitch: %f", pitch);
	// log_info("\n Yaw: %f", yaw);
}

//channel 1
unsigned gpio4_handler(unsigned int_id)
{
    uint64_t time = get_timer_value();

    if(gpio4_rise){
        gpio4_start = time;
        gpiov2_instance->intr_config |= (1 << 4);
        gpio4_rise = 0;
    }
    else{
        gpio4_period = (time - gpio4_start) & 0xFFFFFFFF;
        gpiov2_instance->intr_config &= ~(1 << 4);
        gpio4_rise = 1;

        if(gpio4_period > 1570) return 0;

        ch1 = ((double)gpio4_period * 1280.0) / 20;
    }

    return 0;
}

//channel 2
unsigned gpio7_handler(unsigned int_id)
{
    uint64_t time = get_timer_value();

    if(gpio7_rise){
        gpio7_start = time;
        gpiov2_instance->intr_config |= (1 << 7);
        gpio7_rise = 0;
    }
    else{
        gpio7_period = (time - gpio7_start) & 0xFFFFFFFF;
        gpiov2_instance->intr_config &= ~(1 << 7);
        gpio7_rise = 1;

        if(gpio7_period > 1570) return 0;

        ch2 = ((double)gpio7_period * 1280.0) / 20;
    }

    return 0;
}
//channel 3
unsigned gpio8_handler(unsigned int_id)
{
    uint64_t now = get_timer_value();

    if(gpio8_rise)
    {
        gpio8_start = now;

        /* next interrupt = falling edge */
        gpiov2_instance->intr_config |= (1 << 8);

        gpio8_rise = 0;
    }
    else
    {
        gpio8_period = (uint32_t)(now - gpio8_start)&0xffffffff;

        /* next interrupt = rising edge */
        gpiov2_instance->intr_config &= ~(1 << 8);

        gpio8_rise = 1;
		if(gpio8_period > 1570){
			return 0;
		}
        ch3= ((double)gpio8_period *1280.0)/20;
		//printf("\n gpio8_period: %d", gpio8_period);
    }

    return 0;
}

//channel 4
unsigned gpio14_handler(unsigned int_id)
{
    uint64_t time = get_timer_value();

    if (gpio14_rise)
    {
        gpio14_start = time;

        gpiov2_instance->intr_config |= (1 << 14);

        gpio14_rise = 0;
    }
    else
    {
        gpio14_period = (time - gpio14_start) & 0xFFFFFFFF;

        gpiov2_instance->intr_config &= ~(1 << 14);

        gpio14_rise = 1;
		if(gpio14_period > 1570){
			return 0;
		}
        ch4= ((double)gpio14_period *1280.0)/20;
    }

    return 0;
}



void gpt_gpio_setup(){

    //gpt and pwm generation setup
    gpt_init();
  	plic_init();
    log_info("\n\n\n **** GPT PWM FUNCTIONALITY TEST CODE ****\n\n\n");
    printf("\ngpt %x module", module0);
    printf("\ngpt %x module", module1);
    printf("\ngpt %x module", module2);
    printf("\ngpt %x module", module3);

    instance0 = gpt_get_instance(module0);
    instance1 = gpt_get_instance(module1);
    instance2 = gpt_get_instance(module2);
    instance3 = gpt_get_instance(module3);
    printf("\n Clock Ena address is %x", instance0);
    printf("\n Clock Ena address is %x", instance1);
    printf("\n Clock Ena address is %x", instance2);
    printf("\n Clock Ena address is %x", instance3);
    instance0->gpt_clk_control=GPT_CLK_EN | 0x2000;
    instance1->gpt_clk_control=GPT_CLK_EN | 0x2000;
    instance2->gpt_clk_control=GPT_CLK_EN | 0x2000;
    instance3->gpt_clk_control=GPT_CLK_EN | 0x2000;
    printf("\nclk_enable in clk ctrl reg=%x",instance0->gpt_clk_control);
    printf("\nclk_enable in clk ctrl reg=%x",instance1->gpt_clk_control);
    printf("\nclk_enable in clk ctrl reg=%x",instance2->gpt_clk_control);
    printf("\nclk_enable in clk ctrl reg=%x",instance3->gpt_clk_control);
    
    printf("\n In GPT PWM mode");
    instance0=gpt_configure_ctrl_reg(module0, pwm,pwm_rise | pwm_fall,0x1000, 0x0);
    instance1=gpt_configure_ctrl_reg(module1, pwm,pwm_rise | pwm_fall,0x1000, 0x0);
    instance2=gpt_configure_ctrl_reg(module2, pwm,pwm_rise | pwm_fall,0x1000, 0x0);
    instance3=gpt_configure_ctrl_reg(module3, pwm,pwm_rise | pwm_fall,0x1000, 0x0);
    printf("\n instance[%x]->gpt_clk_control1: %x",  module0, instance0->gpt_clk_control);
    printf("\n instance[%x]->gpt_control: %x",  module1, instance1->gpt_clk_control);
    printf("\n instance[%x]->gpt_control: %x",  module2, instance2->gpt_clk_control);
    printf("\n instance[%x]->gpt_control: %x",  module3, instance3->gpt_clk_control);
    printf("\n after disable  %x", instance0->gpt_control);
    printf("\n after disable  %x", instance1->gpt_control);
    printf("\n after disable  %x", instance2->gpt_control);
    printf("\n after disable  %x", instance3->gpt_control);
    instance0->gpt_control |=0x20;
    instance0->gpt_control &=0xFFDF;
    instance1->gpt_control |=0x20;
    instance1->gpt_control &=0xFFDF;
    instance2->gpt_control |=0x20;
    instance2->gpt_control &=0xFFDF;
    instance3->gpt_control |=0x20;
    instance3->gpt_control &=0xFFDF;
    instance0->gpt_count_reference=1000000;
    instance1->gpt_count_reference=1000000;
    instance2->gpt_count_reference=1000000;
    instance3->gpt_count_reference=1000000;
    instance0->gpt_compare=100000;
    instance1->gpt_compare=100000;
    instance2->gpt_compare=100000;
    instance3->gpt_compare=100000;
    enable_machine_global_interrupts();

    gpiov2_init();
    printf("\n GPIO Active High even Interrupt Test code");
    // gpiov2_instance->direction= GPIO_OUTPUTS;
    // gpiov2_instance->clear = GPIO_OUTPUTS; 
    gpiov2_instance->intr_config = 0x0000;	
	configure_interrupt(PLIC_GPIO_OFFSET + 4);
	isr_table[PLIC_GPIO_OFFSET + 4] = gpio4_handler;

	configure_interrupt(PLIC_GPIO_OFFSET + 7);
	isr_table[PLIC_GPIO_OFFSET + 7] = gpio7_handler;

	configure_interrupt(PLIC_GPIO_OFFSET + 8);
	isr_table[PLIC_GPIO_OFFSET + 8] = gpio8_handler;

	configure_interrupt(PLIC_GPIO_OFFSET + 14);
	isr_table[PLIC_GPIO_OFFSET + 14] = gpio14_handler;
    

    enable_machine_global_interrupts();
}

void esc_setup(){
    instance0 = gpt_get_instance(module0);
    instance1 = gpt_get_instance(module1);
    instance2 = gpt_get_instance(module2);
    instance3 = gpt_get_instance(module3);
    gpt_start(instance0);
    gpt_start(instance1);
    gpt_start(instance2);
    gpt_start(instance3);
    delay_loop(10000,3000);
    instance0->gpt_compare=50000;
    instance1->gpt_compare=50000;
    instance2->gpt_compare=50000;
    instance3->gpt_compare=50000;
	printf("\n ESC setup done");

}


int main()
{

	printf("start\n");
	printf("Roll");
	printf("kp: %f\n", Kp_roll);
	printf("ki: %f\n", Ki_roll);
	printf("kd: %f\n", Kd_roll);
	printf("Pitch");
	printf("kp: %f\n", Kp_pitch);
	printf("ki: %f\n", Ki_pitch);
	printf("kd: %f\n", Kd_pitch);
	printf("Yaw");
	printf("kp: %f\n", Kp_yaw);
	printf("ki: %f\n", Ki_yaw);
	printf("kd: %f\n", Kd_yaw);



	
	static uint64_t start_time, period;
	unsigned char i = 0;
	int timeout;
	unsigned long delay = 10;
	unsigned int write_buf[7] = {0x00};
	unsigned char length = 0;
	double sec;
	float dt;

    //for the battery analog voltage check and then compensation need to be done for the pid controller
    printf("Start\n");
    //need to do the serial check for the jtag debugger
    gpt_gpio_setup();
    delay_loop(10000,2000);
	if (mpu6050_check() != 0) {
		printf("MPU6050 check failed. Exiting.\n");
		return -1;
	}
    mpu6050_init();
	
	mpu6050_calibrate();

    while (ch1 < 49000 &&
       ch2 < 49000 &&
       ch3 < 49500 &&
       ch4 < 49500){
        read_gyro(0);
        printf("\n ch1: %f", ch1);
        printf("\n ch2: %f", ch2);
        printf("\n ch3: %f", ch3);
        printf("\n ch4: %f", ch4);
        error =3;
        // error_signal function use here 
        printf("channel not connected\n");
    }
    error=0;
    while (ch3 < 49600 || ch3 > 51500)
	{
		error = 4;
		printf("\n ch3: %f", ch3);
		printf("throttle not at minimum\n");
	}
    error=0;
    printf("Setup finished\n");

    esc_setup();
    delay_loop(10000,3000);
    log_debug("\n Entering While loop");
	// acc_total = sqrt(
	// 				(acc_x * acc_x) +
	// 				(acc_y * acc_y) +
	// 				(acc_z * acc_z)
	// 			);

	// acc_pitch = asin((float)acc_x / acc_total) * 57.296f;
	// acc_roll  = asin((float)acc_y / acc_total) * 57.296f;

	// pitch = acc_pitch;
	// roll  = acc_roll;	
	// yaw   = 0;

	start_time = (get_timer_value() & 0xffffffff);
	int a=0;
	float temp=0;
	start = 0;

	while(1)
	{   
		// Read raw MPU6050 values
		read_gyro(0);

		// ---------------------------------------------------
		// Gyro smoothing (same as reference code)
		// ---------------------------------------------------
		gyro_roll_in  = (gyro_roll_in * 0.75)  + (((float)gyro_roll  / 65.5) * 0.25);
		gyro_pitch_in = (gyro_pitch_in * 0.75) + (((float)gyro_pitch / 65.5) * 0.25);
		gyro_yaw_in   = (gyro_yaw_in * 0.75)   + (((float)gyro_yaw   / 65.5) * 0.25);

		// printf("\n Gyro Roll: %f", gyro_roll_in);
		// printf("\n Gyro Pitch: %f", gyro_pitch_in);
		// printf("\n Gyro Yaw: %f", gyro_yaw_in);
		// ---------------------------------------------------
		// Gyro angle integration
		// Reference loop time = 4ms
		// 0.0000611 = 0.004 / 65.5
		// ---------------------------------------------------

		dt=0.006f;
		// if (a!=2000){
		// temp+=dt;
		// a++;
		// }
		// else {
		// 	printf("\n Loop Time: %f s", temp/2000.0);
		// 	a=0;
		// 	temp=0;
		// }
		
		pitch += gyro_pitch * (dt/65.5f);
		roll  += gyro_roll * (dt/65.5f);
		// yaw   += (float)gyro_yaw * dt/65.5;

		 // tune this (raw LSB units)
		
		
		yaw += gyro_yaw* dt / 65.5;

	
		// printf("\nRoll  : %f", roll);
		
		// // ---------------------------------------------------
		// // Transfer pitch/roll during yaw movement
		// // ---------------------------------------------------
		pitch -= roll  * sin((float)gyro_yaw * 0.00000159898f);
		roll  += pitch * sin((float)gyro_yaw * 0.00000159898f);

		
		if(acc_x > 4096) acc_x = 4096;
		if(acc_y > 4096) acc_y = 4096;
		if(acc_x < -4096) acc_x = -4096;
		if(acc_y < -4096) acc_y = -4096;

		acc_pitch = asin((float)acc_x / 4096) * 57.296f;
		acc_roll = asin((float)acc_y / 4096) * 57.296f;
		
		// if(start == 1) {
		// 	roll = acc_roll;
		// 	pitch = acc_pitch;
		// 	start = 2;
		// }
		// // ---------------------------------------------------
		// // Accelerometer angle calculations
		// // ---------------------------------------------------
		// acc_total = sqrt(
		// 				(acc_x * acc_x) +
		// 				(acc_y * acc_y) +
		// 				(acc_z * acc_z)
		// 			);

		// if(abs(acc_y) < acc_total)
		// {
		// 	acc_pitch = asin((float)acc_x / acc_total) * 57.296f;
		// 	acc_pitch -= -71.5f;
		// }

		// if(abs(acc_x) < acc_total)
		// {
		// 	acc_roll = asin((float)acc_y / acc_total) * 57.296f;
		// 	acc_roll -= -0.4f;
		// }

		// // ---------------------------------------------------
		// // Complementary filter
		// // Same coefficients as reference code
		// // ---------------------------------------------------
		roll  = roll  * 0.99f + acc_roll  * 0.01f;
		pitch = pitch * 0.99f + acc_pitch * 0.01f;

		pitch_level_adjust=pitch*15;
		roll_level_adjust=roll*15;
		if (!auto_level){
			pitch_level_adjust=0;
			roll_level_adjust=0;
		}


		if (start == 0 && ch3 < 52000 && ch4 < 51000)
		{
			start = 1;
			printf("Start 1\n");
		}
		if (start == 1 && ch3 < 52000 && ch4 > 70000){
			start=2;
			printf("Start 2\n");
			roll = acc_roll;
			pitch = acc_pitch;
			I_roll=0;
			prev_roll_error=0;
			prev_pitch_error=0;
			I_pitch=0;
			prev_yaw_error=0;
			I_yaw=0;

		}	
		if (start == 2 && ch3 < 52000 && ch4 > 96000){
			printf("Stop\n");
			start=0;
		}
		roll_setpoint=0;
		roll_setpoint-=roll_level_adjust;
		roll_setpoint/=3.0;
		pitch_setpoint=0;
		pitch_setpoint-=pitch_level_adjust;
		pitch_setpoint/=3.0;
		yaw_setpoint=0;
		calculate_pid();
		throttle=(int32_t)ch3;
		if(start==2){
			if(throttle>90000) throttle=90000;

		esc_1 = throttle - (pid_pitch*50) - (pid_roll*50) + (pid_yaw*50);        //Calculate the pulse for esc 1 (front-left - CW).
		esc_2 = throttle - (pid_pitch*50) + (pid_roll*50) - (pid_yaw*50);        //Calculate the pulse for esc 2 (front-right - CCW).
		esc_3 = throttle + (pid_pitch*50) - (pid_roll*50) - (pid_yaw*50);        //Calculate the pulse for esc 3 (rear-left - CCW).
		esc_4 = throttle + (pid_pitch*50) + (pid_roll*50) + (pid_yaw*50);        //Calculate the pulse for esc 4 (rear-right - CW).

		// esc_1 = throttle - pid_pitch + pid_roll - pid_yaw;        //Calculate the pulse for esc 1 (front-right - CCW).
		// esc_2 = throttle + pid_pitch + pid_roll + pid_yaw;        //Calculate the pulse for esc 2 (rear-right - CW).
		// esc_3 = throttle + pid_pitch - pid_roll - pid_yaw;        //Calculate the pulse for esc 3 (rear-left - CCW).
		// esc_4 = throttle - pid_pitch - pid_roll + pid_yaw;        //Calculate the pulse for esc 4 (front-left - CW).



    if (esc_1 < 55000) esc_1 = 50000;                           
    if (esc_2 < 55000) esc_2 = 50000;                           
    if (esc_3 < 55000) esc_3 = 50000;                           
    if (esc_4 < 55000) esc_4 = 50000;                           

    if (esc_1 > 100000) esc_1 = 100000;                              //Limit the esc-1 pulse to 1500us.
    if (esc_2 > 100000) esc_2 = 100000;                              //Limit the esc-2 pulse to 1500us.
    if (esc_3 > 100000) esc_3 = 100000;                              //Limit the esc-3 pulse to 1500us.
    if (esc_4 > 100000) esc_4 = 100000;                              //Limit the esc-4 pulse to 1500us.
  }
  else {
    esc_1 = 50000;
    esc_2 = 50000;
    esc_3 = 50000;
    esc_4 = 50000;
  
	  }
	//   printf("\n esc_1: %d", esc_1);
	//   printf("\n esc_2: %d", esc_2);
	  instance0->gpt_compare=esc_3;
	  instance1->gpt_compare=esc_4;
	  instance2->gpt_compare=esc_3;
	  instance3->gpt_compare=esc_4;

	   // ---------------------------------------------------
		// Print angles
		// ---------------------------------------------------
		

		// ---------------------------------------------------
		// Maintain ~4ms loop times
		// ---------------------------------------------------
		//printf("\n%d",esc_3);
	
		if (((get_timer_value() & 0xffffffff) - start_time) > 0x1250){
			printf("e");
		}
		while(((get_timer_value() & 0xffffffff) - start_time) < 0x1250); // 10.486784 ms = 0.010486784 s (same as reference code)

		// uint64_t end_time = get_timer_value(); 
		// uint64_t period = (end_time - start_time)&0xffffffff; 
		// sec = (double)period * 10241.0; // 
		
		// start_time = end_time;
		// log_info("\n Yaw   : %f", yaw);
		// printf("TP:  %lf s\n",sec/1000000000.0);
		start_time = get_timer_value() & 0xffffffff;

	}

	return 0;
}
