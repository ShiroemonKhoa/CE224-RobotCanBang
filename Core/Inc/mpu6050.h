/**
  ******************************************************************************
  * @file           : mpu6050.h
  * @brief          : Header for mpu6050.c - MPU6050 I2C driver & angle estimation
  ******************************************************************************
  */
#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "main.h"
#include "kalman.h"

// Địa chỉ I2C của MPU6050 (khi chân AD0 nối GND)
#define MPU6050_ADDR         (0x68 << 1)

// Các thanh ghi quan trọng
#define MPU6050_SMPLRT_DIV   0x19
#define MPU6050_CONFIG       0x1A
#define MPU6050_GYRO_CONFIG  0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_WHO_AM_I     0x75

// Cấu hình hướng lắp đặt cảm biến trên xe:
// 0: Trục X hướng về phía trước, Trục Y là trục nghiêng pitch
// 1: Trục Y hướng về phía trước, Trục X là trục nghiêng pitch
#define MPU_ORIENTATION      0

typedef struct {
    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;

    float ax, ay, az;         // Đơn vị: g
    float gx, gy, gz;         // Đơn vị: deg/s

    float gyro_x_offset;
    float gyro_y_offset;
    float gyro_z_offset;
    float accel_pitch_offset; // Bù góc nghiêng cơ khí trọng tâm

    float pitch_angle;        // Góc nghiêng sau lọc Kalman (deg)
    float pitch_rate;         // Vận tốc góc theo trục nghiêng (deg/s)

    Kalman_t kalman;
} MPU6050_t;

extern MPU6050_t mpu;

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
void MPU6050_Calibrate(uint16_t samples);
void MPU6050_Read_Data(float dt);

#endif /* INC_MPU6050_H_ */
