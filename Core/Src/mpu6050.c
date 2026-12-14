/**
  ******************************************************************************
  * @file           : mpu6050.c
  * @brief          : MPU6050 Driver and Angle Computation
  ******************************************************************************
  */
#include "mpu6050.h"
#include <math.h>

#define RAD_TO_DEG 57.295779513082320876798154814105f

MPU6050_t mpu;
static I2C_HandleTypeDef *mpu_i2c;

static HAL_StatusTypeDef MPU6050_WriteRegister(uint8_t reg, uint8_t data) {
    return HAL_I2C_Mem_Write(mpu_i2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 5);
}

static HAL_StatusTypeDef MPU6050_ReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t length) {
    return HAL_I2C_Mem_Read(mpu_i2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buffer, length, 5);
}

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c) {
    mpu_i2c = hi2c;
    uint8_t check = 0;

    // 1. Kiểm tra WHO_AM_I
    if (MPU6050_ReadRegisters(MPU6050_WHO_AM_I, &check, 1) != HAL_OK || check != 0x68) {
        return 1; // Khởi tạo thất bại
    }

    // 2. Đánh thức MPU6050, chọn nguồn xung PLL trục X Gyro để ổn định
    MPU6050_WriteRegister(MPU6050_PWR_MGMT_1, 0x01);

    // 3. Cấu hình tốc độ lấy mẫu: SMPLRT_DIV = 0 (1kHz)
    MPU6050_WriteRegister(MPU6050_SMPLRT_DIV, 0x00);

    // 4. Bật bộ lọc thông thấp số (DLPF ~ 42Hz) để khử nhiễu rung động cơ
    MPU6050_WriteRegister(MPU6050_CONFIG, 0x03);

    // 5. Thang đo Gyroscope: +-500 deg/s (FS_SEL = 1, tương đương 65.5 LSB/(deg/s))
    MPU6050_WriteRegister(MPU6050_GYRO_CONFIG, 0x08);

    // 6. Thang đo Accelerometer: +-4g (AFS_SEL = 1, tương đương 8192 LSB/g)
    MPU6050_WriteRegister(MPU6050_ACCEL_CONFIG, 0x08);

    // Khởi tạo bộ lọc Kalman
    Kalman_Init(&mpu.kalman);
    mpu.accel_pitch_offset = 0.0f;

    return 0; // Thành công
}

void MPU6050_Calibrate(uint16_t samples) {
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    uint8_t data[6];

    for (uint16_t i = 0; i < samples; i++) {
        // Đọc 6 byte dữ liệu Gyroscope (0x43 đến 0x48)
        if (MPU6050_ReadRegisters(0x43, data, 6) == HAL_OK) {
            int16_t raw_gx = (int16_t)((data[0] << 8) | data[1]);
            int16_t raw_gy = (int16_t)((data[2] << 8) | data[3]);
            int16_t raw_gz = (int16_t)((data[4] << 8) | data[5]);

            sum_gx += (float)raw_gx;
            sum_gy += (float)raw_gy;
            sum_gz += (float)raw_gz;
        }
        HAL_Delay(2);
    }

    mpu.gyro_x_offset = sum_gx / (float)samples;
    mpu.gyro_y_offset = sum_gy / (float)samples;
    mpu.gyro_z_offset = sum_gz / (float)samples;
}

void MPU6050_Read_Data(float dt) {
    static uint8_t i2c_err_cnt = 0;
    uint8_t data[14];

    // Đọc liên tục 14 byte từ ACCEL_XOUT_H (0x3B)
    if (MPU6050_ReadRegisters(MPU6050_ACCEL_XOUT_H, data, 14) != HAL_OK) {
        if (++i2c_err_cnt >= 3) {
            i2c_err_cnt = 0;
            HAL_I2C_DeInit(mpu_i2c);
            HAL_I2C_Init(mpu_i2c);
        }
        return;
    }
    i2c_err_cnt = 0;

    mpu.raw_ax = (int16_t)((data[0] << 8) | data[1]);
    mpu.raw_ay = (int16_t)((data[2] << 8) | data[3]);
    mpu.raw_az = (int16_t)((data[4] << 8) | data[5]);
    // data[6], data[7] là nhiệt độ (bỏ qua)
    mpu.raw_gx = (int16_t)((data[8] << 8) | data[9]);
    mpu.raw_gy = (int16_t)((data[10] << 8) | data[11]);
    mpu.raw_gz = (int16_t)((data[12] << 8) | data[13]);

    // Đổi sang đơn vị chuẩn (g và deg/s)
    mpu.ax = (float)mpu.raw_ax / 8192.0f;
    mpu.ay = (float)mpu.raw_ay / 8192.0f;
    mpu.az = (float)mpu.raw_az / 8192.0f;

    mpu.gx = ((float)mpu.raw_gx - mpu.gyro_x_offset) / 65.5f;
    mpu.gy = ((float)mpu.raw_gy - mpu.gyro_y_offset) / 65.5f;
    mpu.gz = ((float)mpu.raw_gz - mpu.gyro_z_offset) / 65.5f;

    float raw_pitch = 0.0f;

#if (MPU_ORIENTATION == 0)
    // Trục X hướng trước/sau, trục Y quay ngang (pitch quanh Y)
    raw_pitch = atan2f(mpu.ax, sqrtf(mpu.ay * mpu.ay + mpu.az * mpu.az)) * RAD_TO_DEG;
    mpu.pitch_rate = -mpu.gy; // Đảo dấu (-) để vận tốc góc CÙNG PHA với góc nghiêng (triệt tiêu hiện tượng giật lùi 1 nhịp)
#else
    // Trục Y hướng trước/sau, trục X quay ngang (pitch quanh X)
    raw_pitch = atan2f(mpu.ay, sqrtf(mpu.ax * mpu.ax + mpu.az * mpu.az)) * RAD_TO_DEG;
    mpu.pitch_rate = -mpu.gx;
#endif

    // Bù sai lệch góc đặt cơ khí
    raw_pitch -= mpu.accel_pitch_offset;

    // Cập nhật góc qua bộ lọc Kalman
    mpu.pitch_angle = Kalman_GetAngle(&mpu.kalman, raw_pitch, mpu.pitch_rate, dt);
}
