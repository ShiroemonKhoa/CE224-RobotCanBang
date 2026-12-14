/**
  ******************************************************************************
  * @file           : kalman.c
  * @brief          : 1D Kalman Filter Implementation (Kristian Lauszus algorithm)
  ******************************************************************************
  */
#include "kalman.h"

void Kalman_Init(Kalman_t *kalman) {
    kalman->Q_angle = 0.001f;
    kalman->Q_bias = 0.003f;
    kalman->R_measure = 0.50f;  // Tăng từ 0.03 -> 0.50 để lọc sạch nhiễu quán tính khi MPU6050 đặt ở Tầng 1

    kalman->angle = 0.0f;
    kalman->bias = 0.0f;
    kalman->rate = 0.0f;

    kalman->P[0][0] = 0.0f;
    kalman->P[0][1] = 0.0f;
    kalman->P[1][0] = 0.0f;
    kalman->P[1][1] = 0.0f;
}

float Kalman_GetAngle(Kalman_t *kalman, float newAngle, float newRate, float dt) {
    // Bước 1: Dự đoán trạng thái (Predict)
    kalman->rate = newRate - kalman->bias;
    kalman->angle += dt * kalman->rate;

    // Dự đoán ma trận hiệp phương sai sai số
    kalman->P[0][0] += dt * (dt * kalman->P[1][1] - kalman->P[0][1] - kalman->P[1][0] + kalman->Q_angle);
    kalman->P[0][1] -= dt * kalman->P[1][1];
    kalman->P[1][0] -= dt * kalman->P[1][1];
    kalman->P[1][1] += kalman->Q_bias * dt;

    // Bước 2: Cập nhật đo lường (Update)
    float S = kalman->P[0][0] + kalman->R_measure; // Đổi mới hiệp phương sai (Innovation covariance)
    float K[2]; // Hệ số lợi ích Kalman (Kalman gain)
    K[0] = kalman->P[0][0] / S;
    K[1] = kalman->P[1][0] / S;

    float y = newAngle - kalman->angle; // Phần dư (Angle difference)
    kalman->angle += K[0] * y;
    kalman->bias += K[1] * y;

    // Cập nhật lại ma trận hiệp phương sai sai số
    float P00_temp = kalman->P[0][0];
    float P01_temp = kalman->P[0][1];

    kalman->P[0][0] -= K[0] * P00_temp;
    kalman->P[0][1] -= K[0] * P01_temp;
    kalman->P[1][0] -= K[1] * P00_temp;
    kalman->P[1][1] -= K[1] * P01_temp;

    return kalman->angle;
}

void Kalman_SetAngle(Kalman_t *kalman, float angle) {
    kalman->angle = angle;
}
