/**
  ******************************************************************************
  * @file           : kalman.h
  * @brief          : 1D Kalman Filter for IMU sensor fusion
  ******************************************************************************
  */
#ifndef INC_KALMAN_H_
#define INC_KALMAN_H_

typedef struct {
    float Q_angle;   // Nhiễu quá trình đo gia tốc (Process noise variance)
    float Q_bias;    // Nhiễu trôi của Gyro (Gyro bias noise variance)
    float R_measure; // Nhiễu đo lường (Measurement noise variance)
    float angle;     // Góc ước lượng (Calculated angle)
    float bias;      // Độ lệch gyro ước lượng (Calculated gyro bias)
    float rate;      // Tốc độ góc sau khi trừ bias (Unbiased rate)
    float P[2][2];   // Ma trận hiệp phương sai sai số (Error covariance matrix)
} Kalman_t;

void Kalman_Init(Kalman_t *kalman);
float Kalman_GetAngle(Kalman_t *kalman, float newAngle, float newRate, float dt);
void Kalman_SetAngle(Kalman_t *kalman, float angle);

#endif /* INC_KALMAN_H_ */
