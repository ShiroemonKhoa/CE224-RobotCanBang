/**
  ******************************************************************************
  * @file           : balance.h
  * @brief          : Balancing & Motor Control System Header (Optimized for L298N)
  ******************************************************************************
  */
#ifndef INC_BALANCE_H_
#define INC_BALANCE_H_

#include "main.h"

// Giới hạn PWM (ARR của TIM1 là 999 -> Tần số 1 kHz cực chuẩn cho L298N)
#define PWM_MAX               950
#define PWM_DEADBAND          280   // 280 PWM để bù sụt áp 2V của L298N và tạo lực kháng cự mạnh mẽ khi bị tác động ngoại lực

// Góc ngã tối đa (deg) - vượt quá sẽ ngắt động cơ để bảo vệ an toàn (tránh xe chạy lê dưới sàn)
#define MAX_FALL_ANGLE        28.0f

// Đảo chiều động cơ và encoder nếu cần (1 hoặc -1)
#define MOTOR_LEFT_POLARITY   -1    // Đã đảo chiều (-1) để bánh trái quay đúng chiều tiến khi nghiêng tới
#define MOTOR_RIGHT_POLARITY  1
#define ENC_LEFT_POLARITY     1
#define ENC_RIGHT_POLARITY    -1    // 2 bánh đối diện nhau có 1 bánh ngược dấu

// Cấu trúc chứa toàn bộ biến trạng thái & thông số điều khiển
typedef struct {
    // PID Vòng Cân Bằng (Angle / Balance Loop)
    float Kp_bal;
    float Kd_bal;

    // PID Vòng Tốc Độ (Velocity / Speed Loop)
    float Kp_spd;
    float Ki_spd;

    // Các biến trạng thái góc
    float target_angle;       // Góc nghiêng mong muốn
    float mechanical_zero;    // Góc thăng bằng cơ khí

    // Các biến tốc độ & encoder
    int32_t enc_left_raw;
    int32_t enc_right_raw;
    float current_speed;
    float filtered_speed;
    float target_speed;
    float speed_integral;

    // Lệnh lái (Turn)
    float target_turn;

    // Đầu ra động cơ
    int16_t pwm_left;
    int16_t pwm_right;

    uint8_t is_running;       // 0: Dừng/Ngã, 1: Đang cân bằng, 2: Test động cơ
    uint8_t motor_disabled;   // 1: Cưỡng bức tắt động cơ để cân điểm 0; 0: Chạy bình thường
    uint16_t test_counter;    // Đếm nhịp chạy chế độ test (5ms / nhịp)
} Balance_t;

extern Balance_t robot;

void Balance_Init(void);
void Balance_Loop_5ms(void);
void Motor_SetOutput(int16_t left, int16_t right);
void Motor_Stop(void);
void Balance_ProcessUartChar(uint8_t c);
void Balance_SendTelemetry(void);
void Balance_StartTest(uint16_t duration_ms);

#endif /* INC_BALANCE_H_ */
