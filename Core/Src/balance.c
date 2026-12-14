/**
  ******************************************************************************
  * @file           : balance.c
  * @brief          : Cascaded PID, Motor Control & Realtime Telemetry
  ******************************************************************************
  */
#include "balance.h"
#include "mpu6050.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

Balance_t robot;

// Buffer nhận UART từ ESP32-C6
static char rx_buffer[64];
static uint8_t rx_index = 0;

void Balance_Init(void) {
    // Giá trị khởi đầu PID & Điểm 0 tối ưu đã cân chỉnh
    robot.Kp_bal = 165.0f;
    robot.Kd_bal = 2.2f;

    robot.Kp_spd = 0.38f;   // Hệ số Kp tốc độ chuẩn
    robot.Ki_spd = 0.0016f; // Hệ số Ki tốc độ chống trôi

    robot.target_angle = -3.55f;
    robot.mechanical_zero = -3.55f; // Điểm cân bằng tự nhiên tối ưu chuẩn xác của xe (-3.55 độ)

    robot.current_speed = 0.0f;
    robot.filtered_speed = 0.0f;
    robot.target_speed = 0.0f;
    robot.speed_integral = 0.0f;
    robot.target_turn = 0.0f;

    robot.enc_left_raw = 0;
    robot.enc_right_raw = 0;
    robot.pwm_left = 0;
    robot.pwm_right = 0;
    robot.is_running = 0;
    robot.motor_disabled = 0;
    robot.test_counter = 0;

    // Ban đầu dừng động cơ
    Motor_Stop();
}

static int16_t ApplyDeadband(int16_t pwm) {
    if (pwm == 0) return 0;

    const int16_t RAMP = 20; // Dải dốc tuyến tính mịn quanh điểm 0 giảm rung giật ±280 PWM
    if (pwm > 0) {
        if (pwm <= RAMP) {
            return (int16_t)((float)pwm * PWM_DEADBAND / RAMP);
        }
        return PWM_DEADBAND + (int16_t)((float)(pwm - RAMP) * (PWM_MAX - PWM_DEADBAND) / (PWM_MAX - RAMP));
    } else {
        if (pwm >= -RAMP) {
            return (int16_t)((float)pwm * PWM_DEADBAND / RAMP);
        }
        return -PWM_DEADBAND + (int16_t)((float)(pwm + RAMP) * (PWM_MAX - PWM_DEADBAND) / (PWM_MAX - RAMP));
    }
}

void Motor_SetOutput(int16_t left, int16_t right) {
    // Áp dụng cực tính
    left *= MOTOR_LEFT_POLARITY;
    right *= MOTOR_RIGHT_POLARITY;

    // Giới hạn giá trị trong khoảng PWM_MAX
    if (left > PWM_MAX) left = PWM_MAX;
    if (left < -PWM_MAX) left = -PWM_MAX;
    if (right > PWM_MAX) right = PWM_MAX;
    if (right < -PWM_MAX) right = -PWM_MAX;

    robot.pwm_left = left;
    robot.pwm_right = right;

    int16_t left_duty = ApplyDeadband(left);
    int16_t right_duty = ApplyDeadband(right);

    // --- Động cơ Trái: IN1 (PE0), IN2 (PE1), PWM (PE9 - TIM1_CH1) ---
    if (left_duty > 0) {
        HAL_GPIO_WritePin(GPIOE, IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOE, IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)left_duty);
    } else if (left_duty < 0) {
        HAL_GPIO_WritePin(GPIOE, IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, IN2_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)(-left_duty));
    } else {
        HAL_GPIO_WritePin(GPIOE, IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    }

    // --- Động cơ Phải: IN3 (PE2), IN4 (PE5), PWM (PE11 - TIM1_CH2) ---
    if (right_duty > 0) {
        HAL_GPIO_WritePin(GPIOE, IN3_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOE, IN4_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint16_t)right_duty);
    } else if (right_duty < 0) {
        HAL_GPIO_WritePin(GPIOE, IN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, IN4_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint16_t)(-right_duty));
    } else {
        HAL_GPIO_WritePin(GPIOE, IN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, IN4_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    }
}

void Motor_Stop(void) {
    HAL_GPIO_WritePin(GPIOE, IN1_Pin | IN2_Pin | IN3_Pin | IN4_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    robot.pwm_left = 0;
    robot.pwm_right = 0;
}

void Balance_StartTest(uint16_t duration_ms) {
    robot.test_counter = duration_ms / 5;
    robot.is_running = 2;
}

// Vòng lặp điều khiển chính (gọi từ ngắt TIM6 mỗi 5ms - dt = 0.005s)
void Balance_Loop_5ms(void) {
    static uint8_t velocity_divider = 0;
    static float target_desired = -3.55f;
    static float ramped_target_speed = 0.0f;
    static float ramped_turn = 0.0f;
    const float dt = 0.005f;

    // 1. Luôn đọc cảm biến IMU MPU6050 mỗi 5ms
    MPU6050_Read_Data(dt);

    // 2. Luôn đọc xung Encoder mỗi 20ms (4 nhịp x 5ms) - KHÔNG PHỤ THUỘC TRẠNG THÁI NGÃ/ĐỨNG
    // Đảm bảo khi cầm xe trên tay quay bánh hoặc tìm điểm 0, web luôn hiển thị đúng tốc độ và xung từng bánh!
    if (++velocity_divider >= 4) {
        velocity_divider = 0;

        int16_t enc_l = (int16_t)__HAL_TIM_GET_COUNTER(&htim8) * ENC_LEFT_POLARITY;
        int16_t enc_r = (int16_t)__HAL_TIM_GET_COUNTER(&htim4) * ENC_RIGHT_POLARITY;
        __HAL_TIM_SET_COUNTER(&htim8, 0);
        __HAL_TIM_SET_COUNTER(&htim4, 0);

        // Chặn gai nhiễu Encoder bất thường vượt xa tốc độ vật lý trong 20ms
        if (enc_l > 120) enc_l = 120; else if (enc_l < -120) enc_l = -120;
        if (enc_r > 120) enc_r = 120; else if (enc_r < -120) enc_r = -120;

        robot.enc_left_raw = enc_l;
        robot.enc_right_raw = enc_r;

        robot.current_speed = (float)(enc_l + enc_r) * 0.5f;
        // Lọc thông thấp tốc độ
        robot.filtered_speed = 0.7f * robot.filtered_speed + 0.3f * robot.current_speed;

        // Vòng vận tốc chỉ tính toán khi xe đang chạy cân bằng
        if (robot.is_running == 1 && !robot.motor_disabled && robot.Kp_bal > 0.001f) {
            // Tăng tốc mượt mà khi nhận lệnh lái từ web để xe không bị sốc quán tính ngã
            ramped_target_speed += (robot.target_speed - ramped_target_speed) * 0.15f;

            float speed_error = robot.filtered_speed - ramped_target_speed;
            robot.speed_integral += speed_error;

            // Anti-windup tích phân tốc độ
            if (robot.speed_integral > 300.0f) robot.speed_integral = 300.0f;
            if (robot.speed_integral < -300.0f) robot.speed_integral = -300.0f;

            // Đầu ra điều chỉnh góc nghiêng (độ)
            float angle_adjust = robot.Kp_spd * speed_error + robot.Ki_spd * robot.speed_integral;

            // Giới hạn góc hãm +-5.5 độ để phanh chắc mà không tạo cú phóng burst tự kích
            if (angle_adjust > 5.5f) angle_adjust = 5.5f;
            if (angle_adjust < -5.5f) angle_adjust = -5.5f;

            // QUAN TRỌNG NHẤT: DẤU TRỪ (-) ĐỂ HÃM ĐÀ (NGẢ THÂN VỀ SAU ĐỂ PHANH)
            target_desired = robot.mechanical_zero - angle_adjust;
        } else {
            robot.speed_integral = 0.0f;
            ramped_target_speed = 0.0f;
            ramped_turn = 0.0f;
            target_desired = robot.mechanical_zero;
            robot.target_angle = robot.mechanical_zero;
        }
    }

    // 3. Kiểm tra chế độ Test động cơ cưỡng bức từ ESP32 Web
    if (robot.test_counter > 0) {
        robot.test_counter--;
        robot.is_running = 2;
        ramped_turn = 0.0f;
        // Cho 2 bánh quay đều về phía trước ở mức 55% lực để test
        Motor_SetOutput(550, 550);
        return;
    }

    // 4. Nếu người dùng tắt động cơ để cân điểm 0 hoặc đặt Kp = 0 -> Khóa động cơ hoàn toàn
    if (robot.motor_disabled || robot.Kp_bal <= 0.001f) {
        robot.is_running = 0;
        ramped_target_speed = 0.0f;
        ramped_turn = 0.0f;
        target_desired = robot.mechanical_zero;
        Motor_Stop();
        return;
    }

    // 5. Kiểm tra an toàn: Tính góc nghiêng so với Điểm 0 cơ khí (đối xứng 2 chiều chuẩn xác)
    float tilt_from_zero = fabsf(mpu.pitch_angle - robot.mechanical_zero);
    if (tilt_from_zero > MAX_FALL_ANGLE) {
        robot.is_running = 0;
        robot.target_speed = 0.0f;
        robot.target_turn = 0.0f;
        ramped_target_speed = 0.0f;
        ramped_turn = 0.0f;
        target_desired = robot.mechanical_zero;
        robot.target_angle = robot.mechanical_zero;
        Motor_Stop();
        return;
    }

    // Tự phục hồi chạy nếu dựng xe đứng dậy gần điểm 0 (trong góc +-12 độ)
    if (robot.is_running == 0) {
        if (tilt_from_zero < 12.0f) {
            robot.is_running = 1;
            robot.speed_integral = 0.0f;
            robot.filtered_speed = 0.0f;
            ramped_target_speed = 0.0f;
            ramped_turn = 0.0f;
            robot.target_speed = 0.0f;
            robot.target_turn = 0.0f;
        } else {
            Motor_Stop();
            return;
        }
    }

    // Làm mượt góc mục tiêu mỗi 5ms (bộ lọc thông thấp) để triệt tiêu hoàn toàn hiện tượng nhấp/giật cục
    robot.target_angle += (target_desired - robot.target_angle) * 0.16f;

    // 6. Vòng lặp Cân bằng (Angle Loop - PD mượt, bỏ nhảy bậc đột ngột gây burst)
    float angle_error = mpu.pitch_angle - robot.target_angle;

    float dynamic_kp = robot.Kp_bal;
    float dynamic_kd = robot.Kd_bal;
    float abs_err = fabsf(angle_error);
    if (abs_err > 3.5f) {
        // Chỉ tăng nhẹ tuyến tính khi thật sự nghiêng lớn (> 3.5 độ) để cứu ngã êm
        float extra = (abs_err - 3.5f) * 0.06f;
        if (extra > 0.25f) extra = 0.25f;
        dynamic_kp *= (1.0f + extra);
        dynamic_kd *= (1.0f + extra);
    }

    float pwm_balance = (dynamic_kp * angle_error) + (dynamic_kd * mpu.pitch_rate);

    // 7. Làm mượt lệnh rẽ & nhường lực ưu tiên giữ thăng bằng khi gần trần PWM_MAX
    ramped_turn += (robot.target_turn - ramped_turn) * 0.25f;
    float max_turn_headroom = (float)PWM_MAX - fabsf(pwm_balance);
    if (max_turn_headroom < 0.0f) max_turn_headroom = 0.0f;
    float eff_turn = ramped_turn;
    if (eff_turn > max_turn_headroom) eff_turn = max_turn_headroom;
    else if (eff_turn < -max_turn_headroom) eff_turn = -max_turn_headroom;

    int16_t out_left  = (int16_t)(pwm_balance - eff_turn);
    int16_t out_right = (int16_t)(pwm_balance + eff_turn);

    // 8. Xuất xung ra Motor
    Motor_SetOutput(out_left, out_right);
}

// Hàm chuyển đổi chuỗi sang float an toàn không phụ thuộc thư viện nano.specs
static float safe_atof(const char* s) {
    if (!s) return 0.0f;
    float sign = 1.0f;
    if (*s == '-') { sign = -1.0f; s++; }
    else if (*s == '+') { s++; }
    float val = 0.0f;
    while (*s >= '0' && *s <= '9') {
        val = val * 10.0f + (*s - '0');
        s++;
    }
    if (*s == '.') {
        s++;
        float factor = 0.1f;
        while (*s >= '0' && *s <= '9') {
            val += (*s - '0') * factor;
            factor *= 0.1f;
            s++;
        }
    }
    return val * sign;
}

// Xử lý từng ký tự nhận từ UART2 (ESP32-C6)
void Balance_ProcessUartChar(uint8_t c) {
    if (c == '$') {
        rx_index = 0;
        rx_buffer[rx_index++] = c;
    } else if (rx_index > 0 && rx_index < sizeof(rx_buffer) - 1) {
        rx_buffer[rx_index++] = c;
        if (c == '#' || c == '\n') {
            rx_buffer[rx_index] = '\0';

            // Xử lý lệnh test motor: $TEST#
            if (strstr(rx_buffer, "$TEST#") != NULL) {
                Balance_StartTest(2000); // Test chạy trong 2 giây
            }
            // Khóa động cơ để cân điểm 0: $MOTORS_OFF#
            else if (strstr(rx_buffer, "$MOTORS_OFF#") != NULL) {
                robot.motor_disabled = 1;
                Motor_Stop();
            }
            // Mở lại động cơ: $MOTORS_ON#
            else if (strstr(rx_buffer, "$MOTORS_ON#") != NULL) {
                robot.motor_disabled = 0;
            }
            // Xử lý nạp hệ số PID online: $PID,kp,kd,ksp,ksi#
            else if (strncmp(rx_buffer, "$PID,", 5) == 0) {
                char *p = rx_buffer + 5;
                robot.Kp_bal = safe_atof(p);
                p = strchr(p, ','); if (p) { robot.Kd_bal = safe_atof(++p); }
                p = strchr(p, ','); if (p) { robot.Kp_spd = safe_atof(++p); }
                p = strchr(p, ','); if (p) { robot.Ki_spd = safe_atof(++p); }
            }
            // Xử lý chỉnh điểm 0 cơ khí: $ZERO,angle#
            else if (strncmp(rx_buffer, "$ZERO,", 6) == 0) {
                robot.mechanical_zero = safe_atof(rx_buffer + 6);
            }
            // Xử lý lệnh điều khiển lái: $CMD,speed,turn#
            else if (strncmp(rx_buffer, "$CMD,", 5) == 0) {
                char *p = rx_buffer + 5;
                char *comma = strchr(p, ',');
                if (comma) {
                    float spd = safe_atof(p);
                    float trn = safe_atof(comma + 1);
                    if (spd > 25.0f) spd = 25.0f; else if (spd < -25.0f) spd = -25.0f;
                    if (trn > 90.0f) trn = 90.0f; else if (trn < -90.0f) trn = -90.0f;
                    robot.target_speed = spd;
                    robot.target_turn = trn;
                }
            }

            rx_index = 0;
        }
    } else {
        rx_index = 0;
    }
}

// Gửi telemetry lên ESP32-C6 mỗi 50ms (Định dạng số nguyên nhân 10; truyền xung encoder 2 bánh để chẩn đoán)
void Balance_SendTelemetry(void) {
    char tx_buf[64];
    int32_t ang_x10 = (int32_t)(mpu.pitch_angle * 10.0f);
    int32_t spd_x10 = (int32_t)(robot.filtered_speed * 10.0f);
    int32_t zero_x10 = (int32_t)(robot.mechanical_zero * 10.0f);

    int len = snprintf(tx_buf, sizeof(tx_buf), "$DATA,%ld,%ld,%d,%d,%d,%ld#\r\n",
                       (long)ang_x10, (long)spd_x10,
                       (int)robot.enc_left_raw, (int)robot.enc_right_raw, (int)robot.is_running,
                       (long)zero_x10);
    if (len > 0) {
        HAL_UART_Transmit(&huart2, (uint8_t*)tx_buf, len, 20);
    }
}
