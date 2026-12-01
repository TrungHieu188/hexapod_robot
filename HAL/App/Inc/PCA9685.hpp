#pragma once

#include "stm32f4xx_hal.h"
#include <cstdint>

class PCA9685 {
private:
    I2C_HandleTypeDef* m_hi2c;          // Con trỏ trỏ tới bộ I2C phần cứng
    uint8_t            m_devAddr;       // Địa chỉ I2C 8-bit (đã dịch trái 1 bit theo chuẩn HA)
    uint8_t            m_regBuffer[64]; // Bộ đệm RAM chứa 16 kênh x 4 thanh ghi/kênh

public:
    // Constructor: Nhận bộ I2C và địa chỉ 7-bit của mạch (mặc định 0x40)
    PCA9685(I2C_HandleTypeDef* hi2c, uint8_t addr7Bit = 0x40);

    // Khởi tạo chip PCA9685 và cài đặt tần số PWM (50Hz cho Servo RC)
    bool init(float freqHz = 50.0f);

    // Ghi độ rộng xung (micro-giây) của 1 kênh (0..15) vào bộ đệm RAM
    void setPulseWidthUs(uint8_t channel, float pulseUs);

    // Đẩy toàn bộ bộ đệm 64-byte từ RAM xuống IC qua I2C trong 1 lần truyền
    bool flush();
};
