#pragma once

#include "PCA9685.hpp"
#include <cstdint>

class Servo {
private:
    PCA9685* m_driver;     // Con trỏ trỏ tới pcaLeft (0x40) hoặc pcaRight (0x41)
    uint8_t  m_channel;    // Kênh cắm PWM trên mạch đó (0..15)
    float    m_offsetDeg;  // Góc bù sai số lắp ráp cơ khí tại mốc 0 độ
    bool     m_inverted;   // Đảo chiều quay (true nếu lắp đối xứng gương)
    float    m_minDeg;     // Biên độ xoay âm tối đa cho phép (ví dụ -60.0f)
    float    m_maxDeg;     // Biên độ xoay dương tối đa cho phép (ví dụ +60.0f)

    // Giới hạn xung an toàn riêng cho dòng MG996R
    static constexpr float CENTER_PULSE_US = 1500.0f;
    static constexpr float US_PER_DEG      = 10.0f;   // 900 us / 90 độ = 10 us/độ
    static constexpr float MIN_PULSE_US    = 600.0f;
    static constexpr float MAX_PULSE_US    = 2400.0f;

public:
    Servo(PCA9685* driver, uint8_t channel,
          float offsetDeg = 0.0f, bool inverted = false,
          float minDeg = -60.0f, float maxDeg = 60.0f);

    // Ra lệnh quay tới góc logic (Độ) đã qua kẹp biên an toàn và cộng bù offset
    void setAngle(float angleDeg);

    // Hàm hỗ trợ chỉnh nhanh offset hoặc giới hạn trong lúc test
    void setOffset(float offsetDeg) { m_offsetDeg = offsetDeg; }
    void setLimits(float minDeg, float maxDeg) { m_minDeg = minDeg; m_maxDeg = maxDeg; }
};
