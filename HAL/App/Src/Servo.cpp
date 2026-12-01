#include "Servo.hpp"

Servo::Servo(PCA9685* driver, uint8_t channel,
             float offsetDeg, bool inverted,
             float minDeg, float maxDeg)
    : m_driver(driver), m_channel(channel),
      m_offsetDeg(offsetDeg), m_inverted(inverted),
      m_minDeg(minDeg), m_maxDeg(maxDeg) {}

void Servo::setAngle(float angleDeg) {
    if (m_driver == nullptr) return;

    // BƯỚC 1: Kẹp biên độ xoay logic (Bảo vệ không cho khớp va vào khung cơ khí)
    if (angleDeg < m_minDeg) angleDeg = m_minDeg;
    if (angleDeg > m_maxDeg) angleDeg = m_maxDeg;

    // BƯỚC 2: Xử lý đảo chiều trước, sau đó mới cộng bù lệch lắp ráp (m_offsetDeg)
    // Nhờ thứ tự này, tại angleDeg = 0 độ, việc đổi m_inverted không làm lệch mốc 0 đã cân!
    float physicalAngle = (m_inverted ? -angleDeg : angleDeg) + m_offsetDeg;

    // BƯỚC 3: Quy đổi sang độ rộng xung micro-giây quanh tâm 1500 us
    float pulseUs = CENTER_PULSE_US + (physicalAngle * US_PER_DEG);

    // BƯỚC 4: Chặn cứng lớp bảo vệ cuối cho mạch IC của MG996R (600..2400 us)
    if (pulseUs < MIN_PULSE_US) pulseUs = MIN_PULSE_US;
    if (pulseUs > MAX_PULSE_US) pulseUs = MAX_PULSE_US;

    // BƯỚC 5: Ghi nháp vào bộ đệm RAM của PCA9685
    m_driver->setPulseWidthUs(m_channel, pulseUs);
}
