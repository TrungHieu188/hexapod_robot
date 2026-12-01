#include "PCA9685.hpp"
#include <cmath>

// Địa chỉ các thanh ghi nội bộ của IC PCA9685 (tra từ Datasheet)
constexpr uint8_t REG_MODE1      = 0x00;
constexpr uint8_t REG_PRESCALE   = 0xFE;
constexpr uint8_t REG_LED0_ON_L  = 0x06;

// Các bit điều khiển trong thanh ghi MODE1
constexpr uint8_t MODE1_SLEEP    = 0x10; // Bit 4: Đưa IC vào chế độ ngủ để đổi tần số
constexpr uint8_t MODE1_AI       = 0x20; // Bit 5: Auto-Increment (tự tăng địa chỉ thanh ghi)
constexpr uint8_t MODE1_RESTART  = 0x80; // Bit 7: Khởi động lại bộ tạo xung PWM

// 1. Định nghĩa Constructor
PCA9685::PCA9685(I2C_HandleTypeDef* hi2c, uint8_t addr7Bit)
    : m_hi2c(hi2c), m_devAddr(static_cast<uint8_t>(addr7Bit << 1)) {
    // Xóa sạch bộ đệm RAM về 0 ngay khi đối tượng vừa sinh ra
    for (int i = 0; i < 64; ++i) {
        m_regBuffer[i] = 0;
    }
}

// 2. Định nghĩa hàm khởi tạo phần cứng PCA9685
bool PCA9685::init(float freqHz) {
    if (m_hi2c == nullptr) return false;

    // Bước A: Đưa PCA9685 vào chế độ SLEEP (Bắt buộc phải Sleep mới sửa được thanh ghi PRESCALE)
    uint8_t sleepMode = MODE1_SLEEP;
    if (HAL_I2C_Mem_Write(m_hi2c, m_devAddr, REG_MODE1, I2C_MEMADD_SIZE_8BIT, &sleepMode, 1, 10) != HAL_OK) {
        return false; // Trả về false ngay nếu đứt dây I2C hoặc sai địa chỉ mạch
    }

    // Bước B: Tính và ghi hệ số chia tần số (Prescale) từ xung gốc 25MHz của PCA9685
    // Công thức Datasheet: prescale = round(25,000,000 / (4096 * freqHz)) - 1
    float prescaleVal = roundf(25000000.0f / (4096.0f * freqHz)) - 1.0f;
    uint8_t prescale = static_cast<uint8_t>(prescaleVal);
    if (HAL_I2C_Mem_Write(m_hi2c, m_devAddr, REG_PRESCALE, I2C_MEMADD_SIZE_8BIT, &prescale, 1, 10) != HAL_OK) {
        return false;
    }

    // Bước C: Đánh thức IC dậy (bỏ bit SLEEP) và bật chế độ Auto-Increment (MODE1_AI)
    uint8_t wakeMode = MODE1_AI;
    if (HAL_I2C_Mem_Write(m_hi2c, m_devAddr, REG_MODE1, I2C_MEMADD_SIZE_8BIT, &wakeMode, 1, 10) != HAL_OK) {
        return false;
    }
    HAL_Delay(1); // Đợi bộ dao động thạch anh nội của PCA9685 ổn định (tối thiểu 500us)

    // Bước D: Bật bit RESTART kèm Auto-Increment để IC bắt đầu xuất xung PWM
    uint8_t restartMode = MODE1_RESTART | MODE1_AI;
    if (HAL_I2C_Mem_Write(m_hi2c, m_devAddr, REG_MODE1, I2C_MEMADD_SIZE_8BIT, &restartMode, 1, 10) != HAL_OK) {
        return false;
    }

    return true;
}

// 3. Định nghĩa hàm quy đổi độ rộng xung (us) và lưu vào bộ đệm RAM
void PCA9685::setPulseWidthUs(uint8_t channel, float pulseUs) {
    if (channel > 15) return; // Bảo vệ tràn mảng nếu truyền kênh > 15

    // Ở tần số 50Hz, 1 chu kỳ = 20,000 micro-giây được chia thành 4096 bậc (0..4095)
    uint16_t offTicks = static_cast<uint16_t>((pulseUs * 4096.0f) / 20000.0f);
    if (offTicks > 4095) offTicks = 4095;

    // Tính vị trí byte bắt đầu của kênh đó trong mảng 64-byte (mỗi kênh chiếm 4 byte)
    uint8_t idx = channel * 4;

    // Xung bật lên mức CAO ngay tại thời điểm 0 (ON = 0)
    m_regBuffer[idx + 0] = 0x00;                  // LEDn_ON_L
    m_regBuffer[idx + 1] = 0x00;                  // LEDn_ON_H

    // Xung hạ xuống mức THẤP tại thời điểm offTicks (Tách số 12-bit thành 2 byte)
    m_regBuffer[idx + 2] = offTicks & 0xFF;       // LEDn_OFF_L (8 bit thấp)
    m_regBuffer[idx + 3] = (offTicks >> 8) & 0x0F;// LEDn_OFF_H (4 bit cao)
}

// 4. Định nghĩa hàm đẩy toàn bộ 64-byte xuống phần cứng
bool PCA9685::flush() {
    if (m_hi2c == nullptr) return false;

    // Ghi liên tiếp 64 bytes bắt đầu từ thanh ghi LED0_ON_L (0x06)
    return (HAL_I2C_Mem_Write(m_hi2c, m_devAddr, REG_LED0_ON_L,
                              I2C_MEMADD_SIZE_8BIT, m_regBuffer, 64, 10) == HAL_OK);
}
