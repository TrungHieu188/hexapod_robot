#ifndef GAIT_HPP
#define GAIT_HPP

#include <cstdint>
#include "RobotTypes.hpp"

// Các chế độ dáng đi (sau này chỉ cần mở comment hoặc thêm mới vào đây)
enum class GaitType : uint8_t {
    TRIPOD = 0
    // RIPPLE = 1,
    // WAVE   = 2
};

class Gait {
public:
    Gait(float stepHeightMm = 25.0f, float cyclePeriodSec = 1.4f);

    // Chọn dáng đi (mặc định là TRIPOD)
    void setGait(GaitType type);

    // Chỉnh độ cao nhấc chân (mm) và chu kỳ 1 vòng (giây)
    void setStepParams(float stepHeightMm, float cyclePeriodSec);

    // Đặt lệnh di chuyển theo chuẩn FLU: tiến/lùi (mm), ngang (mm), xoay (độ)
    void setCommand(float stepX_mm, float stepY_mm, float turnDeg);

    // Cập nhật đồng hồ pha theo bước thời gian dtSec (0.02f cho 50Hz)
    void update(float dtSec);

    // Reset pha về 0
    void resetPhase();

    // Tính độ lệch ΔP (Body Frame) cho chân legIndex (0..5)
    Vector3D computeLegOffset(uint8_t legIndex, const Vector3D& homeBodyPos) const;

private:
    bool isMoving() const;
    static float clampf(float val, float minVal, float maxVal);

    GaitType m_type;
    float    m_dutyFactor;      // Tỷ lệ chạm đất (Tripod = 0.50f)
    float    m_phaseOffsets[6]; // Độ lệch pha của 6 chân [0..1)

    float    m_stepHeight;      // Chiều cao nhấc chân (mm)
    float    m_cyclePeriod;     // Chu kỳ 1 vòng pha (giây)

    float    m_stepX;           // Sải bước trục X (mm)
    float    m_stepY;           // Sải bước trục Y (mm)
    float    m_turnRad;         // Góc xoay mỗi nhịp (rad)

    float    m_phase;           // Pha tổng chạy tuần hoàn [0.0f .. 1.0f)
};

#endif // GAIT_HPP
