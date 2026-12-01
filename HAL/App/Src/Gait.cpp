#include "Gait.hpp"
#include <cmath>

// ============================================================================
// PHẦN 1: KHỞI TẠO & CẤU HÌNH DÁNG ĐI
// ============================================================================

Gait::Gait(float stepHeightMm, float cyclePeriodSec)
    : m_type(GaitType::TRIPOD),
      m_dutyFactor(0.50f),
      m_stepHeight(stepHeightMm),
      m_cyclePeriod(cyclePeriodSec),
      m_stepX(0.0f),
      m_stepY(0.0f),
      m_turnRad(0.0f),
      m_phase(0.0f) {

    setGait(GaitType::TRIPOD);
}

void Gait::setGait(GaitType type) {
    m_type = type;

    // Thứ tự chân: [0:FL, 1:ML, 2:RL, 3:FR, 4:MR, 5:RR]
    switch (type) {
        case GaitType::TRIPOD:
        default:
            m_dutyFactor      = 0.50f; // 50% chạm đất, 50% nhấc chân
            m_phaseOffsets[0] = 0.0f;  // Nhóm A: 0, 2, 4
            m_phaseOffsets[1] = 0.5f;  // Nhóm B: 1, 3, 5
            m_phaseOffsets[2] = 0.0f;
            m_phaseOffsets[3] = 0.5f;
            m_phaseOffsets[4] = 0.0f;
            m_phaseOffsets[5] = 0.5f;
            break;

        // Sau này muốn thêm RIPPLE hoặc WAVE chỉ cần thêm case ở đây
    }
}

void Gait::setStepParams(float stepHeightMm, float cyclePeriodSec) {
    m_stepHeight  = clampf(stepHeightMm, 5.0f, 35.0f);
    m_cyclePeriod = clampf(cyclePeriodSec, 0.4f, 6.0f);
}

void Gait::setCommand(float stepX_mm, float stepY_mm, float turnDeg) {
    m_stepX   = clampf(stepX_mm, -50.0f, 50.0f);
    m_stepY   = clampf(stepY_mm, -50.0f, 50.0f);
    m_turnRad = clampf(turnDeg,  -20.0f, 20.0f) * DEG_TO_RAD;
}

void Gait::resetPhase() {
    m_phase = 0.0f;
}

// ============================================================================
// PHẦN 2: CẬP NHẬT PHA & TÍNH QUỸ ĐẠO (Chạy mỗi 20ms)
// ============================================================================

void Gait::update(float dtSec) {
    if (!isMoving()) {
        m_phase = 0.0f;
        return;
    }

    m_phase += dtSec / m_cyclePeriod;
    if (m_phase >= 1.0f) {
        m_phase -= 1.0f;
    }
}

Vector3D Gait::computeLegOffset(uint8_t legIndex, const Vector3D& homeBodyPos) const {
    if (legIndex >= 6 || !isMoving()) {
        return Vector3D{0.0f, 0.0f, 0.0f};
    }

    // 1. Tính pha cục bộ u trong [0.0f, 1.0f) của riêng chân này
    float u = m_phase + m_phaseOffsets[legIndex];
    if (u >= 1.0f) {
        u -= 1.0f;
    }

    // 2. Chia 2 pha: Swing (nhấc) và Stance (chạm sàn)
    float swingRatio = 1.0f - m_dutyFactor;
    float k = 0.0f; // Vị trí ngang chuẩn hóa [-0.5 .. +0.5]
    float z = 0.0f; // Độ cao nhấc chân (mm)

    if (u < swingRatio) {
        // Pha SWING: nhấc cung sin, vung tới trước theo cosin êm
        float s = u / swingRatio;
        k = -0.5f * cosf(PI_VAL * s);
        z = m_stepHeight * sinf(PI_VAL * s);
    } else {
        // Pha STANCE: bám sàn kéo lùi tuyến tính đẩy thân tiến lên
        float s = (u - swingRatio) / m_dutyFactor;
        k = 0.5f - s;
        z = 0.0f;
    }

    // 3. Thành phần tịnh tiến
    float dx = k * m_stepX;
    float dy = k * m_stepY;

    // 4. Thành phần xoay tại chỗ quanh tâm thân (Yaw)
    if (fabsf(m_turnRad) > 1e-4f) {
        float angle = k * m_turnRad;
        float cosA  = cosf(angle);
        float sinA  = sinf(angle);
        dx += (homeBodyPos.x * cosA - homeBodyPos.y * sinA) - homeBodyPos.x;
        dy += (homeBodyPos.x * sinA + homeBodyPos.y * cosA) - homeBodyPos.y;
    }

    return Vector3D{dx, dy, z};
}

// ============================================================================
// PHẦN 3: HÀM PHỤ TRỢ NỘI BỘ
// ============================================================================

bool Gait::isMoving() const {
    return (fabsf(m_stepX) > 0.5f) ||
           (fabsf(m_stepY) > 0.5f) ||
           (fabsf(m_turnRad) > (0.5f * DEG_TO_RAD));
}

float Gait::clampf(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}
