#include "Leg.hpp"
#include <cmath>

// ============================================================================
// PHẦN 1: KHỞI TẠO & CẤU HÌNH TƯ THẾ CHUẨN (Chạy 1 lần lúc cấp nguồn)
// ============================================================================

Leg::Leg(const Servo& coxa, const Servo& femur, const Servo& tibia,
         float mountAngleDeg, float defaultReachFromCoxa, float defaultBodyHeight)
    : m_coxa(coxa), m_femur(femur), m_tibia(tibia) {

    // Tính sẵn sin/cos góc gắn chân γ để tái sử dụng trong vòng lặp 50Hz
    float mountRad = mountAngleDeg * DEG_TO_RAD;
    m_cosMount = cosf(mountRad);
    m_sinMount = sinf(mountRad);

    // Bước 0A: Tính tọa độ đứng nghỉ P_home trong Body Frame
    setHomeStance(defaultReachFromCoxa, defaultBodyHeight);
}

void Leg::setHomeStance(float reachFromCoxa, float bodyHeight) {
    float totalRadius = BODY_RADIUS + reachFromCoxa; // 100 + 110 = 210 mm

    m_homeBodyPos = Vector3D{
        totalRadius * m_cosMount, // x_home = R_total * cos(γ)
        totalRadius * m_sinMount, // y_home = R_total * sin(γ)
        -bodyHeight               // z_home = -H_body
    };
}

// ============================================================================
// PHẦN 2: ĐƯỜNG ỐNG ĐIỀU KHIỂN TỌA ĐỘ (Chạy liên tục mỗi chu kỳ 20ms)
// Luồng dữ liệu: Offset (ΔP) -> Body Frame (P_b) -> Leg Frame (P_l) -> Servo
// ============================================================================

void Leg::setBodyOffset(const Vector3D& offset) {
    // Bước 0B: P_b = P_home + ΔP
    setBodyPosition(m_homeBodyPos + offset);
}

void Leg::setBodyPosition(const Vector3D& bodyPos) {
    // Bước 1: Chuyển Body Frame -> Leg Frame (xoay trục góc γ, dịch gốc -100mm)
    Vector3D localPos;
    localPos.x = (bodyPos.x * m_cosMount + bodyPos.y * m_sinMount) - BODY_RADIUS;
    localPos.y = (-bodyPos.x * m_sinMount + bodyPos.y * m_cosMount);
    localPos.z = bodyPos.z;

    setLocalPosition(localPos);
}

void Leg::setLocalPosition(const Vector3D& localPos) {
    // Giải tọa độ tại trục Coxa ra 3 góc khớp
    JointAngles angles = solveIK(localPos);

    // Ghi góc vào bộ đệm RAM của PCA9685 (chưa flush I2C để đồng bộ cả 6 chân)
    m_coxa.setAngle(angles.coxaDeg);
    m_femur.setAngle(angles.femurDeg);
    m_tibia.setAngle(angles.tibiaDeg);
}

// ============================================================================
// PHẦN 3: LÕI GIẢI ĐỘNG HỌC NGHỊCH 3-DOF (Toán học thuần túy)
// ============================================================================

JointAngles Leg::solveIK(const Vector3D& localPos) const {
    // Bước 2: Bù bán kính mặt cầu mũi chân R_foot = 10mm để lấy tâm cầu Point2
    float zCenter = localPos.z + FOOT_RADIUS;

    // Bước 3: Tính góc Coxa (triệt tiêu y_f = 0) và dịch gốc ra khớp Femur (-L1)
    float coxaRad = atan2f(localPos.y, localPos.x);
    float horizontalDist = sqrtf(localPos.x * localPos.x + localPos.y * localPos.y);
    float r = horizontalDist - L1_COXA;

    // Bước 4: Tính khoảng cách thẳng D từ Femur -> Point2 và kẹp vùng an toàn
    float D = sqrtf(r * r + zCenter * zCenter);
    constexpr float MIN_REACH = 78.5f;                        // Đồng bộ giới hạn Tibia >= -8°
    constexpr float MAX_REACH = (L2_FEMUR + L3_TIBIA) - 0.5f; // 151.5 mm (tránh điểm kỳ dị)
    D = clampf(D, MIN_REACH, MAX_REACH);

    // Bước 5A: Giải tam giác 2D (L2, L3, D) tìm góc Femur (dáng Elbow-Up)
    float alpha1 = atan2f(zCenter, r);
    float cosAlpha2 = (L2_FEMUR * L2_FEMUR + D * D - L3_TIBIA * L3_TIBIA)
                    / (2.0f * L2_FEMUR * D);
    float alpha2 = acosf(clampf(cosAlpha2, -1.0f, 1.0f));
    float femurRad = alpha1 + alpha2;

    // Bước 5B: Tìm góc trong β và trừ góc vát mặc định (63.43°) ra góc lệnh Tibia
    float cosBeta = (L2_FEMUR * L2_FEMUR + L3_TIBIA * L3_TIBIA - D * D)
                  / (2.0f * L2_FEMUR * L3_TIBIA);
    float betaRad = acosf(clampf(cosBeta, -1.0f, 1.0f));

    // Đổi từ radian sang độ để trả về cho tầng Servo
    JointAngles angles;
    angles.coxaDeg  = coxaRad * RAD_TO_DEG;
    angles.femurDeg = femurRad * RAD_TO_DEG;
    angles.tibiaDeg = (betaRad * RAD_TO_DEG) - TIBIA_ZERO_BETA_DEG;
    return angles;
}

// ============================================================================
// PHẦN 4: HÀM PHỤ TRỢ NỘI BỘ
// ============================================================================

float Leg::clampf(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}
