#pragma once

#include "RobotTypes.hpp"
#include "Servo.hpp"

class Leg {
private:
    // 3 khớp Servo cấu thành nên 1 chân (OOP Composition)
    Servo m_coxa;
    Servo m_femur;
    Servo m_tibia;

    // Tính sẵn cos/sin góc gắn chân lúc khởi tạo để tiết kiệm CPU khi chạy 50Hz
    float m_cosMount;
    float m_sinMount;

    // Tọa độ đứng nghỉ chuẩn của mũi chân trong Hệ tọa độ Thân (Body Frame)
    Vector3D m_homeBodyPos;

    // Thông số cơ khí cố định trích xuất từ bản vẽ SolidWorks (đơn vị: mm và độ)
    static constexpr float BODY_RADIUS         = 100.0f; // Bán kính vòng trục Coxa (D = 200mm)
    static constexpr float L1_COXA             = 40.0f;  // Coxa -> Femur
    static constexpr float L2_FEMUR            = 62.0f;  // Femur -> Tibia
    static constexpr float L3_TIBIA            = 90.0f;  // Tibia Axis1 -> Tâm cầu Point2
    static constexpr float FOOT_RADIUS         = 10.0f;  // Bán kính chỏm cầu đầu mũi chân
    static constexpr float TIBIA_ZERO_BETA_DEG = 63.43f; // 90.0 - 26.57 (góc vát cố hữu của khop3new1)

    // Hàm kẹp giá trị bảo vệ hàm acosf không bao giờ nhận ngoài [-1, 1] gây lỗi NaN
    static float clampf(float val, float minVal, float maxVal);

public:
    // mountAngleDeg: +30, +90, +150 (3 chân Trái) | -30, -90, -150 (3 chân Phải)
    Leg(const Servo& coxa, const Servo& femur, const Servo& tibia,
        float mountAngleDeg,
        float defaultReachFromCoxa = 110.0f,
        float defaultBodyHeight    = 90.0f);

    // Đổi tư thế đứng nghỉ (tầm với tính từ trục Coxa và chiều cao gầm tính từ mặt đất)
    void setHomeStance(float reachFromCoxa, float bodyHeight);

    // Bộ giải Động học nghịch thuần toán học (nhận tọa độ Leg-Local, trả về 3 góc Độ)
    JointAngles solveIK(const Vector3D& localPos) const;

    // 1. Điều khiển bằng tọa độ cục bộ tính từ trục Coxa (dùng khi test riêng từng chân)
    void setLocalPosition(const Vector3D& localPos);

    // 2. Điều khiển bằng tọa độ tuyệt đối trong Hệ tọa độ Thân (dùng cho tầng Hexapod)
    void setBodyPosition(const Vector3D& bodyPos);

    // 3. Điều khiển bằng độ lệch (offset) so với vị trí đứng nghỉ Home (dùng cho tầng Gait)
    // Ví dụ: {+30, 0, 0} = bước tới trước 30mm; {0, 0, +30} = nhấc thẳng chân lên 30mm
    void setBodyOffset(const Vector3D& offset);

    // Lấy tọa độ đứng nghỉ hiện tại trong Body Frame
    Vector3D getHomeBodyPos() const { return m_homeBodyPos; }
};
