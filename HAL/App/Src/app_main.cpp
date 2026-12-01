#include "app_main.h"
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "RobotTypes.hpp"
#include "PCA9685.hpp"
#include "Servo.hpp"
#include "Leg.hpp"
#include "Gait.hpp"
#include "HC05.hpp"
#include <cmath>

// ============================================================================
// THÔNG SỐ TỐC ĐỘ TỐI ĐA (100% - Ký tự 'q')
// ============================================================================
constexpr float MAX_STEP_X_MM    = 50.0f; // Sải bước tối đa (mm)
constexpr float MAX_TURN_DEG     = 16.0f; // Góc xoay tối đa mỗi nhịp (độ)
constexpr float MIN_CYCLE_SEC    = 1.0f;  // Chu kỳ nhanh nhất an toàn cho MG996R (giây)
constexpr float STEP_HEIGHT_MM   = 28.0f; // Độ cao nhấc chân cố định (mm)

// ============================================================================
// KHỞI TẠO PHẦN CỨNG & BIẾN TRẠNG THÁI
// ============================================================================
static PCA9685 pcaLeft(&hi2c1, 0x40);  // Mạch Trái: kênh 0..8
static PCA9685 pcaRight(&hi2c1, 0x41); // Mạch Phải: kênh 7..15
static HC05    bt(&huart2);            // Module Bluetooth HC-05 trên USART2

static volatile bool isTick20ms = false;

// Biến lưu trạng thái độc lập giữa Hướng đi và Tốc độ
static char  currentMoveCmd    = 'S';   // Mặc định đứng yên
static float currentSpeedScale = 0.5f;  // Mặc định 50% tốc độ khi mới bật nguồn

// Bảng thông số hiệu chuẩn 18 servo
static Servo servos[18] = {
    // --- CHÂN 0: TRÁI TRƯỚC (+30°) ---
    Servo(&pcaLeft,   8,   0.0f, false, -45.0f, 45.0f),
    Servo(&pcaLeft,   7,  -8.0f, true,  -60.0f, 60.0f),
    Servo(&pcaLeft,   6,  10.0f, true,   -5.0f, 60.0f),

    // --- CHÂN 1: TRÁI GIỮA (+90°) ---
    Servo(&pcaLeft,   5,  -4.0f, false, -45.0f, 45.0f),
    Servo(&pcaLeft,   4,  -5.0f, true,  -60.0f, 60.0f),
    Servo(&pcaLeft,   3,   7.0f, true,   -5.0f, 60.0f),

    // --- CHÂN 2: TRÁI SAU (+150°) ---
    Servo(&pcaLeft,   2,  -3.0f, false, -45.0f, 45.0f),
    Servo(&pcaLeft,   1, -10.0f, true,  -60.0f, 60.0f),
    Servo(&pcaLeft,   0,  -1.0f, true,   -5.0f, 60.0f),

    // --- CHÂN 3: PHẢI TRƯỚC (-30°) ---
    Servo(&pcaRight,  7,  15.0f, false, -45.0f, 45.0f),
    Servo(&pcaRight,  8,  12.0f, true,  -60.0f, 60.0f),
    Servo(&pcaRight,  9,   8.0f, true,   -5.0f, 60.0f),

    // --- CHÂN 4: PHẢI GIỮA (-90°) ---
    Servo(&pcaRight, 10,   8.0f, false, -45.0f, 45.0f),
    Servo(&pcaRight, 11,   5.0f, true,  -60.0f, 60.0f),
    Servo(&pcaRight, 12,   7.0f, true,   -5.0f, 60.0f),

    // --- CHÂN 5: PHẢI SAU (-150°) ---
    Servo(&pcaRight, 13,  11.0f, false, -45.0f, 45.0f),
    Servo(&pcaRight, 14,   7.0f, true,  -60.0f, 60.0f),
    Servo(&pcaRight, 15,  14.0f, true,   -5.0f, 60.0f)
};

static Leg legs[6] = {
    Leg(servos[0],  servos[1],  servos[2],   +30.0f, 110.0f, 90.0f),
    Leg(servos[3],  servos[4],  servos[5],   +90.0f, 110.0f, 90.0f),
    Leg(servos[6],  servos[7],  servos[8],  +150.0f, 110.0f, 90.0f),
    Leg(servos[9],  servos[10], servos[11],  -30.0f, 110.0f, 90.0f),
    Leg(servos[12], servos[13], servos[14],  -90.0f, 110.0f, 90.0f),
    Leg(servos[15], servos[16], servos[17], -150.0f, 110.0f, 90.0f)
};

static Gait gait(STEP_HEIGHT_MM, 1.4f);

// ============================================================================
// HÀM NGẮT HAL (CẦU NỐI C -> C++)
// ============================================================================
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3) {
        isTick20ms = true;
    }
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    bt.onRxComplete(huart);
}

// ============================================================================
// HÀM PHỤ TRỢ
// ============================================================================
static void flushBoth() {
    pcaLeft.flush();
    pcaRight.flush();
}

static void updateControlFromBluetooth(char rawCmd) {
    // 1. Phân loại ký tự: Nhóm TỐC ĐỘ (0..9, q)
    if (rawCmd >= '0' && rawCmd <= '9') {
        currentSpeedScale = static_cast<float>(rawCmd - '0') * 0.1f; // 0.0 -> 0.9
    } else if (rawCmd == 'q') {
        currentSpeedScale = 1.0f; // 100%
    }
    // 2. Phân loại ký tự: Nhóm HƯỚNG DI CHUYỂN (F, B, L, R, G, I, H, J, S)
    else if (rawCmd == 'F' || rawCmd == 'B' || rawCmd == 'L' || rawCmd == 'R' ||
             rawCmd == 'G' || rawCmd == 'I' || rawCmd == 'H' || rawCmd == 'J' ||
             rawCmd == 'S') {
        currentMoveCmd = rawCmd;
    }

    // 3. Nếu Speed = 0 hoặc lệnh Stop ('S') -> Dừng robot
    if (currentSpeedScale < 0.05f || currentMoveCmd == 'S') {
        gait.setCommand(0.0f, 0.0f, 0.0f);
        return;
    }

    // 4. Chia đều tỷ lệ tốc độ cho sải chân và tốc độ vung chân bằng căn bậc hai
    float factor = sqrtf(currentSpeedScale);

    float stepX = MAX_STEP_X_MM * factor;
    float turn  = MAX_TURN_DEG  * factor;
    float cycle = MIN_CYCLE_SEC / factor;

    gait.setStepParams(STEP_HEIGHT_MM, cycle);

    // 5. Áp dụng 9 hướng điều khiển theo chuẩn FLU (+X tiến, +Yaw rẽ trái)
    switch (currentMoveCmd) {
        case 'F': // Tiến thẳng
            gait.setCommand(+stepX, 0.0f, 0.0f);
            break;
        case 'B': // Lùi thẳng
            gait.setCommand(-stepX, 0.0f, 0.0f);
            break;
        case 'L': // Xoay tại chỗ sang trái (+Yaw)
            gait.setCommand(0.0f, 0.0f, +turn);
            break;
        case 'R': // Xoay tại chỗ sang phải (-Yaw)
            gait.setCommand(0.0f, 0.0f, -turn);
            break;
        case 'G': // Vừa tiến vừa rẽ trái (Forward Left)
            gait.setCommand(+stepX * 0.75f, 0.0f, +turn * 0.75f);
            break;
        case 'I': // Vừa tiến vừa rẽ phải (Forward Right)
            gait.setCommand(+stepX * 0.75f, 0.0f, -turn * 0.75f);
            break;
        case 'H': // Vừa lùi vừa rẽ trái (Back Left)
            gait.setCommand(-stepX * 0.75f, 0.0f, -turn * 0.75f);
            break;
        case 'J': // Vừa lùi vừa rẽ phải (Back Right)
            gait.setCommand(-stepX * 0.75f, 0.0f, +turn * 0.75f);
            break;
        default:
            gait.setCommand(0.0f, 0.0f, 0.0f);
            break;
    }
}

// ============================================================================
// CHƯƠNG TRÌNH CHÍNH (GỌI TỪ main.c)
// ============================================================================
extern "C" void App_Init(void) {
    pcaLeft.init();
    pcaRight.init();
    bt.init();

    // Đưa cả 6 chân về tư thế đứng nghỉ chuẩn và giữ ổn định 1.5s
    for (int i = 0; i < 6; ++i) {
        legs[i].setBodyOffset(Vector3D{0.0f, 0.0f, 0.0f});
    }
    flushBoth();
    HAL_Delay(1500);

    // Cấu hình dáng đi Tripod mặc định
    gait.setGait(GaitType::TRIPOD);
    gait.setStepParams(STEP_HEIGHT_MM, 1.4f);

    // Bắt đầu đếm nhịp 20ms sau khi robot đã đứng vững
    HAL_TIM_Base_Start_IT(&htim3);
}

extern "C" void App_Loop(void) {
    if (!isTick20ms) {
        return;
    }
    isTick20ms = false;

    // Cập nhật hướng & tốc độ từ HC-05
    updateControlFromBluetooth(bt.getLastCommand());

    // Chạy động học và xuất xung đồng bộ
    gait.update(0.02f);
    for (int i = 0; i < 6; ++i) {
        Vector3D offset = gait.computeLegOffset(i, legs[i].getHomeBodyPos());
        legs[i].setBodyOffset(offset);
    }
    flushBoth();
}
