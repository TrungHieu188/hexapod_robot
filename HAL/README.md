# Hexapod_F411 (18-DOF STM32F411 Robot)

Firmware điều khiển robot nhện 6 chân 18 bậc tự do viết bằng C++ OOP trên STM32F411CEU6 Black Pill.

## Phần cứng chính
- **MCU:** STM32F411CEU6 (100MHz)
- **PWM Driver:** 2x PCA9685 (I2C1, địa chỉ `0x40` và `0x41`)
- **Servo:** 18x MG996R
- **Bluetooth:** HC-05 (USART2, 9600 baud) điều khiển qua app *Bluetooth RC Controller*

## Tính năng
- Động học nghịch 3D (Inverse Kinematics) chuẩn hệ tọa độ FLU.
- Dáng đi Tripod Gait 50Hz đồng bộ qua ngắt `TIM3` (20ms).
- Điều khiển 9 hướng (`F, B, L, R, G, I, H, J, S`) và 11 mức tốc độ (`0..9, q`).
