#ifndef HC05_HPP
#define HC05_HPP

#include "usart.h"
#include <cstdint>

class HC05 {
public:
    explicit HC05(UART_HandleTypeDef* huart);

    // Kích hoạt ngắt nhận byte đầu tiên (gọi trong App_Init)
    void init();

    // Gọi bên trong HAL_UART_RxCpltCallback (từ app_main.cpp)
    void onRxComplete(UART_HandleTypeDef* huart);

    // Đọc ký tự lệnh mới nhất nhận được ('F', 'B', 'L', 'R', 'S'...)
    char getLastCommand() const;

private:
    UART_HandleTypeDef* m_huart;
    uint8_t             m_rxByte;
    volatile char       m_lastCmd;
};

#endif // HC05_HPP
