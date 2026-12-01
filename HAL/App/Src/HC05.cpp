#include "HC05.hpp"

HC05::HC05(UART_HandleTypeDef* huart)
    : m_huart(huart), m_rxByte(0), m_lastCmd('S') {}

void HC05::init() {
    // Bắt đầu lắng nghe 1 byte qua ngắt UART
    HAL_UART_Receive_IT(m_huart, &m_rxByte, 1);
}

void HC05::onRxComplete(UART_HandleTypeDef* huart) {
    if (huart->Instance == m_huart->Instance) {
        m_lastCmd = static_cast<char>(m_rxByte);

        // Kích hoạt lại ngắt để nhận byte tiếp theo
        HAL_UART_Receive_IT(m_huart, &m_rxByte, 1);
    }
}

char HC05::getLastCommand() const {
    return m_lastCmd;
}
