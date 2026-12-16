#include "app.h"
#include "main.h"
#include "usart.h"
#include "modbus/slave.hpp"

namespace {

constexpr size_t kBufSize = 256;
uint8_t rx_buf[kBufSize];
uint8_t tx_buf[kBufSize];
volatile uint16_t rx_len = 0;
volatile bool rx_ready = false;
volatile bool tx_done  = false;

class DemoBank final : public modbus::IRegisterBank {
public:
    bool read(uint16_t reg, uint16_t& v) override {
        switch (reg) {
            case 0: v = static_cast<uint16_t>(HAL_GetTick() / 1000); return true;   // uptime [s]
            case 1: v = (HAL_GPIO_ReadPin(LD2_GPIO_Port, LD2_Pin) == GPIO_PIN_SET); return true;
            default: return false;
        }
    }
    bool write(uint16_t reg, uint16_t v) override {
        if (reg != 1) return false;                                                  // 1 = LED
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, v ? GPIO_PIN_SET : GPIO_PIN_RESET);
        return true;
    }
};

DemoBank bank;
modbus::Slave slave{1, bank};

void start_rx() {
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_buf, kBufSize);
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);   // half-transfer nepotrebujeme
}

void send(const uint8_t* data, uint16_t len) {
    HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);   // driver ON
    HAL_UART_Transmit_DMA(&huart2, data, len);
}

}  // namespace

extern "C" {

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t size) {
    if (huart == &huart2) { rx_len = size; rx_ready = true; }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
    if (huart == &huart2) {
        HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);  // driver OFF
        tx_done = true;
    }
}

void app_main(void) {
    start_rx();
    for (;;) {
        if (rx_ready) {
            rx_ready = false;
            const size_t n = slave.process(rx_buf, rx_len, tx_buf, sizeof tx_buf);
            if (n) send(tx_buf, static_cast<uint16_t>(n));
            else   start_rx();
        }
        if (tx_done) { tx_done = false; start_rx(); }
    }
}

}  // extern "C"