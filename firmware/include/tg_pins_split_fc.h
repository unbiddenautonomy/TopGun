#pragma once
// GPIO numbers of the XIAO ESP32S3 Sense for TARGET_SPLIT_FC (blueprint 1.2.7).
#define TG_PIN_FC_TX     5    // pad D4, UART1 TX to flight controller RX
#define TG_PIN_FC_RX     6    // pad D5, UART1 RX from flight controller TX
#define TG_PIN_PHYS_RX  44    // pad D7, UART2 RX, controller hook
#define TG_PIN_PHYS_TX  43    // pad D6, UART2 TX, controller hook
#define TG_PIN_I2C_SDA   2    // pad D1, optional forward ToF
#define TG_PIN_I2C_SCL   4    // pad D3, optional forward ToF
#define TG_PIN_SD_SCK    7
#define TG_PIN_SD_MISO   8
#define TG_PIN_SD_MOSI   9
#define TG_PIN_SD_CS    21
