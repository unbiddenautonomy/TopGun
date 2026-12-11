#pragma once
// GPIO numbers of the XIAO ESP32S3 Sense for TARGET_SINGLE_ESP32 (blueprint 1.2.8).
#define TG_PIN_VBAT_ADC  1    // pad D0, ADC1 channel 0
#define TG_PIN_IMU_CS    2    // pad D1
#define TG_PIN_IMU_INT   3    // pad D2
#define TG_PIN_M1        4    // pad D3, rear right, CW
#define TG_PIN_M2        5    // pad D4, front right, CCW
#define TG_PIN_M3        6    // pad D5, rear left, CCW
#define TG_PIN_M4       44    // pad D7, front left, CW
#define TG_PIN_PHYS_RX  43    // pad D6, UART1 RX, controller hook
#define TG_PIN_IMU_SCK   7    // pad D8
#define TG_PIN_IMU_MISO  8    // pad D9
#define TG_PIN_IMU_MOSI  9    // pad D10
#define TG_PIN_LED      21
