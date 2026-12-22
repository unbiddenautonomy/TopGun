#pragma once
// Target and feature guards (blueprint 5.3). First include of every file outside core/.

#if defined(TARGET_SPLIT_FC) && defined(TARGET_SINGLE_ESP32)
#error "Define exactly one of TARGET_SPLIT_FC and TARGET_SINGLE_ESP32"
#endif
#if !defined(TARGET_SPLIT_FC) && !defined(TARGET_SINGLE_ESP32) && !defined(TG_HOST_BUILD)
#error "Define TARGET_SPLIT_FC or TARGET_SINGLE_ESP32, or TG_HOST_BUILD for host tests"
#endif
#if defined(TARGET_SPLIT_FC) && defined(TG_SRCSET_SINGLE_ESP32)
#error "TARGET_SPLIT_FC was built with the single_esp32 source set"
#endif
#if defined(TARGET_SINGLE_ESP32) && defined(TG_SRCSET_SPLIT_FC)
#error "TARGET_SINGLE_ESP32 was built with the split_fc source set"
#endif

#if defined(TARGET_SINGLE_ESP32)
#define TG_HAS_ONBOARD_CONTROL 1
#define TG_TARGET_TYPE 2
#elif defined(TARGET_SPLIT_FC)
#define TG_HAS_ONBOARD_CONTROL 0
#define TG_TARGET_TYPE 1
#endif

#ifndef TG_FEATURE_SD
#define TG_FEATURE_SD 0
#endif
#ifndef TG_FEATURE_PHYS_CTRL
#define TG_FEATURE_PHYS_CTRL 0
#endif
#if defined(TARGET_SINGLE_ESP32) && TG_FEATURE_SD
#error "TG_FEATURE_SD is unavailable on TARGET_SINGLE_ESP32: the IMU uses the microSD pads"
#endif
#ifndef TG_FEATURE_TOF
#define TG_FEATURE_TOF 0
#endif
#if defined(TARGET_SINGLE_ESP32) && TG_FEATURE_TOF
#error "TG_FEATURE_TOF (option I-9) is unavailable on TARGET_SINGLE_ESP32: GPIO2 is the IMU chip select and GPIO4 drives motor 1"
#endif

// Bench-check web page (I-27). On by default: it runs only on the ground with no app in contact.
#ifndef TG_FEATURE_WEB
#define TG_FEATURE_WEB 1
#endif

#define TG_ESC_DSHOT300 1
#ifndef TG_ESC_PROTOCOL
#define TG_ESC_PROTOCOL TG_ESC_DSHOT300
#endif
#if TG_ESC_PROTOCOL != TG_ESC_DSHOT300
#error "Only DShot300 is implemented"
#endif
