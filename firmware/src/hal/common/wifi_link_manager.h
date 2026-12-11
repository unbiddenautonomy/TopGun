#pragma once
#include "tg_build.h"
#include <atomic>
#include <cstdint>
#include "esp_event.h"
#include "esp_netif.h"
#include "tg_types.h"

namespace tg {

class WifiLinkManager {                   // topology and settings of 0.2
public:
    struct Config {
        const char* psk;                  // TG_WIFI_PSK, 12 to 63 ASCII characters
        uint8_t     channel;              // WIFI_CHANNEL. 0: auto, else 1 to 13.
        int8_t      tx_power_qdbm;        // WIFI_TX_POWER_QDBM, 8 to 80
        bool        bench_sta;            // BENCH_STA_MODE
        const char* sta_ssid;             // TG_STA_SSID, bench only
        const char* sta_psk;              // TG_STA_PSK, bench only
    };
    Status      begin(const Config& cfg); // blocks for at most 3000 ms, including the 1500 ms channel scan. ERR_IO on any driver error.
    bool        stationConnected() const; // SoftAP: one station associated. Bench: an IP address was obtained.
    int8_t      pollRssi();               // dBm of the peer, 0 when unknown. tg_monitor only.
    Status      setTxPower(int8_t qdbm);  // tg_monitor, when parameter 15 changes
    uint8_t     channel() const;
    bool        benchMode() const;
    uint32_t    disconnectCount() const;
    const char* ssid() const;             // "TOPGUN-" plus 4 hex digits
private:
    static void eventHandler(void* arg, esp_event_base_t base, int32_t id, void* data);   // default event loop task
    uint8_t pickChannel();                // {1, 6, 11} with the lowest summed linear RSSI power
    Config cfg_{}; char ssid_[12] = {}; uint8_t channel_ = 0;
    std::atomic<bool> connected_{false}; std::atomic<uint32_t> disconnects_{0};
};

}  // namespace tg
