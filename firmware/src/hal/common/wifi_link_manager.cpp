#include "tg_build.h"
#include "wifi_link_manager.h"
#include <cstdio>
#include <cstring>
#include "esp_mac.h"
#include "esp_wifi.h"
#include "hal_policy.h"
#include "lwip/ip4_addr.h"
#include "dhcpserver/dhcpserver.h"

#ifndef TG_WIFI_PSK
#error "TG_WIFI_PSK is undefined: copy firmware/secrets.example.ini to firmware/secrets.ini and set wifi_psk"
#endif
// sizeof includes the terminating zero: 12 characters need 13 bytes.
static_assert(sizeof(TG_WIFI_PSK) >= 13, "wifi_psk in secrets.ini must have at least 12 characters");
static_assert(sizeof(TG_WIFI_PSK) <= 64, "wifi_psk in secrets.ini must have at most 63 characters");

namespace tg {

namespace {
constexpr uint32_t kScanTotalMs = 1500;
constexpr uint32_t kScanPerChannelMs = kScanTotalMs / 13;   // 13 channels in country IN
constexpr uint16_t kMaxScanRecords = 32;
wifi_ap_record_t g_scan_records[kMaxScanRecords];          // static: the scan runs once, in begin()

bool ok(esp_err_t e) { return e == ESP_OK; }
}  // namespace

void WifiLinkManager::eventHandler(void* arg, esp_event_base_t base, int32_t id, void*) {
    auto* self = static_cast<WifiLinkManager*>(arg);
    if (base == WIFI_EVENT) {
        switch (id) {
            case WIFI_EVENT_AP_STACONNECTED: self->connected_.store(true); break;
            case WIFI_EVENT_AP_STADISCONNECTED:
                self->connected_.store(false);
                self->disconnects_.fetch_add(1);
                break;
            case WIFI_EVENT_STA_START: esp_wifi_connect(); break;
            case WIFI_EVENT_STA_DISCONNECTED:
                self->connected_.store(false);
                self->disconnects_.fetch_add(1);
                esp_wifi_connect();
                break;
            default: break;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        self->connected_.store(true);
    }
}

uint8_t WifiLinkManager::pickChannel() {
    // Station mode only for the scan, so the access point never beacons on a channel it is about to leave.
    if (!ok(esp_wifi_set_mode(WIFI_MODE_STA)) || !ok(esp_wifi_start())) return 1;
    wifi_scan_config_t sc{};
    sc.show_hidden = true;
    sc.scan_type = WIFI_SCAN_TYPE_PASSIVE;
    sc.scan_time.passive = kScanPerChannelMs;
    uint16_t n = kMaxScanRecords;
    uint8_t ch[kMaxScanRecords];
    int8_t rssi[kMaxScanRecords];
    size_t count = 0;
    if (ok(esp_wifi_scan_start(&sc, true)) && ok(esp_wifi_scan_get_ap_records(&n, g_scan_records))) {
        for (uint16_t i = 0; i < n; ++i) {
            ch[count] = g_scan_records[i].primary;
            rssi[count] = g_scan_records[i].rssi;
            ++count;
        }
    }
    esp_wifi_clear_ap_list();
    esp_wifi_stop();
    return pickQuietChannel(ch, rssi, count);
}

Status WifiLinkManager::begin(const Config& cfg) {
    cfg_ = cfg;
    if (!ok(esp_netif_init())) return Status::ERR_IO;
    const esp_err_t loop_err = esp_event_loop_create_default();
    if (loop_err != ESP_OK && loop_err != ESP_ERR_INVALID_STATE) return Status::ERR_IO;

    esp_netif_t* netif = cfg.bench_sta ? esp_netif_create_default_wifi_sta() : esp_netif_create_default_wifi_ap();
    if (netif == nullptr) return Status::ERR_IO;

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (!ok(esp_wifi_init(&init))) return Status::ERR_IO;
    if (!ok(esp_wifi_set_storage(WIFI_STORAGE_RAM))) return Status::ERR_IO;   // Wi-Fi never writes flash
    if (!ok(esp_wifi_set_country_code("IN", false))) return Status::ERR_IO;
    if (!ok(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &eventHandler, this, nullptr)) ||
        !ok(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &eventHandler, this, nullptr)))
        return Status::ERR_IO;

    uint8_t mac[6] = {};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    std::snprintf(ssid_, sizeof ssid_, "TOPGUN-%02X%02X", mac[4], mac[5]);

    if (cfg.bench_sta) {
        channel_ = 0;
        wifi_config_t sta{};
        std::strncpy(reinterpret_cast<char*>(sta.sta.ssid), cfg.sta_ssid, sizeof sta.sta.ssid - 1);
        std::strncpy(reinterpret_cast<char*>(sta.sta.password), cfg.sta_psk, sizeof sta.sta.password - 1);
        sta.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        if (!ok(esp_wifi_set_mode(WIFI_MODE_STA)) || !ok(esp_wifi_set_config(WIFI_IF_STA, &sta)) ||
            !ok(esp_wifi_set_ps(WIFI_PS_NONE)) || !ok(esp_wifi_start()))
            return Status::ERR_IO;
        return setTxPower(cfg.tx_power_qdbm);
    }

    channel_ = (cfg.channel >= 1 && cfg.channel <= 13) ? cfg.channel : pickChannel();

    // DHCP pool 192.168.4.2 to 192.168.4.4. The drone keeps the default 192.168.4.1/24.
    esp_netif_dhcps_stop(netif);
    dhcps_lease_t lease{};
    lease.enable = true;
    IP4_ADDR(&lease.start_ip, 192, 168, 4, 2);
    IP4_ADDR(&lease.end_ip, 192, 168, 4, 4);
    if (!ok(esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET, ESP_NETIF_REQUESTED_IP_ADDRESS, &lease, sizeof lease)))
        return Status::ERR_IO;
    if (esp_netif_dhcps_start(netif) != ESP_OK) return Status::ERR_IO;

    wifi_config_t ap{};
    std::memcpy(ap.ap.ssid, ssid_, std::strlen(ssid_));
    ap.ap.ssid_len = static_cast<uint8_t>(std::strlen(ssid_));
    std::strncpy(reinterpret_cast<char*>(ap.ap.password), cfg.psk, sizeof ap.ap.password - 1);
    ap.ap.channel = channel_;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.pairwise_cipher = WIFI_CIPHER_TYPE_CCMP;
    ap.ap.max_connection = 1;
    ap.ap.beacon_interval = 100;
    if (!ok(esp_wifi_set_mode(WIFI_MODE_AP)) || !ok(esp_wifi_set_config(WIFI_IF_AP, &ap)) ||
        !ok(esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N)) ||
        !ok(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20)) || !ok(esp_wifi_set_ps(WIFI_PS_NONE)) ||
        !ok(esp_wifi_start()))
        return Status::ERR_IO;
    return setTxPower(cfg.tx_power_qdbm);
}

bool WifiLinkManager::stationConnected() const { return connected_.load(); }

int8_t WifiLinkManager::pollRssi() {
    if (cfg_.bench_sta) {
        wifi_ap_record_t rec{};
        return esp_wifi_sta_get_ap_info(&rec) == ESP_OK ? rec.rssi : 0;
    }
    wifi_sta_list_t list{};
    if (esp_wifi_ap_get_sta_list(&list) != ESP_OK || list.num == 0) return 0;
    return list.sta[0].rssi;
}

Status WifiLinkManager::setTxPower(int8_t qdbm) {
    if (qdbm < 8) qdbm = 8;
    if (qdbm > 80) qdbm = 80;
    return esp_wifi_set_max_tx_power(qdbm) == ESP_OK ? Status::OK : Status::ERR_IO;
}

uint8_t WifiLinkManager::channel() const { return channel_; }
bool WifiLinkManager::benchMode() const { return cfg_.bench_sta; }
uint32_t WifiLinkManager::disconnectCount() const { return disconnects_.load(); }
const char* WifiLinkManager::ssid() const { return ssid_; }

}  // namespace tg
