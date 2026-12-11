#pragma once
#include "tg_build.h"
#include <cstddef>
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "tg_types.h"

namespace tg {

class UdpEndpoint {
public:
    Status open(uint16_t local_port, uint32_t recv_timeout_ms);   // socket, bind to any address, SO_RCVTIMEO. ERR_IO on failure.
    // Blocks up to the timeout. ERR_TIMEOUT: nothing arrived. ERR_IO: socket error.
    Status recvFrom(uint8_t* buf, size_t cap, size_t& len_out, PeerAddr& from_out);
    // ERR_NO_MEM: lwIP had no buffer (ENOMEM). ERR_IO: any other error.
    Status sendTo(const PeerAddr& to, const uint8_t* buf, size_t len);
    void   close();
private:
    int fd_ = -1; SemaphoreHandle_t tx_mutex_ = nullptr;   // serialises senders. recvFrom() has one caller.
};

}  // namespace tg
