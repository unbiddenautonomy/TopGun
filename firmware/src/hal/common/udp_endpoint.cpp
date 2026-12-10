#include "tg_build.h"
#include "udp_endpoint.h"
#include <cerrno>
#include <cstring>
#include "lwip/sockets.h"

namespace tg {

namespace {
constexpr TickType_t kTxMutexWait = pdMS_TO_TICKS(20);
}

Status UdpEndpoint::open(uint16_t local_port, uint32_t recv_timeout_ms) {
    if (tx_mutex_ == nullptr) {
        tx_mutex_ = xSemaphoreCreateMutex();
        if (tx_mutex_ == nullptr) return Status::ERR_IO;
    }
    fd_ = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd_ < 0) return Status::ERR_IO;
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(local_port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (lwip_bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) { close(); return Status::ERR_IO; }
    if (recv_timeout_ms > 0) {
        timeval tv{};
        tv.tv_sec = static_cast<long>(recv_timeout_ms / 1000);
        tv.tv_usec = static_cast<long>((recv_timeout_ms % 1000) * 1000);
        if (lwip_setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv) != 0) { close(); return Status::ERR_IO; }
    }
    return Status::OK;
}

Status UdpEndpoint::recvFrom(uint8_t* buf, size_t cap, size_t& len_out, PeerAddr& from_out) {
    len_out = 0;
    if (fd_ < 0) return Status::ERR_IO;
    sockaddr_in src{};
    socklen_t slen = sizeof src;
    const int n = lwip_recvfrom(fd_, buf, cap, 0, reinterpret_cast<sockaddr*>(&src), &slen);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return Status::ERR_TIMEOUT;
        return Status::ERR_IO;
    }
    len_out = static_cast<size_t>(n);
    from_out.ipv4_be = src.sin_addr.s_addr;
    from_out.port = ntohs(src.sin_port);
    return Status::OK;
}

Status UdpEndpoint::sendTo(const PeerAddr& to, const uint8_t* buf, size_t len) {
    if (fd_ < 0) return Status::ERR_IO;
    if (xSemaphoreTake(tx_mutex_, kTxMutexWait) != pdTRUE) return Status::ERR_IO;
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(to.port);
    dst.sin_addr.s_addr = to.ipv4_be;
    const int n = lwip_sendto(fd_, buf, len, 0, reinterpret_cast<sockaddr*>(&dst), sizeof dst);
    const int err = errno;
    xSemaphoreGive(tx_mutex_);
    if (n == static_cast<int>(len)) return Status::OK;
    return err == ENOMEM ? Status::ERR_NO_MEM : Status::ERR_IO;
}

void UdpEndpoint::close() {
    if (fd_ >= 0) lwip_close(fd_);
    fd_ = -1;
}

}  // namespace tg
