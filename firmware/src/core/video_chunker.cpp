#include "video_chunker.h"
#include "packet_codec.h"

namespace tg {

void VideoChunker::setSession(uint16_t session_id) {
    if (session_id != session_id_) seq_ = 0;
    session_id_ = session_id;
}

void VideoChunker::startFrame(uint32_t frame_len, uint32_t capture_ts_ms) {
    frame_id_ = static_cast<uint16_t>(frame_id_ + 1);
    if (frame_len > kMaxVideoFrameLen) frame_len = 0;   // too large to describe: sent as nothing
    frame_len_ = frame_len;
    capture_ts_ms_ = capture_ts_ms;
    idx_ = 0;
    count_ = static_cast<uint8_t>((frame_len + kVideoChunkDataMax - 1) / kVideoChunkDataMax);
}

bool VideoChunker::next(uint32_t now_ms, uint8_t header26[26], uint16_t& header_crc, size_t& data_offset,
                        size_t& data_len) {
    if (idx_ >= count_) return false;
    data_offset = static_cast<size_t>(idx_) * kVideoChunkDataMax;
    const size_t remain = frame_len_ - data_offset;
    data_len = remain < kVideoChunkDataMax ? remain : kVideoChunkDataMax;
    VideoChunkHeader h{};
    h.frame_id = frame_id_;
    h.chunk_idx = idx_;
    h.chunk_count = count_;
    h.frame_len = frame_len_;
    h.capture_ts_ms = capture_ts_ms_;
    header_crc = codec::encodeVideoHeader(header26, session_id_, seq_, now_ms, static_cast<uint16_t>(data_len), h);
    seq_ = static_cast<uint16_t>(seq_ + 1);
    ++idx_;
    return true;
}

uint16_t VideoChunker::frameId() const { return frame_id_; }

}  // namespace tg
