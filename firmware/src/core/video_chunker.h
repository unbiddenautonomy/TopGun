#pragma once
#include <cstddef>
#include <cstdint>
#include "messages.h"

namespace tg {

class VideoChunker {                         // used only by tg_video
public:
    void setSession(uint16_t session_id);
    void startFrame(uint32_t frame_len, uint32_t capture_ts_ms);        // frame_id += 1
    // Fills the next chunk's 26 header bytes and its CRC. Returns false when the frame is complete.
    bool next(uint32_t now_ms, uint8_t header26[26], uint16_t& header_crc, size_t& data_offset, size_t& data_len);
    uint16_t frameId() const;
    uint8_t  chunkCount() const { return count_; }
    void     setFrameIdForTest(uint16_t id) { frame_id_ = id; }
    void     setSeqForTest(uint16_t seq) { seq_ = seq; }
private:
    uint16_t session_id_ = 0, frame_id_ = 0, seq_ = 0; uint32_t frame_len_ = 0, capture_ts_ms_ = 0; uint8_t idx_ = 0, count_ = 0;
};

}  // namespace tg
