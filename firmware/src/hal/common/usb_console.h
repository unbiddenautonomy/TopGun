#pragma once
#include "tg_build.h"
#include <cstdint>
#include "tg_types.h"

namespace tg {

class UsbConsole {
public:
    struct Hooks {                                   // filled by Orchestrator. A null pointer makes the command print "unsupported".
        void* ctx;
        void          (*printStats)(void* ctx);
        CommandResult (*paramGet)(void* ctx, uint8_t id, int32_t& value_out);
        CommandResult (*paramSet)(void* ctx, uint8_t id, int32_t value);
        CommandResult (*paramSave)(void* ctx);
        Status        (*motorTest)(void* ctx, uint8_t motor);                  // single only
        Status        (*motorDir)(void* ctx, uint8_t motor, bool reversed);    // single only
        void          (*dumpEvents)(void* ctx);
        CommandResult (*reboot)(void* ctx);
    };
    explicit UsbConsole(const Hooks& hooks);
    Status begin();                                  // installs the USB Serial/JTAG driver, so reads never block
    void poll();                                     // tg_monitor, every 200 ms. Reads at most 128 bytes without blocking and runs each complete line.
private:
    void runLine();
    Hooks hooks_; char line_[96] = {}; uint8_t len_ = 0; bool stats_stream_ = true; uint32_t last_stats_ms_ = 0;
    bool ready_ = false; bool overflow_ = false;
};

}  // namespace tg
