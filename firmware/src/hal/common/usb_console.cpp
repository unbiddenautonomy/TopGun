#include "tg_build.h"
#include "usb_console.h"
#include <cstdio>
#include "console_parser.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_timer.h"

namespace tg {

namespace {
const char* resultName(CommandResult r) {
    switch (r) {
        case CommandResult::OK:              return "OK";
        case CommandResult::ERR_STATE:       return "ERR_STATE";
        case CommandResult::ERR_ARG:         return "ERR_ARG";
        case CommandResult::ERR_UNSUPPORTED: return "ERR_UNSUPPORTED";
        case CommandResult::ERR_PREARM:      return "ERR_PREARM";
        case CommandResult::ERR_BUSY:        return "ERR_BUSY";
        case CommandResult::ERR_TOKEN:       return "ERR_TOKEN";
        case CommandResult::ERR_STORAGE:     return "ERR_STORAGE";
    }
    return "?";
}
const char* statusName(Status s) {
    switch (s) {
        case Status::OK:        return "OK";
        case Status::ERR_STATE: return "ERR_STATE";
        case Status::ERR_ARG:   return "ERR_ARG";
        case Status::ERR_BUSY:  return "ERR_BUSY";
        default:                return "ERR";
    }
}
void unsupported() { std::printf("unsupported\n"); }
}  // namespace

UsbConsole::UsbConsole(const Hooks& hooks) : hooks_(hooks) {}

Status UsbConsole::begin() {
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) return Status::ERR_IO;
    usb_serial_jtag_vfs_use_driver();   // printf goes through the same driver
    ready_ = true;
    return Status::OK;
}

void UsbConsole::poll() {
    if (!ready_) return;
    uint8_t buf[128];
    const int n = usb_serial_jtag_read_bytes(buf, sizeof buf, 0);
    for (int i = 0; i < n; ++i) {
        const char c = static_cast<char>(buf[i]);
        if (c == '\r' || c == '\n') {
            if (overflow_) std::printf("line too long\n");
            else if (len_ > 0) runLine();
            len_ = 0;
            overflow_ = false;
            continue;
        }
        if (len_ < sizeof line_ - 1) line_[len_++] = c;
        else overflow_ = true;
    }
    const uint32_t now = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    if (stats_stream_ && now - last_stats_ms_ >= 1000) {
        last_stats_ms_ = now;
        if (hooks_.printStats != nullptr) hooks_.printStats(hooks_.ctx);
    }
}

void UsbConsole::runLine() {
    line_[len_] = '\0';
    const ConsoleLine l = parseConsoleLine(line_);
    switch (l.cmd) {
        case ConsoleCmd::EMPTY: return;
        case ConsoleCmd::STATS:
            if (hooks_.printStats) hooks_.printStats(hooks_.ctx); else unsupported();
            return;
        case ConsoleCmd::STATS_ON:  stats_stream_ = true; std::printf("stats on\n"); return;
        case ConsoleCmd::STATS_OFF: stats_stream_ = false; std::printf("stats off\n"); return;
        case ConsoleCmd::PARAM_GET: {
            if (!hooks_.paramGet) { unsupported(); return; }
            if (l.a0 < 0 || l.a0 > 255) { std::printf("param %ld: ERR_ARG\n", static_cast<long>(l.a0)); return; }
            int32_t v = 0;
            const CommandResult r = hooks_.paramGet(hooks_.ctx, static_cast<uint8_t>(l.a0), v);
            if (r == CommandResult::OK) std::printf("param %ld = %ld\n", static_cast<long>(l.a0), static_cast<long>(v));
            else std::printf("param %ld: %s\n", static_cast<long>(l.a0), resultName(r));
            return;
        }
        case ConsoleCmd::PARAM_SET: {
            if (!hooks_.paramSet) { unsupported(); return; }
            if (l.a0 < 0 || l.a0 > 255) { std::printf("param set: ERR_ARG\n"); return; }
            const CommandResult r = hooks_.paramSet(hooks_.ctx, static_cast<uint8_t>(l.a0), l.a1);
            std::printf("param set %ld %ld: %s\n", static_cast<long>(l.a0), static_cast<long>(l.a1), resultName(r));
            return;
        }
        case ConsoleCmd::PARAM_SAVE:
            if (!hooks_.paramSave) { unsupported(); return; }
            std::printf("param save: %s\n", resultName(hooks_.paramSave(hooks_.ctx)));
            return;
        case ConsoleCmd::MOTOR_TEST:
            if (!hooks_.motorTest) { unsupported(); return; }
            std::printf("motor_test %ld: %s\n", static_cast<long>(l.a0),
                        statusName(hooks_.motorTest(hooks_.ctx, static_cast<uint8_t>(l.a0))));
            return;
        case ConsoleCmd::MOTOR_DIR:
            if (!hooks_.motorDir) { unsupported(); return; }
            std::printf("motor_dir %ld %s: %s\n", static_cast<long>(l.a0), l.reversed ? "reversed" : "normal",
                        statusName(hooks_.motorDir(hooks_.ctx, static_cast<uint8_t>(l.a0), l.reversed)));
            return;
        case ConsoleCmd::EVENTS:
            if (hooks_.dumpEvents) hooks_.dumpEvents(hooks_.ctx); else unsupported();
            return;
        case ConsoleCmd::REBOOT:
            if (!hooks_.reboot) { unsupported(); return; }
            std::printf("reboot: %s\n", resultName(hooks_.reboot(hooks_.ctx)));
            return;
        case ConsoleCmd::BAD_ARGS: std::printf("bad arguments\n"); return;
        case ConsoleCmd::UNKNOWN:
        default:
            std::printf("commands: stats [on|off], param get <id>, param set <id> <value>, param save, "
                        "motor_test <1..4>, motor_dir <1..4> <normal|reversed>, events, reboot\n");
            return;
    }
}

}  // namespace tg
