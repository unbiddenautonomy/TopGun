#include "console_parser.h"
#include <cstring>

namespace tg {

namespace {
constexpr int kMaxWords = 5;
constexpr int kMaxWordLen = 24;

int split(const char* s, char words[kMaxWords][kMaxWordLen]) {
    int n = 0;
    while (*s) {
        while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
        if (!*s) break;
        if (n == kMaxWords) return kMaxWords + 1;
        int len = 0;
        while (*s && *s != ' ' && *s != '\t' && *s != '\r' && *s != '\n') {
            if (len < kMaxWordLen - 1) words[n][len++] = *s;
            else return kMaxWords + 1;
            ++s;
        }
        words[n][len] = '\0';
        ++n;
    }
    return n;
}

bool parseInt(const char* w, int32_t& out) {
    bool neg = false;
    if (*w == '+' || *w == '-') { neg = *w == '-'; ++w; }
    if (!*w) return false;
    int64_t v = 0;
    for (; *w; ++w) {
        if (*w < '0' || *w > '9') return false;
        v = v * 10 + (*w - '0');
        if (v > 2147483648LL) return false;
    }
    if (neg) v = -v;
    if (v > 2147483647LL || v < -2147483648LL) return false;
    out = static_cast<int32_t>(v);
    return true;
}

ConsoleLine make(ConsoleCmd c) { return ConsoleLine{c, 0, 0, false}; }
}  // namespace

ConsoleLine parseConsoleLine(const char* line) {
    char w[kMaxWords][kMaxWordLen];
    const int n = split(line, w);
    if (n == 0) return make(ConsoleCmd::EMPTY);
    if (n > kMaxWords) return make(ConsoleCmd::BAD_ARGS);

    if (std::strcmp(w[0], "stats") == 0) {
        if (n == 1) return make(ConsoleCmd::STATS);
        if (n == 2 && std::strcmp(w[1], "on") == 0) return make(ConsoleCmd::STATS_ON);
        if (n == 2 && std::strcmp(w[1], "off") == 0) return make(ConsoleCmd::STATS_OFF);
        return make(ConsoleCmd::BAD_ARGS);
    }
    if (std::strcmp(w[0], "param") == 0) {
        ConsoleLine r = make(ConsoleCmd::BAD_ARGS);
        if (n == 3 && std::strcmp(w[1], "get") == 0 && parseInt(w[2], r.a0)) { r.cmd = ConsoleCmd::PARAM_GET; return r; }
        if (n == 4 && std::strcmp(w[1], "set") == 0 && parseInt(w[2], r.a0) && parseInt(w[3], r.a1)) {
            r.cmd = ConsoleCmd::PARAM_SET;
            return r;
        }
        if (n == 2 && std::strcmp(w[1], "save") == 0) return make(ConsoleCmd::PARAM_SAVE);
        return make(ConsoleCmd::BAD_ARGS);
    }
    if (std::strcmp(w[0], "motor_test") == 0) {
        ConsoleLine r = make(ConsoleCmd::BAD_ARGS);
        if (n == 2 && parseInt(w[1], r.a0) && r.a0 >= 1 && r.a0 <= 4) r.cmd = ConsoleCmd::MOTOR_TEST;
        return r;
    }
    if (std::strcmp(w[0], "motor_dir") == 0) {
        ConsoleLine r = make(ConsoleCmd::BAD_ARGS);
        if (n == 3 && parseInt(w[1], r.a0) && r.a0 >= 1 && r.a0 <= 4) {
            if (std::strcmp(w[2], "normal") == 0) { r.cmd = ConsoleCmd::MOTOR_DIR; r.reversed = false; }
            else if (std::strcmp(w[2], "reversed") == 0) { r.cmd = ConsoleCmd::MOTOR_DIR; r.reversed = true; }
        }
        return r;
    }
    if (std::strcmp(w[0], "events") == 0) return make(n == 1 ? ConsoleCmd::EVENTS : ConsoleCmd::BAD_ARGS);
    if (std::strcmp(w[0], "reboot") == 0) return make(n == 1 ? ConsoleCmd::REBOOT : ConsoleCmd::BAD_ARGS);
    return make(ConsoleCmd::UNKNOWN);
}

}  // namespace tg
