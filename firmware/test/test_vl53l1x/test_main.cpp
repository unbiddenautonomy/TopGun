// I-9: the VL53L1X ultra-lite driver port (core/vl53l1x_uld) against a register-level fake of the sensor.
#include <unity.h>
#include <cstring>
#include <vector>
#include "vl53l1x_uld.h"

using namespace tg;

namespace {
struct Write { uint16_t reg; std::vector<uint8_t> data; };

class FakeSensor : public IRegBus {
public:
    uint8_t regs[0x200] = {};
    std::vector<Write> writes;
    int boot_after_reads = 0;      // FIRMWARE__SYSTEM_STATUS reads before it shows booted
    bool fail = false;
    uint32_t delays_ms = 0;
    FakeSensor() {
        regs[0x010F] = 0xEA; regs[0x0110] = 0xCC;
        regs[0x00DE] = 0x01; regs[0x00DF] = 0x23;    // oscillator value 0x123
    }
    bool write(uint16_t reg, const uint8_t* d, size_t n) override {
        if (fail) return false;
        writes.push_back({reg, std::vector<uint8_t>(d, d + n)});
        for (size_t i = 0; i < n; ++i) regs[reg + i] = d[i];
        if (reg == 0x0087 && n == 1 && d[0] == 0x40) regs[0x0031] = 0x01;   // ranging: data ready (active high)
        if (reg == 0x0086 && n == 1 && d[0] == 0x01) regs[0x0031] = 0x00;   // interrupt cleared
        return true;
    }
    bool read(uint16_t reg, uint8_t* d, size_t n) override {
        if (fail) return false;
        if (reg == 0x00E5) regs[0x00E5] = boot_after_reads-- > 0 ? 0x00 : 0x01;
        std::memcpy(d, regs + reg, n);
        return true;
    }
    void delayMs(uint32_t ms) override { delays_ms += ms; }
    const Write* last(uint16_t reg) const {
        for (auto it = writes.rbegin(); it != writes.rend(); ++it) if (it->reg == reg) return &*it;
        return nullptr;
    }
};
}  // namespace

void setUp() {}
void tearDown() {}

void test_init_writes_the_uld_sequence() {
    FakeSensor s;
    s.boot_after_reads = 3;
    Vl53l1xUld d(s);
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(d.init()));
    TEST_ASSERT_EQUAL_UINT32(3, s.delays_ms);
    // The default configuration goes out in one burst, then one ranging for VHV, then the VHV bounds.
    TEST_ASSERT_EQUAL_UINT16(0x002D, s.writes[0].reg);
    TEST_ASSERT_EQUAL_UINT32(Vl53l1xUld::kDefaultConfigLen, s.writes[0].data.size());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(Vl53l1xUld::kDefaultConfig, s.writes[0].data.data(), 91);
    TEST_ASSERT_EQUAL_HEX8(0x01, Vl53l1xUld::kDefaultConfig[0x2E - 0x2D]);   // I2C pulled up to 3V3
    TEST_ASSERT_EQUAL_HEX8(0x00, Vl53l1xUld::kDefaultConfig[0x87 - 0x2D]);   // no automatic start
    TEST_ASSERT_EQUAL_HEX8(0x09, s.regs[0x0008]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s.regs[0x000B]);
    // Long distance mode and the 33 ms budget.
    TEST_ASSERT_EQUAL_HEX8(0x0A, s.regs[0x004B]);
    TEST_ASSERT_EQUAL_HEX8(0x0F, s.regs[0x0060]);
    TEST_ASSERT_EQUAL_HEX8(0x0D, s.regs[0x0063]);
    TEST_ASSERT_EQUAL_HEX8(0xB8, s.regs[0x0069]);
    const uint8_t woi[4] = {0x0F, 0x0D, 0x0E, 0x0E};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(woi, s.regs + 0x0078, 4);
    const uint8_t budget_a[2] = {0x00, 0x60}, budget_b[2] = {0x00, 0x6E};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(budget_a, s.last(0x005E)->data.data(), 2);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(budget_b, s.last(0x0061)->data.data(), 2);
    // Inter-measurement period: 0x123 * 33 * 1.075 = 10323 ticks, big-endian.
    const uint8_t imp[4] = {0x00, 0x00, 0x28, 0x53};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(imp, s.last(0x006C)->data.data(), 4);
    // Ranging runs at the end.
    TEST_ASSERT_EQUAL_UINT16(0x0087, s.writes.back().reg);
    TEST_ASSERT_EQUAL_HEX8(0x40, s.writes.back().data[0]);
}

void test_init_failures() {
    FakeSensor never;
    never.boot_after_reads = 1000;
    TEST_ASSERT_EQUAL(static_cast<int>(Status::ERR_TIMEOUT), static_cast<int>(Vl53l1xUld(never).init()));
    FakeSensor other;
    other.regs[0x0110] = 0xCD;
    TEST_ASSERT_EQUAL(static_cast<int>(Status::ERR_NOT_FOUND), static_cast<int>(Vl53l1xUld(other).init()));
    TEST_ASSERT_TRUE(other.writes.empty());   // nothing is written to a device that is not a VL53L1X
    FakeSensor absent;
    absent.fail = true;                       // no ACK on the bus
    TEST_ASSERT_EQUAL(static_cast<int>(Status::ERR_TIMEOUT), static_cast<int>(Vl53l1xUld(absent).init()));
}

void test_poll_reads_and_clears_one_result() {
    FakeSensor s;
    Vl53l1xUld d(s);
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(d.init()));
    RangeStatus st = RangeStatus::ERROR;
    uint16_t mm = 0;
    bool io = true;
    s.regs[0x0089] = 0x09;                       // range valid
    s.regs[0x0096] = 0x04; s.regs[0x0097] = 0xD2;   // 1234 mm
    TEST_ASSERT_TRUE(d.poll(st, mm, io));
    TEST_ASSERT_FALSE(io);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::OK), static_cast<uint8_t>(st));
    TEST_ASSERT_EQUAL_UINT16(1234, mm);
    TEST_ASSERT_EQUAL_UINT16(0x0086, s.writes.back().reg);
    TEST_ASSERT_FALSE(d.poll(st, mm, io));       // cleared: nothing new
    TEST_ASSERT_FALSE(io);
    s.fail = true;
    TEST_ASSERT_FALSE(d.poll(st, mm, io));
    TEST_ASSERT_TRUE(io);
}

void test_range_status_classes() {
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::OK), static_cast<uint8_t>(Vl53l1xUld::classify(9)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::OK), static_cast<uint8_t>(Vl53l1xUld::classify(0xE9)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::NO_TARGET), static_cast<uint8_t>(Vl53l1xUld::classify(4)));   // signal fail
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::NO_TARGET), static_cast<uint8_t>(Vl53l1xUld::classify(5)));   // out of bounds
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::ERROR), static_cast<uint8_t>(Vl53l1xUld::classify(6)));       // sigma fail
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::ERROR), static_cast<uint8_t>(Vl53l1xUld::classify(7)));       // wrap-around
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::ERROR), static_cast<uint8_t>(Vl53l1xUld::classify(0)));       // no update
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeStatus::ERROR), static_cast<uint8_t>(Vl53l1xUld::classify(31)));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_init_writes_the_uld_sequence);
    RUN_TEST(test_init_failures);
    RUN_TEST(test_poll_reads_and_clears_one_result);
    RUN_TEST(test_range_status_classes);
    return UNITY_END();
}
