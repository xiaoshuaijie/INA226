#include "INA226.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "linux_timebase.hpp"
#include "thread.hpp"

#define CHECK(cond)                                                          \
  do                                                                         \
  {                                                                          \
    if (!(cond))                                                             \
    {                                                                        \
      std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, \
                   #cond);                                                   \
      std::abort();                                                          \
    }                                                                        \
  } while (false)

namespace
{

class MockI2C : public LibXR::I2C
{
 public:
  uint16_t regs[256] = {};
  int fail_read_reg = -1;
  int fail_write_reg = -1;
  uint16_t expected_addr = 0x40;

  LibXR::ErrorCode Read(uint16_t, LibXR::RawData, LibXR::ReadOperation&, bool) override
  {
    return LibXR::ErrorCode::NOT_SUPPORT;
  }

  LibXR::ErrorCode Write(uint16_t, LibXR::ConstRawData, LibXR::WriteOperation&,
                         bool) override
  {
    return LibXR::ErrorCode::NOT_SUPPORT;
  }

  LibXR::ErrorCode SetConfig(Configuration) override { return LibXR::ErrorCode::OK; }

  LibXR::ErrorCode MemRead(uint16_t slave_addr, uint16_t mem_addr,
                           LibXR::RawData read_data, LibXR::ReadOperation&,
                           MemAddrLength mem_addr_size, bool in_isr) override
  {
    CHECK(slave_addr == expected_addr);
    CHECK(read_data.size_ == 2);
    CHECK(mem_addr_size == MemAddrLength::BYTE_8);
    CHECK(!in_isr);
    if (static_cast<int>(mem_addr) == fail_read_reg)
    {
      return LibXR::ErrorCode::TIMEOUT;
    }
    auto* bytes = static_cast<uint8_t*>(read_data.addr_);
    const uint16_t VAL = regs[mem_addr & 0xFFu];
    bytes[0] = static_cast<uint8_t>(VAL >> 8);
    bytes[1] = static_cast<uint8_t>(VAL & 0xFFu);
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode MemWrite(uint16_t slave_addr, uint16_t mem_addr,
                            LibXR::ConstRawData write_data, LibXR::WriteOperation&,
                            MemAddrLength mem_addr_size, bool in_isr) override
  {
    CHECK(slave_addr == expected_addr);
    CHECK(write_data.size_ == 2);
    CHECK(mem_addr_size == MemAddrLength::BYTE_8);
    CHECK(!in_isr);
    if (static_cast<int>(mem_addr) == fail_write_reg)
    {
      return LibXR::ErrorCode::TIMEOUT;
    }
    const auto* bytes = static_cast<const uint8_t*>(write_data.addr_);
    regs[mem_addr & 0xFFu] =
        static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
    return LibXR::ErrorCode::OK;
  }
};

bool Approx(float a, float b, float eps = 1.0e-5f) { return std::fabs(a - b) <= eps; }

}  // namespace

int main()
{
  static LibXR::LinuxTimebase timebase;
  (void)timebase;
  MockI2C bus;

  // 1. Unconfigured & ID validation checks
  INA226 sensor(bus);
  INA226::Data sample = {};
  CHECK(!sensor.IsConfigured());
  CHECK(sensor.ReadSample(sample) == LibXR::ErrorCode::STATE_ERR);
  CHECK(sensor.ConfigureDevice() == LibXR::ErrorCode::NOT_FOUND);

  bus.regs[0xFE] = 0x5449;
  bus.regs[0xFF] = 0x2280;  // INA228 ID must be rejected
  CHECK(sensor.ConfigureDevice() == LibXR::ErrorCode::NOT_FOUND);

  bus.regs[0xFF] = 0x2261;
  CHECK(sensor.ConfigureDevice() == LibXR::ErrorCode::OK);
  CHECK(sensor.IsConfigured());
  CHECK(bus.regs[0x00] == 0x4327);

  // 2. Conversion ready, positive/negative readings, reserved bit masking
  CHECK(sensor.ReadSample(sample) == LibXR::ErrorCode::EMPTY);

  bus.regs[0x06] = 1u << 3;
  bus.regs[0x02] = static_cast<uint16_t>(9600u | 0x8000u);  // 12.0 V with reserved MSB
  bus.regs[0x01] = 1600;                                    // +4 mV / 2 mOhm = +2 A
  LibXR::Thread::Sleep(5);
  CHECK(sensor.ReadSample(sample) == LibXR::ErrorCode::OK);
  CHECK(sample.valid);
  CHECK(sample.timestamp_ms >= 1u);
  CHECK(Approx(sample.shunt_voltage_v, 0.004f));
  CHECK(Approx(sample.bus_voltage_v, 12.0f));
  CHECK(Approx(sample.current_a, 2.0f));
  CHECK(Approx(sample.power_w, 24.0f));

  bus.regs[0x01] = static_cast<uint16_t>(static_cast<int16_t>(-1600));
  CHECK(sensor.ReadSample(sample) == LibXR::ErrorCode::OK);
  CHECK(Approx(sample.current_a, -2.0f));
  CHECK(Approx(sample.power_w, -24.0f));

  // 3. Read failure must leave output untouched
  bus.fail_read_reg = 0x02;
  CHECK(sensor.ReadSample(sample) == LibXR::ErrorCode::TIMEOUT);
  CHECK(Approx(sample.current_a, -2.0f));
  bus.fail_read_reg = -1;

  // 4. SoftReset clears configured state
  CHECK(sensor.SoftReset() == LibXR::ErrorCode::OK);
  CHECK(!sensor.IsConfigured());
  CHECK(bus.regs[0x00] == 0x8000);

  // 5. OnMonitor probe, publish, EMPTY skip, and 1000 ms error backoff
  int pub_count = 0;
  INA226::Data last_pub = {};
  auto cb = LibXR::Topic::Callback::Create(
      [](bool, int* count, const INA226::Data&) { ++(*count); }, &pub_count);
  auto topic = LibXR::Topic::Find("ina226_data");
  CHECK(topic != nullptr);
  LibXR::Topic sub(topic);
  sub.RegisterCallback(cb);

  // First OnMonitor probes and configures (does not publish yet)
  sensor.OnMonitor();
  CHECK(sensor.IsConfigured());
  CHECK(pub_count == 0);

  // Advance >10 ms: CVRF = 0 -> EMPTY -> no publication
  bus.regs[0x06] = 0;
  LibXR::Thread::Sleep(15);
  sensor.OnMonitor();
  CHECK(pub_count == 0);

  // Advance >10 ms: CVRF = 1 -> valid sample published
  bus.regs[0x06] = 1u << 3;
  bus.regs[0x01] = 800;
  bus.regs[0x02] = 8000;  // 10 V
  LibXR::Thread::Sleep(15);
  sensor.OnMonitor();
  CHECK(pub_count == 1);
  last_pub = sensor.GetData();
  CHECK(last_pub.valid);
  CHECK(Approx(last_pub.bus_voltage_v, 10.0f));
  CHECK(Approx(last_pub.current_a, 1.0f));

  // Bus error -> publishes one invalid sample, then backs off 1000 ms
  bus.fail_read_reg = 0x06;
  LibXR::Thread::Sleep(15);
  sensor.OnMonitor();
  CHECK(pub_count == 2);
  CHECK(!sensor.GetData().valid);
  CHECK(!sensor.IsConfigured());

  LibXR::Thread::Sleep(50);
  sensor.OnMonitor();
  CHECK(pub_count == 2);  // Still in backoff

  bus.fail_read_reg = -1;
  LibXR::Thread::Sleep(1000);
  sensor.OnMonitor();
  CHECK(sensor.IsConfigured());
  CHECK(pub_count == 2);

  // 6. Invalid parameters rejected
  INA226 bad_shunt(bus, {.i2c_addr = 64,
                         .shunt_resistor_uohm = 0,
                         .sample_interval_ms = 10,
                         .i2c_timeout_ms = 50,
                         .data_topic_name = "ina226_bad_shunt",
                         .averaging = INA226::Averaging::AVG_4,
                         .bus_conv_time = INA226::ConversionTime::US_1100,
                         .shunt_conv_time = INA226::ConversionTime::US_1100,
                         .auto_init = false});
  CHECK(bad_shunt.ConfigureDevice() == LibXR::ErrorCode::ARG_ERR);

  INA226 bad_addr(bus, {.i2c_addr = 0x3F,
                        .shunt_resistor_uohm = 2000,
                        .sample_interval_ms = 10,
                        .i2c_timeout_ms = 50,
                        .data_topic_name = "ina226_bad_addr",
                        .averaging = INA226::Averaging::AVG_4,
                        .bus_conv_time = INA226::ConversionTime::US_1100,
                        .shunt_conv_time = INA226::ConversionTime::US_1100,
                        .auto_init = false});
  CHECK(bad_addr.ConfigureDevice() == LibXR::ErrorCode::ARG_ERR);

  std::puts("INA226 host tests PASSED");
  return 0;
}
