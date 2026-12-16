#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 德州仪器 INA226 数字功率监测芯片（I2C）驱动模块 / Driver Module for the Texas Instruments INA226 digital power monitor over I2C
depends: []
=== END MANIFEST === */
// clang-format on

#include <cstdint>
#include <memory>

#include "i2c.hpp"
#include "libxr.hpp"
#include "message.hpp"
#include "semaphore.hpp"
#include "timebase.hpp"

/**
 * @brief INA226 数字功率监测芯片驱动模块，在 OnMonitor 中轮询转换完成标志并发布测量结果。
 *        Driver Module for the INA226 digital power monitor; polls conversion-ready state
 *        in OnMonitor and publishes measurements to a Topic.
 */
class INA226
{
 public:
  /**
   * @brief 硬件采样平均次数编码（CONFIG[11:9]）。
   *        Hardware averaging count encoding (CONFIG[11:9]).
   */
  enum class Averaging : uint8_t
  {
    AVG_1 = 0,     ///< 1 次平均 / 1 sample average
    AVG_4 = 1,     ///< 4 次平均 / 4 sample average
    AVG_16 = 2,    ///< 16 次平均 / 16 sample average
    AVG_64 = 3,    ///< 64 次平均 / 64 sample average
    AVG_128 = 4,   ///< 128 次平均 / 128 sample average
    AVG_256 = 5,   ///< 256 次平均 / 256 sample average
    AVG_512 = 6,   ///< 512 次平均 / 512 sample average
    AVG_1024 = 7,  ///< 1024 次平均 / 1024 sample average
  };

  /**
   * @brief 单通道 ADC 转换时间编码（CONFIG[8:6] 与 CONFIG[5:3]）。
   *        Per-channel ADC conversion time encoding (CONFIG[8:6] and CONFIG[5:3]).
   */
  enum class ConversionTime : uint8_t
  {
    US_140 = 0,   ///< 140 µs
    US_204 = 1,   ///< 204 µs
    US_332 = 2,   ///< 332 µs
    US_588 = 3,   ///< 588 µs
    US_1100 = 4,  ///< 1.1 ms
    US_2116 = 5,  ///< 2.116 ms
    US_4156 = 6,  ///< 4.156 ms
    US_8244 = 7,  ///< 8.244 ms
  };

  /**
   * @brief 发布的测量结果。
   *        Published measurement snapshot.
   */
  struct Data
  {
    float shunt_voltage_v = 0.0f;  ///< 有符号分流电压 (V)
                                   ///< Signed shunt voltage (V)
    float bus_voltage_v = 0.0f;    ///< 总线电压 (V)
                                   ///< Bus voltage (V)
    float current_a = 0.0f;        ///< 有符号电流 (A)
                                   ///< Signed current (A)
    float power_w = 0.0f;          ///< 有符号功率 (W)，由 bus_voltage_v * current_a 计算
                           ///< Signed power (W), computed as bus_voltage_v * current_a
    uint32_t timestamp_ms = 0;  ///< 读取完成时刻 (LibXR::Timebase, ms)
                                ///< Read completion time (LibXR::Timebase, ms)
    bool valid = false;         ///< 本次采样有效
                                ///< Whether this sample is valid
  };

  /**
   * @brief INA226 配置参数。
   *        INA226 configuration parameters.
   */
  struct Param
  {
    uint16_t i2c_addr;             ///< 7 位器件地址（0x40–0x4F），不含读写位
                                   ///< 7-bit device address (0x40–0x4F) without R/W bit
    uint32_t shunt_resistor_uohm;  ///< 分流电阻 (µΩ)，必须大于 0
                                   ///< Shunt resistance (µΩ); must be greater than 0
    uint32_t
        sample_interval_ms;   ///< 两次轮询的最小间隔 (ms)，0 按 1 处理
                              ///< Minimum interval between polls (ms); 0 is treated as 1
    uint32_t i2c_timeout_ms;  ///< 单次 I2C 传输超时 (ms)，0 按 50 处理
                              ///< Timeout per I2C transaction (ms); 0 is treated as 50
    const char* data_topic_name;     ///< 发布测量结果的 Topic 名称
                                     ///< Name of the Topic that publishes measurements
    Averaging averaging;             ///< 硬件平均次数
                                     ///< Hardware averaging count
    ConversionTime bus_conv_time;    ///< 总线电压转换时间
                                     ///< Bus voltage conversion time
    ConversionTime shunt_conv_time;  ///< 分流电压转换时间
                                     ///< Shunt voltage conversion time
    bool auto_init;                  ///< 为 true 时在构造函数中尝试一次配置，失败不阻塞
                     ///< When true, attempt one configuration in the constructor without
                     ///< blocking
  };

  /**
   * @brief 构造 INA226 驱动实例并创建发布 Topic；auto_init 为 true 时尝试一次器件配置。
   *        Construct INA226 and create the publication Topic; when auto_init is true,
   *        attempt one device configuration.
   *
   * @param i2c INA226 所在的 I2C
   * 总线，生命周期须覆盖本实例，且阻塞访问仅在单任务内串行执行。 I2C bus of the INA226;
   * must outlive this instance and be serialized on one task.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  INA226(LibXR::I2C& i2c,
         const Param& param = {.i2c_addr = 64,
                               .shunt_resistor_uohm = 2000,
                               .sample_interval_ms = 10,
                               .i2c_timeout_ms = 50,
                               .data_topic_name = "ina226_data",
                               .averaging = Averaging::AVG_4,
                               .bus_conv_time = ConversionTime::US_1100,
                               .shunt_conv_time = ConversionTime::US_1100,
                               .auto_init = false})
      : param_(param),
        sample_interval_ms_(param.sample_interval_ms == 0u ? 1u
                                                           : param.sample_interval_ms),
        topic_data_(LibXR::Topic::CreateTopic<Data>(
            (param.data_topic_name != nullptr && param.data_topic_name[0] != '\0')
                ? param.data_topic_name
                : "ina226_data")),
        i2c_(std::addressof(i2c)),
        op_read_block_(sem_i2c_, param.i2c_timeout_ms == 0u ? DEFAULT_I2C_TIMEOUT_MS
                                                            : param.i2c_timeout_ms),
        op_write_block_(sem_i2c_, param.i2c_timeout_ms == 0u ? DEFAULT_I2C_TIMEOUT_MS
                                                             : param.i2c_timeout_ms)
  {
    if (param_.auto_init)
    {
      (void)ConfigureDevice();
    }
  }

  /**
   * @brief 校验参数与器件标识（Manufacturer ID 与 Die ID），并写入连续双通道采样配置。
   *        Validate parameters and device IDs (Manufacturer ID and Die ID), then
   * configure continuous shunt-and-bus conversion.
   *
   * @return 成功返回 OK；参数非法返回 ARG_ERR；器件不匹配返回 NOT_FOUND；总线错误透传
   * LibXR 错误码。 OK on success; ARG_ERR on invalid parameters; NOT_FOUND on ID
   * mismatch; I2C error otherwise.
   */
  LibXR::ErrorCode ConfigureDevice()
  {
    configured_ = false;
    if (!IsParamValid())
    {
      return LibXR::ErrorCode::ARG_ERR;
    }

    uint16_t mfg_id = 0;
    LibXR::ErrorCode ec = ReadReg16(REG_MANUFACTURER_ID, mfg_id);
    if (ec != LibXR::ErrorCode::OK)
    {
      return ec;
    }
    if (mfg_id != MANUFACTURER_ID_TI)
    {
      return LibXR::ErrorCode::NOT_FOUND;
    }

    uint16_t die_id = 0;
    ec = ReadReg16(REG_DIE_ID, die_id);
    if (ec != LibXR::ErrorCode::OK)
    {
      return ec;
    }
    if ((die_id & DIE_ID_MASK) != DIE_ID_INA226)
    {
      return LibXR::ErrorCode::NOT_FOUND;
    }

    const uint16_t AVG_BITS =
        static_cast<uint16_t>(static_cast<uint8_t>(param_.averaging)) << 9;
    const uint16_t VBUS_BITS =
        static_cast<uint16_t>(static_cast<uint8_t>(param_.bus_conv_time)) << 6;
    const uint16_t VSHUNT_BITS =
        static_cast<uint16_t>(static_cast<uint8_t>(param_.shunt_conv_time)) << 3;
    const uint16_t CONFIG =
        static_cast<uint16_t>(CONFIG_RESERVED_DEFAULT | AVG_BITS | VBUS_BITS |
                              VSHUNT_BITS | CONFIG_MODE_SHUNT_BUS_CONT);

    ec = WriteReg16(REG_CONFIG, CONFIG);
    configured_ = (ec == LibXR::ErrorCode::OK);
    return ec;
  }

  /**
   * @brief 向 CONFIG 寄存器写入软复位位，并清除已配置标志。
   *        Issue a software reset via the CONFIG register and clear the configured flag.
   *
   * @return 写入成功返回 OK，参数非法返回 ARG_ERR，否则返回 I2C 错误码。
   *         OK on success, ARG_ERR if address is invalid, or the I2C error code.
   */
  LibXR::ErrorCode SoftReset()
  {
    configured_ = false;
    if (param_.i2c_addr < ADDR_MIN || param_.i2c_addr > ADDR_MAX)
    {
      return LibXR::ErrorCode::ARG_ERR;
    }
    return WriteReg16(REG_CONFIG, CONFIG_RESET);
  }

  /**
   * @brief 读取一次已就绪的采样；仅当返回 OK 时更新 out。
   *        Read one ready conversion; updates out only when returning OK.
   *
   * @param out 采样结果输出缓冲。
   *            Output buffer for the sample.
   * @return 成功返回 OK；未配置返回 STATE_ERR；尚无新转换完成返回 EMPTY；否则返回 I2C
   * 错误码。 OK on success; STATE_ERR if unconfigured; EMPTY if conversion not ready; I2C
   * error otherwise.
   */
  LibXR::ErrorCode ReadSample(Data& out)
  {
    if (!configured_)
    {
      return LibXR::ErrorCode::STATE_ERR;
    }

    uint16_t mask_enable = 0;
    LibXR::ErrorCode ec = ReadReg16(REG_MASK_ENABLE, mask_enable);
    if (ec != LibXR::ErrorCode::OK)
    {
      return ec;
    }
    if ((mask_enable & MASK_ENABLE_CVRF) == 0u)
    {
      return LibXR::ErrorCode::EMPTY;
    }

    uint16_t raw_shunt = 0;
    uint16_t raw_bus = 0;
    ec = ReadReg16(REG_SHUNT_VOLTAGE, raw_shunt);
    if (ec != LibXR::ErrorCode::OK)
    {
      return ec;
    }
    ec = ReadReg16(REG_BUS_VOLTAGE, raw_bus);
    if (ec != LibXR::ErrorCode::OK)
    {
      return ec;
    }

    const float SHUNT_UV =
        static_cast<float>(static_cast<int16_t>(raw_shunt)) * SHUNT_VOLTAGE_LSB_UV;
    const float BUS_V =
        static_cast<float>(raw_bus & BUS_VOLTAGE_MASK) * BUS_VOLTAGE_LSB_V;
    const float CURRENT_A = SHUNT_UV / static_cast<float>(param_.shunt_resistor_uohm);

    out.shunt_voltage_v = SHUNT_UV * 1.0e-6f;
    out.bus_voltage_v = BUS_V;
    out.current_a = CURRENT_A;
    out.power_w = BUS_V * CURRENT_A;
    out.timestamp_ms = NowMs();
    out.valid = true;
    return LibXR::ErrorCode::OK;
  }

  /**
   * @brief 监控回调：未配置时自动探测，已配置时按 sample_interval_ms 轮询并发布新采样。
   *        转换未完成时不重复发布；发生异常时发布一次 valid=false 并退避 1000 ms 后重探。
   *        Monitor callback: probes when unconfigured, polls every sample_interval_ms
   * when configured, skips publication on EMPTY, and publishes one invalid sample with a
   *        1000 ms retry backoff on error.
   */
  void OnMonitor()
  {
    const uint32_t NOW_MS = NowMs();
    if (has_polled_ && (NOW_MS - last_poll_ms_) < wait_interval_ms_)
    {
      return;
    }

    last_poll_ms_ = NOW_MS;
    has_polled_ = true;
    wait_interval_ms_ = sample_interval_ms_;

    if (!configured_)
    {
      const LibXR::ErrorCode EC = ConfigureDevice();
      if (EC == LibXR::ErrorCode::OK)
      {
        return;
      }

      PublishFault();
      return;
    }

    Data sample = {};
    const LibXR::ErrorCode EC = ReadSample(sample);
    if (EC == LibXR::ErrorCode::EMPTY)
    {
      return;
    }
    if (EC != LibXR::ErrorCode::OK)
    {
      PublishFault();
      return;
    }

    data_ = sample;
    topic_data_.Publish(data_);
  }

  /**
   * @brief 获取最近一次由 OnMonitor 发布的采样快照（其他任务应订阅 Topic）。
   *        Get the last sample published by OnMonitor (other tasks should subscribe to
   * the Topic).
   *
   * @return 最近一次采样快照的常引用。
   *         Const reference to the last published sample.
   */
  const Data& GetData() const { return data_; }

  /**
   * @brief 查询芯片当前是否已完成识别与配置。
   *        Check whether the device has been identified and configured.
   *
   * @return 已配置返回 true，否则返回 false。
   *         True when configured, false otherwise.
   */
  bool IsConfigured() const { return configured_; }

 private:
  static constexpr uint16_t ADDR_MIN = 0x40;
  static constexpr uint16_t ADDR_MAX = 0x4F;
  static constexpr uint32_t DEFAULT_I2C_TIMEOUT_MS = 50;
  static constexpr uint32_t RETRY_INTERVAL_MS = 1000;

  static constexpr uint8_t REG_CONFIG = 0x00;
  static constexpr uint8_t REG_SHUNT_VOLTAGE = 0x01;
  static constexpr uint8_t REG_BUS_VOLTAGE = 0x02;
  static constexpr uint8_t REG_MASK_ENABLE = 0x06;
  static constexpr uint8_t REG_MANUFACTURER_ID = 0xFE;
  static constexpr uint8_t REG_DIE_ID = 0xFF;

  static constexpr uint16_t MANUFACTURER_ID_TI = 0x5449;
  static constexpr uint16_t DIE_ID_MASK = 0xFFF0;
  static constexpr uint16_t DIE_ID_INA226 = 0x2260;

  static constexpr uint16_t CONFIG_RESET = 1u << 15;
  static constexpr uint16_t CONFIG_RESERVED_DEFAULT = 1u << 14;
  static constexpr uint16_t CONFIG_MODE_SHUNT_BUS_CONT = 0x0007;
  static constexpr uint16_t MASK_ENABLE_CVRF = 1u << 3;
  static constexpr uint16_t BUS_VOLTAGE_MASK = 0x7FFF;

  static constexpr float SHUNT_VOLTAGE_LSB_UV = 2.5f;
  static constexpr float BUS_VOLTAGE_LSB_V = 0.00125f;

  static uint32_t NowMs()
  {
    return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  }

  bool IsParamValid() const
  {
    return param_.i2c_addr >= ADDR_MIN && param_.i2c_addr <= ADDR_MAX &&
           param_.shunt_resistor_uohm > 0u &&
           static_cast<uint8_t>(param_.averaging) <= 7u &&
           static_cast<uint8_t>(param_.bus_conv_time) <= 7u &&
           static_cast<uint8_t>(param_.shunt_conv_time) <= 7u;
  }

  void PublishFault()
  {
    configured_ = false;
    wait_interval_ms_ = RETRY_INTERVAL_MS;
    data_ = {};
    data_.timestamp_ms = NowMs();
    data_.valid = false;
    topic_data_.Publish(data_);
  }

  LibXR::ErrorCode ReadReg16(uint8_t reg, uint16_t& out)
  {
    uint8_t raw[2] = {};
    const LibXR::ErrorCode EC = i2c_->MemRead(
        param_.i2c_addr, reg, LibXR::RawData(raw, sizeof(raw)), op_read_block_);
    if (EC != LibXR::ErrorCode::OK)
    {
      return EC;
    }

    out = static_cast<uint16_t>((static_cast<uint16_t>(raw[0]) << 8) | raw[1]);
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode WriteReg16(uint8_t reg, uint16_t value)
  {
    const uint8_t RAW[2] = {
        static_cast<uint8_t>(value >> 8),
        static_cast<uint8_t>(value & 0xFFu),
    };
    return i2c_->MemWrite(param_.i2c_addr, reg, LibXR::ConstRawData(RAW, sizeof(RAW)),
                          op_write_block_);
  }

  const Param param_;
  uint32_t sample_interval_ms_ = 10;
  uint32_t last_poll_ms_ = 0;
  uint32_t wait_interval_ms_ = 0;
  bool has_polled_ = false;
  bool configured_ = false;

  Data data_ = {};
  LibXR::Topic topic_data_;

  LibXR::I2C* i2c_ = nullptr;
  LibXR::Semaphore sem_i2c_;
  LibXR::ReadOperation op_read_block_;
  LibXR::WriteOperation op_write_block_;
};
