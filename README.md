# INA226

德州仪器 INA226 数字功率监测芯片（I2C）驱动模块 / Driver Module for the Texas Instruments INA226 digital power monitor over I2C

## 1. 模块作用 / Purpose

INA226 校验器件标识并配置连续双通道采样，在 `OnMonitor()` 中检查转换完成标志（`MASK_ENABLE.CVRF`），读取分流电压与总线电压，按配置的分流电阻计算有符号电流与功率并发布到 Topic。

`auto_init` 为 `false`（默认）时，构造函数仅创建 Topic、不访问总线；首次 `OnMonitor()` 自动探测并配置芯片。`auto_init` 为 `true` 时，构造函数尝试执行一次 `ConfigureDevice()` 且失败不阻塞。转换尚未完成时 `ReadSample()` 返回 `EMPTY`，`OnMonitor()` 不重复发布旧数据；发生总线或器件识别错误时，`OnMonitor()` 清除配置标志、发布一次 `valid = false` 并至少等待 1000 ms 后重新探测。

电流与功率在主机侧直接由 16 位有符号分流电压（2.5 µV/LSB）与 15 位无符号总线电压（1.25 mV/LSB）按 `shunt_resistor_uohm` 计算：`current_a = shunt_voltage_uv / shunt_resistor_uohm`，`power_w = bus_voltage_v * current_a`，保留完整正反向符号并避免芯片内部校准寄存器的量化截断。

模块提供以下公共方法：

- `LibXR::ErrorCode ConfigureDevice()`：校验参数、验证 Manufacturer ID（`0x5449`）和 Die ID（`0x226x`），并写入 `CONFIG` 开启连续双通道采样。
- `LibXR::ErrorCode SoftReset()`：向 `CONFIG` 写入软复位位并清除已配置标志。
- `LibXR::ErrorCode ReadSample(Data& out)`：读取一次新转换；仅返回 `OK` 时更新 `out`，未就绪返回 `EMPTY`。
- `void OnMonitor()`：周期探测、轮询并发布采样结果。
- `const Data& GetData() const`：返回最近一次由 `OnMonitor()` 发布的采样快照。
- `bool IsConfigured() const`：查询芯片当前是否已完成识别与配置。

INA226 verifies the device identifiers, configures continuous shunt-and-bus conversion, polls the conversion-ready flag (`MASK_ENABLE.CVRF`) in `OnMonitor()`, reads the shunt and bus voltages, computes signed current and power from the configured shunt resistance, and publishes the sample to a Topic.

With `auto_init` set to `false` (default), the constructor creates the Topic without touching the bus and the first `OnMonitor()` probes and configures the device. With `auto_init` set to `true`, the constructor attempts one non-blocking `ConfigureDevice()` call. When no new conversion is ready, `ReadSample()` returns `EMPTY` and `OnMonitor()` skips publication instead of repeating stale values. On a bus or identification error, `OnMonitor()` clears the configured state, publishes one `valid = false` sample, and waits at least 1000 ms before probing again.

Current and power are computed on the host directly from the signed 16-bit shunt voltage (2.5 µV/LSB) and unsigned 15-bit bus voltage (1.25 mV/LSB): `current_a = shunt_voltage_uv / shunt_resistor_uohm` and `power_w = bus_voltage_v * current_a`. This preserves sign for bidirectional current and avoids quantization loss from the on-chip calibration register.

The Module provides the following public methods:

- `LibXR::ErrorCode ConfigureDevice()`: validate parameters, verify Manufacturer ID (`0x5449`) and Die ID (`0x226x`), and write `CONFIG` for continuous dual-channel conversion.
- `LibXR::ErrorCode SoftReset()`: issue a software reset via `CONFIG` and clear the configured state.
- `LibXR::ErrorCode ReadSample(Data& out)`: read one completed conversion; updates `out` only on `OK` and returns `EMPTY` when not ready.
- `void OnMonitor()`: probe, poll on schedule, and publish measurements.
- `const Data& GetData() const`: return the last sample published by `OnMonitor()`.
- `bool IsConfigured() const`: report whether the device is currently configured.

## 2. 采样数据 / Sample Data

`INA226::Data` 的字段：

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `shunt_voltage_v` | `float` | 有符号分流电压，单位 V |
| `bus_voltage_v` | `float` | 总线电压，单位 V |
| `current_a` | `float` | 有符号电流，单位 A |
| `power_w` | `float` | 有符号功率，单位 W（`bus_voltage_v * current_a`） |
| `timestamp_ms` | `uint32_t` | 读取完成时刻的 `LibXR::Timebase` 毫秒值 |
| `valid` | `bool` | 本次采样有效 |

The fields of `INA226::Data`:

| Field | Type | Meaning |
| --- | --- | --- |
| `shunt_voltage_v` | `float` | Signed shunt voltage in V |
| `bus_voltage_v` | `float` | Bus voltage in V |
| `current_a` | `float` | Signed current in A |
| `power_w` | `float` | Signed power in W (`bus_voltage_v * current_a`) |
| `timestamp_ms` | `uint32_t` | `LibXR::Timebase` milliseconds at read completion |
| `valid` | `bool` | Whether the sample is valid |

## 3. 构造接口 / Constructor

```cpp
INA226(LibXR::I2C& i2c,
       const Param& param = {.i2c_addr = 64,
                             .shunt_resistor_uohm = 2000,
                             .sample_interval_ms = 10,
                             .i2c_timeout_ms = 50,
                             .data_topic_name = "ina226_data",
                             .averaging = Averaging::AVG_4,
                             .bus_conv_time = ConversionTime::US_1100,
                             .shunt_conv_time = ConversionTime::US_1100,
                             .auto_init = false});
```

依赖：

- `i2c`：INA226 所在的 `LibXR::I2C` 总线，取自 BSP 的硬件注册（`XR_REGISTER`）；所有阻塞调用须在单一任务上下文中串行执行。

配置参数（`Param`）：

- `i2c_addr`：7 位器件地址（`0x40`–`0x4F`），不含读写位，默认 64（`0x40`）。
- `shunt_resistor_uohm`：分流电阻，单位 µΩ，默认 2000（2 mΩ）；必须大于 0，否则 `ConfigureDevice()` 返回 `ARG_ERR`。
- `sample_interval_ms`：两次轮询的最小间隔，单位 ms，默认 10；0 按 1 处理。实际轮询周期同时受 `settings.monitor_sleep_ms` 限制。
- `i2c_timeout_ms`：单次 I2C 传输超时，单位 ms，默认 50；0 按 50 处理。
- `data_topic_name`：发布的 Topic 名称，默认 `"ina226_data"`。
- `averaging`：硬件平均次数枚举（`INA226::Averaging::AVG_1` 至 `AVG_1024`），默认 `AVG_4`。
- `bus_conv_time`：总线电压转换时间枚举（`INA226::ConversionTime::US_140` 至 `US_8244`），默认 `US_1100`。
- `shunt_conv_time`：分流电压转换时间枚举（`INA226::ConversionTime::US_140` 至 `US_8244`），默认 `US_1100`。
- `auto_init`：为 `true` 时在构造函数中尝试一次配置，默认 `false`。

Dependencies:

- `i2c`: the `LibXR::I2C` bus of the INA226, taken from the BSP's Registration (`XR_REGISTER`); serialize blocking accesses on a single task.

Configuration parameters (`Param`):

- `i2c_addr`: 7-bit device address (`0x40`–`0x4F`) without the R/W bit, default 64 (`0x40`).
- `shunt_resistor_uohm`: shunt resistance in µΩ, default 2000 (2 mΩ); must be positive, otherwise `ConfigureDevice()` returns `ARG_ERR`.
- `sample_interval_ms`: minimum interval between polls in ms, default 10; 0 is treated as 1. The actual poll period is also bounded by `settings.monitor_sleep_ms`.
- `i2c_timeout_ms`: timeout per I2C transaction in ms, default 50; 0 is treated as 50.
- `data_topic_name`: name of the published Topic, default `"ina226_data"`.
- `averaging`: hardware averaging enum (`INA226::Averaging::AVG_1` through `AVG_1024`), default `AVG_4`.
- `bus_conv_time`: bus voltage conversion time enum (`INA226::ConversionTime::US_140` through `US_8244`), default `US_1100`.
- `shunt_conv_time`: shunt voltage conversion time enum (`INA226::ConversionTime::US_140` through `US_8244`), default `US_1100`.
- `auto_init`: when `true`, attempt one configuration in the constructor, default `false`.

## 4. Topic

| Topic | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `data_topic_name`（默认 `ina226_data`） | 发布 | `INA226::Data` | 功率监测采样，字段见第 2 节 |

| Topic | Direction | Type | Meaning |
| --- | --- | --- | --- |
| `data_topic_name` (default `ina226_data`) | Publish | `INA226::Data` | Power-monitor sample, fields in section 2 |

## 5. 配置示例 / Configuration Example

`xrobot instance add xiaoshuaijie/INA226` 写入的实例，`i2c` 填写为 BSP 通过 `XR_REGISTER`（硬件注册）注册的 I2C 名称：

An instance written by `xrobot instance add xiaoshuaijie/INA226`, with `i2c` set to an I2C name registered by the BSP with `XR_REGISTER` (Registration):

```yaml
modules:
  - module: xiaoshuaijie/INA226
    id: ina226_0
    args:
      - i2c: meter_i2c
      - param:
          i2c_addr: 64
          shunt_resistor_uohm: 2000
          sample_interval_ms: 10
          i2c_timeout_ms: 50
          data_topic_name: "ina226_data"
          averaging: INA226::Averaging::AVG_4
          bus_conv_time: INA226::ConversionTime::US_1100
          shunt_conv_time: INA226::ConversionTime::US_1100
          auto_init: false
settings:
  monitor_sleep_ms: 2
```

## 6. 依赖与硬件 / Dependencies and Hardware

依赖：LibXR（C++20）。

硬件：一片通过 I2C 连接的 INA226 和外部分流电阻；I2C 由 BSP 通过 `XR_REGISTER` 注册，时基与平台在构造模块前完成初始化。

Dependencies: LibXR (C++20).

Hardware: one INA226 connected over I2C with an external shunt resistor; the I2C bus is registered by the BSP with `XR_REGISTER`, and the timebase and platform are initialized before module construction.
