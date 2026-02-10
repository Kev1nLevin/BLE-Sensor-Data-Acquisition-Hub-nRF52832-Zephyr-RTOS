# BLE Sensor Data Acquisition Hub

**nRF52832 | Zephyr RTOS | ICM-42688-P IMU | SPI NOR Flash**

A real-time sensor acquisition system that reads 6-axis IMU data over SPI and streams wirelessly via BLE GATT services, with timestamped data logging to external flash memory and optimized power management.

---

## Architecture

```
┌─────────────────────────────────────────────────────────┐
│                    nRF52832 SoC                         │
│                                                         │
│  ┌──────────┐    ┌──────────────┐    ┌──────────────┐  │
│  │ IMU      │───▶│ Circular     │───▶│ BLE GATT     │──│──▶ Central
│  │ Driver   │SPI │ Buffer       │    │ Service       │  │   (Phone/PC)
│  │(ICM42688)│    │ (512 samples)│    │ (Notify)      │  │
│  └──────────┘    └──────┬───────┘    └──────────────┘  │
│                         │                               │
│                         ▼                               │
│                  ┌──────────────┐                       │
│                  │ Flash Logger │                       │
│                  │ (SPI NOR)    │                       │
│                  │ CRC + Wear   │                       │
│                  └──────────────┘                       │
│                                                         │
│  ┌──────────────────────────────────────────────────┐  │
│  │ Power Management (Zephyr PM Subsystem)           │  │
│  │ Profiles: High-Perf | Balanced | Low-Power | ULP │  │
│  └──────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────┘
```

## Features

- **Real-time IMU acquisition** at configurable rates (up to 1 kHz) over SPI at 24 MHz
- **Lock-free SPSC circular buffer** decouples sensor reads from BLE transmission
- **Custom BLE GATT service** with characteristics for data streaming, configuration, status, flash log download, and device commands
- **Timestamped flash logging** with CRC-16 integrity checks, sector-level wear leveling, and automatic erase management
- **4 power profiles** leveraging Zephyr's PM subsystem — from full performance to ultra-low-power (accel-only, wake-on-motion)
- **Runtime reconfiguration** — sampling rate, sensor ranges, streaming/logging modes all adjustable over BLE

## Hardware

| Component | Part | Interface |
|-----------|------|-----------|
| MCU | nRF52832 (PCA10040-DK) | — |
| IMU | ICM-42688-P (6-axis) | SPI1 @ 24 MHz |
| Flash | W25Q80DV (1 MB SPI NOR) | SPI2 @ 8 MHz |
| Debug | UART0 (115200 baud) | USB-UART |

### Pin Mapping

| Signal | Pin | Function |
|--------|-----|----------|
| IMU SCK | P0.25 | SPI1 Clock |
| IMU MOSI | P0.24 | SPI1 Data Out |
| IMU MISO | P0.23 | SPI1 Data In |
| IMU CS | P0.22 | SPI1 Chip Select |
| IMU INT1 | P0.11 | Data Ready IRQ |
| Flash SCK | P0.19 | SPI2 Clock |
| Flash MOSI | P0.20 | SPI2 Data Out |
| Flash MISO | P0.21 | SPI2 Data In |
| Flash CS | P0.18 | SPI2 Chip Select |

## BLE Service

**Service UUID:** `12345678-1234-5678-1234-56789abcdef0`

| Characteristic | UUID | Properties | Description |
|---------------|------|------------|-------------|
| IMU Data | `...def1` | Notify | Batched IMU samples (accel + gyro) |
| Sensor Config | `...def2` | Read/Write | Sampling rate, ranges, enable flags |
| Device Status | `...def3` | Read/Notify | State, battery, uptime, flash usage |
| Flash Log | `...def4` | Notify | Bulk log data download |
| Command | `...def5` | Write | Start/stop, erase, reset, self-test |

### Command Opcodes

| Opcode | Command | Description |
|--------|---------|-------------|
| 0x01 | START_SAMPLING | Begin data acquisition |
| 0x02 | STOP_SAMPLING | Halt data acquisition |
| 0x03 | START_LOGGING | Enable flash logging |
| 0x04 | STOP_LOGGING | Disable flash logging |
| 0x05 | ERASE_FLASH | Erase all log data |
| 0x06 | DOWNLOAD_LOG | Stream log over BLE |
| 0x07 | RESET_DEVICE | Cold reboot |
| 0x08 | SELF_TEST | Run IMU self-test |

## Build & Flash

### Prerequisites

- [Zephyr SDK](https://docs.zephyrproject.org/latest/develop/getting_started/index.html) (v0.16+)
- nRF Command Line Tools (nrfjprog)
- Python 3.8+

### Build

```bash
# Set up Zephyr environment
source ~/zephyrproject/zephyr/zephyr-env.sh

# Build for nRF52832-DK
west build -b nrf52dk_nrf52832 -p always

# Flash
west flash

# Monitor serial output
screen /dev/ttyACM0 115200
```

### Build with custom config

```bash
west build -b nrf52dk_nrf52832 -- \
    -DCONFIG_SENSOR_SAMPLING_RATE_HZ=200 \
    -DCONFIG_SENSOR_BATCH_SIZE=20
```

## Configuration

Key options in `Kconfig` / `prj.conf`:

| Option | Default | Description |
|--------|---------|-------------|
| `SENSOR_SAMPLING_RATE_HZ` | 100 | IMU acquisition rate |
| `SENSOR_BATCH_SIZE` | 10 | Samples per BLE notification |
| `CIRCULAR_BUFFER_CAPACITY` | 512 | Ring buffer depth (power of 2) |
| `FLASH_LOG_MAX_SECTORS` | 256 | Flash log capacity (× 4 KB) |
| `PM_IDLE_TIMEOUT_MS` | 500 | Idle-to-sleep timeout |

## Power Consumption (Estimated)

| Profile | Avg Current | Use Case |
|---------|------------|----------|
| High Performance | ~8 mA | Continuous streaming, no sleep |
| Balanced | ~3 mA | Sleep between sample bursts |
| Low Power | ~1 mA | Reduced ODR, radio sleep when idle |
| Ultra Low Power | ~50 µA | Accel-only, wake on motion |

## Project Structure

```
ble-sensor-hub/
├── CMakeLists.txt
├── Kconfig                         # Custom configuration options
├── prj.conf                        # Zephyr project configuration
├── boards/
│   └── nrf52dk_nrf52832.overlay    # Devicetree hardware description
├── include/
│   ├── sensor_hub.h                # Common types and definitions
│   ├── imu_driver.h                # IMU SPI driver API
│   ├── ble_service.h               # BLE GATT service API
│   ├── flash_logger.h              # Flash logging API
│   ├── circular_buffer.h           # Ring buffer API
│   ├── sensor_pipeline.h           # Pipeline orchestrator API
│   └── power_mgmt.h                # Power management API
├── src/
│   ├── main.c                      # Application entry point
│   ├── imu_driver.c                # SPI IMU implementation
│   ├── ble_service.c               # BLE GATT implementation
│   ├── flash_logger.c              # Flash log with CRC + wear leveling
│   ├── circular_buffer.c           # Lock-free SPSC ring buffer
│   ├── sensor_pipeline.c           # Data flow orchestrator
│   └── power_mgmt.c                # Zephyr PM integration
└── docs/
    └── ble_protocol.md             # BLE protocol documentation
```

## License

Apache-2.0
