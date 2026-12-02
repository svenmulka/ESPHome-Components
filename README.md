# ESPHome Components for M-Bus and wM-Bus

![License](https://img.shields.io/badge/license-GPLv3-f3922d?style=for-the-badge&labelColor=2b4c5a)

Custom [ESPHome](https://esphome.io/) components for wired M-Bus and wireless M-Bus (wM-Bus) meter communication and data processing.

This repository is a fork of [IoTLabs ESPHome-Components](https://github.com/IoTLabs-pl/ESPHome-Components), maintained and extended by Ingenieurbüro Mulka (IB-Mulka). Its focus is meter communication and the reuse of a common telegram processing infrastructure across different transport interfaces.

## Overview

The main changes compared with the upstream project are:

- A common frame-source interface decoupling meter processing from the communication interface.
- Shared frame types, timestamps and protocol processing for wired and wireless M-Bus.
- Wired M-Bus communication via UART, currently implemented for Engelmann SensoStar U heat meters.
- Improved reception robustness of the SX1276 radio implementation.
- Extended Engelmann meter drivers and driver field discovery during configuration validation.
- Optimized meter field storage, separate telegram and meter state, and telegram-based field aging.

## Architecture

```mermaid
flowchart TD
    RF["Wireless M-Bus meters"] --> RADIO["wmbus_radio<br/>SX1276 / SX1262"]
    METER["Engelmann SensoStar U"] --> UART["mbus_uart<br/>Wired M-Bus via UART"]
    subgraph COMPONENTS["ESPHome M-Bus components"]
        RADIO --> SOURCE["wmbus_common<br/>FrameSource / Frame / Timestamp"]
        UART --> SOURCE
        SOURCE --> WM["wmbus_meter<br/>Meter management and decoding"]
        DRIVERS["wmbusmeters and IB-Mulka<br/>extended driver definitions"] -.-> WM
    end
    WM --> ENTITIES["ESPHome sensors and automations"]
    ENTITIES --> HA["Home Assistant / MQTT"]
```

The diagram shows the logical data flow rather than C++ include dependencies. Both communication components implement the common `wmbus::FrameSource` interface. Meter processing is independent of whether the frame was received over a radio or UART interface.

## Components

| Component | Purpose |
| --- | --- |
| [`wmbus_common`](#wmbus_common) | Shared frame types, protocol processing and decoder infrastructure |
| [`wmbus_meter`](#wmbus_meter) | Meter management, decoding and ESPHome entities |
| [`wmbus_radio`](#wmbus_radio) | Wireless M-Bus reception |
| [`mbus_uart`](#mbus_uart) | Wired M-Bus communication via UART |

## Hardware and compatibility

| Hardware | Status |
| --- | --- |
| Semtech SX1276 | Tested; receive path revised for improved robustness |
| Semtech SX1262 | Existing upstream implementation; not verified with this fork |
| Engelmann SensoStar U with ESP32-C6 WLAN module | Tested with `mbus_uart` |
| Other wired M-Bus meters | Not verified; the current polling sequence is SensoStar-specific |

The SX1262 status does not imply a known defect. Its operation has not been validated following the changes in this fork.

## `wmbus_common`

This component provides the shared frame types, frame-source interface (`wmbus::FrameSource`), timestamps and protocol processing for wired and wireless M-Bus. Meter telegrams are decoded using the driver definitions of [wmbusmeters](https://wmbusmeters.org/), compiled into the firmware at build time. See [components/wmbus_common/README.md](components/wmbus_common/README.md) for details.

**Example configuration:**

Choose one of the following configurations:

```yaml
wmbus_common:
  drivers: all
```

```yaml
wmbus_common:
  drivers:
    - sensostar_ibm
    - waterstarm_ibm
```

```yaml
wmbus_common:
  drivers:
    - name: waterstarm_ibm
      fields:
        - total_m3
    - name: sensostar_ibm
      fields:
        - total_kwh
        - forward_max_c
```

If you use `wmbus_meter` component, you may not need to configure `wmbus_common` component, as it will be automatically included as a dependency. Dependent components will automatically load required drivers and fields based on their configuration, so specifying them on this level is redundant.

However, if you want to load specific drivers or fields that are not required by any dependent component, you should specify them in `wmbus_common` configuration. These are also the drivers a meter with `type: auto` chooses from.

### Extended meter drivers

IB-Mulka maintains extended XMQ driver definitions providing additional measurement values and meter-specific registers:

| Driver definition | Meter |
| --- | --- |
| `sensostar_ibm.xmq` | Engelmann SensoStar |
| `waterstarm_ibm.xmq` | Engelmann WaterStar M |

These drivers use the shared decoding infrastructure for both wired and wireless M-Bus. Standard wmbusmeters drivers remain available.

## `wmbus_meter`

This component manages individual meters independently of their transport. It consumes frames from a compatible frame source (`wmbus_radio` or `mbus_uart`) and provides decoded meter values to ESPHome sensors and automations.

**Wireless M-Bus example (Engelmann WaterStar M):**

```yaml
wmbus_meter:
  id: my_water_meter
  source_id: radio_component
  meter_id: 12345678
  type: waterstarm_ibm
  key: "00000000000000000000000000000000"
  on_telegram:
    - then:
        - logger.log:
            level: WARN
            format: "Telegram: %s"
            args: ["telegram->as_json().c_str()"]
```

**Wired M-Bus example (Engelmann SensoStar U):**

```yaml
wmbus_meter:
  id: my_heat_meter
  source_id: mbus_component
  meter_id: 12345678
  type: sensostar_ibm

sensor:
  - platform: wmbus_meter
    parent_id: my_heat_meter
    name: "Total Heat Energy"
    field: total_kwh
  - platform: wmbus_meter
    parent_id: my_heat_meter
    name: "Flow Temperature"
    field: forward_c
  - platform: wmbus_meter
    parent_id: my_heat_meter
    name: "Maximum Flow Temperature"
    field: forward_max_c
```

Combine these examples with the respective radio or UART configuration below. Replace the example meter IDs and encryption key with those of your own meters.

`source_id` identifies the frame source, either a `wmbus_radio` or an `mbus_uart` component. It replaces the former `radio_id` parameter.

`type` is the driver name, or `auto` to detect the driver from the first telegram among the drivers listed in `wmbus_common`.
`key` parameter is optional and allows encrypted telegrams to be decoded where supported by the protocol and decoder. It should be provided as hexadecimal or ASCII encoded string. If not set, packets will be processed as unencrypted.

### Driver field discovery and selective loading

During ESPHome configuration validation, all fields available for the selected meter driver are listed in the validated YAML configuration. This allows users to discover supported fields without inspecting the XMQ driver definition.

Available fields are not necessarily loaded into the firmware. To reduce memory usage, fields are selected at build time through sensor configurations or explicit field selection in `wmbus_common`. The actual fields received depend on the contents of each telegram.

### Meter state and field aging

Internal storage and management of decoded fields have been optimized for embedded devices. The accumulated meter state is maintained separately from the contents of individual telegrams.

Field values are retained across telegrams and refreshed when received again. Values that are not refreshed within 200 received telegrams are automatically removed from the meter state. Aging is based on telegram count, not elapsed time, and does not provide a timeout for an offline meter.

### Telegram automations

Component provides `on_telegram` trigger that can be used to send data to a remote server or process it in any other way. It can be used to send data to MQTT broker, HTTP server, or any other service. Two objects are available in the automation lambdas:

- `meter`: the meter state, containing the accumulated decoded meter fields.
- `telegram` (`TelegramInfo`): the decoded information from the current telegram only, containing only fields present in that received telegram.

Use `telegram->as_json()` to inspect the current telegram, rather than the accumulated meter state.

`meter->as_json()` returns the media and the meter's fields: `{"media":"water","total_m3":123.456,"status":"OK"}`.

On the `wmbus_meter` platform, you can use the following sensors to provide data to Home Assistant/MQTT:

- **sensor**: as abstraction for numerical values from the meter, such as consumption, volume, etc.

  ```yaml
  sensor:
    - platform: wmbus_meter
      id: my_water_meter_consumption
      parent_id: my_water_meter
      name: "Water Meter Total Consumption"
      field: total_m3
  ```

  By default, unit of measurement and accuracy decimals are picked from the field name, but you can override them. To publish the value in another unit, ESPHome's `multiply` filter may be useful.

- **text_sensor**
  ```yaml
  text_sensor:
    - platform: wmbus_meter
      id: some_sensor
      parent_id: my_water_meter
      name: My Water Meter Timestamp
      field: timestamp
  ```

  Besides the driver's fields, `timestamp` and `media` are available.

When you use `sensor` and `text_sensor` platforms, required fields will be automatically loaded for corresponding driver, so you don't need to specify them in `wmbus_common` component configuration.

For both `sensor` and `text_sensor`, all config from generic [Sensor](https://esphome.io/components/sensor/index.html) and [Text Sensor](https://esphome.io/components/text_sensor/index.html) components is available, so you can use filters, icons, etc.

## `wmbus_radio`
This component provides a radio interface for 868 MHz LoRa transceivers, allowing it to receive wM-Bus packets. The SX1276 receive path has been revised to improve reception robustness. The existing SX1262 implementation is retained but has not been verified with this fork.
An `spi` component must be configured. The upstream implementation requires ESPHome 2026.8.0 or newer.

**SX1276 example:**

```yaml
spi:
  clk_pin: GPIO0
  mosi_pin: GPIO1
  miso_pin: GPIO2
  id: spi_bus

wmbus_radio:
  id: radio_component
  radio_type: SX1276
  cs_pin: GPIO3
  reset_pin: GPIO4
  dio1_pin: GPIO5

```

`reset_pin` and `dio1_pin` go to the RESET and DIO1 pins of the radio module. `irq_pin` is the old name of `dio1_pin`; it still works with a deprecation warning and will be removed in 2027.3.0.

**SX1262 example (inherited from upstream, not verified with this fork):**

```yaml
spi:
  clk_pin: GPIO0
  mosi_pin: GPIO1
  miso_pin: GPIO2

wmbus_radio:
  id: radio_component
  radio_type: SX1262
  cs_pin: GPIO3
  reset_pin: GPIO4
  busy_pin: GPIO5
  dio1_pin: GPIO6
  rf_switch: true
  tcxo_voltage: 1.8V
  use_dcdc: true
```

SX1262 also needs `busy_pin` wired to its BUSY pin. `tcxo_voltage` is optional and accepts the supported SX1262 voltages: `1.6V`, `1.7V`, `1.8V`, `2.2V`, `2.4V`, `2.7V`, `3.0V`, or `3.3V`. It defaults to `0V`, for modules where DIO3 does not control a TCXO. `rf_switch` defaults to `false`; enable it only when DIO2 drives the RF switch. `use_dcdc` defaults to `true`. `rx_boost` (default `false`) switches the receiver to boosted gain, trading a little more current for better sensitivity.

### Radio automations

- `on_packet` exposes `packet` and `statistics` (radio statistics).
- `on_frame` exposes `frame` (the received M-Bus frame).

The following logging example illustrates the available objects. Add the automation blocks to the radio configuration above.

```yaml
wmbus_radio:
  on_packet:
    - then:
        - logger.log:
            level: WARN
            format: "Radio statistics: %s"
            args: ["statistics->as_json().c_str()"]
        - logger.log:
            level: WARN
            format: "Packet: %s"
            args: ["packet->as_json().c_str()"]
        - logger.log:
            level: WARN
            format: "Packet-Hex: %s"
            args: ["packet->as_hex().c_str()"]
  on_frame:
    - then:
        - logger.log:
            level: WARN
            format: "Frame: %s"
            args: ["frame->as_json().c_str()"]
        - logger.log:
            level: WARN
            format: "Frame: https://wmbusmeters.org/analyze/%s"
            args: ["frame->as_hex().c_str()"]
```

## `mbus_uart`

This component provides wired M-Bus communication via ESPHome's UART interface. It implements `wmbus::FrameSource`, allowing received M-Bus frames to be processed by the same `wmbus_meter` infrastructure as wireless M-Bus frames.

The current implementation is intended for the Engelmann SensoStar U heat meter with an ESP32-C6 WLAN module. It uses periodic polling, UART receive buffering, response timeouts and a request/response state machine.

**Example configuration:**

```yaml
uart:
  - id: mbus_serial
    tx_pin: GPIO6  # ESP32-C6 SensoStar WLAN module
    rx_pin: GPIO7  # ESP32-C6 SensoStar WLAN module
    baud_rate: 2400
    data_bits: 8
    parity: EVEN
    stop_bits: 1

mbus_uart:
  id: mbus_component
  uart_id: mbus_serial
  update_interval: 30s
  on_frame:
    - mark_as_handled: false
      then:
        - logger.log:
            level: WARN
            format: "Frame: https://wmbusmeters.org/analyze/%s"
            args: ["frame->as_hex().c_str()"]
```

The UART pin assignments follow the ESP32-C6 SensoStar module hardware configuration. Adapt them to your own hardware as required.

The default `update_interval` is 30 seconds. The optional `on_frame` automation exposes the received `wmbus::Frame` pointer as `frame`. `mark_as_handled` defaults to `false`; when enabled, it prevents subsequent handlers that respect the handled flag from processing the frame.

### SensoStar U measurement sequence

Each successful polling cycle is intended to:

1. Request meter data using `REQ_UD2` and publish the received `RSP_UD` frame.
2. Clear the stored maximum values.
3. Request an update of the calculated measurement values for subsequent readout.

The last two operations are SensoStar-specific. This component is not currently a general-purpose M-Bus master for arbitrary wired meters or multi-meter bus installations.

### SensoStar WLAN module hardware

The hardware is based on the WLAN module documented in [STB3/esphome-sensostar](https://github.com/STB3/esphome-sensostar). Refer to that project for hardware details and pin assignments. The [ESP32-C6 board configuration](https://github.com/STB3/esphome-sensostar/blob/main/sensostar_white_LAN.yaml) documents the shared UART pin assignment of the red and white boards.

This implementation uses the hardware of that project, but does not use its firmware source code.

**External power supply detection:** Unlike the original firmware approach, this implementation explicitly requests an update of the calculated measurement values. With the tested SensoStar U setup, the additional plug or adapter used to signal the presence of an external power supply to the meter is therefore no longer required for this readout method. This does not eliminate the power supply required to operate the WLAN module.

The UART connection is intended for the module's compatible internal meter interface. A conventional external two-wire M-Bus installation requires appropriate interface hardware; it must not be connected directly to ESP GPIO pins.

## Related projects and acknowledgements

- [IoTLabs ESPHome-Components](https://github.com/IoTLabs-pl/ESPHome-Components) — upstream project and basis of this fork.
- [SzczepanLeon's ESPHome Components](https://github.com/SzczepanLeon/esphome-components) — foundation of the `wmbus_*` components.
- [wmbusmeters](https://wmbusmeters.org/) — meter decoding infrastructure and driver definitions.
- [IoTLabs wM-Bus-Gateway](https://github.com/IoTLabs-pl/wM-Bus-Gateway) — upstream wireless gateway project.
- [STB3/esphome-sensostar](https://github.com/STB3/esphome-sensostar) — SensoStar WLAN module hardware and original firmware project.

Thanks to the original authors and contributors for making their work publicly available.

## License

This repository is licensed under the GNU General Public License, version 3 (GPLv3), as in the upstream project. See the [LICENSE](LICENSE) file for the full license text.

Existing copyright and license notices are retained. The newly developed `mbus_uart` component is also released under GPLv3. Referenced external projects and hardware retain their respective licenses.
