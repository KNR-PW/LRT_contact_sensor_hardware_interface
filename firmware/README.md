# XIAO ESP32C3 Contact Sensor Firmware

Arduino firmware for wireless contact sensors integrated with
the LRT ROS 2 contact sensor hardware interface.

## Hardware

- Seeed Studio XIAO ESP32C3
- Analog contact sensor
- MCP601 voltage follower
- D3 (GPIO5, ADC2 Channel 0) as analog input

## Requirements

- Arduino IDE 2.x
- ESP32 by Espressif Systems 3.1.0
- Board: XIAO_ESP32C3
- USB CDC On Boot: Enabled
- Serial Monitor: 115200 baud

## Configuration

1. Copy `config.h.example` to `config.h`.
2. Configure WiFi credentials.
3. Set the IPv4 address of the ROS 2 computer.
4. Assign a unique sensor ID.
5. Open `XIAO_C3_PROGRAM.ino` in Arduino IDE.
6. Compile and upload the firmware.

## Sensor IDs

| ID | Sensor |
|----|--------|
| 1 | Front Left |
| 2 | Front Right |
| 3 | Rear Left |
| 4 | Rear Right |

## Communication

| Parameter | Value |
|-----------|-------|
| Protocol | UDP |
| ROS 2 destination port | 5005 |
| Diagnostic destination port | 5006 |
| Local UDP port | 6000 + SENSOR_ID |
| Sampling frequency | 20 Hz |
| ADC resolution | 12 bits |
| Default contact threshold | 125 |

## UDP packet format

The firmware sends a 3-byte binary packet.

| Field | Type | Size |
|-------|------|------|
| sensor_id | uint16_t little-endian | 2 bytes |
| contact | uint8_t | 1 byte |

The hardware interface responds with a 2-byte acknowledgement
containing the sensor ID.

## Diagnostics

The diagnostic UDP stream uses the following CSV format:

`LRT1,sensor_id,sequence,uptime_ms,adc,contact,ack`

## Known limitations

The ESP32-C3 ADC2 peripheral has documented hardware limitations.
This firmware uses the legacy ADC driver to access GPIO5.

ADC readings must be verified with WiFi enabled.
The contact threshold should be calibrated individually for each sensor.

The ROS 2 hardware interface retains the last received contact
state when communication is interrupted.
