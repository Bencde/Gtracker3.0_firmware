# Gtracker3.0 – STM32 Firmware

![Platform](https://img.shields.io/badge/Platform-STM32U545-03234B)
![Language](https://img.shields.io/badge/Language-C-00599C)
![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE-3CB4E7)
![Communication](https://img.shields.io/badge/Communication-MQTT%20%2F%20TLS-660066)
![Status](https://img.shields.io/badge/Status-In%20Development-orange)

Gtracker3.0 is a custom-designed, battery-powered GPS tracking device featuring cellular connectivity, satellite positioning, environmental monitoring and onboard route recording.

The project covers the entire development process, from custom hardware design and embedded firmware development to a dedicated Android application.

This repository contains the embedded firmware running on the STM32U545 microcontroller.

## Related Repository

- [Gtracker3.0 Android Application](https://github.com/Bencde/Gtracker3.0_Android_App)

The companion application is developed using Flutter and communicates with the tracker through an MQTT broker over TLS.

---

## Features

- GNSS-based positioning
- LTE cellular connectivity
- MQTT communication over TLS
- Remote device monitoring and control
- Device pairing and session management
- Continuous route recording
- External flash storage
- Wireless route download
- Battery voltage and charge level monitoring
- Temperature, humidity and atmospheric pressure measurements
- Dynamic system clock scaling
- Configurable UART logging
- Manual AT command interface
- Remote hardware diagnostics
- Remote device shutdown

---

## Hardware Overview

The firmware is designed for a custom PCB built around the STM32U545 microcontroller and the Quectel BG95-M3 cellular module.

| Component | Device | Function |
|---|---|---|
| Microcontroller | STM32U545CET6 | Main processing and peripheral control |
| Cellular module | Quectel BG95-M3 | LTE communication and GNSS positioning |
| External flash | Infineon S25FS256S | 256 Mbit (32 MB) non-volatile storage |
| Environmental sensor | Bosch BME280 | Temperature, humidity and pressure |
| DC-DC converter | Texas Instruments TPS63000 | Buck-boost power conversion |
| Debug interface | ST-LINK | Programming and debugging |

### Peripheral Interfaces

| Interface | Function |
|---|---|
| UART1 | Debug console and diagnostic logging |
| UART4 | BG95 modem communication |
| OCTOSPI | External flash communication |
| I2C | BME280 communication |
| ADC | Battery voltage measurement |
| TIM2 | Periodic route recording |
| GPDMA | UART and ADC data transfers |
| RNG | Session token generation |
<img width="3336" height="2016" alt="GPStracker_3 0_front" src="https://github.com/user-attachments/assets/8a1bce31-3c5e-4854-b2b0-624d3039bee0" />

<img width="2069" height="2016" alt="GPStracker_3 0_back_cuted" src="https://github.com/user-attachments/assets/92b7797a-7738-4661-945a-0f14cc3fafd8" />


---

## System Architecture

```mermaid
flowchart TD
    APP["Android Application<br/>Flutter"]
    BROKER["MQTT Broker"]
    BG95["Quectel BG95-M3<br/>LTE and GNSS"]
    MCU["STM32U545"]
    FLASH["External Flash<br/>S25FS256S"]
    SENSOR["Environmental Sensor<br/>BME280"]
    BATTERY["Battery Monitoring"]
    DEBUG["UART Debug Console"]

    APP <-->|MQTT over TLS| BROKER
    BROKER <-->|Cellular Network| BG95
    BG95 <-->|UART4| MCU
    MCU <-->|OCTOSPI| FLASH
    MCU <-->|I2C| SENSOR
    BATTERY -->|ADC| MCU
    MCU <-->|UART1| DEBUG
```

The STM32 microcontroller manages the application logic, peripheral interfaces, data acquisition and route storage.

The BG95-M3 provides cellular connectivity, GNSS positioning and the TLS socket used by the MQTT client running on the microcontroller.

The Android application provides a remote interface for monitoring and controlling the device.

---

## Firmware Architecture

The firmware is written in C using the STM32 HAL libraries and follows a modular, state-machine-based architecture.

The main application processes incoming communication, monitors device states and schedules hardware operations.

### Main Software Modules

| File | Description |
|---|---|
| `main.c` | System initialization and main application loop |
| `Gtracker_system.c` | Board control, power management and battery monitoring |
| `gtracker_system_clock.c` | Dynamic clock configuration |
| `UART_system.c` | UART reception, command processing and debug bridge |
| `uart_log.c` | Configurable diagnostic logging |
| `BG95.c` | Main modem state machine |
| `BG95_boot.c` | Modem initialization and network connection |
| `BG95_at.c` | AT command processing |
| `BG95_mqtt.c` | MQTT packet handling and communication |
| `BG95_requests.c` | Command parsing, pairing and request dispatching |
| `BG95_device.c` | Device status and hardware diagnostics |
| `BG95_gnss.c` | GNSS positioning and radio resource management |
| `BG95_recording.c` | Periodic position acquisition |
| `BG95_route.c` | Route storage and retrieval |

### Startup Sequence

1. Initialize the microcontroller and system clocks.
2. Initialize the peripheral interfaces.
3. Initialize the external flash memory.
4. Power on the BG95-M3 module.
5. Establish cellular network connectivity.
6. Activate the data connection.
7. Configure and establish the TLS connection.
8. Connect to the MQTT broker.
9. Subscribe to the device command topic.
10. Enter normal application operation.

---

## MQTT Communication

The tracker communicates with the Android application using MQTT 3.1.1 over a TLS connection.

| Parameter | Configuration |
|---|---|
| Protocol | MQTT 3.1.1 |
| Transport | TLS 1.2 |
| Port | 8883 |
| Payload format | JSON |
| Quality of Service | QoS 1 |
| Session management | Token-based pairing |

### MQTT Topics

| Topic | Direction |
|---|---|
| `gtracker/<device_id>/cmd` | Application → Tracker |
| `gtracker/<device_id>/reply/<app_id>` | Tracker → Application |

Each tracker uses a configurable topic prefix. Responses are published to an application-specific reply topic.

### Supported Commands

| Command | Description |
|---|---|
| `pair` | Establish a session with the tracker |
| `session.renew` | Extend the active session |
| `unpair` | Release the current session |
| `status.get` | Retrieve the current device status |
| `gps.set` | Enable or disable GNSS |
| `position.get` | Request a fresh GNSS position |
| `recording.set` | Start or stop route recording |
| `route.get` | Download recorded route data |
| `adc.test` | Read ADC and battery voltage measurements |
| `sensor.test` | Read environmental sensor measurements |
| `flash.test` | Test external flash memory |
| `device.off` | Perform a controlled device shutdown |

### Example Pairing Request

```json
{
  "id": "1",
  "op": "pair",
  "app_id": "DemoClient000000000001",
  "pair_key": "YOUR_PAIR_KEY"
}
```

The tracker generates a session token using the STM32 hardware random number generator. The application uses this token to authenticate subsequent requests.

### Example Status Request

```json
{
  "id": "2",
  "op": "status.get",
  "session_token": "SESSION_TOKEN_FROM_PAIR"
}
```

The JSON examples are formatted for readability. Send each request as a compact, single-line JSON payload.

---

## GNSS and Route Recording

The BG95-M3 shares internal resources between cellular communication and GNSS positioning.

The firmware dynamically manages radio priority to coordinate position acquisition and MQTT communication.

During route recording, TIM2 periodically triggers a position acquisition request. The main application processes the request, obtains a valid GNSS fix and stores the recorded position in external flash memory.

Each stored position contains:

- Latitude
- Longitude
- UTC timestamp
- CRC-32 integrity information

Route data can be downloaded remotely using the `route.get` command. Cursor-based pagination allows large routes to be transferred across multiple MQTT messages.

> **Important:** Starting a new recording erases the previous route from the dedicated recording sector. Download any route you want to keep before starting a new recording.

---

## Power Management

Power consumption is an important design consideration for the battery-powered tracker.

The firmware supports two system clock profiles.

| Operating mode | CPU frequency | Purpose |
|---|---|---|
| Normal mode | 24 MHz | General operation and monitoring |
| Performance mode | 55 MHz | Processing-intensive operations |

The higher clock frequency is used during selected operations, such as route data preparation. The system can subsequently return to its normal operating frequency.

Additional power management features include:

- External flash sleep mode
- GNSS activation on demand
- Controlled modem power sequencing
- Peripheral clock management
- Remote device shutdown

---

## UART Debugging and Logging

The firmware provides a UART-based diagnostic interface through UART1.

Diagnostic logging and manual modem communication can be controlled independently during runtime.

### UART Commands

| Command | Function |
|---|---|
| `LOGON` | Enable diagnostic logging |
| `LOGOFF` | Disable diagnostic logging |
| `DEBUGON` | Enable the manual UART bridge |
| `DEBUGOFF` | Return to normal firmware operation |

Commands are case-sensitive and must be terminated with a line ending.

### Manual Modem Communication

When debug mode is enabled, UART1 is connected to the BG95 communication interface through a software UART bridge.

This allows direct interaction with the modem using AT commands.

Example:

```text
DEBUGON
AT
AT+CSQ
AT+CEREG?
DEBUGOFF
```

Exit debug mode before changing the diagnostic logging settings.

### Example Status Output

```text
---------- STATUS ----------
Battery:        78 %
LTE signal:     -73 dBm
GPS enabled:    YES
GPS fix:        YES
GPS CN0:        38 dB-Hz
Recording:      NO
----------------------------
```

Disabling diagnostic logging does not disable MQTT communication or remote status requests.

---

## Getting Started

### Requirements

- STM32CubeIDE
- ST-LINK programmer/debugger
- Gtracker3.0 hardware
- Active SIM card with cellular data access
- MQTT broker with TLS support
- Compatible LTE and GNSS antennas

### 1. Clone the Repository

Clone or download this repository to your local machine.

### 2. Import the Project

Open STM32CubeIDE and navigate to:

**File → Import → General → Existing Projects into Workspace**

Select the cloned project directory and import the project.

### 3. Configure the Device

The private configuration file is excluded from version control to protect network credentials and device-specific information.

Create the following file locally:

`Core/Src/BG95/BG95_config.h`

Example configuration:

```c
#ifndef BG95_CONFIG_H
#define BG95_CONFIG_H

#define MQTT_HOST            "your-broker.example.com"
#define MQTT_USER            "YOUR_MQTT_USERNAME"
#define MQTT_PASSWORD        "YOUR_MQTT_PASSWORD"
#define MQTT_CLIENT          "YOUR_CLIENT_ID"
#define MQTT_APN             "YOUR_NETWORK_APN"
#define MQTT_CA              "broker-ca.pem"

#define BG95_PAIR_KEY        "YOUR_PRIVATE_PAIRING_KEY"
#define BG95_TRACKER_PREFIX  "gtracker/YOUR_DEVICE_ID"

#endif
```

Replace all example values with your own configuration.

The corresponding CA certificate must also be uploaded to the BG95 module's internal file system.

> **Security:** Never commit real MQTT credentials, private pairing keys or other sensitive configuration data to a public repository.

### 4. Build and Flash

1. Connect the ST-LINK debugger to the target hardware.
2. Build the project using STM32CubeIDE.
3. Flash the firmware to the microcontroller.
4. Open a serial terminal connected to UART1.
5. Enable diagnostic logging using `LOGON`.
6. Verify cellular and MQTT connectivity.
7. Connect to the tracker using the Android application.

---

## Project Structure

```text
Gtracker3.0/
├── Core/
│   ├── Inc/
│   │   ├── BG95.h
│   │   ├── UART_system.h
│   │   └── uart_log.h
│   └── Src/
│       ├── BG95/
│       │   ├── BG95.c
│       │   ├── BG95_at.c
│       │   ├── BG95_boot.c
│       │   ├── BG95_device.c
│       │   ├── BG95_gnss.c
│       │   ├── BG95_mqtt.c
│       │   ├── BG95_recording.c
│       │   ├── BG95_requests.c
│       │   └── BG95_route.c
│       ├── main.c
│       ├── Gtracker_system.c
│       ├── gtracker_system_clock.c
│       ├── UART_system.c
│       └── uart_log.c
├── Drivers/
├── Gtracker3.0.ioc
├── .gitignore
└── README.md
```

The structure above highlights the main application files. Generated peripheral initialization files and additional hardware drivers are omitted for clarity.

---

## Development Status

| Feature | Status |
|---|---|
| Custom hardware development | ✅ Implemented |
| STM32 peripheral initialization | ✅ Implemented |
| Cellular network connectivity | ✅ Implemented |
| MQTT over TLS | ✅ Implemented |
| Android application communication | ✅ Implemented |
| Device pairing | ✅ Implemented |
| GNSS positioning | ✅ Implemented |
| Route recording | ✅ Implemented |
| External flash storage | ✅ Implemented |
| Remote route download | ✅ Implemented |
| Environmental monitoring | ✅ Implemented |
| Battery monitoring | ✅ Implemented |
| Dynamic clock scaling | ✅ Implemented |
| UART debugging and logging | ✅ Implemented |
| Power consumption optimization | 🔄 In progress |
| Long-term field testing | 🔄 In progress |
| Adapt sampling and upload intervalls | 🔄 In progress |
| Add geofencing with entry/exit events and notifications in the mobile application | 🔄 In progress |
|  Resume interrupted GPX transfers from the last confirmed chunk | 🔄 In progress |


---

## Author

**Bence Csákai**

Electrical Engineer  
MSc Student – Intelligent Chips and Systems  
EIT Digital Master School

- GitHub: [@Bencde](https://github.com/Bencde)

---

*Gtracker3.0 is an independently developed embedded systems project combining custom hardware design, firmware development, cellular communication, satellite positioning and mobile application development.*
