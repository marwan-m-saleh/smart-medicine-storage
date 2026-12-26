# Smart Medicine Storage Monitoring System

An ESP32 monitors a simulated medicine refrigerator. It controls cooling and raises alarms locally, sends live alerts over MQTT (HiveMQ) and stores summaries on ThingSpeak over HTTPS. It runs in the [Wokwi](https://wokwi.com) simulator.

> **Simulation only.** The temperature limits are classroom settings. The prototype has no medical certification and must not be used to store real medicine.

![Wokwi circuit in manual mode](docs/images/wokwi-circuit.png)

## Features

- Reads temperature and humidity every 2 seconds and rejects invalid readings.
- Starts cooling above 8 °C and stops at 5 °C or below (hysteresis).
- Warns below 2 °C, above 8 °C, on a sensor fault, or when the door stays open for more than 10 seconds.
- Keeps control and alarms running when Wi-Fi is down.
- Publishes telemetry, alerts and status over MQTT, and accepts a remote reporting interval.
- Uploads the mean, minimum, maximum and alarm codes to ThingSpeak every 20 seconds.
- Has a manual mode (DHT22 slider) and an automatic mode (software thermal model).

## Architecture

![Data flow](docs/images/architecture.png)

| Part | Connection | Role |
|---|---|---|
| DHT22 | GPIO 27 | Temperature and relative humidity |
| Door switch | GPIO 4 | HIGH when open, 40 ms debounce |
| Relay and blue LED | GPIO 13 | Cooling |
| Green, red, yellow LEDs | GPIO 25, 26, 32 | No alarm, temperature or sensor alarm, door alarm |
| Buzzer | GPIO 23 | Audible alarm |
| LCD 16x2 (I²C, 0x27) | SDA 21, SCL 22 | Readings, door and cooling |

## Repository layout

```
sketch/sketch.ino       ESP32 firmware
sketch/diagram.json     Wokwi wiring
sketch/libraries.txt    Wokwi libraries
tests/native.cpp        Tests that run on a PC
docs/                   Project report and images
```

`diagram.json` was rebuilt from the pin table and screenshot in the report, so its layout differs from the screenshot.

## Run it in Wokwi

1. Create a new ESP32 project on [wokwi.com](https://wokwi.com).
2. Replace the contents of `sketch.ino`, `diagram.json` and `libraries.txt` with the files in [`sketch/`](sketch).
3. Start the simulation and use the serial monitor at 115200 baud.

### Serial commands

| Command | Effect |
|---|---|
| `manual` / `auto` | Use the DHT22 slider / the thermal model |
| `fault` / `recover` | Inject / clear a sensor fault |
| `offline` / `online` | Disconnect / reconnect Wi-Fi |
| `pause` / `resume` | Pause / resume MQTT |
| `status` | Print the local state |
| `probe` | Test HTTPS to ThingSpeak without writing |
| `key <write key>` / `clear` | Set / clear the ThingSpeak write key, held in RAM only |

## MQTT

Broker `broker.hivemq.com`, port 1883. To watch from a browser, open the [HiveMQ web client](https://www.hivemq.com/demos/websocket-client/) on port 8884 with SSL and subscribe to `medicine-storage/fridge-36a47638/#`.

| Topic ending | Publisher | Message |
|---|---|---|
| `telemetry` | ESP32 | Periodic report, every 10 s by default |
| `alerts` | ESP32 | Sent when the alarm flags change |
| `status` | ESP32 | Latest state, retained |
| `commands` | Client | `{"interval":6}` (4 to 120 s) or `{"get":"status"}` |
| `ack` | ESP32 | Result and current interval |

Alarm codes add together: **1** low temperature, **2** high temperature, **4** door open too long, **8** sensor fault.

The broker is public, so anyone who knows the topic can read or publish to it. Use demonstration data only.

## ThingSpeak

Create a channel with these fields, then enter its write key with the `key` command. Never commit the key.

| Field | Value | Field | Value |
|---|---|---|---|
| 1 | Temperature | 5 | Alarm codes seen in the window |
| 2 | Relative humidity | 6 | Mean temperature |
| 3 | Door open (0/1) | 7 | Minimum temperature |
| 4 | Cooling on (0/1) | 8 | Maximum temperature |

![Fields 1 to 4](docs/images/dashboard-fields-1-4.png)
![Fields 5 to 8](docs/images/dashboard-fields-5-8.png)

## Tests

The tests compile the control and formatting code from the sketch for a PC. No ESP32 is needed.

```sh
g++ -std=c++17 -o native tests/native.cpp && ./native
```

With Visual Studio, from a Developer Command Prompt:

```bat
cl /std:c++17 /EHsc /utf-8 tests\native.cpp /Fe:native.exe && native.exe
```

## Limitations

- The circuit is simulated and the thermal model runs at accelerated rates.
- Only the latest unsent summary is kept during an outage.
- A physical version would need calibrated sensors, a private authenticated broker and storage for longer outages.

## Team

- **Marawan Mohammed Mahmoud**: circuit, ESP32 logic, door timing, cooling, MQTT commands, ThingSpeak integration
- **Zeyad Mohamed Fathy**: aggregation and dashboard analysis

Built for CSE382 (IoT), Faculty of Engineering, MSA University, Fall 2026. Full details are in the [project report](docs/project-report.pdf).
