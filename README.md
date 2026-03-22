# CAN BUS Gateway System with IoT Connectivity

This project simulates a CAN bus network with multiple ECU sensor nodes (STM32 Bluepill + MCP2515), a Gateway MCU that receives/routes data, a TFT ILI9341 display for local monitoring, and an ESP32 that uploads data to Firebase.

## 1. System Overview

Data flow:

```text
ECU Sender 1 (Pot1, ID 0x123)  \
ECU Sender 2 (Pot2, ID 0x124)   >---- CAN bus (125 kbps) ----> Gateway MCU (STM32 + MCP2515)
ECU Sender 3 (DHT11, ID 0x125) /

Gateway MCU ---- UART 9600 ----> ESP32 ---- WiFi/HTTPS ----> Firebase Realtime Database
            |
            +---- SPI2 ----> TFT ILI9341 (320x240)
```

## 2. Main Features

- 3 sensor nodes publish data to the CAN bus:
- `ecu_send1.c`: reads potentiometer 1, sends ID `0x123`.
- `ecu_send2.c`: reads potentiometer 2, sends ID `0x124`.
- `ecu_send3.c`: reads DHT11, sends ID `0x125`.
- `ecu_recei.c` (Gateway):
- receives CAN frames from senders.
- updates sensor values and node status on TFT.
- forwards processed data to ESP32 over UART.
- `esp32.cpp`:
- receives UART text lines from Gateway.
- parses Speed, RPM, and Temperature.
- periodically sends values to Firebase RTDB.

## 3. Project Structure

```text
platformio.ini
src/
  ecu_send1.c      # STM32 sender 1 (potentiometer)
  ecu_send2.c      # STM32 sender 2 (potentiometer)
  ecu_send3.c      # STM32 sender 3 (DHT11)
  ecu_recei.c      # STM32 gateway receiver
  tft_ili9341.c    # ILI9341 driver + UI
  tft_ili9341.h
  esp32.cpp        # ESP32 UART -> Firebase bridge
  main.c           # old test file (not used in main build)
  note_pin.txt
```

## 4. Build Environments (PlatformIO)

`platformio.ini` defines 5 environments:

- `bluepill_f103c8_sender1` -> builds `ecu_send1.c`
- `bluepill_f103c8_sender2` -> builds `ecu_send2.c`
- `bluepill_f103c8_sender3` -> builds `ecu_send3.c`
- `bluepill_f103c8_receiver` -> builds `ecu_recei.c` + `tft_ili9341.c`
- `esp32dev` -> builds `esp32.cpp`

## 5. Suggested Hardware

- 4 x STM32F103C8T6 (Bluepill)
- 4 x MCP2515 + TJA1050 CAN modules
- 1 x ESP32 DevKit
- 1 x TFT ILI9341 SPI 320x240
- 2 x potentiometers (for sender1/sender2)
- 1 x DHT11
- 120 ohm termination resistors at both CAN bus ends
- shared power and common GND

## 6. Pin Mapping (from current code)

### 6.1 STM32 + MCP2515 (all senders + receiver)

- SPI1 SCK: `PA5`
- SPI1 MISO: `PA6`
- SPI1 MOSI: `PA7`
- MCP2515 CS: `PA4`
- UART debug/forward TX: `PA2` (9600 baud)

### 6.2 Sensor sender pins

- `ecu_send1.c`: ADC reads potentiometer on `PA0`, sends ID `0x123`
- `ecu_send2.c`: ADC reads potentiometer on `PA0`, sends ID `0x124`
- `ecu_send3.c`: DHT11 data on `PA0`, sends ID `0x125`

Note: `note_pin.txt` mentions potentiometer on `A1`, but current source code reads ADC channel 0 (`PA0`).

### 6.3 TFT ILI9341 on Gateway (`tft_ili9341.c`)

- SPI2 SCK: `PB13`
- SPI2 MISO: `PB14`
- SPI2 MOSI: `PB15`
- TFT CS: `PB12`
- TFT DC: `PB10`
- TFT RST: `PB11`

### 6.4 Gateway UART to ESP32

- STM32 TX `PA2` -> ESP32 RX2 `GPIO16`
- ESP32 TX2 `GPIO17` (not required by current logic)
- common GND

## 7. CAN Frame Format

- CAN bitrate: `125 kbps` (based on current MCP2515 8MHz config in source code)

Current payload format:

- `ID 0x123`: 2-byte little-endian ADC value from Pot1 (`0..4095`)
- `ID 0x124`: 2-byte little-endian ADC value from Pot2 (`0..4095`)
- `ID 0x125`: 2-byte little-endian scaled temperature `temp_x10`

Important note:

- In `ecu_send3.c`, frame `0x125` currently sends only temperature (`temp*10`), not humidity.
- In `ecu_recei.c`, UART output labels `Humi` using `data[1]`, so this is not true humidity with the current sender payload.

## 8. ESP32 and Firebase Configuration

File: `src/esp32.cpp`

Update these macros:

- `WIFI_SSID`
- `WIFI_PASSWORD`
- `API_KEY`
- `DATABASE_URL`
- `USER_EMAIL`
- `USER_PASSWORD`

Firebase paths used:

- `carData/speed` (km/h, derived from S1 percentage)
- `carData/rpm` (RPM, derived from S2 percentage)
- `carData/temp` (deg C)

## 9. Build and Flash

Run in the project root:

```bash
# Sender 1
pio run -e bluepill_f103c8_sender1 -t upload

# Sender 2
pio run -e bluepill_f103c8_sender2 -t upload

# Sender 3
pio run -e bluepill_f103c8_sender3 -t upload

# Gateway receiver + TFT
pio run -e bluepill_f103c8_receiver -t upload

# ESP32
pio run -e esp32dev -t upload
```

Build only (without upload):

```bash
pio run -e bluepill_f103c8_receiver
pio run -e esp32dev
```

## 10. End-to-End Test Procedure

1. Wire CAN bus correctly (CANH/CANL + 120 ohm at both ends).
2. Flash firmware to all 3 senders, gateway, and ESP32.
3. Power all boards and ensure common GND.
4. Verify TFT shows 3 columns (SPEED/RPM/TEMP) and node status.
5. Check ESP32 serial monitor for parsed `S1`, `S2`, `Temp` messages.
6. Open Firebase RTDB and confirm `carData/*` updates.

## 11. Common Issues

- No CAN frames received:
- verify MCP2515 crystal setting (8MHz vs 16MHz).
- verify 120 ohm bus termination.
- verify all nodes use the same CAN bitrate.
- TFT does not display:
- verify SPI2 wiring (`PB13/14/15`) and `CS/DC/RST` pins.
- ESP32 does not receive UART data:
- verify `PA2 -> GPIO16`, baud 9600, and common GND.
- Firebase does not update:
- verify WiFi, API key, user/password, and database URL.

## 12. Security Notes

WiFi/Firebase credentials are currently hard-coded in `src/esp32.cpp`. Recommended actions:

- rotate credentials if this repository was published,
- move secrets to a local non-committed config,
- add secret files to `.gitignore`.