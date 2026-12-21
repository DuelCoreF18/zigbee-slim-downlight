# zigbee-slim-downlight
Zigbee firmware for the Lumary 6" canless RGBCW recessed light (13W, 1000lm), with the stock controller swapped for a Seeed XIAO ESP32C6. This Arduino sketch runs it as a Zigbee router for Home Assistant (ZHA), with color and warm/cold white. Built on this model, but the pin map and notes can help you work out the wiring on similar downlights.


## Warning

This involves opening a mains-powered light fixture and replacing its controller. It voids any warranty and safety certification. Disconnect power before working on it. Build at your own risk.

## Hardware

- Lumary Smart Recessed Light, 6" canless, RGBCW (13W, 1000lm)
- Seeed XIAO ESP32C6, wired in place of the stock controller (a Tuya WB2L module)
- External antenna (the metal backplate shields the on-board one)
- LED driver label: 30 Vdc max, 400 mA max

## Pin map

| Channel    | XIAO pin | GPIO |
|------------|----------|------|
| Red        | D8       | 19   |
| Green      | D9       | 20   |
| Blue       | D7       | 17   |
| Warm white | D5       | 23   |
| Cold white | D6       | 16   |

Outputs are active high. Set `INVERT_OUTPUT` if your driver stage is inverted.

For reference when tracing the wiring, these were the pins with an ESP-C05 (ESP32-C3) module swapped onto the stock board: cold GPIO3, warm GPIO4, red GPIO6, blue GPIO5, green GPIO7.

Other lights may be wired differently. Verify each channel before running at full brightness.

## Features

- Zigbee router, no Wi-Fi
- On/off, brightness, XY color and color temperature (2700 K to 6500 K)
- Color and white are never on together
- Estimated current cap to protect the LED driver
- Restores its last state after a power cut
- Returns to a set white after being off for 1 minute
- Start-up settings and color loop effect

## Build

Arduino IDE with the ESP32 board package (3.x). Open `zigbee_slim_downlight/zigbee_slim_downlight.ino`.

| Tools menu setting | Value |
|--------------------|-------|
| Board              | XIAO_ESP32C6 |
| Zigbee mode        | Zigbee ZCZR (coordinator/router) |
| Partition Scheme   | Zigbee ZCZR 4MB with spiffs |
| USB CDC On Boot    | Enabled |
| Erase All Flash    | Enabled for the first flash only |

With no external antenna attached, set `USE_EXTERNAL_ANTENNA` to `0`.

## Pairing

Put ZHA in "Add device" mode and power up the light. To leave the network and pair again, hold BOOT for about 3 seconds.

## Known limitations

- The per-channel current values (`CH_MA`) are placeholders. Measure your own and update them before relying on the power cap.
- `WHITE_LUX` and `RGB_GAIN` were tuned for this fixture.
- Zigbee OTA is included in the sketch but has not worked reliably yet. Plan on flashing over USB.
- Written for ZHA. Zigbee2MQTT has not been tested.

## License

MIT. See [LICENSE](LICENSE).
