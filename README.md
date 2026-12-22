# zigbee-slim-downlight
Zigbee firmware for the Lumary 6" canless RGBCW recessed light (13W, 1000lm), with the stock controller swapped for a Seeed XIAO ESP32C6. This Arduino sketch runs it as a Zigbee router for Home Assistant (ZHA), with color and warm/cold white. Built on this model, but the pin map and notes can help you work out the wiring on similar downlights.


## Why this exists

When I started, I could find Zigbee light examples for RGB or for tunable white, but nothing that handled both RGB and cool/warm white in one light. The stock Arduino and ESPHome Zigbee examples drive a single RGB LED, and Home Assistant's own five-channel support is RGB or white, not both together.

This sketch fills that gap. It appears in ZHA as one color-dimmable light with XY color and color temperature. Behind that, it converts XY color to the three color channels, blends warm and cold white for color temperature, never runs both sets at once, and caps the estimated current so the LED driver isn't overloaded.

![XIAO ESP32C6 wired to the LED driver board](docs/wiring-closeup.jpg)

## Warning

This involves opening a mains-powered light fixture and replacing its controller. It voids any warranty and safety certification. Disconnect power before working on it. Build at your own risk.

The XIAO is powered from the driver board's 3.3 V. Disconnect the light from mains before plugging in USB.

## Parts and tools

- Lumary Smart Recessed Light, 6" canless, RGBCW (13W, 1000lm)
- [Seeed XIAO ESP32C6](https://www.amazon.com/dp/B0DJ6N55FX)
- [2.4 GHz receiver antenna, 150 mm](https://www.amazon.com/dp/B07W4WWT9T), plugged into the XIAO's U.FL connector
- 30 AWG solid wire
- Hot air gun, very useful for removing the original module (a Tuya WB2L)
- Soldering iron

## Wiring

The LED driver board on my light is marked `JBT-S1003-HGL REV3.0`. With the original module removed, the wires go to the pads at `CN1`. Listed in pad order, left to right:

| Pad signal       | Wire color | XIAO pin | GPIO |
|------------------|------------|----------|------|
| 3.3 V            | Yellow     | 3V3      |      |
| Ground           | Green      | GND      |      |
| Green LED        | Green      | D9       | 20   |
| Red LED          | Red        | D8       | 19   |
| Blue LED         | Blue       | D7       | 17   |
| Cool white LED   | Black      | D6       | 16   |
| Warm white LED   | White      | D5       | 23   |

You can use different XIAO pins for the LED channels if you update the `PIN_` definitions in the sketch. I chose this order because it was the most efficient route from the XIAO to my LED driver board and reduces confusion from crossing wires. In mine, only the ground and 3.3 V wires cross each other.

![Wires soldered to the back of the XIAO](docs/xiao-pads.jpg)

The LED driver label reads 30 Vdc max, 400 mA max. Outputs are active high; set `INVERT_OUTPUT` if your driver stage is inverted.

Other lights and board revisions may differ. Verify each pad before soldering, and each channel before running at full brightness.

## Antenna

**Position the external antenna as close to the edge of the light as possible.** The metal backplate shields the XIAO's on-board ceramic antenna, so the sketch switches to the external one by default.

![XIAO, antenna and driver board on the back of the light](docs/overview.jpg)

## Color tuning

The RGB power adjustment matters a lot. The red, green and blue strings differ greatly in efficiency, so driving them equally gives poor colors. With the values below I was able to get color accuracy very close to Philips Hue bulbs.

```cpp
const float RGB_GAIN[3] = { 1.0f, 0.7f, 0.18f };   // R, G, B
```

If you adapt this to your own light, expect to experiment with these:

- Keep every value at or below 1.0, and trim the strongest channels instead of boosting the weakest.
- Yellow looks too green: lower G.
- Purple looks too blue or lavender, or cyan looks too blue: lower B.
- `RGB_GAMMA` (2.2) shapes mid-range colors.
- `WHITE_LUX` evens out brightness across the color temperature range. It holds lux readings from my light, so measure your own.

Comparing side by side with a reference bulb set to the same color makes this much easier.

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
- Written for ZHA. Zigbee2MQTT has not been tested.

## License

MIT. See [LICENSE](LICENSE).
