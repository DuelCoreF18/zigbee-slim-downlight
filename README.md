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

If you adapt this to your own light, expect to experiment with these values. They are tuned by eye against a reference bulb, not with a colorimeter.

### How the gain works

- Home Assistant sends a color and a brightness. The sketch scales the color by the brightness, applies the gamma curve (`RGB_GAMMA`, 2.2) to each channel, and then multiplies each channel by its `RGB_GAIN`.
- Because the gain is applied after gamma, on the linear output, the balance between red, green and blue is the same at every brightness level. One number per channel is enough. There is no separate curve for low, mid and high brightness.
- A gain of 1.0 means no change. Keep every value at or below 1.0. A gain can only reduce a channel, so you balance the mix by trimming the strongest channels, not by boosting the weakest.
- The white channels are tuned separately (see `WHITE_LUX` below).

### Tuning process

The trick is to judge the secondary colors (yellow, cyan and magenta). Each one is a mix of only two primaries, so when it looks wrong you only have two suspects, and the one that looks too strong is the one to trim. The weakest primary stays at full power (1.0) and becomes your reference channel. The other two are each trimmed against it.

1. **Set up a reference.** Put a Philips Hue bulb (or any bulb whose colors you trust) next to your light, aimed at the same surface. Set both to the same color from Home Assistant, so the only difference you see is your light's channel balance.
2. **Start with all three gains at 1.0.**
3. **Begin with the most washed-out secondary color.** Compare it with the Hue and decide which of its two primaries is overpowering the other. Lower that one. The other primary stays at 1.0 and is your reference channel.

   | Secondary color | Made of | What you see | What to change |
   | --- | --- | --- | --- |
   | Yellow | Red + green | Too green | Lower G |
   | Purple / magenta | Red + blue | Too blue or lavender | Lower B |
   | Cyan | Green + blue | Too blue | Lower B |

4. **Adjust in small steps.** Reflash and compare again until that color matches the Hue.
5. **For the second color, use the reference channel and the third primary.** This is the secondary color made from the channel you did not lower and the channel you haven't touched yet. Lower that remaining channel until the color matches the Hue.
6. **The third secondary color is your check.** It is made from the two channels you lowered, so you have not compared them with each other yet. If each one was balanced correctly against the reference channel, this color should already match the Hue without changes. If it doesn't, one of the two gains is off, so go back and recheck.

   Example from my light: purple (red + blue) was the most washed out, and blue was overpowering, so I lowered B and left R at 1.0 as the reference. Lowering blue also improved cyan. Yellow (red + green) was next, so I lowered G, again against R. Cyan (green + blue) is made of the two lowered channels, so it was the check.

7. **Finally, dim the lights and check the colors again.** In my testing the colors held up when dimming. The gamma curve (`RGB_GAMMA`) is applied to each channel before the gain, which makes dimming follow the same curve as the colors Home Assistant sends. If your colors shift at low brightness, try adjusting `RGB_GAMMA` first.

Keep every gain at or below 1.0 and trim the strongest channels, so you never ask a channel for more than it can give.

### Other settings

- `RGB_GAMMA` (2.2) shapes mid-range colors. Change it only if the mid-brightness colors look wrong after the gains are right.
- `WHITE_LUX` evens out brightness across the color temperature range. It holds lux readings from my light, taken at five color temperatures, so measure your own. This table is across color temperature, not brightness.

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
