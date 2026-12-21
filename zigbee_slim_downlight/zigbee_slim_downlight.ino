/*
  Lumary recessed light - XIAO ESP32C6 Zigbee ROUTER
  5-channel PWM (R, G, B, Warm white, Cold white). No Wi-Fi.

  Appears to ZHA / Zigbee2MQTT as ONE color-dimmable light supporting:
  on/off, brightness, RGB (XY) color and color temperature (154-370 mireds,
  6500 K - 2700 K).

  Behavior is modeled on the ESPHome config this fixture ran before:
    - 20 kHz PWM, 10-bit (the resolution the earlier working sketch used)
    - gamma 2.8
    - color interlock (RGB and white are never on together)
    - constant-brightness white blending
  plus a current-based power cap so the 400 mA LED driver is never overloaded.

  ---- Arduino IDE settings (Tools menu) ----
  Board:               XIAO_ESP32C6
  Zigbee mode:         "Zigbee ZCZR (coordinator/router)"
  Partition Scheme:    "Zigbee ZCZR 4MB with spiffs"
  USB CDC On Boot:     ENABLED  (GPIO16/17 are the default UART pins and are also
                       the cold-white / blue outputs; with CDC disabled Serial
                       would fight them, and you couldn't see the log over USB)
  Erase All Flash:     Enabled for the first flash only. It wipes the Zigbee
                       network pairing every time, so turn it off afterwards.

  Pairing: put ZHA in "Add device" mode and power up the board.
  Re-pair / leave network: hold the BOOT button for ~3 s (factory reset).

  ---- Tuning ----
  1. Measure each channel's full-on current and fill in CH_MA[] below.
  2. If it still pulses, lower MAX_TOTAL_MA. If colors look off, adjust GAMMA.
  3. Set DEBUG_LOG to 1 to print every command and the estimated draw / power-cap
     scaling over Serial (115200). Leave it 0 in normal use.
*/

#ifndef ZIGBEE_MODE_ZCZR
#error "Select Tools -> Zigbee mode: 'Zigbee ZCZR (coordinator/router)' (and the matching partition scheme)."
#endif

// ---------- Optional OTA (disabled for now) ----------
// Set to 1 to include the Zigbee OTA client. Requires a core that has these calls.
#define ENABLE_OTA 1
#define OTA_UPGRADE_RUNNING_FILE_VERSION  20
#define OTA_UPGRADE_MANUFACTURER          0x1001
#define OTA_UPGRADE_IMAGE_TYPE            0x1011
#define OTA_UPGRADE_HW_VERSION            0x0101
#define OTA_MAX_BLOCK_SIZE                48

// ---------- Optional features (compile-time switches) ----------
// ENABLE_STARTUP_ATTRS: expose the standard Start-up behavior / Start-up color
//   temperature / Start-up current level settings to Home Assistant.
// ENABLE_COLOR_LOOP: advertise the "Color loop" effect. In v3 the Zigbee stack crashed
//   (assertion in zcl_color_control_commands.c) when a color loop was requested and kept
//   crashing on every boot afterwards. v11 retries it with the missing EnhancedCurrentHue
//   attribute. If it crashes again, set this to 0 (see recovery steps).
// If the light ever crash-loops, set ENABLE_STARTUP_ATTRS to 0 as well and reflash.
#ifndef ENABLE_STARTUP_ATTRS
#define ENABLE_STARTUP_ATTRS 1
#endif

// USE_EXTERNAL_ANTENNA: the XIAO ESP32-C6 has a small ceramic antenna on the board and a
// connector for an external one, with a switch between them. The board USES THE CERAMIC
// ONE UNLESS THE SKETCH SWITCHES IT: GPIO3 low turns the switch on, GPIO14 high selects
// the external connector. Every Lumary XIAO gets an external antenna plugged in (the
// metal backplate shields the ceramic one), so this defaults to 1. Set it to 0 only for a
// bench board with no antenna attached (with nothing plugged in and 1 selected, the
// radio is nearly deaf). Builds before v16 never switched it, so they ran on the ceramic one.
#ifndef USE_EXTERNAL_ANTENNA
#define USE_EXTERNAL_ANTENNA 1
#endif
#ifndef ENABLE_COLOR_LOOP
#define ENABLE_COLOR_LOOP 1   // EXPERIMENT (v11): enhanced-hue attribute added; set 0 to go back to the safe build
#endif

#include "Zigbee.h"
#include <math.h>
#include "esp_system.h"
#include <Preferences.h>

// Must stay above every function: the Arduino IDE auto-generates function prototypes
// near the top of the file, and any prototype that mentions this type needs it declared.
struct SavedState {           // 10 bytes, no padding
  uint8_t  ver;               // layout version (1)
  uint8_t  on;
  uint8_t  level;
  uint8_t  mode;              // 0 = color (XY), 1 = white (color temperature)
  uint16_t x, y;              // CurrentX / CurrentY (color mode)
  uint16_t mireds;            // color temperature (white mode)
};

struct SavedSettings {        // the start-up settings Home Assistant can change; 6 bytes
  uint8_t  ver;               // layout version (1)
  uint8_t  startOnOff;        // 0 = off, 1 = on, 2 = toggle (treated as previous), 0xFF = previous
  uint8_t  startLevel;        // 1-254, or 0xFF = previous brightness
  uint8_t  pad;
  uint16_t startMireds;       // the start-up white; also the white used after being off a while
};

// Per-command logging. Printing from the Zigbee callbacks can stall the Zigbee
// task (slow replies -> "device did not respond" in ZHA), so it is OFF by default.
// Set to 1 only while tuning currents / debugging, with a Serial Monitor open.
#define DEBUG_LOG 0
#if DEBUG_LOG
#define LOGF(...) Serial.printf(__VA_ARGS__)
#else
#define LOGF(...) ((void)0)
#endif

// ---------- Hardware ----------
#define PIN_RED    19   // D8
#define PIN_GREEN  20   // D9
#define PIN_BLUE   17   // D7
#define PIN_WARM   23   // D5
#define PIN_COLD   16   // D6

#define BUTTON_PIN 9    // BOOT button on XIAO ESP32C6

// Set true if your MOSFET stage is inverted (LOW = LED on)
const bool INVERT_OUTPUT = false;

// ---------- Output tuning ----------
// 20 kHz / 10-bit is exactly what the earlier working sketch used. (Higher
// resolution at 20 kHz may not be possible on the C6's LEDC clock, and a failed
// ledcAttach() leaves a channel permanently dark.)
const uint32_t PWM_FREQ = 20000;
const uint8_t  PWM_BITS = 10;
const uint32_t PWM_MAX  = (1UL << PWM_BITS) - 1;   // 1023

// ESPHome's default gamma_correct is 2.8
const float GAMMA = 2.8f;       // white channels / brightness slider
const float RGB_GAMMA = 2.2f;   // color channels: matches the sRGB colors Home Assistant sends
                                // (2.8 under-drives mid values like red=128 and pushes purple toward blue)

// ---------- Power limiting ----------
// Driver label: 30 Vdc max, 400 mA max.
// Full-on current per channel in mA: R, G, B, Warm, Cold.
// *** PLACEHOLDERS - measure each channel at 100% and replace these. ***
const float CH_MA[5] = { 100.0f, 100.0f, 100.0f, 150.0f, 150.0f };

// Estimated total draw is capped here (driver max is 400 mA; keep ~12% margin).
// All channels are scaled down together when the estimate exceeds this.
const float MAX_TOTAL_MA = 350.0f;

// ---------- Zigbee ----------
#define LIGHT_ENDPOINT 10

// Color temperature range in mireds (lower = colder). Same values as the earlier
// working sketch. 6500 K ~ 154, 2700 K ~ 370.
const uint16_t MIREDS_COLD = 154;
const uint16_t MIREDS_WARM = 370;

// ---------- White calibration ----------
// Measured light output (lux, any consistent units, same distance) at FULL brightness
// across the color temperature slider, cold -> warm:
//   index 0 = 154 mireds (6494 K), 1 = 208 (4808 K), 2 = 262 (3817 K),
//         3 = 316 (3165 K),        4 = 370 (2703 K)
// (Positions are even steps in MIREDS, which is what the light receives. The Home
// Assistant slider is probably linear in Kelvin, so its middle is NOT index 2.)
//
// RAW output with no correction applied, recovered by dividing the readings taken
// with the previous table by the gains it applied. The light dips by up to ~13%
// between cold and warm (deepest around 4800 K), so the middle is boosted and the
// brighter end trimmed to flatten the output. Re-measure at these five Kelvin values
// after flashing; all five should read close to the same number.
// Set every entry to the same number to turn this correction off.
const float WHITE_LUX[5] = { 3402.0f, 2980.0f, 3086.0f, 3126.0f, 3460.0f };

// Gain applied to the white output at slider position t (0 = cold, 1 = warm).
// Target level is the dimmer of the two ends, since an end can't be made brighter.
static float whiteGain(float t) {
  float target = fminf(WHITE_LUX[0], WHITE_LUX[4]);
  float pos = fminf(fmaxf(t, 0.0f), 1.0f) * 4.0f;
  int i = (int)pos;
  if (i > 3) i = 3;
  float f = pos - (float)i;
  float lux = WHITE_LUX[i] + (WHITE_LUX[i + 1] - WHITE_LUX[i]) * f;
  return target / lux;
}

// ---------- RGB balance ----------
// Per-channel gain on the LINEAR output of the red, green and blue strings, to
// balance their very different efficiencies (default 1.0 = no change).
// Keep every value <= 1.0 and trim the strongest channels, not the weakest.
// Tuning by eye: yellow too green -> lower G (or leave R at 1.0 and lower G);
// purple too blue/lavender -> lower B; cyan too blue -> lower B.
const float RGB_GAIN[3] = { 1.0f, 0.7f, 0.18f };   // R, G, B

// ---------- Start-up settings and the "back to white" reset ----------
const uint16_t DEFAULT_START_MIREDS = 366;     // default start-up white, about 2700 K (same as the Hue bulbs)
const uint32_t WHITE_RESET_MS       = 60000;   // off at least this long -> the next turn-on comes up in the start-up white
const uint32_t RESET_GRACE_MS       = 250;     // after a turn-on, wait this long for an explicit color/temperature that follows

#define ZCL_ONOFF  ESP_ZB_ZCL_CLUSTER_ID_ON_OFF
#define ZCL_LEVEL  ESP_ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL
#define ZCL_COLOR  ESP_ZB_ZCL_CLUSTER_ID_COLOR_CONTROL

// Thin wrapper around the library's light:
//  - lets the sketch read the raw XY color the coordinator sent (the library converts
//    XY to RGB at full luminance with clipping, which washes colors out);
//  - adds the standard start-up attributes and the color-loop attributes, which the
//    library does not offer, so Home Assistant shows the start-up settings and the
//    "Color loop" effect.
class LumaryLight : public ZigbeeColorDimmableLight {
public:
  int extraAttrFailures = 0;   // how many of the extra attributes the stack refused (printed at start-up)

  LumaryLight(uint8_t endpoint) : ZigbeeColorDimmableLight(endpoint) {
    uint8_t  startOnOff = 0xFF;                 // previous
    uint8_t  startLevel = 0xFF;                 // previous
    uint16_t startMireds = DEFAULT_START_MIREDS;
    uint8_t  loopActive = 0, loopDirection = 1;
    uint16_t loopTime = 25, loopStartHue = 0x2300, loopStoredHue = 0, enhancedHue = 0;

    esp_zb_attribute_list_t *onoff = esp_zb_cluster_list_get_cluster(_cluster_list, ZCL_ONOFF, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_attribute_list_t *level = esp_zb_cluster_list_get_cluster(_cluster_list, ZCL_LEVEL, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_attribute_list_t *color = esp_zb_cluster_list_get_cluster(_cluster_list, ZCL_COLOR, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    if (!onoff || !level || !color) { extraAttrFailures = 99; return; }

#if ENABLE_STARTUP_ATTRS
    if (esp_zb_on_off_cluster_add_attr(onoff, ESP_ZB_ZCL_ATTR_ON_OFF_START_UP_ON_OFF, &startOnOff) != ESP_OK) extraAttrFailures++;
    if (esp_zb_level_cluster_add_attr(level, ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_START_UP_CURRENT_LEVEL_ID, &startLevel) != ESP_OK) extraAttrFailures++;
    if (esp_zb_color_control_cluster_add_attr(color, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_START_UP_COLOR_TEMPERATURE_MIREDS_ID, &startMireds) != ESP_OK) extraAttrFailures++;
#endif
#if ENABLE_COLOR_LOOP
    // The stack's color-loop code reads EnhancedCurrentHue (0x4000); the library never
    // creates it. Its absence is the suspected cause of the earlier assertion crash.
    if (esp_zb_color_control_cluster_add_attr(color, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_ENHANCED_CURRENT_HUE_ID, &enhancedHue) != ESP_OK) extraAttrFailures++;
    if (esp_zb_color_control_cluster_add_attr(color, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_ACTIVE_ID, &loopActive) != ESP_OK) extraAttrFailures++;
    if (esp_zb_color_control_cluster_add_attr(color, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_DIRECTION_ID, &loopDirection) != ESP_OK) extraAttrFailures++;
    if (esp_zb_color_control_cluster_add_attr(color, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_TIME_ID, &loopTime) != ESP_OK) extraAttrFailures++;
    if (esp_zb_color_control_cluster_add_attr(color, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_START_ENHANCED_HUE_ID, &loopStartHue) != ESP_OK) extraAttrFailures++;
    if (esp_zb_color_control_cluster_add_attr(color, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_STORED_ENHANCED_HUE_ID, &loopStoredHue) != ESP_OK) extraAttrFailures++;
#endif
    (void)startOnOff; (void)startLevel; (void)startMireds; (void)loopActive; (void)loopDirection;
    (void)loopTime; (void)loopStartHue; (void)loopStoredHue; (void)enhancedHue; (void)onoff; (void)level;
  }

  // Attribute access. Do NOT call these from inside a Zigbee callback (the stack
  // already holds its lock there); loop() is the place.
  bool readU8(uint16_t cluster, uint16_t attr, uint8_t &v) {
    return getClusterAttribute(cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, &v, sizeof(v));
  }
  bool readU16(uint16_t cluster, uint16_t attr, uint16_t &v) {
    return getClusterAttribute(cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, &v, sizeof(v));
  }
  void writeU8(uint16_t cluster, uint16_t attr, uint8_t v) {
    setClusterAttribute(cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, &v);
  }
  void writeU16(uint16_t cluster, uint16_t attr, uint16_t v) {
    setClusterAttribute(cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, &v);
  }

  bool readXY(uint16_t &x, uint16_t &y) {
    return readU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_CURRENT_X_ID, x)
        && readU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_CURRENT_Y_ID, y);
  }

  // Writes CurrentX / CurrentY exactly as given (used to restore the saved color).
  void writeXY(uint16_t x, uint16_t y) {
    writeU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_CURRENT_X_ID, x);
    writeU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_CURRENT_Y_ID, y);
  }
};

LumaryLight zbLight(LIGHT_ENDPOINT);

enum { CH_R, CH_G, CH_B, CH_W, CH_C };
const int PINS[5] = { PIN_RED, PIN_GREEN, PIN_BLUE, PIN_WARM, PIN_COLD };

// Gamma curve: perceived level (0.0-1.0) -> linear light/duty (0.0-1.0)
static inline float rgbGamma(float x) {
  return powf(fminf(fmaxf(x, 0.0f), 1.0f), RGB_GAMMA);
}
static inline float gammaCorrect(float x) {
  return powf(fminf(fmaxf(x, 0.0f), 1.0f), GAMMA);
}

static bool quietLog = false;   // set while the color loop redraws, so DEBUG_LOG does not flood

// duty[i]: final linear duty 0.0-1.0 per channel (gamma ALREADY applied by caller).
// Applies the current-based power cap, then writes PWM.
void writeChannels(const float in[5]) {
  float duty[5];
  float totalMa = 0.0f;

  for (int i = 0; i < 5; i++) {
    duty[i] = fminf(fmaxf(in[i], 0.0f), 1.0f);
    totalMa += duty[i] * CH_MA[i];
  }

  float scale = 1.0f;
  if (totalMa > MAX_TOTAL_MA) {
    scale = MAX_TOTAL_MA / totalMa;
    for (int i = 0; i < 5; i++) duty[i] *= scale;
  }

  for (int i = 0; i < 5; i++) {
    uint32_t raw = (uint32_t)(duty[i] * PWM_MAX + 0.5f);
    if (raw > PWM_MAX) raw = PWM_MAX;
    ledcWrite(PINS[i], INVERT_OUTPUT ? (PWM_MAX - raw) : raw);
  }

  if (!quietLog) {
    LOGF("est. %.0f mA%s\n", totalMa * scale,
         scale < 1.0f ? " (power cap active)" : "");
  }
}

// ---------- Remember the last state across power loss ----------
// Same idea as ESPHome's RESTORE_DEFAULT_OFF: after a power cut the light comes back
// the way it was (on/off, brightness, color or white); with nothing saved yet it stays
// off. The state is written to flash SAVE_DELAY_MS after the LAST change, so dragging
// a slider or running an effect causes one write, not hundreds. Nothing is written if
// the state is identical to what is already stored.
const uint32_t SAVE_DELAY_MS = 10000;

static SavedState cur = { 1, 0, 254, 1, 0, 0, DEFAULT_START_MIREDS };   // what the light is doing now
static SavedState savedCopy;                                              // state in flash
static bool haveSaved = false;
static SavedSettings cfg = { 1, 0xFF, 0xFF, 0, DEFAULT_START_MIREDS };   // start-up settings (set from Home Assistant)
static SavedSettings cfgSaved;                                            // settings in flash
static bool haveCfgSaved = false;
static bool cfgSynced = false;       // true once the settings have been pushed to the Zigbee stack after the join
static bool bootRestored = false;    // true if power-up applied a saved state or a start-up setting
static volatile bool stateDirty = false;
static volatile uint32_t lastChangeMs = 0;
static volatile bool syncing = false;   // true while we push state into the Zigbee stack (callbacks muted)
static Preferences prefs;

// "Back to white": when the light has been off for WHITE_RESET_MS or more, the next
// turn-on comes up in the start-up white instead of the old color or effect.
static bool lastOn = false;                  // last on/off state seen
static uint32_t offSinceMs = 0;              // when it was last turned off
static bool offIsLong = true;                // after power-up while off, count the off time as long
static volatile bool resetPending = false;   // a turn-on is waiting (RESET_GRACE_MS) to become the start-up white
static volatile uint32_t resetAtMs = 0;
static volatile uint8_t resetLevel = 254;
static volatile bool stopLoopPending = false;   // a white command arrived while the color loop ran
static bool loopActive = false;              // color loop running

static inline void noteChange() {
  lastChangeMs = millis();
  stateDirty = true;
}

// Called from the callbacks with the new on/off state. Returns true when this is a
// turn-on after the light had been off for WHITE_RESET_MS or more.
static bool turnedOnAfterLongOff(bool state) {
  bool res = false;
  if (state && !lastOn) {
    res = offIsLong || (uint32_t)(millis() - offSinceMs) >= WHITE_RESET_MS;
  } else if (!state && lastOn) {
    offSinceMs = millis();
    offIsLong = false;
  }
  lastOn = state;
  return res;
}

static bool loadState(SavedState &out) {
  SavedState t;
  prefs.begin("lumary", false);
  size_t n = prefs.getBytes("st", &t, sizeof(t));
  prefs.end();
  if (n != sizeof(t) || t.ver != 1) return false;
  out = t;
  return true;
}

static bool loadSettings(SavedSettings &out) {
  SavedSettings t;
  prefs.begin("lumary", false);
  size_t n = prefs.getBytes("cfg", &t, sizeof(t));
  prefs.end();
  if (n != sizeof(t) || t.ver != 1) return false;
  out = t;
  return true;
}

static void saveIfDue() {
  if (!stateDirty || (uint32_t)(millis() - lastChangeMs) < SAVE_DELAY_MS) return;
  stateDirty = false;
  SavedState s = cur;
  SavedSettings c = cfg;
  bool writeState = !(haveSaved && memcmp(&s, &savedCopy, sizeof(s)) == 0);
  bool writeCfg = !(haveCfgSaved && memcmp(&c, &cfgSaved, sizeof(c)) == 0);
  if (!writeState && !writeCfg) return;   // nothing new
  prefs.begin("lumary", false);
  if (writeState) prefs.putBytes("st", &s, sizeof(s));
  if (writeCfg) prefs.putBytes("cfg", &c, sizeof(c));
  prefs.end();
  if (writeState) { savedCopy = s; haveSaved = true; }
  if (writeCfg) { cfgSaved = c; haveCfgSaved = true; }
  LOGF("Saved to flash (state:%d settings:%d)\n", writeState, writeCfg);
}

// ---------- Zigbee callbacks ----------

// Color mode: color channels only, whites off (color interlock).
// r, g, b are display-encoded (sRGB-style) values 0.0-1.0, the way Home Assistant
// thinks of colors. Gamma is applied per channel after scaling by brightness, so
// hue is preserved.
static void applyColor(bool state, float r, float g, float b, uint8_t level) {
  float v[5] = { 0, 0, 0, 0, 0 };
  if (state) {
    float lvl = level / 255.0f;
    v[CH_R] = rgbGamma(r * lvl) * RGB_GAIN[0];
    v[CH_G] = rgbGamma(g * lvl) * RGB_GAIN[1];
    v[CH_B] = rgbGamma(b * lvl) * RGB_GAIN[2];
  }
  writeChannels(v);
}

// ---- XY color handling ----
// Home Assistant turns a color into CIE XY with the "Wide RGB D65" matrix (the one in
// the Philips Hue developer guide). This is its exact inverse, so the sRGB color the
// user picked comes back out unchanged (checked to within 0.1/255 over the whole
// color wheel). The library's own conversion is not used: it forces full luminance
// and clips, so violet arrived as magenta and mid colors washed out.
static const float XYZ_TO_LIN[3][3] = {
  {  1.656494f, -0.354852f, -0.255038f },
  { -0.707196f,  1.655399f,  0.036153f },
  {  0.051714f, -0.121365f,  1.011530f },
};

static inline float srgbEncode(float c) {
  c = fminf(fmaxf(c, 0.0f), 1.0f);
  return c <= 0.0031308f ? 12.92f * c : 1.055f * powf(c, 1.0f / 2.4f) - 0.055f;
}

// x16/y16: the 16-bit CurrentX/CurrentY values (ZHA sends chromaticity * 65535).
// rgb[]: display-encoded color 0.0-1.0 with the strongest channel at 1.0
// (brightness comes separately from "level"). Returns false if XY is unusable.
static bool xyToEncodedRgb(uint16_t x16, uint16_t y16, float rgb[3]) {
  float x = x16 / 65535.0f;
  float y = y16 / 65535.0f;
  if (y < 0.0001f) return false;
  float X = x / y, Y = 1.0f, Z = (1.0f - x - y) / y;
  float lin[3];
  float mx = 0.0f;
  for (int i = 0; i < 3; i++) {
    lin[i] = fmaxf(XYZ_TO_LIN[i][0] * X + XYZ_TO_LIN[i][1] * Y + XYZ_TO_LIN[i][2] * Z, 0.0f);
    mx = fmaxf(mx, lin[i]);
  }
  if (mx <= 0.0f) return false;
  for (int i = 0; i < 3; i++) rgb[i] = srgbEncode(lin[i] / mx);
  return true;
}

// The RGB callback only records that something changed. The raw XY is read later,
// from loop(): inside the callback the stack holds its lock (so we may not read the
// cluster) and the new Y value has not been stored yet.
static volatile bool    colorPending = false;
static volatile bool    colorState   = false;
static volatile uint8_t colorLevel   = 255;
static volatile uint8_t libRed = 255, libGreen = 255, libBlue = 255;   // fallback only

void onRgb(bool state, uint8_t red, uint8_t green, uint8_t blue, uint8_t level) {
  if (syncing) return;
  if (!state) resetPending = false;
  if (turnedOnAfterLongOff(state)) {   // first turn-on after a long off: becomes the start-up white
    resetPending = true;
    resetAtMs = millis() + RESET_GRACE_MS;
    resetLevel = level;
    colorPending = false;
    return;
  }
  libRed = red; libGreen = green; libBlue = blue;
  colorState = state;
  colorLevel = level;
  colorPending = true;
}

// Called from loop(): apply the latest XY color.
static void processColor() {
  if (!colorPending) return;
  colorPending = false;
  bool state = colorState;
  uint8_t level = colorLevel;

  float rgb[3];
  uint16_t x = 0, y = 0;
  bool haveXY = zbLight.readXY(x, y) && xyToEncodedRgb(x, y, rgb);
  bool changed = haveXY && (cur.mode != 0 || x != cur.x || y != cur.y);

  if (resetPending) {                // a turn-on is waiting to become the start-up white
    if (!changed) {                  // plain on / brightness change: the reset will handle it
      cur.on = state; cur.level = level; resetLevel = level;
      return;
    }
    resetPending = false;            // an explicit color came with the turn-on: that wins
  }

  if (loopActive) {                  // the color loop draws the colors; just follow on/off and brightness
    cur.on = state; cur.level = level;
    noteChange();
    return;
  }

  cur.on = state; cur.level = level; cur.mode = 0;
  noteChange();
  if (haveXY) {
    cur.x = x; cur.y = y;
    LOGF("XY -> on:%d level:%d x:%u y:%u => R:%.0f G:%.0f B:%.0f\n",
         state, level, x, y, rgb[0] * 255, rgb[1] * 255, rgb[2] * 255);
  } else {
    rgb[0] = libRed / 255.0f; rgb[1] = libGreen / 255.0f; rgb[2] = libBlue / 255.0f;
    LOGF("XY unreadable, using library RGB %d %d %d\n", libRed, libGreen, libBlue);
  }
  applyColor(state, rgb[0], rgb[1], rgb[2], level);
}

// Color temperature mode: constant-brightness blend of warm/cold white, RGB off.
// Gamma is applied to the overall brightness FIRST, then that light is split
// between warm and cold. (Gamma on each white after the split would make the
// middle of the temperature slider much dimmer than the ends.)
static void applyTemp(bool state, uint8_t level, uint16_t mireds) {
  float v[5] = { 0, 0, 0, 0, 0 };
  if (state) {
    mireds = constrain(mireds, MIREDS_COLD, MIREDS_WARM);
    // t: 0.0 = fully cold ... 1.0 = fully warm
    float t = (float)(mireds - MIREDS_COLD) / (float)(MIREDS_WARM - MIREDS_COLD);
    float light = gammaCorrect(level / 255.0f) * whiteGain(t);   // flatten the slider
    v[CH_W] = light * t;
    v[CH_C] = light * (1.0f - t);
  }
  writeChannels(v);
}

void onTemp(bool state, uint8_t level, uint16_t mireds) {
  if (syncing) return;
  if (!state) resetPending = false;
  mireds = constrain(mireds, MIREDS_COLD, MIREDS_WARM);
  if (turnedOnAfterLongOff(state)) {   // first turn-on after a long off: becomes the start-up white
    resetPending = true;
    resetAtMs = millis() + RESET_GRACE_MS;
    resetLevel = level;
    colorPending = false;
    return;
  }
  LOGF("Temp -> on:%d level:%d mireds:%d\n", state, level, mireds);
  colorPending = false;   // a color update still waiting for loop() must not override this
  if (resetPending) {
    if (cur.mode == 1 && mireds == cur.mireds) {   // plain on / brightness change: the reset will handle it
      cur.on = state; cur.level = level; resetLevel = level;
      return;
    }
    resetPending = false;                          // an explicit temperature came with the turn-on: that wins
  }
  if (loopActive) stopLoopPending = true;          // choosing a white ends the color loop
  cur.on = state; cur.level = level; cur.mode = 1; cur.mireds = mireds;
  noteChange();
  applyTemp(state, level, mireds);
}

// Apply a saved state to the LEDs. Returns false if the saved color is unusable.
static bool applySaved(const SavedState &s) {
  if (s.mode == 1) {
    applyTemp(s.on, s.level, s.mireds);
    return true;
  }
  float rgb[3];
  if (!xyToEncodedRgb(s.x, s.y, rgb)) return false;
  applyColor(s.on, rgb[0], rgb[1], rgb[2], s.level);
  return true;
}

// ---------- Color loop ----------
// Home Assistant's "Color loop" effect sends the standard Zigbee ColorLoopSet command.
// If the stack records it in the ColorLoopActive / Time / Direction attributes, loop()
// notices and runs the hue rotation here, on the light.
static float    loopStartHue = 0, loopPeriodMs = 25000, loopSign = 1;
static uint32_t loopStartMs = 0;

static void hueToRgb(float h, float rgb[3]) {   // full saturation and value
  h = fmodf(h, 360.0f);
  if (h < 0) h += 360.0f;
  float hp = h / 60.0f;
  float x = 1.0f - fabsf(fmodf(hp, 2.0f) - 1.0f);
  float r = 0, g = 0, b = 0;
  switch ((int)hp) {
    case 0:  r = 1; g = x; break;
    case 1:  r = x; g = 1; break;
    case 2:  g = 1; b = x; break;
    case 3:  g = x; b = 1; break;
    case 4:  r = x; b = 1; break;
    default: r = 1; b = x; break;
  }
  rgb[0] = r; rgb[1] = g; rgb[2] = b;
}

static float rgbToHue(const float rgb[3]) {
  float mx = fmaxf(rgb[0], fmaxf(rgb[1], rgb[2]));
  float mn = fminf(rgb[0], fminf(rgb[1], rgb[2]));
  float d = mx - mn;
  if (d < 1e-4f) return 0.0f;
  float h;
  if (mx == rgb[0])      h = fmodf((rgb[1] - rgb[2]) / d, 6.0f);
  else if (mx == rgb[1]) h = (rgb[2] - rgb[0]) / d + 2.0f;
  else                   h = (rgb[0] - rgb[1]) / d + 4.0f;
  h *= 60.0f;
  if (h < 0) h += 360.0f;
  return h;
}

#if ENABLE_COLOR_LOOP
static void startLoop() {
  uint8_t dir = 1;
  uint16_t secs = 25, startHue = 0x2300;
  zbLight.readU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_TIME_ID, secs);
  zbLight.readU8(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_DIRECTION_ID, dir);
  zbLight.readU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_START_ENHANCED_HUE_ID, startHue);
  if (secs < 2) secs = 2;
  if (secs > 600) secs = 600;

  float rgb[3];
  if (cur.mode == 0 && xyToEncodedRgb(cur.x, cur.y, rgb)) loopStartHue = rgbToHue(rgb);   // begin at the current color
  else loopStartHue = startHue * 360.0f / 65536.0f;
  loopPeriodMs = secs * 1000.0f;
  loopSign = dir ? 1.0f : -1.0f;
  loopStartMs = millis();
  loopActive = true;
  Serial.printf("Color loop ON (%u s per cycle, %s)\n", secs, dir ? "up" : "down");
}

#endif

// The color loop leaves color_mode / enhanced_color_mode at "hue and saturation", and
// ZHA keeps showing a hue after the light is back to a white or XY color. Put both back
// (ZCL: 1 = X/Y, 2 = color temperature). Call from loop(), never from a callback.
static void setColorModes(bool white) {
  uint8_t mode = white ? 2 : 1;
  zbLight.writeU8(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_MODE_ID, mode);
  zbLight.writeU8(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_ENHANCED_COLOR_MODE_ID, mode);
}

// restoreColor: put the color from before the loop back (used when the effect is turned off).
static void stopLoop(bool restoreColor, bool writeAttr) {
  if (!loopActive) return;
  loopActive = false;
#if ENABLE_COLOR_LOOP
  if (writeAttr) zbLight.writeU8(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_ACTIVE_ID, 0);
#else
  (void)writeAttr;
#endif
  if (restoreColor) applySaved(cur);   // cur still holds the pre-loop color
  setColorModes(cur.mode == 1);
  Serial.println("Color loop OFF");
}

#if ENABLE_COLOR_LOOP
static void renderLoop() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 30) return;
  last = now;
  float hue = loopStartHue + loopSign * 360.0f * (float)(now - loopStartMs) / loopPeriodMs;
  float rgb[3];
  hueToRgb(hue, rgb);
  quietLog = true;
  applyColor(cur.on, rgb[0], rgb[1], rgb[2], cur.level);
  quietLog = false;
}
#endif

// ---------- Start-up white after a long off ----------
static uint16_t startWhite() {
  return (cfg.startMireds >= MIREDS_COLD && cfg.startMireds <= MIREDS_WARM) ? cfg.startMireds : DEFAULT_START_MIREDS;
}

static void processReset() {
  if (!resetPending) return;
  if ((int32_t)(millis() - resetAtMs) < 0) return;   // still waiting for an explicit color
  resetPending = false;

  uint16_t m = startWhite();
  // The reset changes the COLOR only. Brightness stays whatever the turn-on asked for
  // (e.g. the Inovelli switch). The Power-on level applies only to power returning.
  uint8_t level = (uint8_t)resetLevel;
  if (level == 0) level = (cur.level > 0) ? cur.level : 254;   // the turn-on can arrive with level 0; never reset to a dark "on"
  if (loopActive) stopLoop(false, true);

  syncing = true;                          // keep the library's callbacks quiet while we update it
  zbLight.setLightColorTemperature(m);     // switches the light to white mode and updates the attributes
  zbLight.setLightLevel(level);
  syncing = false;
  setColorModes(true);                     // white: color_mode and enhanced_color_mode = temperature

  cur.on = 1; cur.level = level; cur.mode = 1; cur.mireds = m;
  noteChange();
  applyTemp(true, level, m);
  LOGF("Back to start-up white: %u mireds, level %u\n", m, level);
}

// ---------- Start-up settings <-> Zigbee attributes ----------
// After the network join: tell the stack (and so Home Assistant) what the light is
// already doing. The callbacks are muted meanwhile so the output does not flicker.
static void syncStackToSaved(const SavedState &s) {
  syncing = true;
  if (s.mode == 1) {
    zbLight.setLightColorTemperature(s.mireds);
    zbLight.setLightLevel(s.level);
    zbLight.setLightState(s.on);
  } else {
    float rgb[3];
    if (xyToEncodedRgb(s.x, s.y, rgb)) {
      zbLight.setLight(s.on, s.level, (uint8_t)(rgb[0] * 255.0f + 0.5f),
                       (uint8_t)(rgb[1] * 255.0f + 0.5f), (uint8_t)(rgb[2] * 255.0f + 0.5f));
      zbLight.writeXY(s.x, s.y);   // exact saved color, not the library's re-derived one
    }
  }
  syncing = false;
}

// Write the saved start-up settings into the stack's attributes (they are what ZHA reads).
static void syncSettingsToStack() {
#if ENABLE_STARTUP_ATTRS
  zbLight.writeU8(ZCL_ONOFF, ESP_ZB_ZCL_ATTR_ON_OFF_START_UP_ON_OFF, cfg.startOnOff);
  zbLight.writeU8(ZCL_LEVEL, ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_START_UP_CURRENT_LEVEL_ID, cfg.startLevel);
  zbLight.writeU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_START_UP_COLOR_TEMPERATURE_MIREDS_ID, cfg.startMireds);
#endif
#if ENABLE_COLOR_LOOP
  zbLight.writeU8(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_ACTIVE_ID, 0);
#endif
  cfgSynced = true;
}

// Called from loop(): notice changes to the start-up settings (and a color-loop
// start/stop, when enabled) that Home Assistant wrote into the attributes.
static void pollAttributes() {
  if (!cfgSynced) return;
  static uint32_t last = 0;
  static uint8_t n = 0;
  uint32_t now = millis();
  if (now - last < 250) return;
  last = now;

#if ENABLE_COLOR_LOOP
  uint8_t a;
  if (zbLight.readU8(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_COLOR_LOOP_ACTIVE_ID, a)) {
    if (a && !loopActive) startLoop();
    else if (!a && loopActive) stopLoop(true, false);
  }
#endif

#if ENABLE_STARTUP_ATTRS
  if ((n++ & 3) != 0) return;   // the start-up settings: about once a second
  uint8_t v8;
  uint16_t v16;
  if (zbLight.readU8(ZCL_ONOFF, ESP_ZB_ZCL_ATTR_ON_OFF_START_UP_ON_OFF, v8) && v8 != cfg.startOnOff) {
    cfg.startOnOff = v8; noteChange();
    Serial.printf("Start-up behavior set to %u\n", v8);
  }
  if (zbLight.readU8(ZCL_LEVEL, ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_START_UP_CURRENT_LEVEL_ID, v8) && v8 != cfg.startLevel) {
    cfg.startLevel = v8; noteChange();
    Serial.printf("Start-up level set to %u\n", v8);
  }
  if (zbLight.readU16(ZCL_COLOR, ESP_ZB_ZCL_ATTR_COLOR_CONTROL_START_UP_COLOR_TEMPERATURE_MIREDS_ID, v16) && v16 != cfg.startMireds) {
    cfg.startMireds = v16; noteChange();
    Serial.printf("Start-up color temperature set to %u mireds\n", v16);
  }
#else
  (void)n;
#endif
}

void setup() {
  Serial.begin(115200);
  Serial.println("Lumary Zigbee light starting");

  // Why did we (re)boot? A BROWNOUT here means the supply is sagging under load.
  esp_reset_reason_t rr = esp_reset_reason();
  Serial.printf("Reset reason: %d (%s)\n", (int)rr,
                rr == ESP_RST_POWERON ? "power-on" :
                rr == ESP_RST_BROWNOUT ? "BROWNOUT" :
                rr == ESP_RST_SW ? "software reset" :
                rr == ESP_RST_PANIC ? "CRASH/panic" :
                rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT ? "WATCHDOG" : "other");

  // Antenna select must happen before the radio starts (Zigbee.begin below).
  pinMode(3, OUTPUT);
  digitalWrite(3, LOW);                  // turn the antenna switch on
  delay(100);
  pinMode(14, OUTPUT);
  digitalWrite(14, USE_EXTERNAL_ANTENNA ? HIGH : LOW);   // HIGH = external connector, LOW = ceramic
  Serial.printf("Antenna: %s\n", USE_EXTERNAL_ANTENNA ? "EXTERNAL" : "built-in ceramic");

  for (int i = 0; i < 5; i++) {
    if (!ledcAttach(PINS[i], PWM_FREQ, PWM_BITS)) {
      Serial.printf("ERROR: ledcAttach failed on GPIO%d (check freq/resolution)\n", PINS[i]);
    }
    ledcWrite(PINS[i], INVERT_OUTPUT ? PWM_MAX : 0);   // start off
  }
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // Power-up: bring the light back right away, following the start-up settings.
  SavedState boot;
  bool haveBoot = loadState(boot);
  SavedSettings savedCfg;
  if (loadSettings(savedCfg)) { cfg = savedCfg; cfgSaved = savedCfg; haveCfgSaved = true; }
  if (haveBoot) { cur = boot; savedCopy = boot; haveSaved = true; }

  if (cfg.startOnOff == 0) {                        // start-up behavior: Off
    cur.on = 0;
    applyTemp(false, cur.level, cur.mireds);
    bootRestored = true;
  } else if (cfg.startOnOff == 1) {                 // start-up behavior: On, in the start-up white
    cur.on = 1; cur.mode = 1; cur.mireds = startWhite();
    if (cfg.startLevel >= 1 && cfg.startLevel <= 254) cur.level = cfg.startLevel;
    else if (!haveBoot) cur.level = 254;
    applySaved(cur);
    bootRestored = true;
  } else if (haveBoot) {                            // previous value (also used for Toggle)
    if (applySaved(cur)) bootRestored = true;
    else cur.on = 0;                                // saved color unusable: stay off
  }
  lastOn = cur.on;
  offIsLong = !cur.on;                              // power was cut, so an "off" now counts as a long one
  Serial.printf("Start-up: behavior %u, state on:%d level:%d mode:%s\n", cfg.startOnOff, cur.on, cur.level,
                cur.mode ? "white" : "color");

  // Same setup order as the earlier working sketch
  // ZHA only offers a color picker for XY (plus color temperature); hue/saturation-only
  // capabilities left the picker out, so XY it is.
  uint16_t capabilities = ZIGBEE_COLOR_CAPABILITY_X_Y | ZIGBEE_COLOR_CAPABILITY_COLOR_TEMP;
#if ENABLE_COLOR_LOOP
  capabilities |= ZIGBEE_COLOR_CAPABILITY_COLOR_LOOP | ZIGBEE_COLOR_CAPABILITY_ENHANCED_HUE;
#endif
  zbLight.setLightColorCapabilities(capabilities);
  Serial.printf("Extra Zigbee attributes the stack refused: %d (start-up settings %s, color loop %s)\n",
                zbLight.extraAttrFailures, ENABLE_STARTUP_ATTRS ? "on" : "off", ENABLE_COLOR_LOOP ? "on" : "off");
  zbLight.setManufacturerAndModel("Lumary", "6in Slim Light");
  zbLight.onLightChangeRgb(onRgb);
  zbLight.onLightChangeTemp(onTemp);
  zbLight.setLightColorTemperatureRange(MIREDS_COLD, MIREDS_WARM);

#if ENABLE_OTA
  // Must be added BEFORE the endpoint is registered.
  zbLight.addOTAClient(OTA_UPGRADE_RUNNING_FILE_VERSION, 0xFFFFFFFF, OTA_UPGRADE_HW_VERSION,
                       OTA_UPGRADE_MANUFACTURER, OTA_UPGRADE_IMAGE_TYPE, OTA_MAX_BLOCK_SIZE);
#endif

  Zigbee.addEndpoint(&zbLight);

  Serial.println("Starting Zigbee subsystem (router)...");
  if (!Zigbee.begin(ZIGBEE_ROUTER)) {
    Serial.println("Failed to start! Rebooting...");
    delay(2000);
    ESP.restart();
  }
  // Note: setup() does not wait for the network join, same as the earlier sketch.
}

void loop() {
  processColor();   // apply any XY color change recorded by the callback
  processReset();   // a turn-on after a long off becomes the start-up white
  if (stopLoopPending) { stopLoopPending = false; stopLoop(false, true); }
#if ENABLE_COLOR_LOOP
  if (loopActive) renderLoop();
#endif
  pollAttributes(); // start-up settings written by Home Assistant
  saveIfDue();      // write the state to flash 10 s after the last change

  // Once, after the network join: restore the last light state
  static bool joined = false;
  if (!joined && Zigbee.connected()) {
    joined = true;
    Serial.println("Connected to Zigbee network.");
    if (bootRestored) syncStackToSaved(cur);   // light is already showing it; update the stack to match
    else zbLight.restoreLight();               // nothing saved yet: start off
    syncSettingsToStack();
#if ENABLE_OTA
    zbLight.requestOTAUpdate();
#endif
  }

  // Hold BOOT for 3 s to factory reset the Zigbee stack (forget network, re-pair)
  if (digitalRead(BUTTON_PIN) == LOW) {
    uint32_t start = millis();
    while (digitalRead(BUTTON_PIN) == LOW) {
      delay(50);
      if (millis() - start > 3000) {
        Serial.println("Factory reset - rebooting...");
        Zigbee.factoryReset();   // reboots the device
      }
    }
  }
  delay(10);
}
