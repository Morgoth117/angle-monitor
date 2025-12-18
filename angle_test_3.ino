#include <Wire.h>
#include <EEPROM.h>
#include <U8g2lib.h>

#define AS5600_ADDR     0x36
#define RAW_ANGLE_MSB   0x0C

// Flip if direction is backwards
#define REVERSE_RELATIVE 1

// ---------- OLED ----------
U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// ---------- Buttons ----------
#define BTN_UP     3
#define BTN_SEL    4
#define BTN_DOWN   5
#define DEBOUNCE_MS 35

// ---------- EEPROM ----------
#define EEPROM_MAGIC_ADDR   0
#define EEPROM_MAGIC_VALUE  0xA5
#define EEPROM_VER_ADDR     1
#define EEPROM_VER_VALUE    1
#define EEPROM_CAL0_ADDR    2
#define EEPROM_CAL45_ADDR   4
#define EEPROM_CAL90_ADDR   6
#define EEPROM_CKSUM_ADDR   8

// ---------- Calibration ----------
bool calReady = false;
uint16_t cal0=0, cal45=0, cal90=0;
uint16_t d45=0, d90=0;
float s1=1.0f, s2=1.0f;

// ---------- UI ----------
enum UiState { UI_MENU, UI_CAL_0, UI_CAL_45, UI_CAL_90, UI_MAIN, UI_ERROR };
UiState ui = UI_MENU;
int menuIdx = 0;

// ---------- Timing ----------
unsigned long lastDrawMs = 0;
const unsigned long DRAW_PERIOD_MS = 50;

// ---------- Button struct ----------
struct DebouncedButton {
  uint8_t pin;
  bool stable = HIGH;
  bool lastStable = HIGH;
  unsigned long lastChangeMs = 0;
};

DebouncedButton bUp, bSel, bDown;

// ---------- I2C ----------
bool readRegister16(uint8_t reg, uint16_t &out) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return false;
  out = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}

static inline float countsToDegrees(uint16_t c) {
  return (c & 0x0FFF) * (360.0f / 4096.0f);
}

static inline uint16_t deltaCounts(uint16_t a, uint16_t b) {
  return (uint16_t)((b - a + 4096) & 0x0FFF);
}

// ---------- EEPROM helpers ----------
uint8_t checksumCal(uint16_t a, uint16_t b, uint16_t c) {
  uint8_t x = 0;
  x ^= a & 0xFF; x ^= a >> 8;
  x ^= b & 0xFF; x ^= b >> 8;
  x ^= c & 0xFF; x ^= c >> 8;
  x ^= EEPROM_VER_VALUE;
  return x;
}

void saveCal() {
  EEPROM.update(EEPROM_MAGIC_ADDR, EEPROM_MAGIC_VALUE);
  EEPROM.update(EEPROM_VER_ADDR, EEPROM_VER_VALUE);
  EEPROM.put(EEPROM_CAL0_ADDR, cal0);
  EEPROM.put(EEPROM_CAL45_ADDR, cal45);
  EEPROM.put(EEPROM_CAL90_ADDR, cal90);
  EEPROM.update(EEPROM_CKSUM_ADDR, checksumCal(cal0, cal45, cal90));
}

bool loadCal() {
  if (EEPROM.read(EEPROM_MAGIC_ADDR) != EEPROM_MAGIC_VALUE) return false;
  if (EEPROM.read(EEPROM_VER_ADDR) != EEPROM_VER_VALUE) return false;

  uint16_t a,b,c;
  EEPROM.get(EEPROM_CAL0_ADDR, a);
  EEPROM.get(EEPROM_CAL45_ADDR, b);
  EEPROM.get(EEPROM_CAL90_ADDR, c);

  if (EEPROM.read(EEPROM_CKSUM_ADDR) != checksumCal(a,b,c)) return false;

  cal0=a; cal45=b; cal90=c;
  return true;
}

// ---------- Calibration math ----------
uint16_t progressFrom0(uint16_t raw) {
  uint16_t d = deltaCounts(cal0, raw);
#if REVERSE_RELATIVE
  d = (4096 - d) & 0x0FFF;
#endif
  return d;
}

bool computeCal() {
  d45 = progressFrom0(cal45);
  d90 = progressFrom0(cal90);
  if (d45 == 0 || d90 <= d45) return false;
  s1 = 45.0f / countsToDegrees(d45);
  s2 = 45.0f / countsToDegrees(d90 - d45);
  calReady = true;
  return true;
}

bool getCalDeg(uint16_t raw, float &deg) {
  if (!calReady) return false;
  uint16_t d = progressFrom0(raw);
  if (d <= d45) {
    deg = countsToDegrees(d) * s1;
    return true;
  }
  if (d <= d90) {
    deg = 45.0f + countsToDegrees(d - d45) * s2;
    return true;
  }
  return false;
}

// ---------- Buttons ----------
bool updateButton(DebouncedButton &b) {
  bool now = digitalRead(b.pin);
  unsigned long t = millis();

  if (now != b.stable) {
    b.stable = now;
    b.lastChangeMs = t;
  }
  if ((t - b.lastChangeMs) >= DEBOUNCE_MS && b.lastStable != b.stable) {
    b.lastStable = b.stable;
    return (b.stable == LOW);
  }
  return false;
}

// ---------- OLED ----------
void drawText(const char* l1, const char* l2=nullptr) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr((128-u8g2.getStrWidth(l1))/2, 14, l1);
  if (l2) u8g2.drawStr((128-u8g2.getStrWidth(l2))/2, 30, l2);
  u8g2.sendBuffer();
}

void drawAngle(float deg) {
  char buf[16];
  dtostrf(deg, 0, 2, buf);
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_logisoso16_tf);
  u8g2.drawStr((128-u8g2.getStrWidth(buf))/2, 26, buf);
  u8g2.sendBuffer();
}

void drawMenu() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0,14, menuIdx==0?">":" ");
  u8g2.drawStr(10,14,"Use Precal");
  u8g2.drawStr(0,30, menuIdx==1?">":" ");
  u8g2.drawStr(10,30,"New Calibration");
  u8g2.sendBuffer();
}

// ---------- SETUP ----------
void setup() {
  Serial.begin(115200);

  pinMode(BTN_UP, INPUT_PULLUP);
  pinMode(BTN_SEL, INPUT_PULLUP);
  pinMode(BTN_DOWN, INPUT_PULLUP);

  bUp.pin = BTN_UP;
  bSel.pin = BTN_SEL;
  bDown.pin = BTN_DOWN;

  Wire.begin();
  Wire.setClock(100000);

  u8g2.begin();
  u8g2.setI2CAddress(0x3C << 1);

  if (loadCal() && computeCal()) {
    ui = UI_MENU;
  } else {
    ui = UI_CAL_0;
  }
}

// ---------- LOOP ----------
void loop() {
  uint16_t raw16;
  if (!readRegister16(RAW_ANGLE_MSB, raw16)) return;
  uint16_t raw = raw16 & 0x0FFF;

  bool up = updateButton(bUp);
  bool sel = updateButton(bSel);
  bool down = updateButton(bDown);

  if (ui == UI_MENU) {
    if (up || down) menuIdx = 1 - menuIdx;
    if (sel) ui = (menuIdx==0) ? UI_MAIN : UI_CAL_0;
  }
  else if (ui == UI_CAL_0 && sel) { cal0 = raw; ui = UI_CAL_45; }
  else if (ui == UI_CAL_45 && sel) { cal45 = raw; ui = UI_CAL_90; }
  else if (ui == UI_CAL_90 && sel) {
    cal90 = raw;
    if (computeCal()) { saveCal(); ui = UI_MAIN; }
    else ui = UI_ERROR;
  }
  else if (ui == UI_ERROR && sel) ui = UI_CAL_0;

  unsigned long now = millis();
  if (now - lastDrawMs >= DRAW_PERIOD_MS) {
    lastDrawMs = now;
    if (ui == UI_MENU) drawMenu();
    else if (ui == UI_CAL_0) drawText("SET 0.00", "PRESS SELECT");
    else if (ui == UI_CAL_45) drawText("SET 45.00", "PRESS SELECT");
    else if (ui == UI_CAL_90) drawText("SET 90.00", "PRESS SELECT");
    else if (ui == UI_ERROR) drawText("CAL ERROR", "PRESS SELECT");
    else if (ui == UI_MAIN) {
      float deg;
      if (getCalDeg(raw, deg)) drawAngle(deg);
      else drawText("OUT OF CAL");
    }
  }
}
