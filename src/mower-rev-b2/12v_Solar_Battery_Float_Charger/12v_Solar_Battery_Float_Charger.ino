// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 StJohn Lennox-Kerr (K4IOK).
// Mower Rev B2, 5 V and 16 MHz. Build for Arduino Nano ATmega328P. See hardware/mower-rev-b2/Build-notes.md.
// SSD1306 at 0x3C. Install U8g2 for its U8x8 direct-to-display text driver.
#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include <U8x8lib.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

const uint8_t PWM_PIN = 9, MODE_PIN = 2, ADJUST_PIN = 3;
const uint8_t BAT_PIN = A0, PV_PIN = A1, NTC_PIN = A2;
const uint16_t TICK_MS = 500;
const int16_t BAT_MIN = 10500, BAT_TRIP = 15000, REBULK = 12400; // mV
const uint8_t OLED_ADDRESS = 0x3C;
U8X8_SSD1306_128X64_NONAME_HW_I2C oled(U8X8_PIN_NONE);

// One class buffers a single padded text row. The SSD1306 holds the screen.
class TextRow : public Print {
public:
  char buf[17];
  uint8_t used = 0;
  size_t write(uint8_t ch) override {
    if (used == 16) return 0;
    buf[used++] = ch;
    return 1;
  }
  void finish(uint8_t row) {
    while (used < 16) buf[used++] = ' ';
    buf[16] = '\0';
    oled.drawString(0, row, buf);
    used = 0;
  }
};
enum Stage : uint8_t { NIGHT, BULK, ABSORB, FLOATING };
enum Fault : uint8_t { OK, NO_BAT, HIGH_BAT, PV_RAIL, NTC_OPEN, NTC_SHORT,
                       TEMP_RANGE, STORAGE, OLED_FAULT };
enum Event : uint8_t { NONE, TAP, HOLD };
enum Item : uint8_t { BAT_GAIN_UP, BAT_GAIN_DOWN, BAT_ZERO_UP, BAT_ZERO_DOWN,
                      PV_GAIN_UP, PV_GAIN_DOWN, PV_ZERO_UP, PV_ZERO_DOWN,
                      CAP_ABS, CAP_FLOAT, UNITS, SAVE_RUN, ITEM_COUNT };
struct Button {
  uint8_t pin;
  bool raw, down, held;
  uint32_t changed, pressed;
};
struct Calibration { int16_t gain, offset; }; // per mille; mV
struct Targets { int16_t absorb, floating; }; // 25 C base, mV
struct Settings {
  Calibration bat, pv;
  Targets profile[2];
  uint8_t agm, fahrenheit, enabled;
};
struct Record {
  uint8_t version;
  uint16_t seq;
  Settings config;
  uint16_t crc;
} __attribute__((packed));
static_assert(sizeof(Settings) == 19 && sizeof(Record) == 24, "AVR EEPROM layout changed");

const Settings DEFAULTS = {{1000,0}, {1000,0}, {{14400,13500},{14600,13600}}, 0,0,0};
Settings cfg;
const int PERMIT_ADDR = 60, SLOT_BASE = 64, SLOT_BYTES = 32;
const uint8_t PERMIT_RUN = 0x5A; // erased or damaged permission defaults to OFF
const uint8_t COMMITTED = 0xA7, FORMAT = 1;
int8_t activeSlot = -1;
uint16_t sequence = 0;
bool storageOK = true, displayOK = false, inMenu = false, ignoreButtons = false;
Button modeButton = {MODE_PIN,false,false,false,0,0};
Button adjustButton = {ADJUST_PIN,false,false,false,0,0};
Stage stage = NIGHT;
Fault fault = OK;
Item item = BAT_GAIN_UP;
const __FlashStringHelper *notice = nullptr;
uint32_t noticeAt, lastTick, lastScreen, absorbWall, absorbQualified;
bool previousInBand = false;
uint8_t goodTicks = 0, lowTicks = 0, duty = 0;
uint16_t batRaw, pvRaw, ntcRaw, loadedRaw, loadedPeakRaw;
int16_t batMv, loadedMv, peakMv, pvMv, absorbMv, floatMv;
float tempC;
bool pvAvailable = false, sampled = false;

bool between(long value, long lo, long hi) { return value >= lo && value <= hi; }
bool validCal(const Calibration &c) {
  return between(c.gain, 850, 1150) && between(c.offset, -250, 250);
}
bool validTargets(const Targets &t) {
  return between(t.absorb, 13800, 14800) && between(t.floating, 13200, 13800)
      && t.absorb >= t.floating + 200;
}
bool validConfig(const Settings &c) {
  return c.agm <= 1 && c.fahrenheit <= 1 && c.enabled <= 1
      && validCal(c.bat) && validCal(c.pv) && validTargets(c.profile[0]) && validTargets(c.profile[1]);
}
uint16_t checksum(const Record &r) {
  const uint8_t *data = reinterpret_cast<const uint8_t*>(&r);
  uint16_t crc = 0xffff;
  for (size_t i=0; i<offsetof(Record, crc); ++i) {
    crc ^= uint16_t(data[i]) << 8;
    for (uint8_t bit=0; bit<8; ++bit)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}
bool readSlot(uint8_t slot, Record &r) {
  int addr = SLOT_BASE + slot * SLOT_BYTES;
  if (EEPROM.read(addr) != COMMITTED) return false;
  EEPROM.get(addr + 1, r);
  return r.version == FORMAT && r.crc == checksum(r) && validConfig(r.config);
}
void stopCharge() {
  analogWrite(PWM_PIN, 0);
  duty = 0;
  stage = NIGHT;
  goodTicks = lowTicks = 0;
  absorbQualified = 0;
  previousInBand = false;
}
bool saveConfig() {
  if (!storageOK || !validConfig(cfg)) {
    storageOK = false;
    stopCharge();
    return false;
  }
  // Revoke permission before disarming, even if the upcoming slot write tears.
  if (!cfg.enabled) {
    EEPROM.update(PERMIT_ADDR, 0);
    if (EEPROM.read(PERMIT_ADDR) != 0) { storageOK = false; stopCharge(); return false; }
  }
  Record r = {FORMAT, uint16_t(sequence + 1), cfg, 0};
  r.crc = checksum(r);
  uint8_t slot = activeSlot == 0 ? 1 : 0;
  int addr = SLOT_BASE + slot * SLOT_BYTES;
  EEPROM.update(addr, 0);           // invalidate inactive slot before reusing it
  EEPROM.put(addr + 1, r);          // EEPROM.put uses byte-wise update
  EEPROM.update(addr, COMMITTED);   // one-byte commit, after payload and CRC
  Record check;
  if (!readSlot(slot, check) || memcmp(&r, &check, sizeof(r)) != 0) {
    storageOK = false;
    stopCharge();
    return false;
  }
  activeSlot = slot;
  sequence = r.seq;
  if (cfg.enabled) {
    EEPROM.update(PERMIT_ADDR, PERMIT_RUN); // grant only after a verified commit
    if (EEPROM.read(PERMIT_ADDR) != PERMIT_RUN) { storageOK = false; stopCharge(); return false; }
  }
  return true;
}
void loadConfig() {
  Record a, b;
  bool haveA = readSlot(0, a), haveB = readSlot(1, b);
  if (haveA || haveB) {
    // Only adjacent generations are written. Unsigned distance handles wrap.
    bool newerB = haveB && (!haveA || uint16_t(b.seq - a.seq) < 0x8000U);
    const Record &chosen = newerB ? b : a;
    cfg = chosen.config;
    activeSlot = newerB ? 1 : 0;
    sequence = chosen.seq;
    // A torn inactive slot lacks a commit marker. A *committed* invalid
    // peer can represent lost calibration or a lost disarm, so recommission.
    if ((!haveA && EEPROM.read(SLOT_BASE) == COMMITTED) ||
        (!haveB && EEPROM.read(SLOT_BASE + SLOT_BYTES) == COMMITTED)) {
      cfg.enabled = 0;
      saveConfig();
    } else if (EEPROM.read(PERMIT_ADDR) != PERMIT_RUN) cfg.enabled = 0;
    return;
  }
  cfg = DEFAULTS;
  // Versions 0x42 and 0x43 used different offsets. Even 0x43 was used with
  // two different ADC references. Recalibrate both channels before enabling.
  uint8_t old = EEPROM.read(0);
  if (old == 0x42 || old == 0x43) {
    uint8_t mode = EEPROM.read(1), unit = EEPROM.read(old == 0x42 ? 42 : 50);
    if (mode <= 1 && unit <= 1) {
      cfg.agm = mode;
      cfg.fahrenheit = unit;
      for (uint8_t i=0; i<2; ++i) {
        float oldP[4]; // 25 C absorb, seconds, 25 C float, V/degree C
        EEPROM.get((old == 0x42 ? 10 : 18) + 16*i, oldP);
        if (!(oldP[0] >= 13.8f && oldP[0] <= 14.8f && oldP[2] >= 13.2f && oldP[2] <= 13.8f
              && oldP[1] == (i ? 3600.0f : 2700.0f) && oldP[3] == (i ? -0.024f : -0.018f))) continue;
        Targets t = {int16_t(lroundf(oldP[0]*1000)), int16_t(lroundf(oldP[2]*1000))};
        if (validTargets(t)) cfg.profile[i] = t;
      }
    }
  }
  if (saveConfig()) EEPROM.update(0, 0); // old settings superseded
}
void factoryReset() {
  stopCharge();
  cfg = DEFAULTS;
  if (saveConfig()) {
    EEPROM.update(SLOT_BASE + (1 - activeSlot) * SLOT_BYTES, 0);
    EEPROM.update(0, 0);
  }
}
Event pollButton(Button &b, uint32_t now, uint16_t holdMs) {
  bool pressed = digitalRead(b.pin) == LOW;
  if (pressed != b.raw) { b.raw = pressed; b.changed = now; }
  if (b.raw != b.down && uint32_t(now - b.changed) >= 30) {
    b.down = b.raw;
    if (b.down) { b.pressed = now; b.held = false; }
    else if (!b.held) return TAP;
  }
  if (b.down && b.raw && !b.held && uint32_t(now - b.pressed) >= holdMs) {
    b.held = true;
    return HOLD;
  }
  return NONE;
}
void setNotice(const __FlashStringHelper *msg) { notice = msg; noticeAt = millis(); }
uint16_t readAverage(uint8_t pin, uint16_t *peak) {
  analogRead(pin); // discard after channel switch
  uint32_t sum = 0;
  uint16_t highest = 0;
  for (uint8_t i=0; i<32; ++i) {
    uint16_t value = analogRead(pin);
    sum += value;
    if (value > highest) highest = value;
  }
  if (peak) *peak = highest;
  return (sum + 16) / 32;
}
void selectReference(uint8_t ref, uint8_t pin) {
  analogReference(ref);  // classic AVR core defers ADMUX write until analogRead
  analogRead(pin);
}
int16_t voltage(uint16_t adc, float fullScaleMv, const Calibration &c) {
  return int16_t(lroundf(adc * (fullScaleMv / 1024.0f) * (c.gain / 1000.0f))) + c.offset;
}
void convertReadings() {
  const float batFS = 1100.0f * (100.0f + 6.8f) / 6.8f;
  const float pvFS = 1100.0f * (150.0f + 6.8f) / 6.8f;
  batMv = voltage(batRaw, batFS, cfg.bat);
  loadedMv = voltage(loadedRaw, batFS, cfg.bat);
  peakMv = voltage(loadedPeakRaw, batFS, cfg.bat);
  pvMv = voltage(pvRaw, pvFS, cfg.pv);
  tempC = NAN;
  if (ntcRaw > 2 && ntcRaw < 1021) {
    // +5V -> fixed 10k -> A2 -> NTC -> GND, ratiometric with AVCC.
    float ratio = ntcRaw / (1023.0f - ntcRaw);
    tempC = 1.0f / (1.0f / 298.15f + logf(ratio) / 3950.0f) - 273.15f;
  }
}
Fault checkFault() {
  if (!storageOK) return STORAGE;
  if (!displayOK) return OLED_FAULT;
  if (ntcRaw >= 1021) return NTC_OPEN;
  if (ntcRaw <= 2) return NTC_SHORT;
  if (!isfinite(tempC) || tempC < 0 || tempC > 45) return TEMP_RANGE;
  if (batRaw >= 1020 || loadedPeakRaw >= 1020 || batMv >= BAT_TRIP || peakMv >= BAT_TRIP) return HIGH_BAT;
  if (batRaw <= 2 || loadedRaw <= 2 || batMv < BAT_MIN || loadedMv < BAT_MIN) return NO_BAT;
  if (pvRaw >= 1020) return PV_RAIL;
  return OK;
}
void updateTargets() {
  const Targets &t = cfg.profile[cfg.agm];
  int16_t adjustment = lroundf((tempC - 25.0f) * (cfg.agm ? -24.0f : -18.0f));
  absorbMv = constrain(t.absorb + adjustment, 13500, 14800);
  floatMv = constrain(t.floating + adjustment, 13000, 13800);
}
void regulate(int16_t measured, int16_t target) {
  // Bounded incremental duty, one update per sample. No minimum duty or windup.
  int16_t error = target - measured;
  if (error <= -50) duty = 0;
  else if (error < -15) duty = max(0, int(duty) - 8);
  else if (error > 15) duty = min(255, int(duty) + constrain(error / 16, 1, 16));
  analogWrite(PWM_PIN, duty);
}
void controlTick(uint32_t now, uint32_t elapsed) {
  fault = checkFault();
  if (fault == OK) updateTargets();
  const int16_t headroom = pvMv - batMv;
  pvAvailable = headroom >= (pvAvailable ? 350 : 700) && pvMv >= 5000;
  if (fault != OK || inMenu || !cfg.enabled || !pvAvailable || elapsed > 2UL * TICK_MS) {
    stopCharge();
    return;
  }
  if (goodTicks < 3) ++goodTicks;
  if (goodTicks < 3) return; // measurement window left output low
  int16_t measured = max(loadedMv, batMv);
  if (stage == NIGHT) stage = batMv < REBULK ? BULK : FLOATING;
  if (stage == FLOATING) {
    if (batMv < REBULK) { if (lowTicks < 10) ++lowTicks; }
    else lowTicks = 0;
    if (lowTicks >= 10) { stage = BULK; lowTicks = 0; }
  }
  if (stage == BULK && measured >= absorbMv - 50) {
    stage = ABSORB;
    absorbWall = now;
    absorbQualified = 0;
    previousInBand = false;
  }
  if (stage == ABSORB) {
    bool inBand = abs(measured - absorbMv) <= 100;
    if (inBand && previousInBand) absorbQualified += elapsed;
    previousInBand = inBand;
    uint32_t duration = (cfg.agm ? 60UL : 45UL) * 60000UL;
    if (absorbQualified >= duration || uint32_t(now - absorbWall) >= 2UL * duration) {
      stage = FLOATING;
      duty = 0;
    }
  }
  regulate(measured, stage == FLOATING ? floatMv : absorbMv);
}

void serviceSampler(uint32_t now) {
  enum Phase : uint8_t { IDLE, SETTLE_AVCC, SETTLE_INTERNAL };
  static Phase phase = IDLE;
  static uint32_t switchedAt, elapsed;
  if (phase == IDLE) {
    elapsed = now - lastTick;
    if (elapsed < TICK_MS) return;
    lastTick = now;
    loadedRaw = readAverage(BAT_PIN, &loadedPeakRaw); // INTERNAL remains selected between cycles
    analogWrite(PWM_PIN, 0);          // open the charging switch for the path checks
    selectReference(DEFAULT, NTC_PIN);
    phase = SETTLE_AVCC;
    switchedAt = millis();
  } else if (uint32_t(now - switchedAt) >= 30) {
    if (phase == SETTLE_AVCC) {
      ntcRaw = readAverage(NTC_PIN, nullptr);
      selectReference(INTERNAL, BAT_PIN);
      phase = SETTLE_INTERNAL;
      switchedAt = millis();
    } else {
      batRaw = readAverage(BAT_PIN, nullptr);
      pvRaw = readAverage(PV_PIN, nullptr);    // buck can still load the panel
      convertReadings();
      sampled = true;
      phase = IDLE;
      controlTick(lastTick, elapsed);
    }
  }
}

void adjustSetting(Event event) {
  Settings before = cfg;
  if (item <= PV_ZERO_DOWN) {
    Calibration &c = item < PV_GAIN_UP ? cfg.bat : cfg.pv;
    uint8_t action = uint8_t(item) % 4; // same four menu items for each channel
    int16_t sign = (action % 2) ? -1 : 1;
    if (action < 2) c.gain = constrain(c.gain + sign * (event == HOLD ? 10 : 2), 850, 1150);
    else c.offset = constrain(c.offset + sign * (event == HOLD ? 50 : 10), -250, 250);
    convertReadings(); // show result of edit immediately
  } else if (item == UNITS) {
    cfg.fahrenheit ^= 1;
  } else if (event == HOLD && (item == CAP_ABS || item == CAP_FLOAT)) {
    // Capture a 25 C base from a calibrated simulator or regulated bench source.
    Targets next = cfg.profile[cfg.agm];
    if (item == CAP_ABS) next.absorb = batMv; else next.floating = batMv;
    if (sampled && checkFault() == OK && validTargets(next)) {
      cfg.profile[cfg.agm] = next;
      setNotice(F("Captured"));
    } else setNotice(F("Capture refused"));
  } else if (event == HOLD && item == SAVE_RUN) {
    if (!sampled || checkFault() != OK || pvMv < batMv + 700) {
      setNotice(F("Check BAT/PV/NTC"));
      return;
    }
    cfg.enabled = 1;
    if (saveConfig()) {
      inMenu = false;
      ignoreButtons = true;
      stopCharge();
      setNotice(F("Settings saved"));
    }
    return;
  }
  // A completed adjustment survives loss of sunlight even halfway through CAL.
  // The stored configuration stays disarmed until the explicit enable action.
  if (memcmp(&cfg, &before, sizeof(cfg)) != 0) saveConfig();
}
void buttons(uint32_t now) {
  Event mode = pollButton(modeButton, now, 3000);
  Event adjust = pollButton(adjustButton, now, 1800);
  if (ignoreButtons || (modeButton.raw && adjustButton.raw)) {
    ignoreButtons = modeButton.raw || modeButton.down || adjustButton.raw || adjustButton.down;
    return;
  }
  if (inMenu) {
    if (mode == TAP) { item = Item((uint8_t(item) + 1) % ITEM_COUNT); notice = nullptr; }
    else if (adjust != NONE) adjustSetting(adjust);
  } else if (mode == HOLD) {
    stopCharge();                  // interlock before any EEPROM or display traffic
    inMenu = true;
    item = BAT_GAIN_UP;
    if (cfg.enabled) { cfg.enabled = 0; saveConfig(); }
    ignoreButtons = true;
    notice = nullptr;
  } else if (mode == TAP) {
    stopCharge();                  // requalify when a different profile is selected
    cfg.agm ^= 1;
    saveConfig();
  } else if (adjust == TAP) {
    cfg.fahrenheit ^= 1;
    saveConfig();
  }
}

const __FlashStringHelper *faultText(Fault f) {
  switch (f) {
    case NTC_OPEN: return F("Probe open/rail");
    case NTC_SHORT: return F("Probe short/rail");
    case TEMP_RANGE: return F("Battery temp");
    case NO_BAT: return F("BAT low/path");
    case HIGH_BAT: return F("BAT high/rail");
    case PV_RAIL: return F("PV ADC clipped");
    case STORAGE: return F("EEPROM error");
    case OLED_FAULT: return F("OLED error");
    default: return F("");
  }
}
const __FlashStringHelper *stageText() {
  switch (stage) {
    case BULK: return F("BULK");
    case ABSORB: return F("ABSORB");
    case FLOATING: return F("FLOAT");
    default: return F("NIGHT");
  }
}
const __FlashStringHelper *itemText() {
  switch (item) {
    case BAT_GAIN_UP:   return F("BAT gain +");
    case BAT_GAIN_DOWN: return F("BAT gain -");
    case BAT_ZERO_UP:   return F("BAT offset +");
    case BAT_ZERO_DOWN: return F("BAT offset -");
    case PV_GAIN_UP:    return F("PV gain +");
    case PV_GAIN_DOWN:  return F("PV gain -");
    case PV_ZERO_UP:    return F("PV offset +");
    case PV_ZERO_DOWN:  return F("PV offset -");
    case CAP_ABS:       return F("Capture absorb");
    case CAP_FLOAT:     return F("Capture float");
    case UNITS:         return F("Temp units");
    default:            return F("Save & enable");
  }
}
uint8_t estimateSoc(int16_t mv) {
  // Piecewise interpolation of the upstream rested-voltage estimate.
  const int16_t volts[] = {11900,12000,12200,12300,12400,12500,12600,12700,12800};
  const uint8_t pc[] = {10,20,40,55,70,80,90,95,100};
  if (mv <= volts[0]) return pc[0];
  for (uint8_t i=1; i<sizeof(pc); ++i)
    if (mv <= volts[i])
      return pc[i-1] + int32_t(mv-volts[i-1]) * (pc[i]-pc[i-1]) / (volts[i]-volts[i-1]);
  return 100;
}
void printVolts(TextRow &row, int16_t mv) { row.print(mv / 1000.0f, 2); row.print('V'); }
void runRow(TextRow &row, uint8_t line) {
  switch (line) {
    case 0:
      if (fault != OK) row.print(F("FAULT"));
      else if (!cfg.enabled) row.print(F("SETUP"));
      else row.print(stageText());
      row.print(cfg.agm ? F("  AGM") : F("  FLA"));
      break;
    case 1: row.print(F("BAT ")); printVolts(row, batMv); break;
    case 2: row.print(F("PV  ")); printVolts(row, pvMv); break;
    case 3:
      row.print('T');
      if (isfinite(tempC)) {
        row.print(cfg.fahrenheit ? tempC * 1.8f + 32 : tempC, 1);
        row.print(cfg.fahrenheit ? 'F' : 'C');
      } else row.print(F("--"));
      row.print(F(" PWM")); row.print((uint16_t(duty)*100 + 127)/255); row.print('%');
      break;
    case 4: case 5:
      row.print(line == 4 ? F("Abs   ") : F("Float "));
      if (fault == OK) printVolts(row, line == 4 ? absorbMv : floatMv);
      else row.print(F("--"));
      break;
    case 6:
      if (stage == ABSORB) {
        row.print(F("At V ")); row.print(absorbQualified / 60000UL);
        row.print(cfg.agm ? F("/60 min") : F("/45 min"));
      } else if (stage == NIGHT && fault == OK) {
        row.print(F("SoC ~")); row.print(estimateSoc(batMv)); row.print('%');
      } else row.print(F("SoC --"));
      break;
    case 7:
      if (fault != OK) row.print(faultText(fault));
      else if (!cfg.enabled) row.print(F("Hold D2: setup"));
      else if (notice) row.print(notice);
      else if (!pvAvailable) row.print(F("Low PV / path"));
      break;
  }
}
void menuRow(TextRow &row, uint8_t line) {
  bool pv = item >= PV_GAIN_UP && item <= PV_ZERO_DOWN;
  Calibration &c = pv ? cfg.pv : cfg.bat;
  switch (line) {
    case 0: row.print(cfg.agm ? F("CAL OFF  AGM") : F("CAL OFF  FLA")); break;
    case 1: row.print(itemText()); break;
    case 2:
      if (item <= PV_ZERO_DOWN) { row.print(F("Gain ")); row.print(c.gain/1000.0f, 3); }
      else if (item == UNITS) row.print(cfg.fahrenheit ? F("Fahrenheit") : F("Celsius"));
      else if (item == CAP_ABS || item == CAP_FLOAT) {
        row.print(F("Base ")); const Targets &t = cfg.profile[cfg.agm];
        printVolts(row, item == CAP_ABS ? t.absorb : t.floating);
      } else row.print(F("Confirm with D3"));
      break;
    case 3:
      if (item <= PV_ZERO_DOWN) { row.print(F("Offset ")); row.print(c.offset); row.print(F("mV")); }
      break;
    case 4: row.print(F("BAT ")); printVolts(row, batMv); break;
    case 5: row.print(F("PV  ")); printVolts(row, pvMv); break;
    case 6: row.print(F("D2 next")); break;
    case 7:
      if (notice) row.print(notice);
      else if (checkFault() != OK) row.print(faultText(checkFault()));
      else if (item <= PV_ZERO_DOWN) row.print(F("D3 tap/hold step"));
      else if (item == UNITS) row.print(F("D3 toggle"));
      else row.print(F("Hold D3 confirm"));
      break;
  }
}
bool oledResponds() {
  Wire.beginTransmission(OLED_ADDRESS);
  return Wire.endTransmission() == 0 && !Wire.getWireTimeoutFlag();
}
void drawScreen() {
  // Update one row per visit so button polling can run between I2C transfers.
  static uint8_t line = 0;
  if (!displayOK) return;
  if (notice && uint32_t(millis() - noticeAt) >= 2500) notice = nullptr;
  TextRow row;
  if (line == 0) displayOK = oledResponds();
  if (displayOK) {
    if (inMenu) menuRow(row, line); else runRow(row, line);
    row.finish(line);
    line = (line + 1) % 8;
    displayOK = !Wire.getWireTimeoutFlag();
  }
  if (!displayOK) {
    fault = OLED_FAULT;
    stopCharge();
    Serial.println(F("OLED error: PWM off until reset"));
  }
}
void startupButtons(bool bothAtBoot) {
  if (bothAtBoot) {
    if (displayOK) oled.drawString(0, 0, "Hold both 3s");
    uint32_t start = millis();
    while (digitalRead(MODE_PIN) == LOW && digitalRead(ADJUST_PIN) == LOW) {
      if (uint32_t(millis() - start) >= 3000) {
        factoryReset();
        if (displayOK) oled.drawString(0, 0, storageOK ? "Defaults loaded" : "EEPROM error");
        break;
      }
      delay(5);
    }
  }
  // Suppress the release of a startup chord or lone held key.
  uint32_t releasedAt = millis();
  while (uint32_t(millis() - releasedAt) < 35) {
    if (digitalRead(MODE_PIN) == LOW || digitalRead(ADJUST_PIN) == LOW) releasedAt = millis();
    delay(5);
  }
}
void setup() {
  digitalWrite(PWM_PIN, LOW);  // preload port latch before enabling output driver
  pinMode(PWM_PIN, OUTPUT);
  pinMode(MODE_PIN, INPUT_PULLUP);
  pinMode(ADJUST_PIN, INPUT_PULLUP);
  bool both = digitalRead(MODE_PIN) == LOW && digitalRead(ADJUST_PIN) == LOW;
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(2500, true);
  displayOK = oledResponds();
  if (displayOK) {
    oled.setI2CAddress(OLED_ADDRESS << 1);
    oled.begin();
    oled.setFont(u8x8_font_chroma48medium8_r);
    displayOK = !Wire.getWireTimeoutFlag();
  }
  loadConfig();
  startupButtons(both);
  selectReference(INTERNAL, BAT_PIN);
  delay(30);  // first reading also needs reference settling
  lastTick = millis() - TICK_MS;
  lastScreen = lastTick;
  Serial.println(F("Solar maintainer 2.0; PWM off at startup"));
  if (!displayOK) Serial.println(F("OLED error: PWM off until reset"));
}
void loop() {
  uint32_t now = millis();
  buttons(now);
  serviceSampler(now);
  if (sampled && uint32_t(now - lastScreen) >= 20) { lastScreen = now; drawScreen(); }
}
