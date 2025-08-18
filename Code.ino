//chatgpt code for testing/comparisions

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>

// ====== Hardware Config ======
// ADC pins (ADC1 only for Wi-Fi stability)
constexpr int PIN_LM35_L = 34; // GPIO34
constexpr int PIN_LM35_R = 35; // GPIO35

// PWM output pins (LEDC capable)
constexpr int PIN_PWM_L = 25;  // GPIO25
constexpr int PIN_PWM_R = 26;  // GPIO26

// Buttons (active LOW, use INPUT_PULLUP)
constexpr int BTN_LOW  = 13;
constexpr int BTN_MID  = 12;
constexpr int BTN_HIGH = 14;
constexpr int BTN_AUTO = 27;

// LCD (I2C)
constexpr uint8_t LCD_ADDR = 0x27; // change to 0x3F if needed
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

// LEDC PWM config
constexpr uint32_t PWM_FREQ = 25000; // 25 kHz (above audible range)
constexpr uint8_t  PWM_RES  = 12;    // 0..4095
constexpr int CH_L = 0;
constexpr int CH_R = 1;

// Preferences (NVS)
Preferences prefs;
const char* NVS_NS = "fanctl";
const char* NVS_KEY_MODE = "mode";

// ====== Control Params ======
// Fixed duties for modes (0..100)
constexpr int DUTY_LOW  = 25;
constexpr int DUTY_MID  = 55;
constexpr int DUTY_HIGH = 100;

// Filtering
constexpr int AVG_SAMPLES = 16;    // moving average window
constexpr float TEMP_MIN_VALID = 0.0f;
constexpr float TEMP_MAX_VALID = 110.0f;

// Debounce
constexpr uint32_t BTN_DEBOUNCE_MS = 50;

// ====== State ======
enum Mode : uint8_t { MODE_LOW=0, MODE_MID=1, MODE_HIGH=2, MODE_AUTO=3 };
volatile Mode currentMode = MODE_AUTO;

float avgBufL[AVG_SAMPLES] = {0};
float avgBufR[AVG_SAMPLES] = {0};
int idxAvg = 0;
int filled = 0;

uint32_t lastBtnChangeMs = 0;

// ====== Helpers ======
static inline uint32_t pctToCounts(int pct){
  if (pct <= 0) return 0;
  if (pct >= 100) return (1u<<PWM_RES) - 1;
  return (uint32_t)((((1u<<PWM_RES) - 1) * (uint32_t)pct) / 100u);
}

float adcToTempC(int raw){
  // ESP32 ADC: 0..4095 for ~0..3.3V (non-linear but acceptable here)
  float v = (raw / 4095.0f) * 3.3f; // volts
  float t = v * 100.0f;             // LM35: 10 mV/°C
  return t;
}

float clampTemp(float t){
  if (t < TEMP_MIN_VALID) return TEMP_MIN_VALID;
  if (t > TEMP_MAX_VALID) return TEMP_MAX_VALID;
  return t;
}

float readTempAveraged(int pin){
  // Take a few fast samples, average
  const int N = 4;
  int acc = 0;
  for(int i=0;i<N;i++) acc += analogRead(pin);
  float t = adcToTempC(acc / (float)N);
  return clampTemp(t);
}

void updateMovingAverage(float tL, float tR){
  avgBufL[idxAvg] = tL;
  avgBufR[idxAvg] = tR;
  idxAvg = (idxAvg + 1) % AVG_SAMPLES;
  if (filled < AVG_SAMPLES) filled++;
}

float meanBuf(const float* buf){
  int n = max(1, filled);
  float s = 0.0f;
  for(int i=0;i<n;i++) s += buf[i];
  return s / n;
}

bool sensorFault(float t){
  // If reading is near 0 or maxed or NaN, consider fault
  if (!isfinite(t)) return true;
  if (t <= 0.5f) return true;           // likely open/short
  if (t >= 109.5f) return true;         // saturated
  return false;
}

int autoMapDuty(float t){
  if (t >= 70.0f) return 100; // critical
  if (t < 30.0f) return 20;
  if (t < 40.0f) {
    // 30→40 : 20%→50%
    float k = (t - 30.0f) / 10.0f; // 0..1
    return (int)roundf(20.0f + k * (50.0f - 20.0f));
  }
  if (t < 55.0f) {
    // 40→55 : 50%→85%
    float k = (t - 40.0f) / 15.0f; // 0..1
    return (int)roundf(50.0f + k * (85.0f - 50.0f));
  }
  // 55→69 : 85%→100%
  if (t < 70.0f) {
    float k = (t - 55.0f) / 15.0f;
    return (int)roundf(85.0f + k * (100.0f - 85.0f));
  }
  return 100; // fallback
}

void applyDuties(int dutyL, int dutyR){
  ledcWrite(CH_L, pctToCounts(dutyL));
  ledcWrite(CH_R, pctToCounts(dutyR));
}

void saveMode(Mode m){
  prefs.begin(NVS_NS, false);
  prefs.putUChar(NVS_KEY_MODE, (uint8_t)m);
  prefs.end();
}

Mode loadMode(){
  prefs.begin(NVS_NS, true);
  uint8_t m = prefs.getUChar(NVS_KEY_MODE, (uint8_t)MODE_AUTO);
  prefs.end();
  if (m > (uint8_t)MODE_AUTO) m = (uint8_t)MODE_AUTO;
  return (Mode)m;
}

const char* modeName(Mode m){
  switch(m){
    case MODE_LOW: return "LOW ";
    case MODE_MID: return "MID ";
    case MODE_HIGH:return "HIGH";
    case MODE_AUTO:return "AUTO";
  }
  return "?";
}

bool readButton(int pin){
  return digitalRead(pin) == LOW; // active low
}

void checkButtons(){
  uint32_t now = millis();
  if (now - lastBtnChangeMs < BTN_DEBOUNCE_MS) return;

  Mode newMode = currentMode;
  if (readButton(BTN_LOW))  newMode = MODE_LOW;
  else if (readButton(BTN_MID))  newMode = MODE_MID;
  else if (readButton(BTN_HIGH)) newMode = MODE_HIGH;
  else if (readButton(BTN_AUTO)) newMode = MODE_AUTO;

  if (newMode != currentMode){
    currentMode = newMode;
    saveMode(currentMode);
    lastBtnChangeMs = now;
  }
}

void lcdPrintCentered(uint8_t row, const String &text){
  int pad = max(0, 16 - (int)text.length());
  int left = pad / 2;
  lcd.setCursor(0, row);
  for(int i=0;i<left;i++) lcd.print(' ');
  lcd.print(text);
  for(int i=0;i<(16-left-(int)text.length());i++) lcd.print(' ');
}

void setup(){
  Serial.begin(115200);

  // ADC config
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db); // ~0-3.3V range

  // Buttons
  pinMode(BTN_LOW,  INPUT_PULLUP);
  pinMode(BTN_MID,  INPUT_PULLUP);
  pinMode(BTN_HIGH, INPUT_PULLUP);
  pinMode(BTN_AUTO, INPUT_PULLUP);

  // PWM
  ledcSetup(CH_L, PWM_FREQ, PWM_RES);
  ledcSetup(CH_R, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_PWM_L, CH_L);
  ledcAttachPin(PIN_PWM_R, CH_R);

  // LCD
  lcd.init();
  lcd.backlight();
  lcdPrintCentered(0, "Dual Fan Ctrl");
  lcdPrintCentered(1, "Init...");

  // Load mode from NVS
  currentMode = loadMode();

  delay(800);
  lcd.clear();
}

void loop(){
  // 1) Read sensors & filter
  float tL = readTempAveraged(PIN_LM35_L);
  float tR = readTempAveraged(PIN_LM35_R);
  updateMovingAverage(tL, tR);
  float fL = meanBuf(avgBufL);
  float fR = meanBuf(avgBufR);

  // 2) Button handling
  checkButtons();

  // 3) Compute duties
  int dutyL=0, dutyR=0;
  bool faultL = sensorFault(fL);
  bool faultR = sensorFault(fR);

  if (faultL || faultR){
    dutyL = 100;
    dutyR = 100;
  } else {
    switch(currentMode){
      case MODE_LOW:  dutyL = dutyR = DUTY_LOW;  break;
      case MODE_MID:  dutyL = dutyR = DUTY_MID;  break;
      case MODE_HIGH: dutyL = dutyR = DUTY_HIGH; break;
      case MODE_AUTO: {
        dutyL = autoMapDuty(fL);
        dutyR = autoMapDuty(fR);
        break;
      }
    }
  }

  // 4) Apply
  applyDuties(dutyL, dutyR);

  // 5) LCD UI
  char line0[17];
  snprintf(line0, sizeof(line0), "L:%4.1f R:%4.1f", fL, fR);
  lcd.setCursor(0,0); lcd.print("                "); // clear line
  lcd.setCursor(0,0); lcd.print(line0);

  char line1[17];
  // e.g., "AUTO  45%/60%"
  snprintf(line1, sizeof(line1), "%-4s %3d%%/%3d%%", modeName(currentMode), dutyL, dutyR);
  lcd.setCursor(0,1); lcd.print("                ");
  lcd.setCursor(0,1); lcd.print(line1);

  // 6) Serial debug (optional)
  static uint32_t lastDbg=0; uint32_t now=millis();
  if (now - lastDbg > 1000){
    lastDbg = now;
    Serial.printf("T_L=%.2f C, T_R=%.2f C | Mode=%s | Duty L/R=%d/%d\n", fL, fR, modeName(currentMode), dutyL, dutyR);
  }

  delay(100); // ~10 Hz loop, LCD effectively updates at 10 Hz
}
