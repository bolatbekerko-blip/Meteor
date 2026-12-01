#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <Wire.h>
#include <math.h>
#include <DHT.h>
#include <WiFi.h>
#include <WebServer.h>

class LGFX : public lgfx::LGFX_Device
{
    lgfx::Panel_ST7789      _panel_instance;
    lgfx::Bus_SPI       _bus_instance;   // SPIバスのインスタンス
    lgfx::Light_PWM     _light_instance;

  public:

    LGFX(void)
    {
      {
        auto cfg = _bus_instance.config();
        cfg.spi_host = SPI2_HOST;     // 使用するSPIを選択  ESP32-S2,C3 : SPI2_HOST or SPI3_HOST / ESP32 : VSPI_HOST or HSPI_HOST
        cfg.spi_mode = 0;             // SPI通信モードを設定 (0 ~ 3)
        cfg.freq_write = 10000000;    // 送信時のSPIクロック (最大80MHz, 80MHzを整数で割った値に丸められます)
        cfg.freq_read  = 6000000;    // 受信時のSPIクロック
        cfg.spi_3wire  = false;        // 受信をMOSIピンで行う場合はtrueを設定
        cfg.use_lock   = true;        // トランザクションロックを使用する場合はtrueを設定
        cfg.dma_channel = SPI_DMA_CH_AUTO; // 使用するDMAチャンネルを設定 (0=DMA不使用 / 1=1ch / 2=ch / SPI_DMA_CH_AUTO=自動設定)
        cfg.pin_sclk = 15;            // SPIのSCLKピン番号を設定
        cfg.pin_mosi = 13;            // SPIのMOSIピン番号を設定
        cfg.pin_miso = -1;            // SPIのMISOピン番号を設定 (-1 = disable)
        cfg.pin_dc   = 21;            // SPIのD/Cピン番号を設定  (-1 = disable)
        _bus_instance.config(cfg);    // 設定値をバスに反映します。
        _panel_instance.setBus(&_bus_instance);      // バスをパネルにセットします。
      }

      {
        auto cfg = _panel_instance.config();    // 表示パネル設定用の構造体を取得します。
        cfg.pin_cs           =    14;  // CSが接続されているピン番号   (-1 = disable)
        cfg.pin_rst          =    22;  // RSTが接続されているピン番号  (-1 = disable)
        cfg.pin_busy         =    -1;  // BUSYが接続されているピン番号 (-1 = disable)
        cfg.memory_width     =   240;
        cfg.memory_height    =   320;
        cfg.panel_width      =   240;  // 実際に表示可能な幅
        cfg.panel_height     =   280;  // 実際に表示可能な高さ
        cfg.offset_x         =     0;  // パネルのX方向オフセット量
        cfg.offset_y         =     20;  // パネルのY方向オフセット量
        cfg.offset_rotation  =     0;  // 回転方向の値のオフセット 0~7 (4~7は上下反転)
        cfg.dummy_read_pixel =     8;  // ピクセル読出し前のダミーリードのビット数
        cfg.dummy_read_bits  =     1;  // ピクセル以外のデータ読出し前のダミーリードのビット数
        cfg.readable         =  false;  // データ読出しが可能な場合 trueに設定
        cfg.invert           =  true;  // パネルの明暗が反転してしまう場合 trueに設定
        cfg.rgb_order        = false;  // パネルの赤と青が入れ替わってしまう場合 trueに設定
        cfg.dlen_16bit       = false;  // 16bitパラレルやSPIでデータ長を16bit単位で送信するパネルの場合 trueに設定
        cfg.bus_shared       =  true;  // SDカードとバスを共有している場合 trueに設定(drawJpgFile等でバス制御を行います)
        _panel_instance.config(cfg);
      }
      {
        auto cfg = _light_instance.config();    // バックライト設定用の構造体を取得します。
        cfg.pin_bl = 17;              // バックライトが接続されているピン番号
        cfg.invert = false;           // バックライトの輝度を反転させる場合 true
        cfg.freq   = 5000;           // バックライトのPWM周波数
        cfg.pwm_channel = 0;          // 使用するPWMのチャンネル番号
        _light_instance.config(cfg);
        _panel_instance.setLight(&_light_instance);  // バックライトをパネルにセットします。
      }
      setPanel(&_panel_instance); // 使用するパネルをセットします。
    }
};

static LGFX tft;                 // LGFXのインスタンスを作成。


// MPU6050 I2C: GPIO32 SDA, GPIO33 SCL.
constexpr int MPU_SDA = 32;
constexpr int MPU_SCL = 33;
uint8_t mpuAddress = 0x68;
bool mpuReady = false;

// BMP085 I2C (shared bus: GPIO32 SDA, GPIO33 SCL, address 0x77).
constexpr uint8_t BMP085_ADDR = 0x77;
constexpr uint8_t BMP085_OSS = 3; // Ultra high resolution (0..3)
bool bmpReady = false;
bool bmpValid = false;
float bmpTemp = NAN;
float pressurePa = NAN;
unsigned long lastBMP = 0;
unsigned long lastBmpRetry = 0;

int16_t bmpAC1 = 0, bmpAC2 = 0, bmpAC3 = 0, bmpB1 = 0, bmpB2 = 0, bmpMB = 0, bmpMC = 0, bmpMD = 0;
uint16_t bmpAC4 = 0, bmpAC5 = 0, bmpAC6 = 0;

bool writeMPU(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool initMPU() {
  for (uint8_t addr = 0x68; addr <= 0x69; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    mpuAddress = addr;
    if (!writeMPU(0x6B, 0x01)) continue; // Wake, PLL clock
    delay(100);
    if (!writeMPU(0x1A, 0x03)) continue; // Digital low-pass filter
    if (!writeMPU(0x1B, 0x00)) continue; // Gyro +/-250 deg/s
    if (!writeMPU(0x1C, 0x00)) continue; // Accel +/-2 g
    if (!writeMPU(0x19, 0x09)) continue; // 100 Hz sample rate
    return true;
  }
  return false;
}

int16_t readWord() {
  uint16_t hi = (uint8_t)Wire.read();
  uint16_t lo = (uint8_t)Wire.read();
  return (int16_t)((hi << 8) | lo);
}

bool readMPU(float &ax, float &ay, float &az,
             float &gx, float &gy, float &gz, float &temp) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddress, (uint8_t)14) != 14) return false;

  ax = readWord() / 16384.0f;
  ay = readWord() / 16384.0f;
  az = readWord() / 16384.0f;
  temp = readWord() / 340.0f + 36.53f;
  gx = readWord() / 131.0f;
  gy = readWord() / 131.0f;
  gz = readWord() / 131.0f;
  return true;
}

bool bmpReadS16(uint8_t reg, int16_t &val) {
  Wire.beginTransmission(BMP085_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(BMP085_ADDR, (uint8_t)2) != 2) return false;
  val = (int16_t)(((uint16_t)(uint8_t)Wire.read() << 8) | (uint8_t)Wire.read());
  return true;
}

bool bmpReadU16(uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(BMP085_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(BMP085_ADDR, (uint8_t)2) != 2) return false;
  val = (uint16_t)(((uint16_t)(uint8_t)Wire.read() << 8) | (uint8_t)Wire.read());
  return true;
}

bool initBMP085() {
  Wire.beginTransmission(BMP085_ADDR);
  if (Wire.endTransmission() != 0) return false;
  if (!bmpReadS16(0xAA, bmpAC1)) return false;
  if (!bmpReadS16(0xAC, bmpAC2)) return false;
  if (!bmpReadS16(0xAE, bmpAC3)) return false;
  if (!bmpReadU16(0xB0, bmpAC4)) return false;
  if (!bmpReadU16(0xB2, bmpAC5)) return false;
  if (!bmpReadU16(0xB4, bmpAC6)) return false;
  if (!bmpReadS16(0xB6, bmpB1)) return false;
  if (!bmpReadS16(0xB8, bmpB2)) return false;
  if (!bmpReadS16(0xBA, bmpMB)) return false;
  if (!bmpReadS16(0xBC, bmpMC)) return false;
  if (!bmpReadS16(0xBE, bmpMD)) return false;
  return true;
}

bool readBMP085(float &outTempC, float &outPressurePa) {
  // Read uncompensated temperature (UT)
  Wire.beginTransmission(BMP085_ADDR);
  Wire.write(0xF4);
  Wire.write(0x2E);
  if (Wire.endTransmission() != 0) return false;
  delay(5);

  uint16_t utRaw = 0;
  if (!bmpReadU16(0xF6, utRaw)) return false;
  long ut = (long)utRaw;

  // Read uncompensated pressure (UP)
  Wire.beginTransmission(BMP085_ADDR);
  Wire.write(0xF4);
  Wire.write((uint8_t)(0x34 + (BMP085_OSS << 6)));
  if (Wire.endTransmission() != 0) return false;
  delay(26); // Wait for OSS = 3 (~25.5 ms)

  Wire.beginTransmission(BMP085_ADDR);
  Wire.write(0xF6);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(BMP085_ADDR, (uint8_t)3) != 3) return false;
  uint32_t msb = (uint8_t)Wire.read();
  uint32_t lsb = (uint8_t)Wire.read();
  uint32_t xlsb = (uint8_t)Wire.read();
  long up = (long)(((msb << 16) | (lsb << 8) | xlsb) >> (8 - BMP085_OSS));

  // Datasheet compensation math
  long x1 = ((ut - (long)bmpAC6) * (long)bmpAC5) >> 15;
  long x2 = ((long)bmpMC << 11) / (x1 + (long)bmpMD);
  long b5 = x1 + x2;
  long t = (b5 + 8) >> 4;
  outTempC = t * 0.1f;

  long b6 = b5 - 4000;
  x1 = ((long)bmpB2 * ((b6 * b6) >> 12)) >> 11;
  x2 = ((long)bmpAC2 * b6) >> 11;
  long x3 = x1 + x2;
  long b3 = (((((long)bmpAC1) * 4 + x3) << BMP085_OSS) + 2) >> 2;
  x1 = ((long)bmpAC3 * b6) >> 13;
  x2 = ((long)bmpB1 * ((b6 * b6) >> 12)) >> 16;
  x3 = ((x1 + x2) + 2) >> 2;
  unsigned long b4 = ((unsigned long)bmpAC4 * (unsigned long)(x3 + 32768)) >> 15;
  unsigned long b7 = ((unsigned long)up - (unsigned long)b3) * (50000UL >> BMP085_OSS);

  long p = 0;
  if (b4 != 0) {
    if (b7 < 0x80000000UL) p = (long)((b7 * 2UL) / b4);
    else p = (long)((b7 / b4) * 2UL);
  } else {
    return false;
  }

  x1 = (p >> 8) * (p >> 8);
  x1 = (x1 * 3038L) >> 16;
  x2 = (-7357L * p) >> 16;
  p = p + ((x1 + x2 + 3791L) >> 4);

  outPressurePa = (float)p;
  return true;
}

// DHT22: DATA -> GPIO25, VCC -> 3.3V, GND -> GND.
constexpr int DHT_PIN = 25;
DHT dht(DHT_PIN, DHT22);
float airTemp = NAN, humidity = NAN;
bool dhtSampled = false;
unsigned long lastDht = 0, lastMPU = 0, lastRetry = 0;

// Waveshare analog UV sensor: AOUT -> GPIO34 (ADC1).
constexpr int UV_PIN = 34;
unsigned long lastUV = 0;

constexpr int BUTTON_PIN = 26;
// KY-021 reed module: S -> GPIO27, middle -> 3.3V, - -> GND.
constexpr int REED_PIN = 27;
constexpr int REED_ACTIVE = LOW; // Change to HIGH if module has inverted logic.
constexpr unsigned long REED_DEBOUNCE_MS = 25;
bool reedRaw = HIGH, reedStable = HIGH;
unsigned long reedChanged = 0;
uint8_t page = 0;
bool buttonRaw = HIGH, buttonStable = HIGH;
unsigned long buttonChanged = 0;
constexpr unsigned long DEBOUNCE_MS = 35;
float ax=0, ay=0, az=0, gx=0, gy=0, gz=0, chipTemp=0;
bool mpuValid = false;
unsigned uvRaw=0, uvMV=0;
bool uvValid=false;


void drawLayout() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextWrap(false);
  tft.fillRect(0, 0, 240, 30, TFT_NAVY);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.setCursor(18, 7); tft.print("SENSOR MONITOR");
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(8, 37); tft.print("ACCEL (g)");
  tft.setCursor(130, 37); tft.print("GYRO");
  tft.setTextSize(1);
  tft.setCursor(188, 43); tft.print("deg/s");
  tft.drawFastHLine(8, 118, 224, TFT_DARKGREY);
  tft.setTextSize(2);
  tft.setCursor(8, 125); tft.print("TILT deg");
  tft.drawFastHLine(8, 185, 224, TFT_DARKGREY);
  tft.setCursor(8, 193); tft.print("DHT22 AIR");
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(8, 218); tft.print("Temp:");
  tft.setCursor(8, 240); tft.print("Hum: ");
  tft.setTextSize(1);
  tft.setTextColor(TFT_MAGENTA, TFT_BLACK);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(8, 266); tft.print("1/3   BUTTON: UV PAGE");
}

void field(int x, int y, int width, uint16_t color, const char *str, int size) {
  tft.fillRect(x, y, width, size*8, TFT_BLACK);
  tft.setTextSize(size);
  tft.setTextColor(color, TFT_BLACK);
  tft.setCursor(x, y);
  tft.print(str);
}

void showAxis(int x, int y, uint16_t color, char axis, float value, bool valid) {
  char buf[24];
  if (valid) snprintf(buf, sizeof(buf), x < 100 ? "%c %6.2f" : "%c %6.1f", axis, value);
  else snprintf(buf, sizeof(buf), "%c    --", axis);
  field(x, y, x < 100 ? 116 : 102, color, buf, 2);
}

void showMPU(bool valid, float ax, float ay, float az,
             float gx, float gy, float gz, float chipTemp) {
  showAxis(8, 58, TFT_RED, 'X', ax, valid);
  showAxis(8, 77, TFT_GREEN, 'Y', ay, valid);
  showAxis(8, 96, 0x7DFF, 'Z', az, valid);
  showAxis(130, 58, TFT_RED, 'X', gx, valid);
  showAxis(130, 77, TFT_GREEN, 'Y', gy, valid);
  showAxis(130, 96, 0x7DFF, 'Z', gz, valid);
  char buf[32];
  if (valid) {
    float roll = atan2f(ay, az) * 180.0f / PI;
    float pitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 180.0f / PI;
    snprintf(buf, sizeof(buf), "Roll:  %7.1f", roll);
    field(8, 145, 224, TFT_WHITE, buf, 2);
    snprintf(buf, sizeof(buf), "Pitch: %7.1f", pitch);
    field(8, 165, 224, TFT_WHITE, buf, 2);
    snprintf(buf, sizeof(buf), "Chip:%.1f C", chipTemp);
    field(140, 129, 92, TFT_LIGHTGREY, buf, 1);
  } else {
    field(8, 145, 224, TFT_RED, "MPU6050 ERROR", 2);
    field(8, 165, 224, TFT_WHITE, "Check SDA/SCL", 2);
    field(140, 129, 92, TFT_LIGHTGREY, "Chip:--", 1);
  }
}

void showDHT() {
  char buf[24];
  if (!dhtSampled) {
    field(80, 218, 152, TFT_YELLOW, "WAIT...", 2);
    field(80, 240, 152, TFT_YELLOW, "WAIT...", 2);
    return;
  }
  if (isnan(airTemp) || isnan(humidity)) {
    field(80, 218, 152, TFT_RED, "--", 2);
    field(80, 240, 152, TFT_RED, "--", 2);
    field(150, 193, 82, TFT_RED, "ERR", 2);
  } else {
    snprintf(buf, sizeof(buf), "%.1f C", airTemp);
    field(80, 218, 152, TFT_YELLOW, buf, 2);
    snprintf(buf, sizeof(buf), "%.1f %%", humidity);
    field(80, 240, 152, 0x7DFF, buf, 2);
    field(150, 193, 82, TFT_GREEN, "OK", 2);
  }
  if (bmpValid && isfinite(pressurePa)) {
    snprintf(buf, sizeof(buf), "BMP:%.0f Pa", pressurePa);
    field(135, 255, 97, TFT_CYAN, buf, 1);
  } else {
    field(135, 255, 97, TFT_LIGHTGREY, "BMP:--", 1);
  }
}

// Read UV independently of the displayed page.
void readUV() {
  uint32_t sumRaw = 0, sumMV = 0;
  for (int i = 0; i < 16; ++i) {
    sumRaw += analogRead(UV_PIN);
    sumMV += analogReadMilliVolts(UV_PIN);
    delayMicroseconds(200);
  }
  uvRaw = (sumRaw + 8) / 16;
  uvMV = (sumMV + 8) / 16;
  uvValid = true;
  Serial.printf("UV: %u mV | ADC: %u / 4095\n", uvMV, uvRaw);
}

void drawUVLayout() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextWrap(false);
  tft.fillRect(0, 0, 240, 30, TFT_NAVY);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.setCursor(18, 7); tft.print("UV MONITOR");
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(12, 46); tft.print("UV VOLTAGE");
  tft.setCursor(12, 112); tft.print("ADC RAW");
  tft.setCursor(12, 181); tft.print("ADC LEVEL");
  tft.drawRect(12, 207, 216, 19, TFT_WHITE);
  tft.setTextSize(1);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(12, 237); tft.print("Relative ADC, not UV index");
  tft.setCursor(8, 266); tft.print("2/3   BUTTON: MAGNET PAGE");
}

void showUV() {
  char buf[32];
  if (!uvValid) {
    field(12, 72, 216, TFT_YELLOW, "WAIT...", 3);
    field(12, 138, 216, TFT_WHITE, "--", 2);
    return;
  }
  snprintf(buf, sizeof(buf), "%u mV", uvMV);
  field(12, 72, 216, TFT_MAGENTA, buf, 3);
  snprintf(buf, sizeof(buf), "%u / 4095", uvRaw);
  field(12, 138, 216, TFT_WHITE, buf, 2);
  unsigned bar = (uvRaw * 214UL) / 4095;
  if (bar > 214) bar = 214;
  tft.fillRect(13, 208, 214, 17, TFT_DARKGREY);
  if (bar > 0) tft.fillRect(13, 208, bar, 17, TFT_MAGENTA);
}

void drawReedLayout() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextWrap(false);
  tft.fillRect(0, 0, 240, 30, TFT_NAVY);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.setCursor(18, 7); tft.print("MAGNET SENSOR");
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(12, 44); tft.print("KY-021 REED");
  tft.setTextSize(1);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(12, 67); tft.print("Digital input: GPIO27");
  tft.drawFastHLine(12, 82, 216, TFT_DARKGREY);
  tft.setCursor(12, 235); tft.print("Presence only, not field strength");
  tft.setCursor(8, 266); tft.print("3/3   BUTTON: MPU PAGE");
}

void showReed() {
  const bool detected = reedStable == REED_ACTIVE;
  const uint16_t color = detected ? TFT_GREEN : TFT_YELLOW;
  tft.fillCircle(120, 118, 24, color);
  field(12, 153, 216, color, detected ? "MAGNET DETECTED" : "NO MAGNET", 2);
  field(12, 180, 216, TFT_WHITE, detected ? "Contact: CLOSED" : "Contact: OPEN", 2);
  field(12, 207, 216, TFT_LIGHTGREY, reedStable == LOW ? "Signal: LOW (0)" : "Signal: HIGH (1)", 2);
}

void checkReed() {
  bool raw = digitalRead(REED_PIN);
  unsigned long now = millis();
  if (raw != reedRaw) {
    reedRaw = raw;
    reedChanged = now;
  }
  if (reedRaw != reedStable && now - reedChanged >= REED_DEBOUNCE_MS) {
    reedStable = reedRaw;
    Serial.println(reedStable == REED_ACTIVE ? "REED: Magnet detected" : "REED: No magnet");
    if (page == 2) showReed();
  }
}

void renderPage() {
  if (page == 0) {
    drawLayout();
    showMPU(mpuValid, ax, ay, az, gx, gy, gz, chipTemp);
    showDHT();
  } else if (page == 1) {
    drawUVLayout();
    showUV();
  } else {
    drawReedLayout();
    showReed();
  }
}

void checkButton() {
  bool raw = digitalRead(BUTTON_PIN);
  unsigned long now = millis();
  if (raw != buttonRaw) {
    buttonRaw = raw;
    buttonChanged = now;
  }
  if (raw != buttonStable && now - buttonChanged >= DEBOUNCE_MS) {
    buttonStable = raw;
    if (buttonStable == LOW) {
      page = (page + 1) % 3;
      renderPage();
    }
  }
}

// Local Wi-Fi access point and built-in website. No internet required.
const char* AP_SSID = "SPACE-TELEMETRY";
const char* AP_PASSWORD = "Space2026";
WebServer server(80);
bool apReady = false;

static const char DASHBOARD[] PROGMEM = R"SPACEHTML(
<!doctype html>
<html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="theme-color" content="#080e20"><title>SPACE TELEMETRY</title><style>
:root{color-scheme:dark;--bg:#080e20;--panel:#111b32;--line:#2a3955;--muted:#91a6c5;--cyan:#5de8ff;--gold:#ffca7a;--pink:#d4a4ff;--green:#67e8ae}*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 95% 0%,#202d54 0,transparent 40%),radial-gradient(ellipse at 5% 35%,#14213c 0,transparent 45%),var(--bg);font:15px system-ui,sans-serif;color:#eef5ff}main{max-width:1160px;margin:auto;padding:22px 16px 40px}.eyebrow{font-size:11px;letter-spacing:.21em;color:var(--cyan);font-weight:700}header{display:flex;align-items:center;justify-content:space-between;gap:20px;flex-wrap:wrap;border-bottom:1px solid var(--line);padding-bottom:20px}h1{font-size:clamp(26px,5vw,42px);letter-spacing:-.045em;line-height:1.05;margin:10px 0}p{line-height:1.6;color:var(--muted);margin:8px 0}.status{display:inline-flex;align-items:center;gap:8px;padding:9px 12px;border:1px solid var(--line);border-radius:30px;font-size:12px}.dot{width:8px;height:8px;border-radius:50%;background:var(--gold)}.live .dot{background:var(--green);box-shadow:0 0 12px var(--green)}.offline .dot{background:#fb7185}.meta{display:grid;grid-template-columns:repeat(auto-fit,minmax(125px,1fr));gap:10px;margin:18px 0}.meta>div,.card{border:1px solid var(--line);background:linear-gradient(150deg,#17223a,#10192c);border-radius:14px}.meta>div{padding:12px 15px}.label{font-size:11px;color:var(--muted);text-transform:uppercase;letter-spacing:.08em}.meta strong{display:block;font-size:18px;margin-top:5px;font-variant-numeric:tabular-nums}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}.card{padding:17px;min-width:0}.card h2{font-size:16px;margin:0 0 5px;font-weight:650}.card .sub{font-size:12px;color:var(--muted);margin:0 0 14px}.axis{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:7px}.axis>div,.pair>div{background:#0a1325;border:1px solid #23324b;border-radius:10px;padding:11px 9px;min-width:0}.axis b,.pair b{display:block;font-size:clamp(17px,4vw,25px);font-variant-numeric:tabular-nums;margin-top:6px;white-space:nowrap}.x{color:#ff899b}.y{color:#67e8ae}.z{color:#6bcfff}.pair{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}.big{font-size:clamp(29px,6vw,40px);font-weight:650;letter-spacing:-.04em;font-variant-numeric:tabular-nums}.unit{color:var(--muted);font-size:12px}.plot{width:100%;height:130px;display:block;margin-top:12px}.plot-note{font-size:11px;color:var(--muted);margin-top:5px}.bar{height:9px;border-radius:20px;background:#29354b;overflow:hidden;margin:15px 0 6px}.bar>div{height:100%;background:linear-gradient(90deg,#6c8cff,#d4a4ff);width:0}.mag{display:flex;align-items:center;gap:15px;margin:20px 0}.magicon{width:58px;height:58px;border:1px solid var(--line);border-radius:50%;display:grid;place-items:center;color:var(--muted);font-size:28px;flex-shrink:0}.magicon.active{background:#153a35;color:var(--green);border-color:#398d73}.attitude{display:flex;align-items:center;gap:16px}.attitude svg{width:100px;flex-shrink:0}.attitude .pair{flex:1}.err{color:#ff9aa9}.ok{color:var(--green)}footer{border-top:1px solid var(--line);margin-top:20px;padding-top:14px;font-size:12px;color:var(--muted)}@media(max-width:620px){.grid{grid-template-columns:1fr}.card{padding:14px}.attitude svg{width:80px}}
</style></head><body><main><header><div><div class="eyebrow">ORBITAL LAB / ESP32 · 01</div><h1>SPACE TELEMETRY</h1><p>Локальный центр управления и мониторинга датчиков</p></div><div id="status" class="status"><span class="dot"></span><span id="statusText">Подключение...</span></div></header>
<section class="meta"><div><span class="label">Время работы</span><strong id="uptime">--</strong></div><div><span class="label">Wi-Fi клиенты</span><strong id="clients">--</strong></div><div><span class="label">TFT страница</span><strong id="page">--</strong></div><div><span class="label">Режим</span><strong>LOCAL AP</strong></div></section>
<div class="grid">
<section class="card"><h2>01 / Акселерометр</h2><p class="sub">MPU6050 · ускорение, g</p><div class="axis"><div class="x">X<b id="ax">--</b></div><div class="y">Y<b id="ay">--</b></div><div class="z">Z<b id="az">--</b></div></div><canvas id="accPlot" class="plot" aria-label="График ускорения"></canvas><div class="plot-note">Последние 60 отсчётов · X / Y / Z</div></section>
<section class="card"><h2>02 / Гироскоп</h2><p class="sub">MPU6050 · угловая скорость, °/с</p><div class="axis"><div class="x">X<b id="gx">--</b></div><div class="y">Y<b id="gy">--</b></div><div class="z">Z<b id="gz">--</b></div></div><canvas id="gyroPlot" class="plot" aria-label="График угловой скорости"></canvas><div class="plot-note">Последние 60 отсчётов · X / Y / Z</div></section>
<section class="card"><h2>03 / Ориентация</h2><p class="sub">Приблизительные углы по акселерометру</p><div class="attitude"><svg viewBox="0 0 100 100" aria-label="Индикатор крена"><circle cx="50" cy="50" r="46" fill="#0a1325" stroke="#415373"/><defs><clipPath id="disc"><circle cx="50" cy="50" r="43"/></clipPath></defs><g clip-path="url(#disc)"><g id="horizon" transform="rotate(0 50 50)"><path d="M-80 -80H180V50H-80Z" fill="#255a8a"/><path d="M-80 50H180V180H-80Z" fill="#795839"/><path d="M-80 50H180" stroke="#f6f8ff" stroke-width="2"/></g></g><path d="M24 50H42L50 56L58 50H76" fill="none" stroke="#ffca7a" stroke-width="3"/><circle cx="50" cy="50" r="46" fill="none" stroke="#415373"/></svg><div class="pair"><div><span class="label">Roll</span><b id="roll">--</b><span class="unit">°</span></div><div><span class="label">Pitch</span><b id="pitch">--</b><span class="unit">°</span></div></div></div><p class="sub" style="margin-top:12px">Температура чипа: <b id="chip">--</b> °C · <span id="mpuState">--</span></p></section>
<section class="card"><h2>04 / Атмосфера</h2><p class="sub">DHT22 · <span id="dhtState">--</span></p><div class="pair"><div><span class="label">Температура</span><b id="temp" style="color:var(--gold)">--</b><span class="unit">°C</span><canvas id="tempPlot" class="plot" aria-label="График температуры"></canvas></div><div><span class="label">Влажность</span><b id="hum" style="color:var(--cyan)">--</b><span class="unit">% RH</span><canvas id="humPlot" class="plot" aria-label="График влажности"></canvas></div></div></section>
<section class="card"><h2>05 / Ультрафиолет</h2><p class="sub">GUVA-S12SD · аналоговый сигнал</p><div class="big" style="color:var(--pink)"><span id="uvmv">--</span> <span class="unit">мВ</span></div><p>ADC: <b id="uvraw">--</b> / 4095</p><div class="bar"><div id="uvbar"></div></div><div class="plot-note">Относительный уровень ADC: <span id="uvpercent">--</span></div><canvas id="uvPlot" class="plot" aria-label="График напряжения UV"></canvas><div class="plot-note">Не UV-индекс; требуется калибровка. Подключение аналогового датчика автоматически не проверяется.</div></section>
<section class="card"><h2>06 / Магнитный контакт</h2><p class="sub">KY-021 · геркон</p><div class="mag"><div class="magicon" id="magicon">&#8745;</div><div><div class="label">Состояние</div><div id="magnet" style="font-weight:700;font-size:19px;margin-top:4px">--</div></div></div><div class="pair"><div><span class="label">Контакт</span><b id="contact">--</b></div><div><span class="label">GPIO 27</span><b id="signal">--</b></div></div><p class="plot-note">Обнаружение магнита, не измерение силы магнитного поля.</p></section>
</div><footer>SPACE TELEMETRY · Обновление сайта каждые 1 с · Графики хранятся в памяти текущей вкладки. <span id="updated"></span></footer></main>
<script>
'use strict';const $=id=>document.getElementById(id), colors=['#ff899b','#67e8ae','#6bcfff'];const hist={accPlot:[[],[],[]],gyroPlot:[[],[],[]],tempPlot:[[]],humPlot:[[]],uvPlot:[[]]};const palette={accPlot:colors,gyroPlot:colors,tempPlot:['#ffca7a'],humPlot:['#5de8ff'],uvPlot:['#d4a4ff']};const num=(v,d=1)=>typeof v==='number'&&Number.isFinite(v)?v.toFixed(d):'--';const set=(id,v)=>$(id).textContent=v;function push(id,values){hist[id].forEach((s,i)=>{s.push(typeof values[i]==='number'&&Number.isFinite(values[i])?values[i]:null);if(s.length>60)s.shift()});plot(id)}function plot(id){const c=$(id),r=c.getBoundingClientRect(),w=Math.round(r.width),h=Math.round(r.height);if(!w||!h)return;const dpr=Math.min(devicePixelRatio||1,2);c.width=w*dpr;c.height=h*dpr;const ctx=c.getContext('2d');ctx.scale(dpr,dpr);const ss=hist[id], vals=ss.flat().filter(v=>v!==null);const left=42,right=w-6,top=9,bottom=h-16;let lo=vals.length?Math.min(...vals):0,hi=vals.length?Math.max(...vals):1;if(id==='accPlot'){lo=Math.min(lo,-2);hi=Math.max(hi,2)}if(id==='uvPlot'){lo=0;hi=Math.max(100,hi)}if(id==='humPlot'){lo=0;hi=100}if(hi-lo<.1){hi+=.5;lo-=.5}ctx.font='10px system-ui';ctx.textAlign='right';ctx.lineWidth=1;for(let i=0;i<4;i++){const y=top+(bottom-top)*i/3;ctx.strokeStyle='#2c3950';ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();ctx.fillStyle='#91a6c5';ctx.fillText(num(hi-(hi-lo)*i/3,hi-lo>20?0:1),left-4,y+3)}ctx.textAlign='left';ctx.fillText('−60',left,bottom+13);ctx.textAlign='right';ctx.fillText('now',right,bottom+13);ss.forEach((s,i)=>{ctx.strokeStyle=palette[id][i];ctx.fillStyle=palette[id][i];ctx.lineWidth=1.8;ctx.beginPath();let open=false,last=null;s.forEach((v,j)=>{if(v===null){open=false;return}const x=right-(s.length-1-j)*(right-left)/59,y=bottom-(v-lo)/(hi-lo)*(bottom-top);if(open)ctx.lineTo(x,y);else ctx.moveTo(x,y);open=true;last=[x,y]});ctx.stroke();if(last){ctx.beginPath();ctx.arc(last[0],last[1],2,0,Math.PI*2);ctx.fill()}})}
function duration(s){s=Math.floor(s||0);return [Math.floor(s/3600),Math.floor(s/60)%60,s%60].map(v=>String(v).padStart(2,'0')).join(':')}
function state(id,ok){set(id,ok?'OK':'Нет данных');$(id).className=ok?'ok':'err'}
function show(d){$('status').className='status live';set('statusText','LIVE · ESP32');set('uptime',duration(d.uptime));set('clients',d.clients);set('page',d.page+'/3');['ax','ay','az'].forEach(k=>set(k,num(d[k],2)));['gx','gy','gz','roll','pitch','chip','temp','hum'].forEach(k=>set(k,num(d[k])));state('mpuState',d.mpu_ok);state('dhtState',d.dht_ok);$('horizon').setAttribute('transform','rotate('+(d.roll===null?0:-d.roll)+' 50 50)');$('horizon').style.opacity=d.mpu_ok?1:.25;set('uvmv',num(d.uv_mv,0));set('uvraw',num(d.uv_raw,0));const percent=d.uv_raw===null?0:Math.max(0,Math.min(100,d.uv_raw/4095*100));$('uvbar').style.width=percent+'%';set('uvpercent',d.uv_raw===null?'--':num(percent)+'%');set('magnet',d.magnet?'МАГНИТ ОБНАРУЖЕН':'НЕТ МАГНИТА');$('magnet').style.color=d.magnet?'#67e8ae':'#ffca7a';$('magicon').className='magicon'+(d.magnet?' active':'');set('contact',d.magnet?'CLOSED':'OPEN');set('signal',d.reed_level?'HIGH':'LOW');push('accPlot',[d.ax,d.ay,d.az]);push('gyroPlot',[d.gx,d.gy,d.gz]);push('tempPlot',[d.temp]);push('humPlot',[d.hum]);push('uvPlot',[d.uv_mv]);set('updated','Последний пакет: '+new Date().toLocaleTimeString());}
async function poll(){const controller=new AbortController();const timer=setTimeout(()=>controller.abort(),3500);try{const r=await fetch('/api',{cache:'no-store',signal:controller.signal});if(!r.ok)throw Error('HTTP '+r.status);show(await r.json())}catch(e){$('status').className='status offline';set('statusText','Нет связи · старые данные');Object.keys(hist).forEach(id=>push(id,hist[id].map(()=>null)))}finally{clearTimeout(timer);setTimeout(poll,1000)}}window.addEventListener('resize',()=>Object.keys(hist).forEach(plot));Object.keys(hist).forEach(plot);poll();
</script></body></html>
)SPACEHTML";

// Use snprintf instead of ambiguous String(float, uint8_t) overloads.
void jsonNumber(String &out, float value, bool valid, int digits) {
  if (!valid || !isfinite(value)) { out += "null"; return; }
  char buf[32];
  snprintf(buf, sizeof(buf), "%.*f", digits, (double)value);
  out += buf;
}

void sendTelemetry() {
  float roll = atan2f(ay, az) * 180.0f / PI;
  float pitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 180.0f / PI;
  bool dhtOK = dhtSampled && isfinite(airTemp) && isfinite(humidity);
  String out;
  out.reserve(640);
  out += "{\"mpu_ok\":"; out += mpuValid ? "true" : "false";
  out += ",\"dht_ok\":"; out += dhtOK ? "true" : "false";
  out += ",\"bmp_ok\":"; out += bmpValid ? "true" : "false";
  out += ",\"ax\":"; jsonNumber(out, ax, mpuValid, 3);
  out += ",\"ay\":"; jsonNumber(out, ay, mpuValid, 3);
  out += ",\"az\":"; jsonNumber(out, az, mpuValid, 3);
  out += ",\"gx\":"; jsonNumber(out, gx, mpuValid, 2);
  out += ",\"gy\":"; jsonNumber(out, gy, mpuValid, 2);
  out += ",\"gz\":"; jsonNumber(out, gz, mpuValid, 2);
  out += ",\"roll\":"; jsonNumber(out, roll, mpuValid, 2);
  out += ",\"pitch\":"; jsonNumber(out, pitch, mpuValid, 2);
  out += ",\"chip\":"; jsonNumber(out, chipTemp, mpuValid, 2);
  out += ",\"temp\":"; jsonNumber(out, airTemp, dhtOK, 1);
  out += ",\"hum\":"; jsonNumber(out, humidity, dhtOK, 1);
  out += ",\"pressure_pa\":"; jsonNumber(out, pressurePa, bmpValid, 1);
  out += ",\"bmp_temp\":"; jsonNumber(out, bmpTemp, bmpValid, 1);
  out += ",\"uv_mv\":"; if (uvValid) out += uvMV; else out += "null";
  out += ",\"uv_raw\":"; if (uvValid) out += uvRaw; else out += "null";
  out += ",\"magnet\":"; out += (reedStable == REED_ACTIVE) ? "true" : "false";
  out += ",\"reed_level\":"; out += reedStable ? "1" : "0";
  out += ",\"page\":"; out += (unsigned int)(page + 1);
  out += ",\"uptime\":"; out += millis() / 1000UL;
  out += ",\"clients\":"; out += (unsigned int)WiFi.softAPgetStationNum();
  out += "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", out);
}

void startLocalWebsite() {
  WiFi.mode(WIFI_AP);
  IPAddress ip(192, 168, 4, 1), subnet(255, 255, 255, 0);
  bool configured = WiFi.softAPConfig(ip, ip, subnet);
  apReady = WiFi.softAP(AP_SSID, AP_PASSWORD);
  if (!apReady) { Serial.println("Wi-Fi AP failed; TFT and sensors continue."); return; }
  if (!configured) Serial.println("AP static IP configuration failed; check actual IP below.");
  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", DASHBOARD);
  });
  server.on("/api", HTTP_GET, sendTelemetry);
  server.on("/favicon.ico", HTTP_GET, []() { server.send(204, "text/plain", ""); });
  server.onNotFound([]() { server.send(404, "text/plain", "Open http://192.168.4.1/"); });
  server.begin();
  Serial.print("Wi-Fi: "); Serial.println(AP_SSID);
  Serial.print("Website: http://"); Serial.println(WiFi.softAPIP());
}

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(REED_PIN, INPUT_PULLUP);
  reedRaw = reedStable = digitalRead(REED_PIN);
  reedChanged = millis();
  tft.init();
  tft.setBrightness(255);
  tft.setRotation(0);
  Wire.begin(MPU_SDA, MPU_SCL);
  Wire.setClock(100000);
  dht.begin();
  pinMode(UV_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(UV_PIN, ADC_11db);
  mpuReady = initMPU();
  if (mpuReady) {
    mpuValid = readMPU(ax, ay, az, gx, gy, gz, chipTemp);
    mpuReady = mpuValid;
  }
  bmpReady = initBMP085();
  if (bmpReady) {
    bmpValid = readBMP085(bmpTemp, pressurePa);
    bmpReady = bmpValid;
  }
  readUV();
  renderPage();
  lastDht = millis();
  lastMPU = lastUV = lastBMP = lastDht;
  startLocalWebsite();
}

void loop() {
  if (apReady) server.handleClient();
  checkButton();
  checkReed();
  unsigned long now = millis();
  if (now - lastMPU >= 150) {
    lastMPU = now;
    if (!mpuReady && now - lastRetry >= 1000) {
      lastRetry = now;
      mpuReady = initMPU();
    }
    mpuValid = mpuReady && readMPU(ax, ay, az, gx, gy, gz, chipTemp);
    mpuReady = mpuValid;
    if (page == 0) showMPU(mpuValid, ax, ay, az, gx, gy, gz, chipTemp);
    if (mpuValid) {
      Serial.printf("MPU A: %.3f %.3f %.3f g | G: %.2f %.2f %.2f deg/s\n", ax, ay, az, gx, gy, gz);
    }
  }
  if (now - lastDht >= 2500) {
    lastDht = now;
    humidity = dht.readHumidity();
    airTemp = dht.readTemperature();
    dhtSampled = true;
    if (page == 0) showDHT();
    if (isnan(airTemp) || isnan(humidity)) Serial.println("DHT22 read error");
    else Serial.printf("DHT22: %.1f C | %.1f %% RH\n", airTemp, humidity);
  }
  if (now - lastBMP >= 1500) {
    lastBMP = now;
    if (!bmpReady && now - lastBmpRetry >= 2000) {
      lastBmpRetry = now;
      bmpReady = initBMP085();
    }
    bmpValid = bmpReady && readBMP085(bmpTemp, pressurePa);
    bmpReady = bmpValid;
    if (page == 0) showDHT();
    if (bmpValid) {
      Serial.printf("BMP085: %.1f Pa | T: %.1f C\n", pressurePa, bmpTemp);
    } else {
      Serial.println("BMP085 read error");
    }
  }
  if (now - lastUV >= 500) {
    lastUV = now;
    readUV();
    if (page == 1) showUV();
  }
  checkButton();
  checkReed();
  if (apReady) server.handleClient();
  delay(5);
}