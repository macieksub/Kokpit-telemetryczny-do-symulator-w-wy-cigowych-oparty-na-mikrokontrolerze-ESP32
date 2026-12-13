#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_NeoPixel.h>

// ================== DEFINICJE PINÓW ESP32 ==================
// Zasilanie dwoma przewodami USB z PC:
// - USB 1 (gniazdo ESP32): transmisja UART + zasilanie ESP32, TFT (3V3) i OLED (3V3)
// - USB 2 (osobny port PC): +5V i GND bezpośrednio dla matrycy 8x8 i taśm SK6812
//   (wspólna masa GND z ESP32; NIE łączyć +5V z USB 2 z pinem VIN ESP32)
#define TFT_CS           5    // VSPI CS (SCK = GPIO 18, MOSI = GPIO 23)
#define TFT_DC          16    // Data / Command (RX2)
#define TFT_RST          4    // Reset ekranu TFT
#define OLED_SDA        21    // I2C SDA
#define OLED_SCL        22    // I2C SCL
#define PIN_SK6812      25    // 2 + 2 (Flagi 0..3) -> 4 (Lewy 4..7) -> 4 (Prawy 8..11)
#define PIN_MATRIX_8X8  26    // Matryca 8x8 WS2812 RGB (64 diody, rezystor 330 Ohm na DIN)

// ================== JASNOŚĆ BEZPIECZNA POD PORT USB PC ==================
#define BRIGHTNESS_MATRIX   8 // Matryca 8x8 WS2812
#define BRIGHTNESS_BARS    10 // Kwadrat 2x2 + oba paski 4 LED SK6812

// ================== KALIBRACJA ORIENTACJI LED ==================
#define MATRIX_SERPENTINE   false // false = sztywna płytka PCB 8x8
#define MATRIX_ROTATION     0     // 0 = pionowo, 1 = 90 st., 2 = 180 st., 3 = 270 st.
#define MATRIX_MIRROR_X     false // true = odbicie lustrzane lewo-prawo
#define REVERSE_LEFT_BAR    false // false = rośnie od dołu do góry
#define REVERSE_RIGHT_BAR   false // false = rośnie od dołu do góry

// ================== INICJALIZACJA OBIEKTÓW ==================
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

// Jawne 100 kHz w konstruktorze (blokuje domyślne 400 kHz biblioteki Adafruit_SSD1306)
Adafruit_SSD1306 oled(128, 32, &Wire, -1, 100000UL, 100000UL);

Adafruit_NeoPixel stripSK(12, PIN_SK6812, NEO_GRBW + NEO_KHZ800);
Adafruit_NeoPixel matrix8x8(64, PIN_MATRIX_8X8, NEO_GRB + NEO_KHZ800);

// ================== STRUKTURA DANYCH TELEMETRYCZNYCH ==================
struct Telemetry {
  int rpmPct = 0;
  int flag = 0;
  int spotL = 0, spotR = 0;
  int thr = 0, brk = 0, ffb = 0;
  int lockFL = 0, lockFR = 0, lockRL = 0, lockRR = 0;
  int absAct = 0, tcAct = 0;
  float gLat = 0.0f, gLon = 0.0f;
  float psiFL = 0.0f, psiFR = 0.0f, psiRL = 0.0f, psiRR = 0.0f;
  int tempFL = 0, tempFR = 0, tempRL = 0, tempRR = 0;
  float fuel = 0.0f, fuelAvg = 0.0f, fuelLaps = 0.0f, bb = 0.0f;
  int tc = 0, abs = 0, pitLimiter = 0;
  bool inputBtn = false; // Przycisk kierownicy Fanatec lub klawisz M z SimHuba
  String delta = "+0.00";
} tele;

// ================== ZMIENNE STANU I TIMERY ==================
uint8_t matrixMode = 0;  // 0: Trakcja/Pedaly, 1: Radar 2D, 2: G-Force (G-G)
uint8_t tftPage = 0;     // 0: Opony PSI/C, 1: Paliwo/Pit, 2: Elektronika
bool redrawStatic = true;

bool oledReady = false;
bool oledForceRedraw = true;
unsigned long oledNotifyUntil = 0;
unsigned long oledReinitAt = 0;
bool wasConnected = false;
String oledTitle = "", oledSub = "";
String lastOledDelta = "";
uint8_t lastOledMode = 255;
bool lastOledInNotify = false;

bool lastBtnState = false;
bool longPressDone = false;
unsigned long btnPressStart = 0;

unsigned long lastPacketTime = 0;
unsigned long packetCount = 0;
unsigned long lastLedRender = 0;
unsigned long lastTftRender = 0;
unsigned long lastOledRender = 0;
unsigned long lastOledCheck = 0;
String serialBuf = "";

// ================== SPRZĘTOWE ODBLOKOWANIE MAGISTRALI I2C ==================
void recoverI2C(int sdaPin, int sclPin) {
  pinMode(sdaPin, INPUT_PULLUP);
  pinMode(sclPin, OUTPUT);
  for (int i = 0; i < 16; i++) {
    digitalWrite(sclPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(sclPin, LOW);
    delayMicroseconds(10);
  }
  pinMode(sdaPin, OUTPUT);
  digitalWrite(sdaPin, LOW);
  delayMicroseconds(10);
  digitalWrite(sclPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(sdaPin, HIGH);
  delayMicroseconds(10);
}

bool initOLED() {
  Wire.end();
  recoverI2C(OLED_SDA, OLED_SCL);
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(30);

  if (oled.begin(SSD1306_SWITCHCAPVCC, 0x3C, false, false)) {
    oledReady = true;
    oledForceRedraw = true;
    return true;
  }
  oledReady = false;
  return false;
}

void checkOLEDHealth() {
  Wire.beginTransmission(0x3C);
  if (Wire.endTransmission() != 0 || !oledReady) {
    initOLED();
  }
}

// ================== FUNKCJE POMOCNICZE ==================
float safeToFloat(String s) {
  s.replace(',', '.');
  return s.toFloat();
}

bool parseBool(String s) {
  s.trim();
  return (s.toInt() > 0) || s.equalsIgnoreCase("true");
}

void triggerOledNotify(String title, String sub) {
  oledTitle = title;
  oledSub = sub;
  oledNotifyUntil = millis() + 1500;
  oledForceRedraw = true;
}

int scaleBar(int pct) {
  pct = constrain(pct, 0, 100);
  if (pct <= 2) return 0;
  return constrain((pct * 8 + 85) / 100, 1, 8);
}

uint16_t XY(uint8_t x, uint8_t y) {
  if (x >= 8 || y >= 8) return 0;
  if (MATRIX_MIRROR_X) x = 7 - x;

  uint8_t t;
  if (MATRIX_ROTATION == 1) {
    t = x; x = 7 - y; y = t;
  } else if (MATRIX_ROTATION == 2) {
    x = 7 - x; y = 7 - y;
  } else if (MATRIX_ROTATION == 3) {
    t = x; x = y; y = 7 - t;
  }

  if (MATRIX_SERPENTINE && (y % 2 == 1)) {
    return (y * 8) + (7 - x);
  }
  return (y * 8) + x;
}

void setMatrixPx(uint8_t x, uint8_t y, uint8_t r, uint8_t g, uint8_t b) {
  if (x < 8 && y < 8) {
    matrix8x8.setPixelColor(XY(x, y), matrix8x8.Color(r, g, b));
  }
}

void setLeftBar(int level, uint8_t r, uint8_t g, uint8_t b, uint8_t w) {
  if (level < 0 || level > 3) return;
  int idx = 4 + (REVERSE_LEFT_BAR ? (3 - level) : level);
  stripSK.setPixelColor(idx, stripSK.Color(r, g, b, w));
}

void setRightBar(int level, uint8_t r, uint8_t g, uint8_t b, uint8_t w) {
  if (level < 0 || level > 3) return;
  int idx = 8 + (REVERSE_RIGHT_BAR ? (3 - level) : level);
  stripSK.setPixelColor(idx, stripSK.Color(r, g, b, w));
}

void drawCorner2x2(uint8_t sx, uint8_t sy, int st) {
  if (st == 0) return;
  uint8_t r = (st == 1) ? 255 : 180;
  uint8_t g = (st == 1) ? 220 : 0;
  uint8_t b = (st == 1) ? 0   : 255;
  setMatrixPx(sx, sy, r, g, b);     setMatrixPx(sx + 1, sy, r, g, b);
  setMatrixPx(sx, sy + 1, r, g, b); setMatrixPx(sx + 1, sy + 1, r, g, b);
}

// ================== 1. AKTUALIZACJA DIOD LED ==================
void updateAllLEDs() {
  stripSK.clear();
  matrix8x8.clear();
  bool blink = (millis() / 100) % 2;

  // --- A. Kwadrat 2x2 (indeksy 0..3): Flagi + Pit Limiter ---
  static int prevFlag = 0;
  static unsigned long greenFlagStart = 0;

  if (tele.flag == 1 && prevFlag != 1) {
    greenFlagStart = millis();
  }
  prevFlag = tele.flag;

  if (tele.pitLimiter) {
    for (int i = 0; i < 4; i++) {
      bool p = ((i % 2) == blink);
      stripSK.setPixelColor(i, p ? stripSK.Color(0, 80, 255, 0) : stripSK.Color(0, 0, 0, 200));
    }
  } else {
    uint32_t fCol = 0;
    switch (tele.flag) {
      case 1:
        if (millis() - greenFlagStart < 3000) {
          fCol = stripSK.Color(0, 255, 0, 0);
        }
        break;
      case 2: fCol = blink ? stripSK.Color(255, 180, 0, 0) : 0; break;
      case 3: fCol = blink ? stripSK.Color(0, 80, 255, 0) : 0; break;
      case 4: fCol = blink ? stripSK.Color(255, 0, 0, 0) : 0; break;
      case 5: fCol = stripSK.Color(0, 0, 0, 220); break;
      case 6: fCol = blink ? stripSK.Color(255, 100, 0, 80) : 0; break;
    }
    for (int i = 0; i < 4; i++) stripSK.setPixelColor(i, fCol);
  }

  // --- B. Paski boczne 4x LED (indeksy 4..7 oraz 8..11): RPM + Shift + ABS/TC ---
  if (tele.rpmPct >= 96) {
    for (int i = 0; i < 4; i++) {
      setLeftBar(i,  blink ? 255 : 0, 0, 0, blink ? 255 : 0);
      setRightBar(i, blink ? 255 : 0, 0, 0, blink ? 255 : 0);
    }
  } else {
    int lit = (tele.rpmPct <= 5) ? 0 : constrain((tele.rpmPct * 4 + 70) / 95, 1, 4);
    for (int i = 0; i < lit; i++) {
      uint8_t r = (i >= 2) ? 255 : 0;
      uint8_t g = (i < 2) ? 255 : ((i == 2) ? 160 : 0);
      setLeftBar(i, r, g, 0, 0);
      setRightBar(i, r, g, 0, 0);
    }
    if (tele.absAct && blink) {
      for (int i = 0; i < 4; i++) setLeftBar(i, 255, 140, 0, 80);
    }
    if (tele.tcAct && blink) {
      for (int i = 0; i < 4; i++) setRightBar(i, 0, 150, 255, 80);
    }
  }

  // --- C. Matryca 8x8 WS2812 (3 tryby pracy) ---
  if (matrixMode == 0) {
    if (blink) {
      drawCorner2x2(0, 0, tele.lockFL);
      drawCorner2x2(6, 0, tele.lockFR);
      drawCorner2x2(0, 6, tele.lockRL);
      drawCorner2x2(6, 6, tele.lockRR);
    }

    int brkL = scaleBar(tele.brk);
    for (int i = 0; i < brkL; i++) {
      setMatrixPx(2, 7 - i, 255, 0, 0);
      setMatrixPx(3, 7 - i, 255, 0, 0);
    }

    int thrL = scaleBar(tele.thr);
    for (int i = 0; i < thrL; i++) {
      setMatrixPx(4, 7 - i, 0, 255, 0);
    }

    int ffbL = scaleBar(tele.ffb);
    for (int i = 0; i < ffbL; i++) {
      bool clip = (tele.ffb > 92 && i >= 6);
      setMatrixPx(5, 7 - i, clip ? 255 : 0, clip ? 0 : 120, clip ? 0 : 255);
    }

    if (tele.absAct) {
      setMatrixPx(0, 3, 255, 140, 0);
      setMatrixPx(0, 4, 255, 140, 0);
    }
    if (tele.tcAct) {
      setMatrixPx(7, 3, 0, 180, 255);
      setMatrixPx(7, 4, 0, 180, 255);
    }

  } else if (matrixMode == 1) {
    for (int y = 2; y <= 5; y++) {
      setMatrixPx(3, y, 0, 90, 200);
      setMatrixPx(4, y, 0, 90, 200);
    }
    if (tele.spotL > 0) {
      for (int y = 1; y <= 6; y++) {
        setMatrixPx(0, y, 255, 60, 0);
        setMatrixPx(1, y, 255, 60, 0);
      }
    }
    if (tele.spotR > 0) {
      for (int y = 1; y <= 6; y++) {
        setMatrixPx(6, y, 255, 60, 0);
        setMatrixPx(7, y, 255, 60, 0);
      }
    }

  } else {
    for (int i = 0; i < 8; i++) {
      setMatrixPx(3, i, 35, 35, 35);
      setMatrixPx(4, i, 35, 35, 35);
      setMatrixPx(i, 3, 35, 35, 35);
      setMatrixPx(i, 4, 35, 35, 35);
    }

    int gx = constrain((int)roundf(3.0f + (tele.gLat / 2.0f) * 3.0f), 0, 6);
    int gy = constrain((int)roundf(3.0f - (tele.gLon / 2.0f) * 3.0f), 0, 6);

    float totG = sqrtf(tele.gLat * tele.gLat + tele.gLon * tele.gLon);
    uint8_t r = (totG >= 1.0f) ? 255 : 0;
    uint8_t g = (totG >= 1.5f) ? 0 : ((totG >= 1.0f) ? 160 : 255);

    setMatrixPx(gx, gy, r, g, 0);     setMatrixPx(gx + 1, gy, r, g, 0);
    setMatrixPx(gx, gy + 1, r, g, 0); setMatrixPx(gx + 1, gy + 1, r, g, 0);
  }

  static uint8_t prevMatrixBuf[64 * 3] = {0};
  static unsigned long lastMatrixForce = 0;

  stripSK.show();

  uint8_t* curBuf = matrix8x8.getPixels();
  bool matrixChanged = (memcmp(curBuf, prevMatrixBuf, 64 * 3) != 0);

  if (matrixChanged || (millis() - lastMatrixForce >= 1000)) {
    delayMicroseconds(500);
    memcpy(prevMatrixBuf, curBuf, 64 * 3);
    lastMatrixForce = millis();
    matrix8x8.show();
  }
}

// ================== 2. OBSŁUGA PRZYCISKU Z SIMHUBA (KIEROWNICA / KLAWISZ M) ==================
void handleInput() {
  bool cur = tele.inputBtn;
  unsigned long now = millis();

  if (cur && !lastBtnState) {
    btnPressStart = now;
    longPressDone = false;
  } else if (cur && lastBtnState) {
    if (!longPressDone && (now - btnPressStart >= 600)) {
      longPressDone = true;
      tftPage = (tftPage + 1) % 3;
      redrawStatic = true;
      const char* pNames[] = {"1: OPONY PSI/C", "2: PALIWO / PIT", "3: ELEKTRONIKA"};
      triggerOledNotify("EKRAN TFT:", pNames[tftPage]);
    }
  } else if (!cur && lastBtnState) {
    if (!longPressDone && (now - btnPressStart >= 15)) {
      matrixMode = (matrixMode + 1) % 3;
      const char* mNames[] = {"1: TRAKCJA/PEDALY", "2: RADAR 2D", "3: G-FORCE (G-G)"};
      triggerOledNotify("MATRYCA 8x8:", mNames[matrixMode]);
    }
  }
  lastBtnState = cur;
}

// ================== 3. AKTUALIZACJA EKRANU 1.8" TFT ==================
void updateTFT() {
  if (redrawStatic) {
    tft.fillScreen(ST77XX_BLACK);
    tft.drawFastHLine(0, 16, 160, ST77XX_WHITE);
    tft.drawFastHLine(0, 102, 160, ST77XX_WHITE);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    tft.setCursor(4, 4);

    if (tftPage == 0) {
      tft.print("1/3 OPONY (PSI/C)");
      tft.drawFastVLine(80, 18, 82, 0x4208);
      tft.drawFastHLine(0, 59, 160, 0x4208);
    } else if (tftPage == 1) {
      tft.print("2/3 PALIWO / PIT");
    } else {
      tft.print("3/3 ELEKTRONIKA");
    }
    redrawStatic = false;
  }

  bool connected = (millis() - lastPacketTime < 1500) && (packetCount > 0);
  tft.setTextSize(1);
  tft.setCursor(108, 4);
  tft.setTextColor(connected ? ST77XX_GREEN : ST77XX_YELLOW, ST77XX_BLACK);
  tft.print(connected ? "SH OK!  " : "WAIT USB");

  char buf[28];
  if (tftPage == 0) {
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "%4.1f", tele.psiFL); tft.setCursor(8, 22);  tft.print(buf);
    snprintf(buf, sizeof(buf), "%4.1f", tele.psiFR); tft.setCursor(88, 22); tft.print(buf);
    snprintf(buf, sizeof(buf), "%4.1f", tele.psiRL); tft.setCursor(8, 63);  tft.print(buf);
    snprintf(buf, sizeof(buf), "%4.1f", tele.psiRR); tft.setCursor(88, 63); tft.print(buf);

    tft.setTextSize(1);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "FL:%3dC ", tele.tempFL); tft.setCursor(8, 44);  tft.print(buf);
    snprintf(buf, sizeof(buf), "FR:%3dC ", tele.tempFR); tft.setCursor(88, 44); tft.print(buf);
    snprintf(buf, sizeof(buf), "RL:%3dC ", tele.tempRL); tft.setCursor(8, 85);  tft.print(buf);
    snprintf(buf, sizeof(buf), "RR:%3dC ", tele.tempRR); tft.setCursor(88, 85); tft.print(buf);

  } else if (tftPage == 1) {
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "BAK:%5.1fL ", tele.fuel); tft.setCursor(6, 26); tft.print(buf);
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "OKR:%5.1f  ", tele.fuelLaps); tft.setCursor(6, 52); tft.print(buf);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "Spalanie: %4.2f L/okr  ", tele.fuelAvg); tft.setCursor(6, 80); tft.print(buf);

  } else {
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "BB: %4.1f%%  ", tele.bb); tft.setCursor(6, 28); tft.print(buf);
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    snprintf(buf, sizeof(buf), "TC:%2d ABS:%2d", tele.tc, tele.abs); tft.setCursor(6, 60); tft.print(buf);
  }

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  snprintf(buf, sizeof(buf), "FUEL:%4.1fL (%3.1fL) BB:%4.1f%%", tele.fuel, tele.fuelLaps, tele.bb);
  tft.setCursor(4, 110);
  tft.print(buf);
}

// ================== 4. AKTUALIZACJA EKRANU 0.91" OLED ==================
void updateOLED() {
  if (!oledReady) return;

  bool inNotify = (millis() < oledNotifyUntil);
  bool changed = oledForceRedraw ||
                 (inNotify != lastOledInNotify) ||
                 (!inNotify && (tele.delta != lastOledDelta || matrixMode != lastOledMode));

  if (!changed) return;

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextWrap(false);

  if (inNotify) {
    oled.drawRect(0, 0, 128, 32, SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(6, 4);  oled.print(oledTitle);
    oled.setCursor(6, 18); oled.print(oledSub);
  } else {
    const char* shortModes[] = {"TRK", "RAD", "G-F"};
    oled.setTextSize(1);
    oled.setCursor(0, 3);  oled.print("DELTA");
    oled.setCursor(0, 20); oled.print(shortModes[matrixMode]);

    if (tele.delta.length() <= 5) {
      oled.setTextSize(3);
      oled.setCursor(36, 5);
    } else {
      oled.setTextSize(2);
      oled.setCursor(44, 9);
    }
    oled.print(tele.delta);
  }

  oled.ssd1306_command(SSD1306_CHARGEPUMP);
  oled.ssd1306_command(0x14);
  oled.ssd1306_command(SSD1306_DISPLAYON);
  oled.display();

  lastOledDelta = tele.delta;
  lastOledMode = matrixMode;
  lastOledInNotify = inNotify;
  oledForceRedraw = false;
}

// ================== 5. PARSER PAKIETÓW SIMHUB ==================
void parseLine(String line) {
  if (!line.startsWith("SH;")) return;
  line.remove(0, 3);
  String v[32];
  int idx = 0, start = 0;
  for (int i = 0; i < (int)line.length() && idx < 32; i++) {
    if (line[i] == ';') {
      v[idx++] = line.substring(start, i);
      start = i + 1;
    }
  }
  if (idx < 32) v[idx++] = line.substring(start);
  if (idx < 29) return;

  tele.rpmPct = v[0].toInt();
  if (parseBool(v[5]))      tele.flag = 6;
  else if (parseBool(v[2])) tele.flag = 2;
  else if (parseBool(v[3])) tele.flag = 3;
  else if (parseBool(v[4])) tele.flag = 5;
  else if (parseBool(v[1])) tele.flag = 1;
  else                      tele.flag = 0;

  tele.spotL  = parseBool(v[6]) ? 1 : 0;
  tele.spotR  = parseBool(v[7]) ? 1 : 0;
  tele.thr    = v[8].toInt();
  tele.brk    = v[9].toInt();
  tele.ffb    = v[10].toInt();
  tele.absAct = parseBool(v[11]) ? 1 : 0;
  tele.tcAct  = parseBool(v[12]) ? 1 : 0;

  tele.gLat   = safeToFloat(v[13]);
  tele.gLon   = safeToFloat(v[14]);

  bool frontSlip = (tele.absAct || (tele.brk > 92 && fabs(tele.gLat) > 0.6f));
  tele.lockFL = (frontSlip && tele.gLat >= -0.2f) ? 1 : 0;
  tele.lockFR = (frontSlip && tele.gLat <=  0.2f) ? 1 : 0;
  tele.lockRL = (tele.tcAct && tele.gLat >= -0.2f) ? 2 : 0;
  tele.lockRR = (tele.tcAct && tele.gLat <=  0.2f) ? 2 : 0;

  tele.psiFL    = safeToFloat(v[15]);
  tele.psiFR    = safeToFloat(v[16]);
  tele.psiRL    = safeToFloat(v[17]);
  tele.psiRR    = safeToFloat(v[18]);
  tele.tempFL   = v[19].toInt();
  tele.tempFR   = v[20].toInt();
  tele.tempRL   = v[21].toInt();
  tele.tempRR   = v[22].toInt();
  tele.fuel     = safeToFloat(v[23]);
  tele.fuelAvg  = safeToFloat(v[24]);
  tele.fuelLaps = safeToFloat(v[25]);
  tele.bb       = safeToFloat(v[26]);
  tele.tc       = v[27].toInt();
  tele.abs      = v[28].toInt();

  if (idx > 29) {
    String d = v[29];
    d.replace(',', '.');
    d.trim();
    if (d.length() > 7) d = d.substring(0, 7);
    if (d.length() > 0) tele.delta = d;
  }
  if (idx > 30) tele.pitLimiter = parseBool(v[30]) ? 1 : 0;
  if (idx > 31) tele.inputBtn   = parseBool(v[31]);

  lastPacketTime = millis();
  packetCount++;
}

// ================== SETUP ==================
void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  delay(250);

  stripSK.begin();
  stripSK.setBrightness(BRIGHTNESS_BARS);
  stripSK.clear();
  stripSK.show();

  delay(10);

  matrix8x8.begin();
  matrix8x8.setBrightness(BRIGHTNESS_MATRIX);
  matrix8x8.clear();
  matrix8x8.show();

  if (initOLED()) {
    triggerOledNotify("FANATEC CSL DD", "KOKPIT AKTYWNY");
  }

  tft.initR(INITR_BLACKTAB);
  tft.setSPISpeed(8000000); // 8 MHz ogranicza zakłócenia na liniach I2C i LED
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);
}

// ================== PĘTLA GŁÓWNA ==================
void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      serialBuf.trim();
      parseLine(serialBuf);
      serialBuf = "";
    } else if (c != '\r' && serialBuf.length() < 250) {
      serialBuf += c;
    }
  }

  handleInput();

  unsigned long now = millis();

  // Jednorazowa reinicjalizacja OLED 400 ms po nawiązaniu połączenia z SimHubem
  bool connected = (now - lastPacketTime < 1500) && (packetCount > 0);
  if (connected && !wasConnected) {
    oledReinitAt = now + 400;
  }
  wasConnected = connected;

  if (oledReinitAt != 0 && now >= oledReinitAt) {
    oledReinitAt = 0;
    initOLED();
  }

  if (now - lastLedRender >= 35) {
    lastLedRender = now;
    updateAllLEDs();
  } else if (now - lastTftRender >= 100) {
    lastTftRender = now;
    updateTFT();
  } else if (now - lastOledRender >= 120) {
    lastOledRender = now;
    updateOLED();
  } else if (now - lastOledCheck >= 2000) {
    lastOledCheck = now;
    checkOLEDHealth();
  }
}
