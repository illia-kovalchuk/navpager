#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <U8g2_for_Adafruit_GFX.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>

// ===== Піни LILYGO TTGO T-Display V1.1 (1.14" ST7789V 135x240) =====
#define TFT_MOSI   19
#define TFT_SCLK   18
#define TFT_CS     5
#define TFT_DC     16
#define TFT_RST    23
#define TFT_BL     4

#define BTN_NEXT   35   // Input-only, на платі є зовнішня підтяжка
#define BTN_ACT    0    // Кнопка BOOT (внутрішній INPUT_PULLUP)

#define ADC_EN     14   // Вмикає дільник напруги АКБ
#define ADC_PIN    34

// 1 або 3 — обери залежно від того, з якого боку зручніше USB-C і кнопки
#define DISPLAY_ROTATION 1

// ===== Nordic UART Service (працює з nRF Connect і Android) =====
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// ===== Палітра RGB565 =====
#define C_BG      0x0000
#define C_WHITE   0xFFFF
#define C_GRAY    0x6B4D
#define C_DARK    0x2104
#define C_BLUE    0x1C9F
#define C_GREEN   0x07E0
#define C_AMBER   0xFD20
#define C_RED     0xF800

Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
U8G2_FOR_ADAFRUIT_GFX u8g2;

enum ScreenMode : uint8_t {
  MODE_BIKE = 0,
  MODE_TRANSIT = 1,
  MODE_COMPASS = 2,
  MODE_STATUS = 3
};

struct NavState {
  ScreenMode mode = MODE_BIKE;
  String icon = "S";          // S, L, R, SL, SR, U, O, F
  int32_t distMeters = 0;     // дистанція (вело / компас)
  String title = "Очікування BLE...";
  String kind = "АВТ";        // АВТ, МРТ, МТР, ТРМ
  String route = "--";
  String stopName = "Немає рейсу";
  int16_t etaMin = -1;
  int16_t stopsLeft = -1;
  int16_t heading = 0;        // 0..359 град
  bool alert = false;
  uint32_t lastPacketMs = 0;
};

NavState state;
ScreenMode viewMode = MODE_BIKE;
bool dirty = true;

// ===== BLE буфер (без виділення пам'яті у spinlock) =====
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
static char rxBuf[256];
static volatile bool rxReady = false;
static volatile bool bleConnected = false;
static volatile bool restartAdv = false;
BLECharacteristic* txChar = nullptr;

// ===== Підсвітка, кнопки та демо =====
static const uint8_t BRIGHT_LEVELS[] = {255, 160, 80};
uint8_t brightIdx = 0;

bool demoMode = true;   // Стартує в демо, вимикається першим BLE-пакетом або довгим GPIO0
uint8_t demoStep = 0;
uint32_t lastDemoMs = 0;

uint32_t lastFlashMs = 0;
bool flashState = false;
uint32_t lastStatusTick = 0;

String serialBuf = "";

// ===== Утиліти =====
void setBacklight(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(TFT_BL, duty);
#else
  ledcWrite(0, duty);
#endif
}

float readBatteryVoltage() {
  digitalWrite(ADC_EN, HIGH);
  delay(5);
  uint32_t mv = analogReadMilliVolts(ADC_PIN);
  digitalWrite(ADC_EN, LOW);
  return (mv * 2.0f) / 1000.0f;
}

int batteryPercent(float v) {
  if (v <= 3.30f) return 0;
  if (v >= 4.20f) return 100;
  return (int)((v - 3.30f) / (4.20f - 3.30f) * 100.0f);
}

// Обрізання UTF-8 по ширині в пікселях без розриву кирилиці
String fitUTF8(const String& text, int maxPx) {
  if (u8g2.getUTF8Width(text.c_str()) <= maxPx) return text;
  String out = text;
  while (out.length() > 0 && u8g2.getUTF8Width((out + "..").c_str()) > maxPx) {
    do {
      out.remove(out.length() - 1);
    } while (out.length() > 0 && ((uint8_t)out[out.length() - 1] & 0xC0) == 0x80);
  }
  return out + "..";
}

void drawThickLine(int x0, int y0, int x1, int y1, int radius, uint16_t color) {
  int steps = max(abs(x1 - x0), abs(y1 - y0));
  if (steps == 0) {
    tft.fillCircle(x0, y0, radius, color);
    return;
  }
  for (int i = 0; i <= steps; i += 2) {
    int x = x0 + (x1 - x0) * i / steps;
    int y = y0 + (y1 - y0) * i / steps;
    tft.fillCircle(x, y, radius, color);
  }
}

void drawArrow(int cx, int cy, const String& code, uint16_t color) {
  if (code == "L") {
    tft.fillRect(cx + 8, cy - 8, 14, 42, color);
    tft.fillRect(cx - 12, cy - 16, 34, 14, color);
    tft.fillTriangle(cx - 32, cy - 9, cx - 8, cy - 28, cx - 8, cy + 10, color);
  } else if (code == "R") {
    tft.fillRect(cx - 22, cy - 8, 14, 42, color);
    tft.fillRect(cx - 22, cy - 16, 34, 14, color);
    tft.fillTriangle(cx + 32, cy - 9, cx + 8, cy - 28, cx + 8, cy + 10, color);
  } else if (code == "SL") {
    drawThickLine(cx + 12, cy + 28, cx - 8, cy - 8, 6, color);
    tft.fillTriangle(cx - 20, cy - 28, cx - 22, cy + 2, cx + 6, cy - 10, color);
  } else if (code == "SR") {
    drawThickLine(cx - 12, cy + 28, cx + 8, cy - 8, 6, color);
    tft.fillTriangle(cx + 20, cy - 28, cx + 22, cy + 2, cx - 6, cy - 10, color);
  } else if (code == "U") {
    tft.fillRect(cx + 8, cy - 10, 12, 42, color);
    tft.fillRect(cx - 20, cy - 20, 40, 12, color);
    tft.fillRect(cx - 20, cy - 10, 12, 22, color);
    tft.fillTriangle(cx - 14, cy + 30, cx - 30, cy + 6, cx + 2, cy + 6, color);
  } else if (code == "O") {
    tft.fillCircle(cx, cy + 6, 22, color);
    tft.fillCircle(cx, cy + 6, 12, C_BG);
    tft.fillRect(cx - 6, cy - 22, 12, 16, color);
    tft.fillTriangle(cx, cy - 34, cx - 15, cy - 14, cx + 15, cy - 14, color);
  } else if (code == "F") {
    tft.fillRect(cx - 20, cy - 28, 5, 62, color);
    for (int r = 0; r < 2; r++) {
      for (int c = 0; c < 3; c++) {
        uint16_t sq = ((r + c) % 2 == 0) ? color : C_DARK;
        tft.fillRect(cx - 15 + c * 12, cy - 28 + r * 12, 12, 12, sq);
      }
    }
  } else {
    // Прямо ("S") за замовчуванням
    tft.fillRect(cx - 7, cy - 8, 14, 42, color);
    tft.fillTriangle(cx, cy - 34, cx - 22, cy - 8, cx + 22, cy - 8, color);
  }
}

void drawTopBar(uint16_t accent) {
  tft.fillRect(0, 0, 240, 21, C_DARK);

  const char* label = "ВЕЛО";
  if (viewMode == MODE_TRANSIT) label = "ТРАНСП";
  else if (viewMode == MODE_COMPASS) label = "КОМПАС";
  else if (viewMode == MODE_STATUS) label = "СТАТУС";

  tft.fillRoundRect(4, 3, 58, 15, 4, accent);
  u8g2.setForegroundColor(C_BG);
  int tw = u8g2.getUTF8Width(label);
  u8g2.setCursor(4 + (58 - tw) / 2, 16);
  u8g2.print(label);

  // Індикатор демо
  if (demoMode) {
    u8g2.setForegroundColor(C_AMBER);
    u8g2.setCursor(68, 16);
    u8g2.print("ДЕМО");
  }

  // Статус BLE + заряд батареї
  uint16_t bleCol = bleConnected ? C_BLUE : C_GRAY;
  tft.fillCircle(178, 10, 4, bleCol);

  float v = readBatteryVoltage();
  String bat = (v > 4.35f) ? "USB" : (String(batteryPercent(v)) + "%");
  u8g2.setForegroundColor(C_WHITE);
  int bw = u8g2.getUTF8Width(bat.c_str());
  u8g2.setCursor(235 - bw, 16);
  u8g2.print(bat);
}

bool isUrgent() {
  if (viewMode == MODE_BIKE && state.distMeters > 0 && state.distMeters <= 50) return true;
  if (viewMode == MODE_TRANSIT && (state.alert || (state.stopsLeft >= 0 && state.stopsLeft <= 1))) return true;
  return false;
}

void renderBike() {
  uint16_t col = isUrgent() ? C_AMBER : C_GREEN;
  drawArrow(50, 64, state.icon, col);

  tft.drawFastVLine(96, 26, 76, C_DARK);

  // Дистанція великим шрифтом
  String numStr;
  String unitStr;
  if (state.distMeters >= 1000) {
    float km = state.distMeters / 1000.0f;
    numStr = String(km, (km < 10.0f) ? 1 : 0);
    unitStr = "км";
  } else {
    numStr = String(state.distMeters);
    unitStr = "м";
  }

  tft.setTextColor(C_WHITE, C_BG);
  tft.setTextSize(numStr.length() > 3 ? 3 : 4);
  tft.setCursor(108, 42);
  tft.print(numStr);

  u8g2.setForegroundColor(C_GRAY);
  u8g2.setCursor(108, 96);
  u8g2.print("через ");
  u8g2.setForegroundColor(col);
  u8g2.print(unitStr);

  tft.drawFastHLine(6, 107, 228, C_DARK);
  u8g2.setForegroundColor(C_WHITE);
  u8g2.setCursor(8, 127);
  u8g2.print(fitUTF8(state.title, 224));
}

void renderTransit() {
  bool urgent = isUrgent();
  uint16_t badgeCol = urgent ? C_RED : C_BLUE;

  // Бейдж маршруту
  String routeText = state.kind + " " + state.route;
  routeText = fitUTF8(routeText, 108);
  tft.fillRoundRect(8, 28, 118, 28, 6, badgeCol);
  u8g2.setForegroundColor(C_WHITE);
  int rw = u8g2.getUTF8Width(routeText.c_str());
  u8g2.setCursor(8 + (118 - rw) / 2, 48);
  u8g2.print(routeText);

  // Час прибуття / термінове попередження
  String etaStr;
  if (state.alert || (state.stopsLeft == 0)) etaStr = "ВИХІД!";
  else if (state.etaMin == 0) etaStr = "ЗАРАЗ";
  else if (state.etaMin > 0) etaStr = String(state.etaMin) + " хв";
  else etaStr = "--";

  u8g2.setForegroundColor(urgent ? C_AMBER : C_WHITE);
  int ew = u8g2.getUTF8Width(etaStr.c_str());
  u8g2.setCursor(232 - ew, 48);
  u8g2.print(etaStr);

  // Назва зупинки
  u8g2.setForegroundColor(C_GRAY);
  u8g2.setCursor(8, 70);
  u8g2.print("Зупинка:");
  u8g2.setForegroundColor(C_WHITE);
  u8g2.setCursor(8, 90);
  u8g2.print(fitUTF8(state.stopName, 224));

  tft.drawFastHLine(6, 101, 228, C_DARK);

  // Крапки залишку зупинок
  if (state.stopsLeft >= 0) {
    int dots = constrain(state.stopsLeft, 0, 8);
    for (int i = 0; i < 8; i++) {
      int dx = 16 + i * 16;
      if (i < dots) {
        tft.fillCircle(dx, 119, 5, (i == dots - 1 && urgent) ? C_RED : C_BLUE);
      } else {
        tft.drawCircle(dx, 119, 5, C_DARK);
      }
    }
    String st = String(state.stopsLeft) + " зуп.";
    u8g2.setForegroundColor(urgent ? C_AMBER : C_WHITE);
    int sw = u8g2.getUTF8Width(st.c_str());
    u8g2.setCursor(232 - sw, 124);
    u8g2.print(st);
  } else {
    u8g2.setForegroundColor(C_GRAY);
    u8g2.setCursor(8, 124);
    u8g2.print("Очікування даних...");
  }
}

void renderCompass() {
  int cx = 62, cy = 78, r = 42;
  tft.drawCircle(cx, cy, r, C_DARK);
  tft.drawCircle(cx, cy, r - 1, C_GRAY);

  float rad = (state.heading - 90.0f) * DEG_TO_RAD;
  float tipX = cx + cosf(rad) * 33;
  float tipY = cy + sinf(rad) * 33;
  float leftX = cx + cosf(rad + 2.45f) * 20;
  float leftY = cy + sinf(rad + 2.45f) * 20;
  float rightX = cx + cosf(rad - 2.45f) * 20;
  float rightY = cy + sinf(rad - 2.45f) * 20;

  tft.fillTriangle((int)tipX, (int)tipY, (int)leftX, (int)leftY, (int)rightX, (int)rightY, C_GREEN);
  tft.fillCircle(cx, cy, 4, C_BG);

  tft.setTextColor(C_WHITE, C_BG);
  tft.setTextSize(3);
  tft.setCursor(118, 42);
  if (state.distMeters >= 1000) {
    tft.print(String(state.distMeters / 1000.0f, 1));
    u8g2.setForegroundColor(C_GREEN);
    u8g2.setCursor(118, 86);
    u8g2.print("км");
  } else {
    tft.print(String(state.distMeters));
    u8g2.setForegroundColor(C_GREEN);
    u8g2.setCursor(118, 86);
    u8g2.print("м");
  }

  u8g2.setForegroundColor(C_GRAY);
  u8g2.setCursor(154, 86);
  u8g2.print(String(state.heading) + " deg");

  u8g2.setForegroundColor(C_WHITE);
  u8g2.setCursor(118, 118);
  u8g2.print(fitUTF8(state.title, 116));
}

void renderStatus() {
  float v = readBatteryVoltage();
  u8g2.setForegroundColor(C_WHITE);

  u8g2.setCursor(8, 44);
  u8g2.print("BLE: ");
  u8g2.setForegroundColor(bleConnected ? C_GREEN : C_AMBER);
  u8g2.print(bleConnected ? "Підключено" : "NavPager (пошук)");

  u8g2.setForegroundColor(C_WHITE);
  u8g2.setCursor(8, 66);
  u8g2.print("АКБ: " + String(v, 2) + " В");
  if (v <= 4.35f) u8g2.print(" (" + String(batteryPercent(v)) + "%)");
  else u8g2.print(" (USB)");

  u8g2.setCursor(8, 88);
  if (state.lastPacketMs == 0) {
    u8g2.print("Пакет: ще не було");
  } else {
    uint32_t sec = (millis() - state.lastPacketMs) / 1000;
    u8g2.print("Пакет: " + String(sec) + " с тому");
  }

  tft.drawFastHLine(6, 102, 228, C_DARK);
  u8g2.setForegroundColor(C_GRAY);
  u8g2.setCursor(8, 124);
  u8g2.print("G35:екран | G0:яскр/демо");
}

void renderScreen() {
  tft.fillScreen(C_BG);

  uint16_t accent = C_GREEN;
  if (viewMode == MODE_TRANSIT) accent = isUrgent() ? C_RED : C_BLUE;
  else if (viewMode == MODE_STATUS) accent = C_WHITE;

  drawTopBar(accent);

  switch (viewMode) {
    case MODE_BIKE:    renderBike(); break;
    case MODE_TRANSIT: renderTransit(); break;
    case MODE_COMPASS: renderCompass(); break;
    case MODE_STATUS:  renderStatus(); break;
  }

  if (isUrgent() && flashState) {
    uint16_t fc = (viewMode == MODE_TRANSIT) ? C_RED : C_AMBER;
    tft.drawRect(0, 0, 240, 135, fc);
    tft.drawRect(1, 1, 238, 133, fc);
    tft.drawRect(2, 2, 236, 131, fc);
  }
}

// ===== Парсер: M=B|I=R|D=120|T=вул. Леся Курбаса =====
void applyField(const String& key, const String& val) {
  if (key == "M") {
    if (val == "B") state.mode = MODE_BIKE;
    else if (val == "T") state.mode = MODE_TRANSIT;
    else if (val == "C") state.mode = MODE_COMPASS;
    else if (val == "I") {
      state.mode = MODE_STATUS;
      state.title = "Очікування...";
    }
    viewMode = state.mode;
  } else if (key == "I") {
    state.icon = val;
  } else if (key == "D") {
    state.distMeters = val.toInt();
  } else if (key == "T") {
    state.title = val;
  } else if (key == "K") {
    state.kind = val;
  } else if (key == "R") {
    state.route = val;
  } else if (key == "N") {
    state.stopName = val;
  } else if (key == "E") {
    state.etaMin = val.toInt();
  } else if (key == "S") {
    state.stopsLeft = val.toInt();
  } else if (key == "H") {
    state.heading = (val.toInt() % 360 + 360) % 360;
  } else if (key == "A") {
    state.alert = (val == "1");
  }
}

void handlePacket(String raw, bool fromDemo = false) {
  raw.trim();
  if (raw.length() == 0) return;

  if (!fromDemo) {
    demoMode = false;
    state.lastPacketMs = millis();
  }
  state.alert = false;

  int start = 0;
  while (start < (int)raw.length()) {
    int sep = raw.indexOf('|', start);
    String part = (sep == -1) ? raw.substring(start) : raw.substring(start, sep);
    int eq = part.indexOf('=');
    if (eq > 0) {
      applyField(part.substring(0, eq), part.substring(eq + 1));
    }
    if (sep == -1) break;
    start = sep + 1;
  }
  dirty = true;
}

void stepDemo() {
  switch (demoStep % 4) {
    case 0:
      handlePacket("M=B|I=R|D=120|T=вул. Ярослава Мудрого", true);
      break;
    case 1:
      handlePacket("M=B|I=L|D=35|T=пр. Князя Володимира", true);
      break;
    case 2:
      handlePacket("M=T|K=АВТ|R=12|N=Залізничний вокзал|E=4|S=2", true);
      break;
    case 3:
      handlePacket("M=C|H=48|D=380|T=Зупинка Дім", true);
      break;
  }
  demoStep++;
}

// ===== BLE Callbacks =====
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    bleConnected = true;
    dirty = true;
  }
  void onDisconnect(BLEServer*) override {
    bleConnected = false;
    restartAdv = true;
    dirty = true;
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    String val = pChar->getValue();
    const char* ptr = val.c_str();
    size_t len = val.length();
#else
    std::string val = pChar->getValue();
    const char* ptr = val.data();
    size_t len = val.size();
#endif
    if (len == 0) return;

    portENTER_CRITICAL(&rxMux);
    size_t n = (len < sizeof(rxBuf) - 1) ? len : (sizeof(rxBuf) - 1);
    memcpy(rxBuf, ptr, n);
    rxBuf[n] = '\0';
    rxReady = true;
    portEXIT_CRITICAL(&rxMux);
  }
};

void setupBLE() {
  BLEDevice::init("NavPager");
  BLEDevice::setMTU(185);

  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* service = server->createService(SERVICE_UUID);
  txChar = service->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  BLECharacteristic* rxChar = service->createCharacteristic(
    RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  rxChar->setCallbacks(new RxCallbacks());

  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

// ===== Обробка кнопок =====
void pollButtons() {
  static bool lastNext = HIGH;
  static uint32_t nextMs = 0;

  bool curNext = digitalRead(BTN_NEXT);
  if (curNext != lastNext && millis() - nextMs > 40) {
    nextMs = millis();
    lastNext = curNext;
    if (curNext == LOW) {
      viewMode = (ScreenMode)((viewMode + 1) % 4);
      dirty = true;
    }
  }

  static bool lastAct = HIGH;
  static uint32_t actDownMs = 0;
  static bool longFired = false;

  bool curAct = digitalRead(BTN_ACT);
  if (curAct == LOW && lastAct == HIGH) {
    actDownMs = millis();
    longFired = false;
  } else if (curAct == LOW && !longFired && (millis() - actDownMs > 700)) {
    longFired = true;
    demoMode = !demoMode;
    lastDemoMs = 0;
    dirty = true;
  } else if (curAct == HIGH && lastAct == LOW) {
    if (!longFired && (millis() - actDownMs > 40)) {
      brightIdx = (brightIdx + 1) % 3;
      setBacklight(BRIGHT_LEVELS[brightIdx]);
    }
  }
  lastAct = curAct;
}

void setup() {
  Serial.begin(115200);

  pinMode(BTN_NEXT, INPUT);
  pinMode(BTN_ACT, INPUT_PULLUP);
  pinMode(ADC_EN, OUTPUT);
  digitalWrite(ADC_EN, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(TFT_BL, 5000, 8);
#else
  ledcSetup(0, 5000, 8);
  ledcAttachPin(TFT_BL, 0);
#endif
  setBacklight(BRIGHT_LEVELS[brightIdx]);

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(135, 240);
  tft.setSPISpeed(40000000);
  tft.setRotation(DISPLAY_ROTATION);

  u8g2.begin(tft);
  u8g2.setFontMode(1);
  u8g2.setFontDirection(0);
  u8g2.setFont(u8g2_font_unifont_t_cyrillic);

  setupBLE();
  stepDemo();
  lastDemoMs = millis();
}

void loop() {
  if (restartAdv) {
    restartAdv = false;
    delay(150);
    BLEDevice::startAdvertising();
  }

  if (rxReady) {
    char local[256];
    portENTER_CRITICAL(&rxMux);
    strncpy(local, rxBuf, sizeof(local) - 1);
    local[sizeof(local) - 1] = '\0';
    rxReady = false;
    portEXIT_CRITICAL(&rxMux);
    handlePacket(String(local));
  }

  // Підтримка команд із USB Serial для швидких тестів
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      handlePacket(serialBuf);
      serialBuf = "";
    } else if (c != '\r' && serialBuf.length() < 250) {
      serialBuf += c;
    }
  }

  pollButtons();

  if (demoMode && (millis() - lastDemoMs > 3500)) {
    lastDemoMs = millis();
    stepDemo();
  }

  if (isUrgent() && (millis() - lastFlashMs > 450)) {
    lastFlashMs = millis();
    flashState = !flashState;
    dirty = true;
  }

  if (viewMode == MODE_STATUS && (millis() - lastStatusTick > 1000)) {
    lastStatusTick = millis();
    dirty = true;
  }

  if (dirty) {
    dirty = false;
    renderScreen();
  }
}
