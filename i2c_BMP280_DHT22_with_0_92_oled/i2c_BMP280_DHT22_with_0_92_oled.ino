#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>
#include <math.h>

/* ================= DISPLAY ================= */
#define OLED_W 128
#define OLED_H 64
#define OLED_ADDR 0x3C
Adafruit_SSD1306 display(OLED_W, OLED_H, &Wire, -1);

/* ================= SENSORS ================= */
#define DHT_PIN 13
#define DHT_TYPE DHT22
DHT dht(DHT_PIN, DHT_TYPE);

Adafruit_BMP280 bmp;

/* ================= CONSTANTS ================= */
constexpr float SEA_LEVEL_HPA = 1013.25f;

/* Timing (sensor-correct) */
constexpr uint32_t BMP_MS = 1000;
constexpr uint32_t DHT_MS = 2000;
constexpr uint32_t UI_MS  = 500;

/* ================= DATA ================= */
/* Raw */
float bmpTemp, bmpPress, bmpAlt;
float dhtTemp, dhtHum;

/* Filtered */
float bmpTempF = 0, bmpPressF = 0;
float dhtTempF = 0, dhtHumF  = 0;

/* Derived */
float dewPt = 0;
float heatIdx = 0;

/* Pressure trend */
float pressRate = 0;
float lastPress = 0;

/* ================= UTILS ================= */
float dewPoint(float T, float RH) {
  const float a = 17.27;
  const float b = 237.7;
  float alpha = ((a * T) / (b + T)) + log(RH / 100.0);
  return (b * alpha) / (a - alpha);
}

float heatIndex(float T, float RH) {
  return -8.784695 +
         1.61139411 * T +
         2.338549   * RH -
         0.14611605 * T * RH -
         0.012308094 * T * T -
         0.016424828 * RH * RH +
         0.002211732 * T * T * RH +
         0.00072546  * T * RH * RH -
         0.000003582 * T * T * RH * RH;
}

const char* pressureTrend() {
  if (pressRate > 0.03f)  return "Rising";
  if (pressRate < -0.03f) return "Falling";
  return "Stable";
}

/* ================= SETUP ================= */
void setup() {
  Wire.begin();
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  display.setTextColor(SSD1306_WHITE);
  display.clearDisplay();

  bmp.begin(0x76);
  dht.begin();

  /* Initialize filters to real values */
  bmpTempF  = bmp.readTemperature();
  bmpPressF = bmp.readPressure() * 0.01f;
  lastPress = bmpPressF;

  display.display();
}

/* ================= SENSOR TASKS ================= */
void readBMP() {
  bmpTemp  = bmp.readTemperature();
  bmpPress = bmp.readPressure() * 0.01f;
  bmpAlt   = bmp.readAltitude(SEA_LEVEL_HPA);

  bmpTempF  += (bmpTemp  - bmpTempF)  * 0.1f;
  bmpPressF += (bmpPress - bmpPressF) * 0.05f;

  pressRate = bmpPressF - lastPress;
  lastPress = bmpPressF;
}

void readDHT() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (!isnan(t) && !isnan(h)) {
    dhtTempF += (t - dhtTempF) * 0.2f;
    dhtHumF  += (h - dhtHumF) * 0.1f;

    dewPt   = dewPoint(dhtTempF, dhtHumF);
    heatIdx = heatIndex(dhtTempF, dhtHumF);
  }
}

/* ================= UI ================= */
void drawUI() {
  display.clearDisplay();

  display.setCursor(0, 0);
  display.printf("BMP %.1fC", bmpTempF);

  display.setCursor(70, 0);
  display.printf("DHT %.1fC", dhtTempF);

  display.setCursor(0, 14);
  display.printf("P %.1fhPa", bmpPressF);

  display.setCursor(70, 14);
  display.printf("Alt %.1fm", bmpAlt);

  display.setCursor(0, 28);
  display.printf("Hum %.1f%%", dhtHumF);

  display.setCursor(70, 28);
  display.printf("DP %.1fC", dewPt);

  display.setCursor(0, 42);
  display.printf("HI %.1fC", heatIdx);

  display.setCursor(70, 42);
  display.print(pressureTrend());

  display.display();
}

/* ================= LOOP ================= */
void loop() {
  static uint32_t tBMP = 0, tDHT = 0, tUI = 0;
  uint32_t now = millis();

  if (now - tBMP >= BMP_MS) {
    tBMP = now;
    readBMP();
  }

  if (now - tDHT >= DHT_MS) {
    tDHT = now;
    readDHT();
  }

  if (now - tUI >= UI_MS) {
    tUI = now;
    drawUI();
  }
}
