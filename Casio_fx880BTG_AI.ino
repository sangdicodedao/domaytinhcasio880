/*
 * =========================================================================
 *  CASIO fx-880BTG AI EDITION - FIRMWARE V4.2
 *  Phan cung : ESP32-S3-N16R8 CAM + OV2640 + OLED 2.42" SSD1309 (I2C 0x3C)
 *              + MCP23017 (0x20) + ma tran phim 8x6 cua bo mach Casio
 *  Moi truong: Arduino IDE 2.x + goi "esp32 by Espressif Systems" 3.x
 *  Thu vien  : Adafruit SSD1306 (kem Adafruit GFX, Adafruit BusIO), ArduinoJson 7.x
 *  Tools     : Board ESP32S3 Dev Module | Flash Size 16MB | Partition Huge APP
 *              PSRAM OPI PSRAM | USB CDC On Boot: Disabled (nap qua cong UART)
 *
 *  Tinh nang:
 *   - 4 buoc tu kiem thu khi bat nguon: OPI PSRAM, OLED 0x3C, MCP23017 0x20, OV2640
 *   - May tinh: + - * / ( ) ^ sqrt sin cos tan (DEG) log ln pi Ans E, nhan ngam
 *   - Camera AI: EXE/OK chup SVGA, SHIFT+EXE chup XGA, 4 kieu cau lenh (TOOLS/FORMAT)
 *   - Lich su 3 cau tra loi gan nhat (SHIFT+3 hoac HOME > 3)
 *   - Cai dat (SETTINGS): 1 Wi-Fi/API Key/Model, 2 Test Camera, 3 Xoa Wi-Fi, 4 Do phim
 *   - Do toa do 48 vi tri phim: TOOLS (tu man hinh may tinh) hoac SETTINGS > 4
 *   - Giu AC 2 giay o moi man hinh: thoat nhanh ve may tinh (che do do phim: 1,5 giay)
 *   - Nut BOOT tren bo ESP32 (dung khi chua han phim): bam = chup SVGA, giu 3 giay =
 *     mo cong cau hinh Casio-AI-Setup
 *   - TLS xac thuc chung chi Google Trust Services, API Key gui qua header
 *   - Model mac dinh gemini-3.5-flash-lite, tu chuyen du phong khi gap HTTP 404
 * =========================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <Wire.h>
#include <ArduinoJson.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <stdarg.h>
#include <math.h>
#include "esp_camera.h"

// =====================================================================
// 1. CAU HINH PHAN CUNG
// =====================================================================
#define FW_VERSION      "V4.2"
#define I2C_SDA         1
#define I2C_SCL         2
#define I2C_FREQ_HZ     100000UL
#define OLED_ADDR       0x3C
#define OLED_RST_PIN    14      // Chi noi khi OLED la loai 7 chan (co chan RES). Loai 4 chan: bo trong.
#define MCP_ADDR        0x20
#define BOOT_BTN_PIN    0       // Nut BOOT tren bo ESP32-S3

// Camera OV2640 (ESP32-S3-N16R8 CAM)
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y9_GPIO_NUM     16
#define Y8_GPIO_NUM     17
#define Y7_GPIO_NUM     18
#define Y6_GPIO_NUM     12
#define Y5_GPIO_NUM     10
#define Y4_GPIO_NUM     8
#define Y3_GPIO_NUM     9
#define Y2_GPIO_NUM     11
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM   13

// Thanh ghi MCP23017 (IOCON.BANK = 0)
static const uint8_t MCP_IODIRA   = 0x00;
static const uint8_t MCP_IODIRB   = 0x01;
static const uint8_t MCP_IPOLA    = 0x02;
static const uint8_t MCP_IPOLB    = 0x03;
static const uint8_t MCP_GPINTENA = 0x04;
static const uint8_t MCP_GPINTENB = 0x05;
static const uint8_t MCP_IOCON    = 0x0A;
static const uint8_t MCP_GPPUA    = 0x0C;
static const uint8_t MCP_GPPUB    = 0x0D;
static const uint8_t MCP_GPIOB    = 0x13;
static const uint8_t MCP_OLATA    = 0x14;
static const uint8_t MCP_OLATB    = 0x15;

static const uint8_t  KEY_ROWS            = 8;
static const uint8_t  KEY_COLS            = 6;
static const uint8_t  COL_MASK            = 0x3F;   // GPB0..GPB5
static const uint32_t KEY_POLL_MS         = 5;
static const uint32_t KEY_DEBOUNCE_MS     = 25;
static const uint32_t AC_HOLD_KEYTEST_MS  = 1500;
static const uint32_t AC_HOLD_PANIC_MS    = 2000;
static const uint32_t BOOT_LONG_MS        = 3000;
static const uint8_t  MCP_MAX_ERRORS      = 20;

static const char*  AP_SSID          = "Casio-AI-Setup";
static const char*  PREF_NS          = "casio_ai";
static const char*  DEFAULT_MODEL    = "gemini-3.5-flash-lite";
static const char*  FALLBACK_MODELS[] = {"gemini-3.5-flash-lite", "gemini-3.1-flash-lite", "gemini-2.5-flash-lite"};
static const size_t FALLBACK_COUNT   = sizeof(FALLBACK_MODELS) / sizeof(FALLBACK_MODELS[0]);
static const char*  GEMINI_BASE_URL  = "https://generativelanguage.googleapis.com/v1beta/models/";

static const size_t AI_TEXT_MAX       = 6000;
static const int    OLED_COLS         = 21;
static const int    AI_LINES_PER_PAGE = 6;
static const int    AI_MAX_LINES      = 400;
static const int    HISTORY_SIZE      = 3;
static const int    CALC_MAX_LEN      = 60;
static const int    CALC_MAX_TOKENS   = 64;

// Chung chi goc Google Trust Services (GTS Root R1, R3, R4 - het han 22/06/2036)
static const char GOOGLE_ROOT_CA[] = R"PEM(-----BEGIN CERTIFICATE-----
MIIFVzCCAz+gAwIBAgINAgPlk28xsBNJiGuiFzANBgkqhkiG9w0BAQwFADBHMQswCQYDVQQGEwJV
UzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3Qg
UjEwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAwWjBHMQswCQYDVQQGEwJVUzEiMCAGA1UE
ChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjEwggIiMA0G
CSqGSIb3DQEBAQUAA4ICDwAwggIKAoICAQC2EQKLHuOhd5s73L+UPreVp0A8of2C+X0yBoJx9vaM
f/vo27xqLpeXo4xL+Sv2sfnOhB2x+cWX3u+58qPpvBKJXqeqUqv4IyfLpLGcY9vXmX7wCl7raKb0
xlpHDU0QM+NOsROjyBhsS+z8CZDfnWQpJSMHobTSPS5g4M/SCYe7zUjwTcLCeoiKu7rPWRnWr4+w
B7CeMfGCwcDfLqZtbBkOtdh+JhpFAz2weaSUKK0PfyblqAj+lug8aJRT7oM6iCsVlgmy4HqMLnXW
nOunVmSPlk9orj2XwoSPwLxAwAtcvfaHszVsrBhQf4TgTM2S0yDpM7xSma8ytSmzJSq0SPly4cpk
9+aCEI3oncKKiPo4Zor8Y/kB+Xj9e1x3+naH+uzfsQ55lVe0vSbv1gHR6xYKu44LtcXFilWr06zq
kUspzBmkMiVOKvFlRNACzqrOSbTqn3yDsEB750Orp2yjj32JgfpMpf/VjsPOS+C12LOORc92wO1A
K/1TD7Cn1TsNsYqiA94xrcx36m97PtbfkSIS5r762DL8EGMUUXLeXdYWk70paDPvOmbsB4om3xPX
V2V4J95eSRQAogB/mqghtqmxlbCluQ0WEdrHbEg8QOB+DVrNVjzRlwW5y0vtOUucxD/SVRNuJLDW
cfr0wbrM7Rv1/oFB2ACYPTrIrnqYNxgFlQIDAQABo0IwQDAOBgNVHQ8BAf8EBAMCAYYwDwYDVR0T
AQH/BAUwAwEB/zAdBgNVHQ4EFgQU5K8rJnEaK0gnhS9SZizv8IkTcT4wDQYJKoZIhvcNAQEMBQAD
ggIBAJ+qQibbC5u+/x6Wki4+omVKapi6Ist9wTrYggoGxval3sBOh2Z5ofmmWJyq+bXmYOfg6LEe
QkEzCzc9zolwFcq1JKjPa7XSQCGYzyI0zzvFIoTgxQ6KfF2I5DUkzps+GlQebtuyh6f88/qBVRRi
ClmpIgUxPoLW7ttXNLwzldMXG+gnoot7TiYaelpkttGsN/H9oPM47HLwEXWdyzRSjeZ2axfG34ar
J45JK3VmgRAhpuo+9K4l/3wV3s6MJT/KYnAK9y8JZgfIPxz88NtFMN9iiMG1D53Dn0reWVlHxYci
NuaCp+0KueIHoI17eko8cdLiA6EfMgfdG+RCzgwARWGAtQsgWSl4vflVy2PFPEz0tv/bal8xa5me
LMFrUKTX5hgUvYU/Z6tGn6D/Qqc6f1zLXbBwHSs09dR2CQzreExZBfMzQsNhFRAbd03OIozUhfJF
fbdT6u9AWpQKXCBfTkBdYiJ23//OYb2MI3jSNwLgjt7RETeJ9r/tSQdirpLsQBqvFAnZ0E6yove+
7u7Y/9waLd64NnHi/Hm3lCXRSHNboTXns5lndcEZOitHTtNCjv0xyBZm2tIMPNuzjsmhDYAPexZ3
FL//2wmUspO8IFgV6dtxQ/PeEMMA3KgqlbbC1j+Qa3bbbP6MvPJwNQzcmRk13NfIRmPVNnGuV/u3
gm3c
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICCTCCAY6gAwIBAgINAgPluILrIPglJ209ZjAKBggqhkjOPQQDAzBHMQswCQYDVQQGEwJVUzEi
MCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjMw
HhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAwWjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZ
R29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjMwdjAQBgcqhkjO
PQIBBgUrgQQAIgNiAAQfTzOHMymKoYTey8chWEGJ6ladK0uFxh1MJ7x/JlFyb+Kf1qPKzEUURout
736GjOyxfi//qXGdGIRFBEFVbivqJn+7kAHjSxm65FSWRQmx1WyRRK2EE46ajA2ADDL24CejQjBA
MA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1UdDgQWBBTB8Sa6oC2uhYHP0/Eq
Er24Cmf9vDAKBggqhkjOPQQDAwNpADBmAjEA9uEglRR7VKOQFhG/hMjqb2sXnh5GmCCbn9MN2azT
L818+FsuVbu/3ZL3pAzcMeGiAjEA/JdmZuVDFhOD3cffL74UOO0BzrEXGhF16b0DjyZ+hOXJYKaV
11RZt+cRLInUue4X
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICCTCCAY6gAwIBAgINAgPlwGjvYxqccpBQUjAKBggqhkjOPQQDAzBHMQswCQYDVQQGEwJVUzEi
MCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjQw
HhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAwWjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZ
R29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjQwdjAQBgcqhkjO
PQIBBgUrgQQAIgNiAATzdHOnaItgrkO4NcWBMHtLSZ37wWHO5t5GvWvVYRg1rkDdc/eJkTBa6zzu
hXyiQHY7qca4R9gq55KRanPpsXI5nymfopjTX15YhmUPoYRlBtHci8nHc8iMai/lxKvRHYqjQjBA
MA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1UdDgQWBBSATNbrdP9JNqPV2Py1
PsVq8JQdjDAKBggqhkjOPQQDAwNpADBmAjEA6ED/g94D9J+uHXqnLrmvT/aDHQ4thQEd0dlq7A/C
r8deVl5c1RxYIigL9zC2L7F8AjEA8GE8p/SgguMh1YQdc4acLa/KNJvxn7kjNuK8YAOdgLOaVsjh
4rsUecrNIdSUtUlD
-----END CERTIFICATE-----
)PEM";

Adafruit_SSD1306 display(128, 64, &Wire, OLED_RST_PIN);
Preferences prefs;
WebServer server(80);

// =====================================================================
// 2. TRANG THAI HE THONG
// =====================================================================
enum AppMode : uint8_t {
  MODE_CALC,
  MODE_HOME,
  MODE_AI_CAM,
  MODE_AI_RESULT,
  MODE_HISTORY,
  MODE_SETTINGS,
  MODE_KEYTEST,
  MODE_PORTAL
};

enum KeyAct : uint8_t { KEY_PRESS, KEY_AC_SHORT, KEY_AC_LONG };

AppMode currentMode = MODE_CALC;

bool      psramOK           = false;
bool      oledOK            = false;
bool      mcpOK             = false;
bool      camOK             = false;
esp_err_t camInitErr        = ESP_OK;
size_t    bootTestJpegBytes = 0;
uint32_t  testKeyCount      = 0;

String wifiSSID   = "";
String wifiPass   = "";
String geminiKey  = "";
String modelName  = DEFAULT_MODEL;
String apPassword = "";

bool     portalActive = false;
String   ssidOptions  = "";
uint32_t restartAtMs  = 0;
bool     lastWifiUp   = false;

// May tinh
String  calcExpr      = "";
String  calcResult    = "0";
double  lastAns       = 0.0;
bool    justEvaluated = false;
uint8_t calcTokLen[CALC_MAX_TOKENS];
int     calcTokCount  = 0;

// AI
int    promptModeIdx = 0;
bool   useXGA        = false;
String aiResponse    = "";
int    aiScrollLine  = 0;

uint16_t wrapStart[AI_MAX_LINES];
uint8_t  wrapLen[AI_MAX_LINES];
int      wrapCount = 0;

struct HistoryEntry {
  String  text;
  uint8_t prompt;
  bool    xga;
};
HistoryEntry history[HISTORY_SIZE];
int historyCount = 0;
int historyIdx   = 0;

bool shiftArmed = false;

const char* promptLabels[4] = {
  "1:Giai chi tiet",
  "2:Chi dap an",
  "3:Dich Anh-Viet",
  "4:Tom tat CT"
};

const char* promptTexts[4] = {
  "Giai bai tap trong anh tung buoc ngan gon, ro rang bang tieng Viet khong dau, chi dung ky tu ASCII, khong dung Markdown hay LaTeX. Ket luan dap an cuoi cung.",
  "Doc cau hoi trong anh va CHI ghi dap an dung cuoi cung (VD: Cau 1: A, Cau 2: 42). Khong giai thich, tieng Viet khong dau, chi dung ky tu ASCII, khong dung Markdown.",
  "Dich chinh xac van ban trong anh sang tieng Viet khong dau, chi dung ky tu ASCII, ngan gon de hieu, khong dung Markdown.",
  "Tom tat cong thuc va kien thuc cot loi lien quan den bai trong anh bang tieng Viet khong dau, chi dung ky tu ASCII, khong dung Markdown hay LaTeX."
};

// Ban do phim [hang R0..R7][cot C0..C5]. O de "" la vi tri chua gan ten: van hien toa do khi do phim.
const char* keyMap[KEY_ROWS][KEY_COLS] = {
  {"ON",    "HOME",   "SET",    "SHIFT",  "BACK",  "UP"},
  {"TOOLS", "FORMAT", "CAT",    "LEFT",   "OK",    "RIGHT"},
  {"(",     ")",      "SQR",    "POW",    "DOWN",  "FRAC"},
  {"SIN",   "COS",    "TAN",    "LOG",    "LN",    "PI"},
  {"7",     "8",      "9",      "DEL",    "AC",    ""},
  {"4",     "5",      "6",      "*",      "/",     ""},
  {"1",     "2",      "3",      "+",      "-",     ""},
  {"0",     ".",      "EXP",    "ANS",    "EXE",   ""}
};

// =====================================================================
// 3. NHAT KY SERIAL (luon ra cong UART du USB CDC On Boot bat hay tat)
// =====================================================================
void logf(const char* fmt, ...) {
  char buf[320];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial0.print(buf);
#endif
}

// =====================================================================
// 4. GIAO TIEP I2C & MCP23017
// =====================================================================
bool mcpWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mcpRead(uint8_t reg, uint8_t& val) {
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MCP_ADDR, (uint8_t)1) != 1) return false;
  val = (uint8_t)Wire.read();
  return true;
}

// Hang GPA0..GPA7: o trang thai cho tat ca la output LOW -> 1 lan doc GPIOB biet co phim nao duoc bam.
// Cot GPB0..GPB5: input + pull-up 100k. GPB6, GPB7 khong dung: dat output LOW (theo khuyen cao datasheet).
bool initMCP23017() {
  Wire.beginTransmission(MCP_ADDR);
  if (Wire.endTransmission() != 0) return false;
  bool ok = mcpWrite(MCP_IOCON, 0x00) &&
            mcpWrite(MCP_GPINTENA, 0x00) && mcpWrite(MCP_GPINTENB, 0x00) &&
            mcpWrite(MCP_IPOLA, 0x00) && mcpWrite(MCP_IPOLB, 0x00) &&
            mcpWrite(MCP_GPPUA, 0x00) && mcpWrite(MCP_GPPUB, COL_MASK) &&
            mcpWrite(MCP_OLATB, 0x00) && mcpWrite(MCP_IODIRB, COL_MASK) &&
            mcpWrite(MCP_OLATA, 0x00) && mcpWrite(MCP_IODIRA, 0x00);
  uint8_t v = 0;
  return ok && mcpRead(MCP_IODIRB, v) && v == COL_MASK;
}

// Tra ve: -1 khong co phim, -2 loi I2C, >= 0 la chi so r * 6 + c
int scanMatrixOnce() {
  uint8_t cols = 0xFF;
  if (!mcpRead(MCP_GPIOB, cols)) return -2;
  if (((uint8_t)~cols & COL_MASK) == 0) return -1;

  int found = -1;
  for (uint8_t r = 0; r < KEY_ROWS && found == -1; r++) {
    // Chi hang r keo LOW. GPA7 luon de output (khuyen cao datasheet MCP23017), cac hang khac tha noi.
    uint8_t dir  = (uint8_t)(0x7F & ~(1u << r));
    uint8_t olat = (uint8_t)~(1u << r);
    if (!mcpWrite(MCP_IODIRA, dir) || !mcpWrite(MCP_OLATA, olat)) { found = -2; break; }
    delayMicroseconds(40);
    if (!mcpRead(MCP_GPIOB, cols)) { found = -2; break; }
    uint8_t low = (uint8_t)~cols & COL_MASK;
    for (uint8_t c = 0; c < KEY_COLS && low; c++) {
      if (low & (1u << c)) { found = r * KEY_COLS + c; break; }
    }
  }
  mcpWrite(MCP_IODIRA, 0x00);
  mcpWrite(MCP_OLATA, 0x00);
  return found;
}

// =====================================================================
// 5. CAMERA OV2640
// =====================================================================
bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk  = XCLK_GPIO_NUM;  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM; config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn  = PWDN_GPIO_NUM;  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_XGA;     // Cap phat bo dem theo do phan giai lon nhat se dung
  config.jpeg_quality = 12;
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  camInitErr = esp_camera_init(&config);
  if (camInitErr != ESP_OK) return false;
  sensor_t* s = esp_camera_sensor_get();
  if (s) s->set_framesize(s, FRAMESIZE_SVGA);
  return true;
}

camera_fb_t* grabFreshFrame(framesize_t fs) {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return nullptr;
  if (s->status.framesize != fs) {
    s->set_framesize(s, fs);
    delay(150);
  }
  for (int i = 0; i < 2; i++) {             // Bo 2 khung cu dang nam trong bo dem
    camera_fb_t* old = esp_camera_fb_get();
    if (old) esp_camera_fb_return(old);
  }
  return esp_camera_fb_get();
}

bool jpegValid(const camera_fb_t* fb) {
  return fb && fb->len > 3000 &&
         fb->buf[0] == 0xFF && fb->buf[1] == 0xD8 &&
         fb->buf[fb->len - 2] == 0xFF && fb->buf[fb->len - 1] == 0xD9;
}

// =====================================================================
// 6. TU KIEM THU PHAN CUNG (4 BUOC)
// =====================================================================
bool testPSRAM() {
  if (!psramFound()) return false;
  const size_t testBytes = 256 * 1024;
  uint8_t* buf = (uint8_t*)ps_malloc(testBytes);
  if (!buf) return false;
  for (size_t i = 0; i < testBytes; i++) buf[i] = (i & 1) ? 0xAA : 0x55;
  bool pass = true;
  for (size_t i = 0; i < testBytes; i++) {
    if (buf[i] != ((i & 1) ? 0xAA : 0x55)) { pass = false; break; }
  }
  free(buf);
  return pass;
}

void runBootSelfTest() {
  logf("\n=== CASIO fx-880BTG AI %s BOOT & SELF-TEST ===\n", FW_VERSION);

  psramOK = testPSRAM();
  logf("[1/4] OPI PSRAM (8MB): %s (%u KB)\n", psramOK ? "PASS" : "FAIL (Tools > PSRAM = OPI PSRAM)",
       (unsigned)(ESP.getPsramSize() / 1024));

  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ_HZ);
  bool began = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);  // xung RES, giu nguyen Wire
  Wire.beginTransmission(OLED_ADDR);
  oledOK = began && (Wire.endTransmission() == 0);
  if (oledOK) {
    display.setTextWrap(false);
    display.clearDisplay();
    display.display();
  }
  logf("[2/4] OLED 2.42\" (0x3C): %s\n", oledOK ? "PASS" : "FAIL");

  mcpOK = initMCP23017();
  logf("[3/4] MCP23017 (0x20): %s\n", mcpOK ? "PASS" : "WARN (Khong tim thay 0x20)");

  camOK = initCamera();
  if (camOK) {
    camera_fb_t* fb = grabFreshFrame(FRAMESIZE_SVGA);
    camOK = jpegValid(fb);
    bootTestJpegBytes = fb ? fb->len : 0;
    if (fb) esp_camera_fb_return(fb);
  }
  if (camOK) {
    logf("[4/4] Camera OV2640: PASS (Frame: %u bytes)\n", (unsigned)bootTestJpegBytes);
  } else {
    logf("[4/4] Camera OV2640: FAIL (ma loi 0x%X %s, Frame: %u bytes)\n", (unsigned)camInitErr,
         esp_err_to_name(camInitErr), (unsigned)bootTestJpegBytes);
  }
}

// =====================================================================
// 7. CHUYEN TIENG VIET CO DAU / KY TU TOAN -> ASCII
// =====================================================================
static void appendSpaceOnce(String& out) {
  if (out.length() == 0 || out[out.length() - 1] != ' ') out += ' ';
}

String sanitizeASCII(const String& raw) {
  String out;
  out.reserve(raw.length());
  size_t len = raw.length();
  for (size_t i = 0; i < len; i++) {
    uint8_t c = (uint8_t)raw[i];
    if (c == '\r' || c == '*' || c == '#' || c == '\x60') continue;
    if (c == '\n' || c == '\t' || (c >= 32 && c <= 126)) {
      out += (c == '\t') ? ' ' : (char)c;
    } else if ((c & 0xE0) == 0xC0 && i + 1 < len) {
      uint16_t cp = ((c & 0x1F) << 6) | ((uint8_t)raw[i + 1] & 0x3F);
      i += 1;
      if (cp >= 0x0300 && cp <= 0x036F) continue;                       // dau to hop: bo qua
      if ((cp >= 0x00C0 && cp <= 0x00C5) || cp == 0x0102) out += 'A';
      else if ((cp >= 0x00E0 && cp <= 0x00E5) || cp == 0x0103) out += 'a';
      else if (cp == 0x0110) out += 'D';
      else if (cp == 0x0111) out += 'd';
      else if (cp >= 0x00C8 && cp <= 0x00CB) out += 'E';
      else if (cp >= 0x00E8 && cp <= 0x00EB) out += 'e';
      else if ((cp >= 0x00CC && cp <= 0x00CF) || cp == 0x0128) out += 'I';
      else if ((cp >= 0x00EC && cp <= 0x00EF) || cp == 0x0129) out += 'i';
      else if ((cp >= 0x00D2 && cp <= 0x00D6) || cp == 0x01A0) out += 'O';
      else if ((cp >= 0x00F2 && cp <= 0x00F6) || cp == 0x01A1) out += 'o';
      else if ((cp >= 0x00D9 && cp <= 0x00DC) || cp == 0x0168 || cp == 0x01AF) out += 'U';
      else if ((cp >= 0x00F9 && cp <= 0x00FC) || cp == 0x0169 || cp == 0x01B0) out += 'u';
      else if (cp == 0x00DD) out += 'Y';
      else if (cp == 0x00FD) out += 'y';
      else if (cp == 0x00B1) out += "+/-";
      else if (cp == 0x00D7) out += 'x';
      else if (cp == 0x00F7) out += '/';
      else if (cp == 0x00B2) out += "^2";
      else if (cp == 0x00B3) out += "^3";
      else if (cp == 0x00B0) out += " do";
      else if (cp == 0x00B7) out += '*';
      else if (cp == 0x03C0) out += "pi";
      else appendSpaceOnce(out);
    } else if ((c & 0xF0) == 0xE0 && i + 2 < len) {
      uint16_t cp = ((c & 0x0F) << 12) | (((uint8_t)raw[i + 1] & 0x3F) << 6) | ((uint8_t)raw[i + 2] & 0x3F);
      i += 2;
      if (cp >= 0x1EA0 && cp <= 0x1EB7) out += ((cp % 2 == 0) ? 'A' : 'a');
      else if (cp >= 0x1EB8 && cp <= 0x1EC7) out += ((cp % 2 == 0) ? 'E' : 'e');
      else if (cp == 0x1EC8 || cp == 0x1ECA) out += 'I';
      else if (cp == 0x1EC9 || cp == 0x1ECB) out += 'i';
      else if (cp >= 0x1ECC && cp <= 0x1EE3) out += ((cp % 2 == 0) ? 'O' : 'o');
      else if (cp >= 0x1EE4 && cp <= 0x1EF1) out += ((cp % 2 == 0) ? 'U' : 'u');
      else if (cp >= 0x1EF2 && cp <= 0x1EF9) out += ((cp % 2 == 0) ? 'Y' : 'y');
      else if (cp == 0x2013 || cp == 0x2014 || cp == 0x2212) out += '-';
      else if (cp == 0x2018 || cp == 0x2019) out += '\'';
      else if (cp == 0x201C || cp == 0x201D) out += '"';
      else if (cp == 0x2026) out += "...";
      else if (cp == 0x2192) out += "->";
      else if (cp == 0x21D2) out += "=>";
      else if (cp == 0x2264) out += "<=";
      else if (cp == 0x2265) out += ">=";
      else if (cp == 0x2260) out += "!=";
      else if (cp == 0x2248) out += "~";
      else if (cp == 0x221A) out += "sqrt";
      else if (cp == 0x221E) out += "inf";
      else appendSpaceOnce(out);
    } else if ((c & 0xF8) == 0xF0 && i + 3 < len) {
      i += 3;                                                              // emoji/ky tu 4 byte: bo qua
    }
  }
  return out;
}

// Ma hoa Base64 (RFC 4648) truc tiep vao bo dem dich. Tra ve so ky tu da ghi.
size_t base64Encode(const uint8_t* src, size_t len, uint8_t* dst) {
  static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t o = 0;
  size_t i = 0;
  for (; i + 2 < len; i += 3) {
    uint32_t v = ((uint32_t)src[i] << 16) | ((uint32_t)src[i + 1] << 8) | src[i + 2];
    dst[o++] = T[(v >> 18) & 63];
    dst[o++] = T[(v >> 12) & 63];
    dst[o++] = T[(v >> 6) & 63];
    dst[o++] = T[v & 63];
  }
  if (i < len) {
    uint32_t v = (uint32_t)src[i] << 16;
    if (i + 1 < len) v |= (uint32_t)src[i + 1] << 8;
    dst[o++] = T[(v >> 18) & 63];
    dst[o++] = T[(v >> 12) & 63];
    dst[o++] = (i + 1 < len) ? T[(v >> 6) & 63] : '=';
    dst[o++] = '=';
  }
  return o;
}

String jsonEscape(const char* s) {
  String out;
  for (const char* p = s; *p; p++) {
    char ch = *p;
    if (ch == '"' || ch == '\\') { out += '\\'; out += ch; }
    else if (ch == '\n') out += "\\n";
    else if ((uint8_t)ch < 0x20) out += ' ';
    else out += ch;
  }
  return out;
}

String htmlEscape(const String& s) {
  String out;
  out.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char ch = s[i];
    if (ch == '&') out += "&amp;";
    else if (ch == '<') out += "&lt;";
    else if (ch == '>') out += "&gt;";
    else if (ch == '"') out += "&quot;";
    else if (ch == '\'') out += "&#39;";
    else out += ch;
  }
  return out;
}

// =====================================================================
// 8. BO TINH BIEU THUC (DEG): + - * / ^ ( ) sqrt sin cos tan log ln pi Ans E, nhan ngam
// =====================================================================
struct Parser {
  const char* s;
  int  i;
  bool syntaxErr;
  bool mathErr;
};

double parseExpr(Parser& p);
double parseUnary(Parser& p);

static bool startsWithTok(const Parser& p, const char* t) {
  return strncmp(p.s + p.i, t, strlen(t)) == 0;
}

static bool startsPrimary(const Parser& p) {
  char ch = p.s[p.i];
  return isdigit((unsigned char)ch) || ch == '.' || ch == '(' ||
         startsWithTok(p, "pi") || startsWithTok(p, "Ans") || startsWithTok(p, "sqrt(") ||
         startsWithTok(p, "sin(") || startsWithTok(p, "cos(") || startsWithTok(p, "tan(") ||
         startsWithTok(p, "log(") || startsWithTok(p, "ln(");
}

static void expectClose(Parser& p) {
  if (p.s[p.i] == ')') p.i++;
  else if (p.s[p.i] != '\0') p.syntaxErr = true;   // Casio tu dong dong ngoac o cuoi bieu thuc
}

static double cleanTrig(double v) {
  return (fabs(v) < 1e-12) ? 0.0 : v;
}

double parsePrimary(Parser& p) {
  char ch = p.s[p.i];
  if (isdigit((unsigned char)ch) || ch == '.') {
    char* end = nullptr;
    double v = strtod(p.s + p.i, &end);
    if (end == p.s + p.i || *end == '.' || isdigit((unsigned char)*end)) { p.syntaxErr = true; return 0; }
    p.i = (int)(end - p.s);
    return v;
  }
  if (startsWithTok(p, "pi"))  { p.i += 2; return M_PI; }
  if (startsWithTok(p, "Ans")) { p.i += 3; return lastAns; }
  if (ch == '(') {
    p.i++;
    double v = parseExpr(p);
    expectClose(p);
    return v;
  }
  static const char* funcs[] = {"sqrt(", "sin(", "cos(", "tan(", "log(", "ln("};
  for (int f = 0; f < 6; f++) {
    if (!startsWithTok(p, funcs[f])) continue;
    p.i += strlen(funcs[f]);
    double x = parseExpr(p);
    expectClose(p);
    double rad = x * M_PI / 180.0;
    switch (f) {
      case 0: if (x < 0) { p.mathErr = true; return NAN; } return sqrt(x);
      case 1: return cleanTrig(sin(rad));
      case 2: return cleanTrig(cos(rad));
      case 3: if (fabs(cos(rad)) < 1e-12) { p.mathErr = true; return NAN; } return cleanTrig(tan(rad));
      case 4: if (x <= 0) { p.mathErr = true; return NAN; } return log10(x);
      default: if (x <= 0) { p.mathErr = true; return NAN; } return log(x);
    }
  }
  p.syntaxErr = true;
  return 0;
}

double parsePower(Parser& p) {
  double base = parsePrimary(p);
  if (!p.syntaxErr && p.s[p.i] == '^') {
    p.i++;
    double e = parseUnary(p);
    base = pow(base, e);
  }
  return base;
}

double parseUnary(Parser& p) {
  if (p.s[p.i] == '-') { p.i++; return -parseUnary(p); }
  if (p.s[p.i] == '+') { p.i++; return parseUnary(p); }
  return parsePower(p);
}

double parseTerm(Parser& p) {
  double v = parseUnary(p);
  while (!p.syntaxErr && !p.mathErr) {
    char ch = p.s[p.i];
    if (ch == '*' || ch == '/') {
      p.i++;
      double r = parseUnary(p);
      if (ch == '/') {
        if (r == 0.0) { p.mathErr = true; return NAN; }
        v /= r;
      } else {
        v *= r;
      }
    } else if (startsPrimary(p)) {
      v *= parsePower(p);                         // nhan ngam: 2pi, 3(4+1), 2sin(30)
    } else {
      break;
    }
  }
  return v;
}

double parseExpr(Parser& p) {
  double v = parseTerm(p);
  while (!p.syntaxErr && !p.mathErr && (p.s[p.i] == '+' || p.s[p.i] == '-')) {
    char op = p.s[p.i++];
    double r = parseTerm(p);
    v = (op == '+') ? v + r : v - r;
  }
  return v;
}

// Tra ve 0 = OK, 1 = Syntax ERROR, 2 = Math ERROR
int evaluateExpression(const String& expr, double& out) {
  Parser p = {expr.c_str(), 0, false, false};
  out = parseExpr(p);
  if (!p.syntaxErr && p.s[p.i] != '\0') p.syntaxErr = true;
  if (p.syntaxErr) return 1;
  if (p.mathErr || isnan(out) || isinf(out)) return 2;
  if (out == 0.0) out = 0.0;                      // bo dau -0
  return 0;
}

String formatNumber(double v) {
  char buf[24];
  snprintf(buf, sizeof(buf), "%.10g", v);
  return String(buf);
}

void calcClear() {
  calcExpr = "";
  calcTokCount = 0;
  calcResult = "0";
  justEvaluated = false;
}

void calcAppend(const char* tok) {
  bool isOperator = (strlen(tok) == 1 && strchr("+-*/^", tok[0]) != nullptr);
  if (justEvaluated) {
    calcExpr = "";
    calcTokCount = 0;
    if (isOperator) {                             // nhu Casio: phep toan tiep noi tren ket qua (Ans)
      calcExpr = "Ans";
      calcTokLen[calcTokCount++] = 3;
    }
    justEvaluated = false;
  }
  size_t n = strlen(tok);
  if ((int)(calcExpr.length() + n) > CALC_MAX_LEN || calcTokCount >= CALC_MAX_TOKENS) return;
  calcExpr += tok;
  calcTokLen[calcTokCount++] = (uint8_t)n;
}

void calcDelete() {
  if (justEvaluated) { justEvaluated = false; }
  if (calcTokCount == 0) return;
  uint8_t n = calcTokLen[--calcTokCount];
  calcExpr.remove(calcExpr.length() - n);
}

void calcEvaluate() {
  if (calcExpr.length() == 0) return;
  double v = 0;
  int rc = evaluateExpression(calcExpr, v);
  if (rc == 1) calcResult = "Syntax ERROR";
  else if (rc == 2) calcResult = "Math ERROR";
  else { lastAns = v; calcResult = formatNumber(v); }
  justEvaluated = true;
  logf("[CALC] %s = %s\n", calcExpr.c_str(), calcResult.c_str());
}

const char* calcTokenForKey(const String& key) {
  static char single[2] = {0, 0};
  if (key.length() == 1 && strchr("0123456789.+-*/()", key[0]) != nullptr) {
    single[0] = key[0];
    return single;
  }
  if (key == "SIN") return "sin(";
  if (key == "COS") return "cos(";
  if (key == "TAN") return "tan(";
  if (key == "LOG") return "log(";
  if (key == "LN")  return "ln(";
  if (key == "SQR") return "sqrt(";
  if (key == "POW") return "^";
  if (key == "PI")  return "pi";
  if (key == "ANS") return "Ans";
  if (key == "EXP") return "E";
  return nullptr;
}

// =====================================================================
// 9. GIAO DIEN OLED 128x64
// =====================================================================
void drawHeader(const char* title) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print(title);
  if (shiftArmed) {
    display.setCursor(98, 0);
    display.print('S');
  }
  display.setCursor(110, 0);
  display.print((WiFi.status() == WL_CONNECTED) ? "[W]" : "[X]");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
}

void drawCalcScreen() {
  if (!oledOK) return;
  drawHeader("fx-880BTG DEG");
  display.setCursor(0, 16);
  String showExpr = (calcExpr.length() > (size_t)OLED_COLS) ? calcExpr.substring(calcExpr.length() - OLED_COLS) : calcExpr;
  display.print(showExpr);
  uint8_t size = (calcResult.length() <= 10) ? 2 : 1;
  display.setTextSize(size);
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(calcResult, 0, 0, &x1, &y1, &w, &h);
  int rx = (w < 127) ? (127 - w) : 0;
  display.setCursor(rx, (size == 2) ? 44 : 50);
  display.print(calcResult);
  display.setTextSize(1);
  display.display();
}

void drawMenu(const char* title, const char* const* items, int count, const char* footer) {
  if (!oledOK) return;
  drawHeader(title);
  for (int i = 0; i < count; i++) {
    display.setCursor(0, 13 + i * 9);
    display.print(items[i]);
  }
  display.setCursor(0, 56);
  display.print(footer);
  display.display();
}

void drawHomeMenu() {
  static const char* const items[] = {"1 May tinh (CALC)", "2 Camera AI", "3 Lich su AI", "4 Cai dat & Test"};
  drawMenu("HOME", items, 4, "BACK: quay lai");
}

void drawSettingsMenu() {
  static const char* const items[] = {"1 Wi-Fi/API Key/Model", "2 Test Camera", "3 Xoa Wi-Fi cu", "4 Do toa do phim"};
  drawMenu("SETTINGS", items, 4, "BACK: quay lai");
}

void drawAICamScreen() {
  if (!oledOK) return;
  drawHeader("AI CAM");
  display.setCursor(0, 13);
  display.print("Che do:");
  display.setCursor(0, 22);
  display.print(promptLabels[promptModeIdx]);
  display.setCursor(0, 34);
  display.print("EXE/OK: chup SVGA");
  display.setCursor(0, 43);
  display.print("SHIFT+EXE: chup XGA");
  display.setCursor(0, 56);
  display.print("TOOLS:doi BACK:thoat");
  display.display();
}

void wrapText(const String& t) {
  wrapCount = 0;
  int len = t.length();
  int i = 0;
  while (i < len && wrapCount < AI_MAX_LINES) {
    if (t[i] == '\n') {
      wrapStart[wrapCount] = i;
      wrapLen[wrapCount++] = 0;
      i++;
      continue;
    }
    int end = i;
    int lastSpace = -1;
    while (end < len && t[end] != '\n' && end - i < OLED_COLS) {
      if (t[end] == ' ') lastSpace = end;
      end++;
    }
    int cut = end;
    if (end < len && t[end] != '\n' && t[end] != ' ' && lastSpace > i) cut = lastSpace;
    wrapStart[wrapCount] = i;
    wrapLen[wrapCount++] = (uint8_t)(cut - i);
    i = cut;
    if (i < len && t[i] == '\n') i++;
    while (i < len && t[i] == ' ') i++;
  }
}

void drawWrappedPage(const String& text, const char* header) {
  if (!oledOK) return;
  drawHeader(header);
  for (int k = 0; k < AI_LINES_PER_PAGE; k++) {
    int ln = aiScrollLine + k;
    if (ln >= wrapCount) break;
    display.setCursor(0, 12 + k * 8);
    for (int j = 0; j < wrapLen[ln]; j++) display.write(text[wrapStart[ln] + j]);
  }
  display.display();
}

int totalPages() {
  return (wrapCount + AI_LINES_PER_PAGE - 1) / AI_LINES_PER_PAGE;
}

void drawAIResult() {
  char hdr[24];
  int pages = totalPages();
  snprintf(hdr, sizeof(hdr), "AI %s %d/%d", useXGA ? "XGA" : "SVGA",
           pages ? aiScrollLine / AI_LINES_PER_PAGE + 1 : 0, pages);
  drawWrappedPage(aiResponse, hdr);
}

void drawHistory() {
  if (!oledOK) return;
  if (historyCount == 0) {
    drawHeader("LICH SU AI");
    display.setCursor(0, 24);
    display.print("Chua co cau tra loi");
    display.setCursor(0, 56);
    display.print("BACK: quay lai");
    display.display();
    return;
  }
  char hdr[24];
  int pages = totalPages();
  snprintf(hdr, sizeof(hdr), "LS %d/%d p%d/%d", historyIdx + 1, historyCount,
           pages ? aiScrollLine / AI_LINES_PER_PAGE + 1 : 0, pages);
  drawWrappedPage(history[historyIdx].text, hdr);
}

void drawKeyTestScreen(const char* lastKey, int r, int c) {
  if (!oledOK) return;
  display.clearDisplay();
  display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(4, 3);
  display.print("HW SELF-TEST " FW_VERSION);
  display.drawLine(0, 13, 127, 13, SSD1306_WHITE);
  display.setCursor(4, 17);
  display.printf("PSRAM: %s (%uMB)", psramOK ? "OK" : "ERR", (unsigned)(ESP.getPsramSize() / (1024 * 1024)));
  display.setCursor(4, 27);
  if (camOK) display.printf("CAM  : OK (%uKB)", (unsigned)(bootTestJpegBytes / 1024));
  else       display.printf("CAM  : ERR 0x%X", (unsigned)camInitErr);
  display.setCursor(4, 37);
  display.printf("MCP  : %s | WiFi:%s", mcpOK ? "OK" : "NO", (WiFi.status() == WL_CONNECTED) ? "OK" : "--");
  display.setCursor(4, 49);
  if (r >= 0) display.printf("%s [%d,%d] #%lu", lastKey, r, c, (unsigned long)testKeyCount);
  else        display.print("Giu AC 1.5s: Thoat");
  display.display();
}

void drawPortalScreen() {
  if (!oledOK) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("WIFI: ");
  display.print(AP_SSID);
  display.setCursor(0, 10);
  display.print("PASS: ");
  display.print(apPassword);
  display.setCursor(0, 20);
  display.print("WEB : ");
  display.print(WiFi.softAPIP().toString());
  display.drawLine(0, 31, 127, 31, SSD1306_WHITE);
  display.setCursor(0, 36);
  display.print("Nhap Wi-Fi, API Key,");
  display.setCursor(0, 45);
  display.print("Model roi bam Luu.");
  display.setCursor(0, 56);
  display.print("AC/BACK: huy bo");
  display.display();
}

void showStatusBanner(const char* line1, const char* line2) {
  logf("[UI] %s - %s\n", line1, line2);
  if (!oledOK) return;
  display.clearDisplay();
  display.drawRect(0, 12, 128, 40, SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(6, 20);
  display.print(line1);
  display.setCursor(6, 34);
  display.print(line2);
  display.display();
}

void redraw() {
  switch (currentMode) {
    case MODE_CALC:      drawCalcScreen(); break;
    case MODE_HOME:      drawHomeMenu(); break;
    case MODE_AI_CAM:    drawAICamScreen(); break;
    case MODE_AI_RESULT: drawAIResult(); break;
    case MODE_HISTORY:   drawHistory(); break;
    case MODE_SETTINGS:  drawSettingsMenu(); break;
    case MODE_KEYTEST:   drawKeyTestScreen("", -1, -1); break;
    case MODE_PORTAL:    drawPortalScreen(); break;
  }
}

void goMode(AppMode m) {
  currentMode = m;
  redraw();
}

void openHistory(int idx) {
  historyIdx = idx;
  aiScrollLine = 0;
  if (historyCount > 0) wrapText(history[historyIdx].text);
  else wrapCount = 0;
  goMode(MODE_HISTORY);
}

void showAIText(const String& text) {
  aiResponse = text;
  aiScrollLine = 0;
  wrapText(aiResponse);
  goMode(MODE_AI_RESULT);
}

void pushHistory(const String& text) {
  for (int i = HISTORY_SIZE - 1; i > 0; i--) history[i] = history[i - 1];
  history[0].text = text;
  history[0].prompt = (uint8_t)promptModeIdx;
  history[0].xga = useXGA;
  if (historyCount < HISTORY_SIZE) historyCount++;
}

// =====================================================================
// 10. CHUP ANH & GUI GEMINI API (BO DEM DUY NHAT TRONG OPI PSRAM)
// =====================================================================
int postGemini(const char* model, const uint8_t* body, size_t len, String& resp) {
  WiFiClientSecure client;
  client.setCACert(GOOGLE_ROOT_CA);
  HTTPClient http;
  http.setConnectTimeout(15000);
  http.setTimeout(30000);
  String url = String(GEMINI_BASE_URL) + model + ":generateContent";
  if (!http.begin(client, url)) return HTTPC_ERROR_CONNECTION_REFUSED;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("x-goog-api-key", geminiKey);
  int code = http.POST((uint8_t*)body, len);
  resp = (code > 0) ? http.getString() : String();
  http.end();
  return code;
}

String parseGeminiResponse(const String& json, int httpCode) {
  JsonDocument filter;
  filter["candidates"][0]["content"]["parts"][0]["text"] = true;
  filter["candidates"][0]["finishReason"] = true;
  filter["promptFeedback"]["blockReason"] = true;
  filter["error"]["message"] = true;

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, json, DeserializationOption::Filter(filter));
  if (httpCode != 200) {
    String msg = err ? String("") : sanitizeASCII(String(doc["error"]["message"] | ""));
    if (msg.length() > 200) msg = msg.substring(0, 200);
    return "Loi HTTP " + String(httpCode) + ".\n" + msg + "\nKiem tra Wi-Fi, API Key va Model (SETTINGS > 1).";
  }
  if (err) return String("Loi doc JSON: ") + err.c_str();

  String text;
  JsonArrayConst parts = doc["candidates"][0]["content"]["parts"].as<JsonArrayConst>();
  for (JsonVariantConst part : parts) text += String(part["text"] | "");
  if (text.length() == 0) {
    const char* block  = doc["promptFeedback"]["blockReason"] | "";
    const char* finish = doc["candidates"][0]["finishReason"] | "";
    return String("AI khong tra loi (") + (*block ? block : finish) + ").\nChup lai ro hon.";
  }
  text = sanitizeASCII(text);
  text.trim();
  if (text.length() > AI_TEXT_MAX) text = text.substring(0, AI_TEXT_MAX);
  return text;
}

void abortCapture(const char* l1, const char* l2) {
  showStatusBanner(l1, l2);
  delay(1500);
  goMode(currentMode == MODE_AI_RESULT ? MODE_AI_RESULT : MODE_AI_CAM);
}

void captureAndSolveAI(bool xga) {
  if (!camOK)                            { abortCapture("LOI CAMERA OV2640!", "Kiem tra cap 24 chan"); return; }
  if (WiFi.status() != WL_CONNECTED)     { abortCapture("CHUA CO WI-FI! [X]", "SETTINGS > 1 de cai"); return; }
  if (geminiKey.length() < 20)           { abortCapture("THIEU API KEY!", "SETTINGS > 1 de nhap"); return; }

  useXGA = xga;
  uint32_t t0 = millis();
  showStatusBanner("DANG CHUP ANH...", xga ? "XGA 1024x768" : "SVGA 800x600");
  camera_fb_t* fb = grabFreshFrame(xga ? FRAMESIZE_XGA : FRAMESIZE_SVGA);
  if (!jpegValid(fb)) {
    if (fb) esp_camera_fb_return(fb);
    abortCapture("CHUP THAT BAI!", "Thu bam chup lai");
    return;
  }

  String prefix = String("{\"contents\":[{\"parts\":[{\"text\":\"") + jsonEscape(promptTexts[promptModeIdx]) +
                  "\"},{\"inline_data\":{\"mime_type\":\"image/jpeg\",\"data\":\"";
  const char* suffix = "\"}}]}]}";
  size_t prefixLen = prefix.length();
  size_t suffixLen = strlen(suffix);
  size_t b64Len    = 4 * ((fb->len + 2) / 3);
  size_t total     = prefixLen + b64Len + suffixLen;
  size_t jpegBytes = fb->len;

  uint8_t* body = (uint8_t*)ps_malloc(total + 1);
  if (!body) {
    esp_camera_fb_return(fb);
    abortCapture("LOI BO NHO PSRAM!", "Bat OPI PSRAM 8MB");
    return;
  }
  memcpy(body, prefix.c_str(), prefixLen);
  size_t olen = base64Encode(fb->buf, fb->len, body + prefixLen);
  esp_camera_fb_return(fb);
  if (olen != b64Len) {
    free(body);
    abortCapture("LOI MA HOA ANH!", "Thu bam chup lai");
    return;
  }
  memcpy(body + prefixLen + b64Len, suffix, suffixLen);
  body[total] = '\0';

  showStatusBanner("DANG HOI GEMINI...", modelName.c_str());
  String resp;
  int code = postGemini(modelName.c_str(), body, total, resp);
  String usedModel = modelName;
  if (code == 404) {
    for (size_t m = 0; m < FALLBACK_COUNT; m++) {
      if (modelName == FALLBACK_MODELS[m]) continue;
      showStatusBanner("DOI MODEL DU PHONG", FALLBACK_MODELS[m]);
      code = postGemini(FALLBACK_MODELS[m], body, total, resp);
      usedModel = FALLBACK_MODELS[m];
      if (code != 404) break;
    }
    if (code == 200 && usedModel != modelName) {
      modelName = usedModel;
      prefs.begin(PREF_NS, false);
      prefs.putString("model", modelName);
      prefs.end();
    }
  }
  free(body);

  logf("[AI] model=%s HTTP=%d jpeg=%u bytes body=%u bytes t=%lu ms\n", usedModel.c_str(), code,
       (unsigned)jpegBytes, (unsigned)total, (unsigned long)(millis() - t0));

  String text;
  if (code <= 0) text = "Loi ket noi: " + HTTPClient::errorToString(code) + "\nKiem tra song Wi-Fi 4G.";
  else text = parseGeminiResponse(resp, code);
  if (code == 200) pushHistory(text);
  showAIText(text);
}

void testCameraFromSettings() {
  if (!camOK) camOK = initCamera();
  if (!camOK) {
    char l2[24];
    snprintf(l2, sizeof(l2), "Ma loi 0x%X", (unsigned)camInitErr);
    showStatusBanner("Camera OV2640 LOI!", l2);
  } else {
    camera_fb_t* fb = grabFreshFrame(FRAMESIZE_SVGA);
    bool ok = jpegValid(fb);
    char l2[24];
    snprintf(l2, sizeof(l2), "Frame: %u bytes", fb ? (unsigned)fb->len : 0u);
    if (fb) { bootTestJpegBytes = fb->len; esp_camera_fb_return(fb); }
    showStatusBanner(ok ? "Camera OV2640 OK!" : "Camera OV2640 LOI!", l2);
  }
  delay(2000);
  goMode(MODE_SETTINGS);
}

// =====================================================================
// 11. CONG CAU HINH WI-FI / API KEY / MODEL (192.168.4.1)
// =====================================================================
bool validApiKey(const String& k) {
  if (k.length() < 20 || k.length() > 128) return false;
  for (size_t i = 0; i < k.length(); i++) {
    char ch = k[i];
    if (!isalnum((unsigned char)ch) && ch != '-' && ch != '_' && ch != '.') return false;
  }
  return true;
}

bool validModel(const String& m) {
  if (m.length() < 3 || m.length() > 48) return false;
  for (size_t i = 0; i < m.length(); i++) {
    char ch = m[i];
    if (!islower((unsigned char)ch) && !isdigit((unsigned char)ch) && ch != '-' && ch != '.') return false;
  }
  return true;
}

String maskedKey() {
  if (geminiKey.length() < 8) return String("chua co");
  return String("...") + geminiKey.substring(geminiKey.length() - 4);
}

void sendPortalPage(int status, const String& message) {
  String html;
  html.reserve(2600);
  html += F("<!DOCTYPE html><html><head><meta charset='utf-8'>"
            "<meta name='viewport' content='width=device-width,initial-scale=1'><title>Casio AI " FW_VERSION "</title>"
            "<style>body{font-family:sans-serif;max-width:420px;margin:16px auto;padding:0 12px;color:#111}"
            "label{display:block;margin-top:12px}input{width:100%;padding:8px;box-sizing:border-box;border:1px solid #999}"
            "button{margin-top:16px;padding:10px 18px;border:1px solid #111;background:#fff}"
            "small{color:#555}.msg{padding:8px;border:1px solid #999;margin:8px 0}</style></head><body>"
            "<h2>Cau hinh Casio fx-880BTG AI</h2>");
  if (message.length()) html += "<div class='msg'>" + htmlEscape(message) + "</div>";
  html += F("<form method='POST' action='/save'>"
            "<label>Ten Wi-Fi (SSID)<input name='ssid' list='nets' maxlength='32' required value='");
  html += htmlEscape(wifiSSID);
  html += F("'></label><datalist id='nets'>");
  html += ssidOptions;
  html += F("</datalist><label>Mat khau Wi-Fi <small>(de trong = giu mat khau cu; mang mo thi de trong)</small>"
            "<input name='pass' type='password' maxlength='63' autocomplete='off'></label>"
            "<label>Gemini API Key <small>(da luu: ");
  html += htmlEscape(maskedKey());
  html += F("; de trong = giu)</small><input name='apikey' type='password' maxlength='128' autocomplete='off'></label>"
            "<label>Model AI<input name='model' maxlength='48' value='");
  html += htmlEscape(modelName);
  html += F("'></label><button type='submit'>Luu &amp; Khoi dong lai</button></form></body></html>");
  server.send(status, "text/html; charset=utf-8", html);
}

void portalHandleRoot() {
  sendPortalPage(200, "");
}

void portalHandleSave() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  String key = server.arg("apikey");
  String model = server.arg("model");
  ssid.trim();
  key.trim();
  model.trim();

  String err;
  if (ssid.length() == 0 || ssid.length() > 32) err = "SSID phai tu 1 den 32 ky tu.";
  else if (pass.length() > 63 || (pass.length() > 0 && pass.length() < 8)) err = "Mat khau Wi-Fi phai 8-63 ky tu (mang mo thi de trong).";
  else if (key.length() > 0 && !validApiKey(key)) err = "API Key khong hop le.";
  else if (key.length() == 0 && geminiKey.length() == 0) err = "Chua co API Key.";
  else if (model.length() > 0 && !validModel(model)) err = "Ten model chi gom a-z, 0-9, dau - va dau cham.";
  if (err.length()) {
    sendPortalPage(400, err);
    return;
  }

  bool ssidChanged = (ssid != wifiSSID);
  prefs.begin(PREF_NS, false);
  prefs.putString("ssid", ssid);
  if (pass.length() > 0 || ssidChanged) prefs.putString("pass", pass);
  if (key.length() > 0) prefs.putString("apikey", key);
  prefs.putString("model", model.length() ? model : String(DEFAULT_MODEL));
  prefs.end();

  server.send(200, "text/html; charset=utf-8",
              F("<!DOCTYPE html><html><head><meta charset='utf-8'></head><body style='font-family:sans-serif'>"
                "<h3>Da luu cau hinh. Dang khoi dong lai...</h3></body></html>"));
  logf("[PORTAL] Da luu cau hinh SSID=%s model=%s\n", ssid.c_str(), model.length() ? model.c_str() : DEFAULT_MODEL);
  restartAtMs = millis() + 1500;
}

void portalHandleNotFound() {
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void startConfigPortal() {
  if (portalActive) { goMode(MODE_PORTAL); return; }
  showStatusBanner("MO CONG CAU HINH", "Dang quet Wi-Fi...");
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, apPassword.c_str());
  int n = WiFi.scanNetworks();
  ssidOptions = "";
  for (int i = 0; i < n && i < 20; i++) {
    String s = WiFi.SSID(i);
    if (s.length()) ssidOptions += "<option value='" + htmlEscape(s) + "'>";
  }
  WiFi.scanDelete();
  server.begin();
  portalActive = true;
  logf("[PORTAL] Wi-Fi %s | mat khau %s | http://%s\n", AP_SSID, apPassword.c_str(),
       WiFi.softAPIP().toString().c_str());
  goMode(MODE_PORTAL);
}

void stopConfigPortal() {
  if (!portalActive) return;
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  if (wifiSSID.length() && WiFi.status() != WL_CONNECTED) WiFi.begin(wifiSSID.c_str(), wifiPass.c_str());
  portalActive = false;
  logf("[PORTAL] Da dong cong cau hinh\n");
}

void clearSavedWifi() {
  prefs.begin(PREF_NS, false);
  prefs.remove("ssid");
  prefs.remove("pass");
  prefs.end();
  wifiSSID = "";
  wifiPass = "";
  WiFi.disconnect(false, true);
  showStatusBanner("DA XOA WI-FI CU", "SETTINGS > 1 de cai");
  delay(1500);
  goMode(MODE_SETTINGS);
}

// =====================================================================
// 12. XU LY PHIM
// =====================================================================
void panicExit() {
  aiResponse = "";
  wrapCount = 0;
  aiScrollLine = 0;
  shiftArmed = false;
  calcClear();
  if (portalActive) stopConfigPortal();
  logf("[KEY] Thoat nhanh ve man hinh may tinh\n");
  goMode(MODE_CALC);
}

void scrollPage(int dir) {
  int maxStart = (totalPages() - 1) * AI_LINES_PER_PAGE;
  if (maxStart < 0) maxStart = 0;
  aiScrollLine += dir * AI_LINES_PER_PAGE;
  if (aiScrollLine < 0) aiScrollLine = 0;
  if (aiScrollLine > maxStart) aiScrollLine = maxStart;
}

void cyclePrompt() {
  promptModeIdx = (promptModeIdx + 1) % 4;
  logf("[AI] Che do cau lenh: %s\n", promptLabels[promptModeIdx]);
}

void onKey(int r, int c, KeyAct act, uint32_t holdMs) {
  const char* name = keyMap[r][c];
  logf("[KEY SCAN] Row=%d, Col=%d -> Key='%s'", r, c, name);
  if (act != KEY_PRESS) logf(" (Hold=%lums)", (unsigned long)holdMs);
  logf("\n");

  if (currentMode == MODE_KEYTEST) {
    if (act == KEY_AC_LONG) { goMode(MODE_CALC); return; }
    testKeyCount++;
    drawKeyTestScreen(name[0] ? name : "--", r, c);
    return;
  }

  if (currentMode == MODE_PORTAL) {
    String k(name);
    if (k == "AC" || k == "BACK") { stopConfigPortal(); goMode(MODE_CALC); }
    return;
  }

  if (act == KEY_AC_LONG) { panicExit(); return; }
  if (name[0] == '\0') return;

  String key(name);
  if (key == "SHIFT") {
    shiftArmed = !shiftArmed;
    redraw();
    return;
  }
  bool sh = shiftArmed;
  shiftArmed = false;

  // Phim/to hop dung chung moi man hinh
  if (key == "HOME") { goMode(MODE_HOME); return; }
  if (key == "SET")  { goMode(MODE_SETTINGS); return; }
  if (sh && key == "EXE") { captureAndSolveAI(true); return; }
  if (sh && key == "1")   { goMode(MODE_CALC); return; }
  if (sh && key == "3")   { openHistory(0); return; }

  switch (currentMode) {
    case MODE_HOME:
      if (key == "1") goMode(MODE_CALC);
      else if (key == "2") goMode(MODE_AI_CAM);
      else if (key == "3") openHistory(0);
      else if (key == "4") goMode(MODE_SETTINGS);
      else if (key == "BACK" || key == "AC") goMode(MODE_CALC);
      else redraw();
      return;

    case MODE_SETTINGS:
      if (key == "1") startConfigPortal();
      else if (key == "2") testCameraFromSettings();
      else if (key == "3") clearSavedWifi();
      else if (key == "4") { testKeyCount = 0; goMode(MODE_KEYTEST); }
      else if (key == "BACK" || key == "AC") goMode(MODE_CALC);
      else redraw();
      return;

    case MODE_AI_CAM:
      if (key == "EXE" || key == "OK") captureAndSolveAI(false);
      else if (key == "TOOLS" || key == "FORMAT") { cyclePrompt(); drawAICamScreen(); }
      else if (key == "BACK" || key == "AC") goMode(MODE_CALC);
      else redraw();
      return;

    case MODE_AI_RESULT:
      if (key == "UP" || key == "LEFT") { scrollPage(-1); drawAIResult(); }
      else if (key == "DOWN" || key == "RIGHT") { scrollPage(1); drawAIResult(); }
      else if (key == "EXE" || key == "OK") captureAndSolveAI(false);
      else if (key == "TOOLS" || key == "FORMAT") { cyclePrompt(); goMode(MODE_AI_CAM); }
      else if (key == "BACK" || key == "AC") goMode(MODE_AI_CAM);
      else redraw();
      return;

    case MODE_HISTORY:
      if (key == "UP") { scrollPage(-1); drawHistory(); }
      else if (key == "DOWN") { scrollPage(1); drawHistory(); }
      else if (key == "RIGHT" && historyIdx + 1 < historyCount) openHistory(historyIdx + 1);
      else if (key == "LEFT" && historyIdx > 0) openHistory(historyIdx - 1);
      else if (key == "BACK" || key == "AC") goMode(MODE_CALC);
      else redraw();
      return;

    case MODE_CALC:
    default:
      break;
  }

  // MODE_CALC
  if (key == "TOOLS") { testKeyCount = 0; goMode(MODE_KEYTEST); return; }
  if (key == "OK")    { captureAndSolveAI(false); return; }
  if (key == "AC")    { calcClear(); }
  else if (key == "DEL") { calcDelete(); }
  else if (key == "EXE") { calcEvaluate(); }
  else {
    const char* tok = calcTokenForKey(key);
    if (tok) calcAppend(tok);
  }
  drawCalcScreen();
}

// Quet ma tran khong chan: chong doi 25 ms, phim AC phan biet bam ngan / giu
void pollKeypad() {
  static uint32_t lastPoll  = 0;
  static int      candKey   = -1;
  static uint32_t candSince = 0;
  static int      stableKey = -1;
  static uint32_t pressT0   = 0;
  static bool     longFired = false;
  static uint8_t  errCount  = 0;

  if (!mcpOK) return;
  uint32_t now = millis();
  if (now - lastPoll < KEY_POLL_MS) return;
  lastPoll = now;

  int k = scanMatrixOnce();
  if (k == -2) {
    if (++errCount >= MCP_MAX_ERRORS) {
      mcpOK = false;
      logf("[WARN] MCP23017 mat ket noi I2C - kiem tra SDA/SCL, tro 12k chan RESET\n");
    }
    return;
  }
  errCount = 0;

  if (k != candKey) { candKey = k; candSince = now; }
  if (now - candSince >= KEY_DEBOUNCE_MS && candKey != stableKey) {
    if (stableKey >= 0) {
      int r = stableKey / KEY_COLS, c = stableKey % KEY_COLS;
      if (strcmp(keyMap[r][c], "AC") == 0 && !longFired) onKey(r, c, KEY_AC_SHORT, now - pressT0);
    }
    stableKey = candKey;
    longFired = false;
    if (stableKey >= 0) {
      pressT0 = now;
      int r = stableKey / KEY_COLS, c = stableKey % KEY_COLS;
      if (strcmp(keyMap[r][c], "AC") != 0) onKey(r, c, KEY_PRESS, 0);
    }
  }

  if (stableKey >= 0 && !longFired) {
    int r = stableKey / KEY_COLS, c = stableKey % KEY_COLS;
    if (strcmp(keyMap[r][c], "AC") == 0) {
      uint32_t th = (currentMode == MODE_KEYTEST) ? AC_HOLD_KEYTEST_MS : AC_HOLD_PANIC_MS;
      uint32_t held = millis() - pressT0;
      if (held >= th) {
        longFired = true;
        onKey(r, c, KEY_AC_LONG, held);
      }
    }
  }
}

// Nut BOOT: bam = chup SVGA, giu 3 giay = mo cong cau hinh (dung khi chua han ma tran phim)
void pollBootButton() {
  static bool     lastRaw   = HIGH;
  static bool     stable    = HIGH;
  static uint32_t changedAt = 0;
  static uint32_t pressedAt = 0;
  static bool     longDone  = false;

  bool raw = digitalRead(BOOT_BTN_PIN);
  uint32_t now = millis();
  if (raw != lastRaw) { lastRaw = raw; changedAt = now; }
  if (now - changedAt >= 30 && raw != stable) {
    stable = raw;
    if (stable == LOW) {
      pressedAt = now;
      longDone = false;
    } else if (!longDone) {
      logf("[BOOT] Bam ngan\n");
      if (currentMode == MODE_PORTAL) { stopConfigPortal(); goMode(MODE_CALC); }
      else if (currentMode != MODE_KEYTEST) captureAndSolveAI(false);
    }
  }
  if (stable == LOW && !longDone && now - pressedAt >= BOOT_LONG_MS) {
    longDone = true;
    logf("[BOOT] Giu 3 giay -> mo cong cau hinh\n");
    startConfigPortal();
  }
}

void pollWifiStatus() {
  static uint32_t lastCheck = 0;
  uint32_t now = millis();
  if (now - lastCheck < 500) return;
  lastCheck = now;
  bool up = (WiFi.status() == WL_CONNECTED);
  if (up == lastWifiUp) return;
  lastWifiUp = up;
  if (up) logf("[WIFI] Da ket noi %s, IP %s\n", wifiSSID.c_str(), WiFi.localIP().toString().c_str());
  else    logf("[WIFI] Mat ket noi\n");
  if (currentMode != MODE_PORTAL && currentMode != MODE_AI_RESULT && currentMode != MODE_HISTORY) redraw();
}

// =====================================================================
// 13. SETUP & LOOP
// =====================================================================
String makeApPassword() {
  static const char charset[] = "23456789ABCDEFGHJKMNPQRSTUVWXYZ";
  char pw[11];
  for (int i = 0; i < 10; i++) pw[i] = charset[random((long)(sizeof(charset) - 1))];   // RNG phan cung (RF dang bat)
  pw[10] = '\0';
  return String(pw);
}

void loadSettings() {
  prefs.begin(PREF_NS, false);
  wifiSSID   = prefs.getString("ssid", "");
  wifiPass   = prefs.getString("pass", "");
  geminiKey  = prefs.getString("apikey", "");
  modelName  = prefs.getString("model", DEFAULT_MODEL);
  apPassword = prefs.getString("appass", "");
  prefs.end();
  if (!validModel(modelName)) modelName = DEFAULT_MODEL;
}

// Mat khau AP ngau nhien 10 ky tu, sinh 1 lan va luu NVS (goi sau khi bat Wi-Fi de RNG dung nhieu RF)
void ensureApPassword() {
  if (apPassword.length() >= 8) return;
  apPassword = makeApPassword();
  prefs.begin(PREF_NS, false);
  prefs.putString("appass", apPassword);
  prefs.end();
}

void setup() {
  Serial.begin(115200);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial0.begin(115200);
#endif
  delay(300);
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);

  loadSettings();

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  ensureApPassword();
  if (wifiSSID.length() > 0) WiFi.begin(wifiSSID.c_str(), wifiPass.c_str());

  server.on("/", HTTP_GET, portalHandleRoot);
  server.on("/save", HTTP_POST, portalHandleSave);
  server.onNotFound(portalHandleNotFound);

  runBootSelfTest();
  logf("[CFG] Wi-Fi: %s | API Key: %s | Model: %s\n", wifiSSID.length() ? wifiSSID.c_str() : "(chua cai)",
       geminiKey.length() ? "da luu" : "(chua co)", modelName.c_str());
  logf("[CFG] Giu nut BOOT 3 giay hoac SETTINGS > 1 de mo cong cau hinh %s\n", AP_SSID);

  drawKeyTestScreen("", -1, -1);
  uint32_t t0 = millis();
  while (millis() - t0 < 2500) delay(20);

  if (!psramOK || !camOK) {
    currentMode = MODE_KEYTEST;            // Giu bang kiem thu de chan doan
    drawKeyTestScreen("", -1, -1);
  } else {
    goMode(MODE_CALC);
  }
}

void loop() {
  if (portalActive) server.handleClient();
  pollKeypad();
  pollBootButton();
  pollWifiStatus();
  if (restartAtMs != 0 && (int32_t)(millis() - restartAtMs) >= 0) ESP.restart();
  delay(2);
}
