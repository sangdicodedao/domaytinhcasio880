/*
 * =========================================================================
 *  CASIO fx-880BTG AI EDITION BY PHAM TIEN SANG VNU 2007
 *  Phan cung: ESP32-S3-N16R8 CAM + OV2640 + OLED 2.42" SSD1309 + MCP23017
 *  Cap nhat V4:
 *    - Mac dinh model gemini-3.5-flash-lite + tu dong fallback gemini-2.5-flash-lite
 *    - Cap phat toan bo Base64 & JSON Payload trong OPI PSRAM (khong tran DRAM)
 *    - Bo loc sanitizeASCII() chong loi o vuong font OLED & ngat dong theo tu
 *    - Cho phep doi Model API truc tiep tren Web Portal 192.168.4.1
 *  Cau hinh Arduino IDE (Tools):
 *    - Board: ESP32S3 Dev Module
 *    - Flash Size: 16MB (128Mb)
 *    - Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
 *    - PSRAM: OPI PSRAM
 *    - USB CDC On Boot: Enabled
 * =========================================================================
 */
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include <ArduinoJson.h>
#include <U8g2lib.h>
#include <Adafruit_MCP23X17.h>
#include "esp_camera.h"
#include "mbedtls/base64.h"

// ================= 1. CAU HINH CHAN GIAO TIEP =================
#define I2C_SDA_PIN  1
#define I2C_SCL_PIN  2
#define MCP_ADDR     0x20

// Pinout Camera chuan cho bo ESP32-S3-N16R8 CAM
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM    4
#define SIOC_GPIO_NUM    5
#define Y9_GPIO_NUM     16
#define Y8_GPIO_NUM     17
#define Y7_GPIO_NUM     18
#define Y6_GPIO_NUM     12
#define Y5_GPIO_NUM     10
#define Y4_GPIO_NUM      8
#define Y3_GPIO_NUM      9
#define Y2_GPIO_NUM     11
#define VSYNC_GPIO_NUM   6
#define HREF_GPIO_NUM    7
#define PCLK_GPIO_NUM   13

// ================= 2. KHOI TAO DOI TUONG PHAN CUNG =================
U8G2_SSD1309_128X64_NONAME0_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, I2C_SCL_PIN, I2C_SDA_PIN);
Adafruit_MCP23X17 mcp;
Preferences prefs;

// ================= 3. BANG ANH XA 48 PHIM (CAP NHAT THEO BUOC DO PHIM) =================
const char* keyMap[8][6] = {
  {"ON",    "HOME",   "SET",    "SHIFT",  "BACK",  "UP"},
  {"TOOLS", "FORMAT", "CAT",    "LEFT",   "OK",    "RIGHT"},
  {"(",     ")",      "SQR",    "POW",    "DOWN",  "FRAC"},
  {"SIN",   "COS",    "TAN",    "LOG",    "LN",    "PI"},
  {"7",     "8",      "9",      "DEL",    "AC",    ""},
  {"4",     "5",      "6",      "*",      "/",     ""},
  {"1",     "2",      "3",      "+",      "-",     ""},
  {"0",     ".",      "EXP",    "ANS",    "EXE",   ""}
};

// ================= 4. TRANG THAI HE THONG & 4 PROMPT AI =================
enum AppMode { MODE_CALC, MODE_MENU, MODE_AI_CAM, MODE_AI_VIEW, MODE_HISTORY, MODE_SETTINGS, MODE_KEYTEST };
AppMode currentMode = MODE_CALC;

String geminiApiKey = "";
String geminiModel  = "gemini-3.5-flash-lite";
const char* FALLBACK_MODEL = "gemini-2.5-flash-lite";

int promptIdx = 0;
const char* promptNames[4] = {"1.Giai chi tiet", "2.Chi dap an", "3.Dich Anh-Viet", "4.Ly thuyet"};
const char* promptTexts[4] = {
  "Giai bai tap trong anh tung buoc ngan gon, ro rang bang tieng Viet khong dau (chi dung ky tu ASCII). Ket luan dap an cuoi cung.",
  "Doc cau hoi trong anh va CHI ghi dap an dung cuoi cung (VD: Cau 1: A, Cau 2: 42). Khong giai thich dai dong, tieng Viet khong dau ASCII.",
  "Dich chinh xac van ban trong anh sang tieng Viet khong dau (ASCII), ngan gon de hieu.",
  "Tom tat cong thuc va kien thuc cot loi lien quan den bai trong anh bang tieng Viet khong dau (ASCII)."
};

String calcExpr = "";
String calcResult = "0";
double lastAns = 0;
bool shiftActive = false;

String aiResponse = "";
String historyBuf[3] = {"(Trong)", "(Trong)", "(Trong)"};
int histViewIdx = 0;
int scrollLine = 0;
bool camReady = false;
bool mcpReady = false;

String lastKey = "";
unsigned long acPressStart = 0;
bool acHolding = false;

// ================= 5. HAM LOC KY TU ASCII CHONG LOI FONT OLED =================
String sanitizeASCII(const String &raw) {
  String clean = "";
  clean.reserve(raw.length());
  for (size_t i = 0; i < raw.length(); i++) {
    uint8_t c = (uint8_t)raw[i];
    if (c == '\r') continue;
    if (c == '*' || c == '#') continue;
    if (c == '\n' || (c >= 32 && c <= 126)) {
      clean += (char)c;
    } else if (c >= 0xC0) {
      if (clean.length() == 0 || clean[clean.length() - 1] != ' ') clean += ' ';
    }
  }
  return clean;
}

// ================= 6. HAM KHOI TAO CAMERA OV2640 =================
bool initCamera(framesize_t fsize = FRAMESIZE_SVGA) {
  esp_camera_deinit();
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    config.frame_size   = fsize;
    config.jpeg_quality = 12;
    config.fb_count     = 2;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size   = FRAMESIZE_VGA;
    config.jpeg_quality = 15;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[ERR] Camera init failed: 0x%x\n", err);
    return false;
  }
  Serial.println("[OK] Camera OV2640 Ready!");
  return true;
}

// ================= 7. QUET MA TRAN 8x6 QUA MCP23017 =================
String scanKeypad(int &outRow, int &outCol) {
  outRow = -1; outCol = -1;
  if (!mcpReady) return "";
  for (int r = 0; r < 8; r++) {
    for (int i = 0; i < 8; i++) mcp.digitalWrite(i, (i == r) ? LOW : HIGH);
    delayMicroseconds(200);
    for (int c = 0; c < 6; c++) {
      if (mcp.digitalRead(8 + c) == LOW) {
        outRow = r; outCol = c;
        return String(keyMap[r][c]);
      }
    }
  }
  return "";
}

// ================= 8. BO TINH BIEU THUC CO BAN (CHE DO CALC) =================
double evalSimple(String expr) {
  expr.replace(" ", "");
  if (expr.length() == 0) return 0;
  int paren = 0;
  for (int i = expr.length() - 1; i >= 0; i--) {
    char ch = expr[i];
    if (ch == ')') paren++;
    else if (ch == '(') paren--;
    else if (paren == 0 && (ch == '+' || ch == '-') && i > 0) {
      double left = evalSimple(expr.substring(0, i));
      double right = evalSimple(expr.substring(i + 1));
      return (ch == '+') ? (left + right) : (left - right);
    }
  }
  paren = 0;
  for (int i = expr.length() - 1; i >= 0; i--) {
    char ch = expr[i];
    if (ch == ')') paren++;
    else if (ch == '(') paren--;
    else if (paren == 0 && (ch == '*' || ch == '/')) {
      double left = evalSimple(expr.substring(0, i));
      double right = evalSimple(expr.substring(i + 1));
      if (ch == '/' && right == 0) return NAN;
      return (ch == '*') ? (left * right) : (left / right);
    }
  }
  if (expr.startsWith("(") && expr.endsWith(")")) {
    return evalSimple(expr.substring(1, expr.length() - 1));
  }
  return expr.toDouble();
}

// ================= 9. HAM HIEN THI OLED 2.42" =================
void drawStatusBar(const char* title) {
  u8g2.setFont(u8g2_font_5x7_tf);
  u8g2.drawStr(0, 7, title);
  if (shiftActive) u8g2.drawStr(94, 7, "[S]");
  u8g2.drawStr(110, 7, (WiFi.status() == WL_CONNECTED) ? "[W]" : "[X]");
  u8g2.drawHLine(0, 9, 128);
}

void showToast(const char* line1, const char* line2 = "") {
  u8g2.clearBuffer();
  drawStatusBar("CASIO AI V4");
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(4, 32, line1);
  u8g2.drawStr(4, 48, line2);
  u8g2.sendBuffer();
}

void drawWrappedText(const String &text, int startLine) {
  u8g2.clearBuffer();
  char header[26];
  snprintf(header, sizeof(header), "AI (L%d) UP/DN", startLine + 1);
  drawStatusBar(header);
  u8g2.setFont(u8g2_font_5x7_tf);

  const int charsPerLine = 25;
  int curLine = 0, y = 18;
  int idx = 0, len = text.length();

  while (idx < len && y <= 63) {
    int nl = text.indexOf('\n', idx);
    int maxEnd = min(idx + charsPerLine, len);
    int endIdx = (nl != -1 && nl <= maxEnd) ? nl : maxEnd;

    if (endIdx < len && endIdx != nl && text[endIdx] != ' ') {
      int sp = text.lastIndexOf(' ', endIdx);
      if (sp > idx + 8) endIdx = sp;
    }

    String sub = text.substring(idx, endIdx);
    sub.trim();
    if (curLine >= startLine) {
      u8g2.drawStr(0, y, sub.c_str());
      y += 9;
    }
    curLine++;
    idx = (endIdx == nl) ? (nl + 1) : endIdx;
    while (idx < len && text[idx] == ' ') idx++;
  }
  u8g2.sendBuffer();
}

void renderUI() {
  if (currentMode == MODE_CALC) {
    u8g2.clearBuffer();
    drawStatusBar("fx-880BTG  DEG");
    u8g2.setFont(u8g2_font_6x10_tf);
    String dispExpr = (calcExpr.length() > 20) ? calcExpr.substring(calcExpr.length() - 20) : calcExpr;
    u8g2.drawStr(2, 26, dispExpr.c_str());
    u8g2.setFont(u8g2_font_9x15B_tf);
    int w = u8g2.getStrWidth(calcResult.c_str());
    u8g2.drawStr(max(2, 126 - w), 58, calcResult.c_str());
    u8g2.sendBuffer();
  } else if (currentMode == MODE_MENU) {
    u8g2.clearBuffer();
    drawStatusBar("HOME MENU (1-4)");
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(4, 22, "1. May tinh (CALC)");
    u8g2.drawStr(4, 34, "2. Camera AI (GEMINI)");
    u8g2.drawStr(4, 46, "3. Lich su AI (3)");
    u8g2.drawStr(4, 58, "4. Cai dat & Test");
    u8g2.sendBuffer();
  } else if (currentMode == MODE_AI_CAM) {
    u8g2.clearBuffer();
    drawStatusBar("GEMINI CAM READY");
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(2, 24, promptNames[promptIdx]);
    u8g2.drawStr(2, 38, "EXE/OK: Chup thuong");
    u8g2.drawStr(2, 49, "SHIFT+EXE: Net cao");
    u8g2.drawStr(2, 60, "TOOLS: Doi Prompt");
    u8g2.sendBuffer();
  } else if (currentMode == MODE_AI_VIEW) {
    drawWrappedText(aiResponse, scrollLine);
  } else if (currentMode == MODE_HISTORY) {
    drawWrappedText("LICH SU #" + String(histViewIdx + 1) + ":\n" + historyBuf[histViewIdx], scrollLine);
  } else if (currentMode == MODE_SETTINGS) {
    u8g2.clearBuffer();
    drawStatusBar("CAI DAT (1-4)");
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(4, 22, "1. Phat WiFi Portal");
    u8g2.drawStr(4, 34, "2. Kiem tra Camera");
    u8g2.drawStr(4, 46, "3. Xoa cau hinh WiFi");
    u8g2.drawStr(4, 58, "4. Do toa do 48 phim");
    u8g2.sendBuffer();
  }
}

// ================= 10. GUI REQUEST HTTPS DEN GEMINI API =================
int postGeminiRequest(const String &modelName, uint8_t *jsonBuf, size_t jsonLen, String &outResp) {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = "https://generativelanguage.googleapis.com/v1beta/models/" + modelName + ":generateContent?key=" + geminiApiKey;
  if (!http.begin(client, url)) return -1;
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(25000);
  int httpCode = http.POST(jsonBuf, jsonLen);
  if (httpCode == 200) outResp = http.getString();
  http.end();
  return httpCode;
}

void captureAndAskGemini(bool highRes) {
  if (WiFi.status() != WL_CONNECTED) {
    showToast("Mat ket noi Wi-Fi!", "Vao SETTINGS -> 1");
    delay(1800); renderUI(); return;
  }
  if (geminiApiKey.length() < 20) {
    showToast("Chua nhap API Key!", "Vao SETTINGS -> 1");
    delay(1800); renderUI(); return;
  }

  showToast(highRes ? "Chup net cao XGA..." : "Dang chup anh...", "Giu vung may 15-20cm");
  if (!initCamera(highRes ? FRAMESIZE_XGA : FRAMESIZE_SVGA)) {
    showToast("Loi Camera OV2640!", "Kiem tra cap & PSRAM");
    delay(2000); renderUI(); return;
  }

  for (int i = 0; i < 3; i++) {
    camera_fb_t *tmp = esp_camera_fb_get();
    if (tmp) esp_camera_fb_return(tmp);
    delay(100);
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    showToast("Khong lay duoc anh!", "Thu chup lai...");
    delay(1500); renderUI(); return;
  }

  showToast("Dang ma hoa anh...", "Xu ly trong PSRAM...");
  size_t b64Len = ((fb->len + 2) / 3) * 4 + 1;
  char *b64Buf = (char*)ps_malloc(b64Len);
  if (!b64Buf) {
    esp_camera_fb_return(fb);
    showToast("Thieu OPI PSRAM!", "Bat PSRAM trong Tools!");
    delay(2000); renderUI(); return;
  }

  size_t outLen = 0;
  mbedtls_base64_encode((unsigned char*)b64Buf, b64Len, &outLen, fb->buf, fb->len);
  b64Buf[outLen] = '\0';
  esp_camera_fb_return(fb);

  String prefix = "{\"contents\":[{\"parts\":[{\"text\":\"" + String(promptTexts[promptIdx]) +
                  "\"},{\"inline_data\":{\"mime_type\":\"image/jpeg\",\"data\":\"";
  String suffix = "\"}}]}]}";
  size_t totalJsonLen = prefix.length() + outLen + suffix.length();
  char *jsonBuf = (char*)ps_malloc(totalJsonLen + 1);
  if (!jsonBuf) {
    free(b64Buf);
    showToast("Loi cap phat PSRAM!", "Thu chup che do thuong");
    delay(1800); renderUI(); return;
  }

  memcpy(jsonBuf, prefix.c_str(), prefix.length());
  memcpy(jsonBuf + prefix.length(), b64Buf, outLen);
  memcpy(jsonBuf + prefix.length() + outLen, suffix.c_str(), suffix.length());
  jsonBuf[totalJsonLen] = '\0';
  free(b64Buf);

  showToast("Dang gui Gemini AI...", "Cho phan hoi (3-7s)");
  String resp = "";
  int httpCode = postGeminiRequest(geminiModel, (uint8_t*)jsonBuf, totalJsonLen, resp);

  if (httpCode == 404 && geminiModel != String(FALLBACK_MODEL)) {
    showToast("Chuyen model du phong", FALLBACK_MODEL);
    httpCode = postGeminiRequest(String(FALLBACK_MODEL), (uint8_t*)jsonBuf, totalJsonLen, resp);
  }
  free(jsonBuf);

  if (httpCode == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, resp)) {
      const char* ans = doc["candidates"][0]["content"]["parts"][0]["text"];
      aiResponse = ans ? sanitizeASCII(String(ans)) : "AI khong tra ve ket qua.";
      historyBuf[2] = historyBuf[1];
      historyBuf[1] = historyBuf[0];
      historyBuf[0] = aiResponse;
      scrollLine = 0;
      currentMode = MODE_AI_VIEW;
    } else {
      aiResponse = "Loi giai ma JSON tu Gemini.";
      currentMode = MODE_AI_VIEW;
    }
  } else {
    aiResponse = "Loi HTTP " + String(httpCode) + "\nKiem tra API Key hoac 4G.";
    currentMode = MODE_AI_VIEW;
  }
  renderUI();
}

// ================= 11. CONG WEB CAU HINH WI-FI 4G, API KEY & MODEL =================
void startConfigPortal() {
  showToast("WiFi: Casio-AI-Setup", "Mo web: 192.168.4.1");
  WiFiManager wm;
  WiFiManagerParameter customApi("apikey", "Gemini API Key (AIzaSy...)", geminiApiKey.c_str(), 80);
  WiFiManagerParameter customModel("model", "Gemini Model ID", geminiModel.c_str(), 40);
  wm.addParameter(&customApi);
  wm.addParameter(&customModel);
  wm.setConfigPortalTimeout(180);

  if (wm.startConfigPortal("Casio-AI-Setup")) {
    String newKey = String(customApi.getValue());
    String newMod = String(customModel.getValue());
    newKey.trim(); newMod.trim();
    prefs.begin("casio_ai", false);
    if (newKey.length() > 15) {
      geminiApiKey = newKey;
      prefs.putString("apikey", geminiApiKey);
    }
    if (newMod.length() > 5) {
      geminiModel = newMod;
      prefs.putString("model", geminiModel);
    }
    prefs.end();
    showToast("Luu thanh cong!", "Dang quay ve may...");
    delay(1200);
  } else {
    showToast("Het gio cau hinh!", "Quay ve may tinh");
    delay(1200);
  }
  currentMode = MODE_CALC;
  renderUI();
}

// ================= 12. SETUP & LOOP CHINH =================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== CASIO fx-880BTG AI V4 BOOT ===");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  u8g2.begin();
  showToast("CASIO fx-880BTG", "Khoi dong V4...");

  if (mcp.begin_I2C(MCP_ADDR, &Wire)) {
    mcpReady = true;
    for (int r = 0; r < 8; r++) { mcp.pinMode(r, OUTPUT); mcp.digitalWrite(r, HIGH); }
    for (int c = 0; c < 6; c++) { mcp.pinMode(8 + c, INPUT_PULLUP); }
    Serial.println("[OK] MCP23017 Ready!");
  } else {
    Serial.println("[WARN] MCP23017 khong tim thay! Kiem tra tro 12k & A0-A2.");
  }

  prefs.begin("casio_ai", true);
  geminiApiKey = prefs.getString("apikey", "");
  geminiModel  = prefs.getString("model", "gemini-3.5-flash-lite");
  prefs.end();

  camReady = initCamera(FRAMESIZE_SVGA);

  WiFi.mode(WIFI_STA);
  WiFi.begin();
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 5000) delay(200);
  renderUI();
}

void handleKey(String k) {
  if (k == "ON") { currentMode = MODE_CALC; shiftActive = false; renderUI(); return; }
  if (k == "SHIFT") { shiftActive = !shiftActive; renderUI(); return; }

  if (shiftActive) {
    shiftActive = false;
    if (k == "1") { currentMode = MODE_CALC; renderUI(); return; }
    if (k == "EXE" || k == "OK") { currentMode = MODE_AI_CAM; captureAndAskGemini(true); return; }
    if (k == "3") { currentMode = MODE_HISTORY; scrollLine = 0; renderUI(); return; }
  }

  if (k == "HOME") { currentMode = MODE_MENU; renderUI(); return; }
  if (k == "SET")  { currentMode = MODE_SETTINGS; renderUI(); return; }

  if (currentMode == MODE_MENU) {
    if (k == "1") currentMode = MODE_CALC;
    else if (k == "2") currentMode = MODE_AI_CAM;
    else if (k == "3") { currentMode = MODE_HISTORY; scrollLine = 0; }
    else if (k == "4") currentMode = MODE_SETTINGS;
    else if (k == "BACK" || k == "AC") currentMode = MODE_CALC;
    renderUI();
  }
  else if (currentMode == MODE_CALC) {
    if (k == "AC") { calcExpr = ""; calcResult = "0"; }
    else if (k == "DEL" && calcExpr.length() > 0) calcExpr.remove(calcExpr.length() - 1);
    else if (k == "ANS") calcExpr += String(lastAns, 2);
    else if (k == "PI")  calcExpr += "3.1416";
    else if (k == "EXE" || k == "OK") {
      double val = evalSimple(calcExpr);
      if (isnan(val)) calcResult = "Math ERROR";
      else { lastAns = val; calcResult = String(val, 4); }
    } else if (k.length() == 1 || k == "(" || k == ")") {
      calcExpr += k;
    }
    renderUI();
  }
  else if (currentMode == MODE_AI_CAM) {
    if (k == "TOOLS" || k == "FORMAT") { promptIdx = (promptIdx + 1) % 4; renderUI(); }
    else if (k == "EXE" || k == "OK") captureAndAskGemini(false);
    else if (k == "BACK" || k == "AC") { currentMode = MODE_CALC; renderUI(); }
  }
  else if (currentMode == MODE_AI_VIEW) {
    if (k == "DOWN") { scrollLine += 3; renderUI(); }
    else if (k == "UP" && scrollLine >= 3) { scrollLine -= 3; renderUI(); }
    else if (k == "BACK") { currentMode = MODE_AI_CAM; renderUI(); }
    else if (k == "EXE") captureAndAskGemini(false);
  }
  else if (currentMode == MODE_HISTORY) {
    if (k == "LEFT")  { histViewIdx = (histViewIdx + 2) % 3; scrollLine = 0; renderUI(); }
    else if (k == "RIGHT") { histViewIdx = (histViewIdx + 1) % 3; scrollLine = 0; renderUI(); }
    else if (k == "DOWN") { scrollLine += 3; renderUI(); }
    else if (k == "UP" && scrollLine >= 3) { scrollLine -= 3; renderUI(); }
    else if (k == "BACK") { currentMode = MODE_CALC; renderUI(); }
  }
  else if (currentMode == MODE_SETTINGS) {
    if (k == "1") startConfigPortal();
    else if (k == "2") {
      bool ok = initCamera(FRAMESIZE_SVGA);
      showToast(ok ? "Camera OV2640 OK!" : "Loi Camera!", "Nhan phim bat ky...");
      delay(1800); renderUI();
    }
    else if (k == "3") {
      WiFiManager wm; wm.resetSettings();
      showToast("Da xoa Wi-Fi cu!", "Khoi dong lai...");
      delay(1500); ESP.restart();
    }
    else if (k == "4") {
      currentMode = MODE_KEYTEST;
      showToast("CHE DO DO 48 PHIM", "Giu AC 1.5s de thoat");
    }
    else if (k == "BACK" || k == "AC") { currentMode = MODE_CALC; renderUI(); }
  }
}

void loop() {
  int r, c;
  String k = scanKeypad(r, c);

  if (k == "AC") {
    if (!acHolding) { acHolding = true; acPressStart = millis(); }
    unsigned long holdLimit = (currentMode == MODE_KEYTEST) ? 1500 : 2000;
    if (millis() - acPressStart >= holdLimit) {
      acHolding = false; shiftActive = false;
      if (currentMode == MODE_KEYTEST) {
        currentMode = MODE_SETTINGS;
      } else {
        aiResponse = ""; calcExpr = ""; calcResult = "0";
        currentMode = MODE_CALC;
      }
      renderUI();
      delay(400);
      return;
    }
  } else {
    acHolding = false;
  }

  if (k != "" && k != lastKey) {
    Serial.printf("[KEY SCAN] Row=%d, Col=%d -> Key='%s'\n", r, c, k.c_str());
    if (currentMode == MODE_KEYTEST) {
      String s1 = "Row=" + String(r) + "  Col=" + String(c);
      String s2 = "Map: " + k + " (Giu AC)";
      showToast(s1.c_str(), s2.c_str());
    } else {
      handleKey(k);
    }
    lastKey = k;
    delay(45);
  } else if (k == "") {
    lastKey = "";
  }
  delay(15);
}
