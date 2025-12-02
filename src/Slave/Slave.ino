/*
  Generate by: Alireza Rahimi , date : 2025 December 2
  NodeMCU NH3 Sensor Node - MESH Broadcast + GC9A01 display
  Mix: painlessMesh (broadcast), MEMS_NH3 sensor, GC9A01 240x240 display
  - send ppm every 5 second(SEND_INTERVAL)
  - show local PPM, Rs, Ratio, TWA, Alert
  - HELLO wait for ACK with retry/timeout
  - mesh.setContainsRoot(true)
*/

#include <painlessMesh.h>
#include <Arduino_GFX_Library.h>
#include "MEMS_NH3.h"
#include <math.h>
#include <stdio.h>

// ================= MESH CONFIG =================
#define MESH_PREFIX "SensorMesh"
#define MESH_PASSWORD "mesh12345"
#define MESH_PORT 5555

// ================ NODE CONFIG ==================
#define NODE_ID "node02"
#define ROOM_NAME "room2"
#define SENSOR_TYPE "NH3"

// ============= NH3 SENSOR CONFIG ==============
MEMS_NH3 sensor(A0, 4700, 3.3, -1.53, 1.35);

// ============== TFT / DISPLAY =================
#define TFT_DC   D1
#define TFT_CS   D8
#define TFT_RST  D2

Arduino_DataBus *bus = new Arduino_ESP8266SPI(TFT_DC, TFT_CS);
Arduino_GFX *gfx = new Arduino_GC9A01(bus, TFT_RST, 0, true);

// =============== BUZZER CONFIG ================
#define BUZZER_PIN D5
#define ALERT_DURATION 10000

// ============== TIMING CONFIG =================
#define SEND_INTERVAL 2000 // send any 2 second
#define READ_INTERVAL 800  // check sensor in 800mili seconds
#define ACK_TIMEOUT 8000
#define MAX_RETRY 3 // Max retry for connect to mesh

// =============== GLOBALS =====================
Scheduler userScheduler;
painlessMesh mesh;

uint16_t messageSeq = 0;
bool waitingForAck = false;
uint32_t lastAckTime = 0;
uint8_t retryCount = 0;

unsigned long buzzerStartTime = 0;
bool buzzerActive = false;

// last message tracking for retries
String lastMessage = "";
String lastSeqString = "";
bool lastWasHello = false;

// display partial update state (copied/adapted)
float prev_ppm = NAN;
float prev_rs = NAN;
float prev_ratio = NAN;
float prev_twa = NAN;
int prev_alert = -1;

struct Area { int16_t x, y, w, h; };
Area areaPPM, areaRs, areaRatio, areaTWA, areaAlert;

// display layout constants (same as you)
const uint16_t BG_COLOR = 0x0000;
const uint16_t LABEL_COLOR = 0xFFFF;
const uint16_t PPM_COLOR = 0x07FF;
const uint16_t RS_COLOR = 0xFD20;
const uint16_t RATIO_COLOR = 0xFFE0;
const uint16_t TWA_COLOR = 0x07E0;
const uint16_t ALERT_SAFE = 0x07E0;
const uint16_t ALERT_CAUTION = 0xFFE0;
const uint16_t ALERT_WARNING = 0xFD20;
const uint16_t ALERT_DANGER = 0xF800;

const char *labelsDisplay[] = { "PPM:", "Rs:", "Ratio:", "TWA:", "" };
const uint8_t LABEL_TEXTSIZE = 1;
const uint8_t VAL_TEXTSIZE_PPM = 2;
const uint8_t VAL_TEXTSIZE_OTHER = 1;
const int16_t LEFT_MARGIN = 20;
const int16_t LABEL_VAL_PADDING = 6;

unsigned long lastReadMillis = 0;

// ================= TASKS =======================
void sendSensorData();
void checkAckTimeout();

Task taskSendSensor(SEND_INTERVAL, TASK_FOREVER, &sendSensorData);
Task taskCheckAck(ACK_TIMEOUT, TASK_FOREVER, &checkAckTimeout);

// ================== DISPLAY HELPERS ================
inline int textPixelWidth(const char *s, uint8_t textSize) {
  return strlen(s) * 6 * textSize;
}

void drawValueAt(int16_t x, int16_t y, const char *txt, uint16_t color, uint8_t textSize=2) {
  gfx->startWrite();
  gfx->setTextSize(textSize);
  gfx->setTextColor(color);
  gfx->setCursor(x, y);
  gfx->print(txt);
  gfx->endWrite();
}

inline void clearArea(const Area &a) {
  gfx->startWrite();
  gfx->fillRect(a.x, a.y, a.w, a.h, BG_COLOR);
  gfx->endWrite();
}

void drawStaticBackground(int16_t cx, int16_t cy, int16_t radius)
{
  gfx->fillScreen(BG_COLOR);
  gfx->fillCircle(cx, cy, radius, BG_COLOR);
  gfx->drawCircle(cx, cy, radius - 1, LABEL_COLOR);

  gfx->setTextSize(2);
  gfx->setTextColor(LABEL_COLOR);
  gfx->setCursor(cx - 25, cy - radius + 16);
  gfx->print("NH3");

  gfx->setTextSize(LABEL_TEXTSIZE);
  gfx->setTextColor(LABEL_COLOR);

  int16_t labelX = LEFT_MARGIN;
  int16_t startY = cy - 40;
  int16_t step = 26;
  for (uint8_t i = 0; i < 5; i++) {
    gfx->setCursor(labelX, startY + i * step);
    gfx->print(labelsDisplay[i]);
  }
}

void computeAreas(int16_t cx, int16_t cy)
{
  int16_t labelX = LEFT_MARGIN;
  int16_t startY = cy - 40;
  int16_t step = 26;
  int16_t maxValW = 120;
  int16_t valH = 18;

  int16_t labelW0 = textPixelWidth(labelsDisplay[0], LABEL_TEXTSIZE);
  int16_t valueX0 = labelX + labelW0 + LABEL_VAL_PADDING;
  areaPPM = { valueX0, startY - 2, maxValW, valH + 8 };

  int16_t labelW1 = textPixelWidth(labelsDisplay[1], LABEL_TEXTSIZE);
  int16_t valueX1 = labelX + labelW1 + LABEL_VAL_PADDING;
  areaRs = { valueX1, startY + step - 2, maxValW, valH };

  int16_t labelW2 = textPixelWidth(labelsDisplay[2], LABEL_TEXTSIZE);
  int16_t valueX2 = labelX + labelW2 + LABEL_VAL_PADDING;
  areaRatio = { valueX2, startY + step*2 - 2, maxValW, valH };

  int16_t labelW3 = textPixelWidth(labelsDisplay[3], LABEL_TEXTSIZE);
  int16_t valueX3 = labelX + labelW3 + LABEL_VAL_PADDING;
  areaTWA = { valueX3, startY + step*3 - 2, maxValW, valH };

  int16_t labelW4 = textPixelWidth(labelsDisplay[4], LABEL_TEXTSIZE);
  int16_t valueX4 = labelX + labelW4 + LABEL_VAL_PADDING + 60;
  areaAlert = { valueX4, startY + step*4 - 2, maxValW, valH };
}

void updateAlertDisplay(int alertLevel)
{
  const char *str;
  uint16_t color;
  switch (alertLevel) {
    case 0: str = "SAFE"; color = ALERT_SAFE; break;    // SAFE
    case 1: str = "CAUTION"; color = ALERT_CAUTION; break; // CAUTION
    case 2: str = "WARNING"; color = ALERT_WARNING; break; // WARNING
    case 3: str = "DANGER"; color = ALERT_DANGER; break;   // DANGER
    default: str = "N/A"; color = LABEL_COLOR; break;
  }
  clearArea(areaAlert);
  drawValueAt(areaAlert.x , areaAlert.y + 2, str, color, 2);
}

// ================= MESH / MSG BUILD =================

String buildHelloMessage()
{
    String msg = "HELLO|";
    msg += NODE_ID;
    msg += "|";
    msg += ROOM_NAME;
    msg += "|";
    msg += SENSOR_TYPE;
    Serial.println("Prepared HELLO: " + msg);
    return msg;
}

String prepareNewDataMessage(float ppm)
{
    messageSeq++; // only when new message
    lastSeqString = "seq" + String(messageSeq);

    String msg = "DATA|";
    msg += NODE_ID;
    msg += "|";
    msg += ROOM_NAME;
    msg += "|";
    msg += SENSOR_TYPE;
    msg += "|";
    msg += String(ppm, 2);        // send PPM with 2 decimals
    msg += "|";
    msg += String(millis());
    msg += "|";
    msg += lastSeqString;

    lastMessage = msg;
    lastWasHello = false;
    return msg;
}

String prepareHelloAsLast()
{
    String hello = buildHelloMessage();
    lastMessage = hello;
    lastSeqString = "registered";
    lastWasHello = true;
    return hello;
}

void sendLastMessage()
{
    if (lastMessage.length() == 0)
    {
        Serial.println("No lastMessage to send.");
        return;
    }
    Serial.println("Broadcasting: " + lastMessage);
    mesh.sendBroadcast(lastMessage);
    waitingForAck = true;
    lastAckTime = millis();
    taskCheckAck.enable();
}

void sendFreshData(float ppm)
{
    prepareNewDataMessage(ppm);
    sendLastMessage();
}

// ================= MESH CALLBACKS =================

void receivedCallback(uint32_t from, String &msg)
{
    Serial.println("\nMessage received from: " + String(from));
    Serial.println("  Content: " + msg);

    if (msg.startsWith("ACK|"))
    {
        String parts[5];
        int idx = 0;
        int lastPos = 0;

        for (int i = 0; i < msg.length() && idx < 4; i++)
        {
            if (msg[i] == '|')
            {
                parts[idx++] = msg.substring(lastPos, i);
                lastPos = i + 1;
            }
        }
        if (idx < 4) parts[idx] = msg.substring(lastPos);

        if (parts[0] != "ACK") {
          Serial.println("ACK format mismatch.");
          return;
        }
        if (parts[1].length() == 0 || parts[2].length() == 0) {
          Serial.println("ACK missing fields.");
          return;
        }

        if (parts[1] == NODE_ID)
        {
            if (parts[2] == lastSeqString || (parts[2] == "registered" && lastWasHello))
            {
                Serial.println("ACK valid for this node: " + parts[2]);
                waitingForAck = false;
                retryCount = 0;
                taskCheckAck.disable();
                lastMessage = "";
                lastSeqString = "";
                lastWasHello = false;
            }
            else
            {
                Serial.println("ACK seq didn't match. Received: " + parts[2] + " expected: " + lastSeqString);
            }
        }
        else
        {
            Serial.println("ACK not for this node (id mismatch).");
        }
    }
}

void newConnectionCallback(uint32_t nodeId)
{
    Serial.println("New connection: " + String(nodeId));
    delay(500);
    String hello = prepareHelloAsLast();
    sendLastMessage();
}

void changedConnectionCallback()
{
    Serial.println("Network connection status changed.");
    auto nodeList = mesh.getNodeList();
    Serial.print("NodeList: ");
    for (const auto &nodeId : nodeList)
    {
        Serial.print(String(nodeId) + " ");
    }
    Serial.println();
}

void nodeTimeAdjustedCallback(int32_t offset)
{
    Serial.println("Network time adjusted. Offset: " + String(offset));
}

// ================ SEND / ACK TIMEOUT ================

void sendSensorData()
{
    if (waitingForAck && retryCount < MAX_RETRY)
    {
        Serial.println("Waiting for previous ACK... (retry " + String(retryCount) + ")");
        return;
    }
    else if (waitingForAck && retryCount >= MAX_RETRY)
    {
        Serial.println("Previous send failed after retries. Will attempt new send.");
        waitingForAck = false;
        retryCount = 0;
        taskCheckAck.disable();
    }

    // read latest processed PPM from sensor
    if (!sensor.isWarmedUp()) {
      Serial.println("Sensor warming up - sending skipped.");
      return;
    }

    float ppm = sensor.getPPM();
    if (isnan(ppm)) {
      Serial.println("PPM read error - not sending.");
      return;
    }

    Serial.println("\nSending PPM:");
    Serial.println("  PPM: " + String(ppm, 2));

    // buzzer activation logic based on sensor alert
    AlertLevel alert = sensor.getAlertLevel();
    int alertInt = (int)alert;
    if (alertInt >= 2) { // WARNING or DANGER
      digitalWrite(BUZZER_PIN, HIGH);
      buzzerStartTime = millis();
      buzzerActive = true;
      Serial.println("Buzzer activated (alert level " + String(alertInt) + ")");
    }

    sendFreshData(ppm);
}

void checkAckTimeout()
{
    if (!waitingForAck)
    {
        taskCheckAck.disable();
        return;
    }

    if (millis() - lastAckTime > ACK_TIMEOUT)
    {
        retryCount++;
        Serial.println("ACK not received! Retry " + String(retryCount) + "/" + String(MAX_RETRY));

        if (retryCount >= MAX_RETRY)
        {
            Serial.println("Sending failed after max retries. Resetting state.");
            waitingForAck = false;
            retryCount = 0;
            taskCheckAck.disable();
            lastMessage = "";
            lastSeqString = "";
            lastWasHello = false;
        }
        else
        {
            Serial.println("Resending last message: " + lastMessage);
            mesh.sendBroadcast(lastMessage);
            lastAckTime = millis();
            taskCheckAck.enable();
        }
    }
}

// ================== SETUP =========================
void setup()
{
  Serial.begin(115200);
  Serial.println("\n\n========================================");
  Serial.println("NodeMCU NH3 Sensor Node (merged)");
  Serial.println("  Node ID: " + String(NODE_ID));
  Serial.println("  Room: " + String(ROOM_NAME));
  Serial.println("  Sensor: " + String(SENSOR_TYPE));
  Serial.println("========================================\n");

  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Display init
  delay(200);
  gfx->begin();
  int16_t scr_w = gfx->width();
  int16_t scr_h = gfx->height();
  int16_t cx = scr_w / 2;
  int16_t cy = scr_h / 2;
  int16_t radius = min(scr_w, scr_h) / 2 - 4;

  computeAreas(cx, cy);
  drawStaticBackground(cx, cy, radius);

  // gfx->setTextSize(1);
  // gfx->setTextColor(LABEL_COLOR);
  // gfx->setCursor(6, scr_h - 16);
  // gfx->print("NH3 - mesh broadcast every 5s");

  // Sensor init & auto-calibrate if needed
  sensor.begin();
  if (!sensor.isCalibrated()) {
    Serial.println("Sensor not calibrated, calibrating (auto)...");
    gfx->setTextSize(1);
    gfx->setTextColor(ALERT_CAUTION);
    gfx->setCursor(cx - 40, cy);
    gfx->print("Calibrating R0...");
    sensor.calibrateR0(100, 100); // may block a bit
    delay(200);
    drawStaticBackground(cx, cy, radius);
  } else {
    Serial.print("R0: ");
    Serial.println(sensor.getR0());
  }

  lastReadMillis = millis();

  // Mesh init
  mesh.setDebugMsgTypes(ERROR | STARTUP | CONNECTION);
  mesh.init(MESH_PREFIX, MESH_PASSWORD, &userScheduler, MESH_PORT);
  mesh.setContainsRoot(true);

  mesh.onReceive(&receivedCallback);
  mesh.onNewConnection(&newConnectionCallback);
  mesh.onChangedConnections(&changedConnectionCallback);
  mesh.onNodeTimeAdjusted(&nodeTimeAdjustedCallback);

  Serial.println("MESH network initialized.");

  userScheduler.addTask(taskSendSensor);
  userScheduler.addTask(taskCheckAck);
  taskSendSensor.enable();

  Serial.println("System ready!\n");

  // initial HELLO
  delay(500);
  String hello = prepareHelloAsLast();
  sendLastMessage();
}

// ================== LOOP ==========================
void loop()
{
  mesh.update();

  // display/read loop (non-blocking based on READ_INTERVAL)
  unsigned long now = millis();
  if (now - lastReadMillis >= READ_INTERVAL) {
    lastReadMillis = now;

    // warm-up display
    if (!sensor.isWarmedUp()) {
      unsigned long remaining = sensor.getWarmupRemaining() / 1000;
      char wb[32];
      sprintf(wb, "Warming: %lus", remaining);
      Area warmArea = { 80, (gfx->height()/2) - 10, 120, 16 };
      clearArea(warmArea);
      drawValueAt(warmArea.x, warmArea.y, wb, ALERT_CAUTION, 1);
      Serial.print("Warming... ");
      Serial.print(remaining);
      Serial.println("s");
      return;
    }

    // read processed values
    float ppm = sensor.getPPM();
    float Rs = sensor.getRs();
    float ratio = sensor.getRatio();
    sensor.updateTWA();
    float twa = sensor.getTWA();
    AlertLevel alert = sensor.getAlertLevel();
    int alertInt = (int)alert;

    if (isnan(ppm)) {
      clearArea(areaPPM);
      drawValueAt(areaPPM.x, areaPPM.y + 2, "Sensor Err", ALERT_DANGER, 2);
      Serial.println("Sensor read error");
      return;
    }

    char buf[32];

    // PPM
    if (isnan(prev_ppm) || fabs(ppm - prev_ppm) > 0.01) {
      dtostrf(ppm, 5, 2, buf);
      clearArea(areaPPM);
      drawValueAt(areaPPM.x, areaPPM.y + 2, buf, PPM_COLOR, VAL_TEXTSIZE_PPM);
      prev_ppm = ppm;
    }

    // Rs
    if (isnan(prev_rs) || fabs(Rs - prev_rs) > 1.0) {
      dtostrf(Rs, 6, 2, buf);
      clearArea(areaRs);
      drawValueAt(areaRs.x, areaRs.y + 2, buf, RS_COLOR, VAL_TEXTSIZE_OTHER);
      prev_rs = Rs;
    }

    // Ratio
    if (isnan(prev_ratio) || fabs(ratio - prev_ratio) > 0.01) {
      dtostrf(ratio, 5, 3, buf);
      clearArea(areaRatio);
      drawValueAt(areaRatio.x, areaRatio.y + 2, buf, RATIO_COLOR, VAL_TEXTSIZE_OTHER);
      prev_ratio = ratio;
    }

    // TWA
    if (isnan(prev_twa) || fabs(twa - prev_twa) > 0.01) {
      dtostrf(twa, 5, 2, buf);
      clearArea(areaTWA);
      drawValueAt(areaTWA.x, areaTWA.y + 2, buf, TWA_COLOR, VAL_TEXTSIZE_OTHER);
      prev_twa = twa;
    }

    // Alert
    if (alertInt != prev_alert) {
      updateAlertDisplay(alertInt);
      prev_alert = alertInt;
    }

    // Serial log
    Serial.println(F("--- NH3 Reading ---"));
    Serial.print(F("PPM: ")); Serial.print(ppm, 2); Serial.println(F(" ppm"));
    Serial.print(F("Rs: ")); Serial.print(Rs, 2); Serial.println(F(" Ω"));
    Serial.print(F("Ratio (Rs/R0): ")); Serial.println(ratio, 3);
    Serial.print(F("Alert Level: ")); Serial.println(sensor.getAlertString());
    Serial.print(F("TWA: ")); Serial.print(twa, 2); Serial.println(F(" ppm"));
    Serial.println();
  }

  // buzzer timeout
  if (buzzerActive && (millis() - buzzerStartTime > ALERT_DURATION)) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerActive = false;
    Serial.println("Buzzer deactivated.");
  }
}
