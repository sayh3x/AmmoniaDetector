/* Generate by Alireza Rahimi, date: 2025 December 2
 * ESP32 Gateway (Mother Node) - MESH + SMS System (Dual-core)
 */

#include <Arduino.h>
#include <painlessMesh.h>
#include <EEPROM.h>
#include <Wire.h>
#include <LiquidCrystal.h>
#include "configSIM800L.h"
#include "StatefulGSMLib.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>

// === LEDs ===
#define LED_SIM 33
#define LED_MESH 32

// ============ MESH network settings ============
#define MESH_PREFIX "SensorMesh"
#define MESH_PASSWORD "mesh12345"
#define MESH_PORT 5555
#define OFFLINE_TIME 60000
// ============ LCD1602A settings ============
#define LCD_RS 19
#define LCD_EN 23
#define LCD_D4 14
#define LCD_D5 27
#define LCD_D6 26
#define LCD_D7 25
LiquidCrystal lcd(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);

// ============ EEPROM settings ============
#define EEPROM_SIZE 512
#define NODE_TABLE_ADDR 0

// ============ Whitelist numbers ============
String allowedNumbers[] = {"+98xxxxxxxxxx"};
const int allowedCount = 1;
String alertNumber = "+98xxxxxxxxxx";

// ============ Alert thresholds ============
#define NH3_HIGH 100.0
#define NH3_LOW 60.0
#define HUM_HIGH 80.0
#define HUM_LOW 20.0

int displayIndex = 0;

// ============ Node data structure ============
struct NodeData
{
    char nodeId[10];
    char room[15];
    char sensorType[15];
    float value1;
    float value2;
    unsigned long lastUpdate;
    bool online;
    bool alertSent;
};

// ============ Node table ============
#define MAX_NODES 10
NodeData nodeTable[MAX_NODES];
int nodeCount = 0;

// ============ Variables / RTOS primitives ============
Scheduler userScheduler;
painlessMesh mesh;

// FreeRTOS synchronization
SemaphoreHandle_t nodeMutex = NULL;
QueueHandle_t smsQueueHandle = NULL;

// Task handles
TaskHandle_t meshTaskHandle = NULL;
TaskHandle_t simTaskHandle = NULL;

// FIX 1: استفاده از notification به جای volatile
// هیچ متغیر volatile نداریم - از xTaskNotify استفاده می‌کنیم

// برای ذخیره‌سازی deferred
volatile bool saveNeeded = false;

// ============ SIM800L setup ============
HardwareSerial HSerial1(1);
SIM800L sim800(HSerial1);
bool gsmReady = false;

// ============ SMS queue item ============
struct QueuedSMS
{
    char number[24];
    char message[161];
    bool isPriority; // FIX 5: برای پیام‌های فوری (آلارم)
};

// ============ Timing constants ============
const unsigned long SMS_PROCESS_INTERVAL_MS = 1500;
const unsigned long SAVE_INTERVAL_MS = 5000;
const unsigned long NODE_CHECK_INTERVAL_MS = 30000;    // FIX 3: برای checkNodeStatus
const unsigned long DISPLAY_UPDATE_INTERVAL_MS = 3000; // به‌روزرسانی نمایشگر هر 3 ثانیه
const TickType_t TASK_DELAY_SHORT = pdMS_TO_TICKS(10);

// ============ Forward declarations ============
bool initSIM800_Task();
bool enqueueSMS_FREERTOS(const String &num, const String &msg, bool priority = false);
bool dequeueSMS_FREERTOS(QueuedSMS &out, TickType_t waitTicks);
void processSMS_local(const String &from, const String &msg);
String processCommand_local(String cmd);
int findNode_local(String nodeId);
int addOrUpdateNode_local(String nodeId, String room, String sensorType);
void updateNodeData_local(int idx, float val1, float val2);
void checkAlert_local(int idx);
void checkNodeStatus_local(); // FIX 3
void saveNodeTable_local();
void loadNodeTable_local();
void updateDisplay_local();

// ============ MESH callbacks ============
void receivedCallback(uint32_t from, String &msg)
{
    Serial.println("\n[MESH] Message received from: " + String(from));

    // FIX 1: اطلاع‌رسانی به meshTask برای بلینک LED
    // استفاده از notification (non-blocking, thread-safe)
    if (meshTaskHandle != NULL)
    {
        xTaskNotifyGive(meshTaskHandle);
    }

    // Parse message
    String parts[10];
    int idx = 0;
    int lastPos = 0;

    for (int i = 0; i < msg.length() && idx < 10; i++)
    {
        if (msg[i] == '|')
        {
            parts[idx++] = msg.substring(lastPos, i);
            lastPos = i + 1;
        }
    }
    if (idx < 10)
        parts[idx] = msg.substring(lastPos);

    if (parts[0] == "HELLO")
    {
        String nodeId = parts[1];
        String room = parts[2];
        String sensorType = parts[3];

        if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(200)))
        {
            int nodeIdx = addOrUpdateNode_local(nodeId, room, sensorType);
            xSemaphoreGive(nodeMutex);
        }
        else
        {
            Serial.println("[MESH] Warning: nodeMutex timeout on HELLO");
        }

        String ack = "ACK|" + nodeId + "|registered";
        mesh.sendSingle(from, ack);
    }
    else if (parts[0] == "DATA")
    {
        String nodeId = parts[1];
        String room = parts[2];
        String sensorType = parts[3];
        String values = parts[4];
        String seq = parts[6];

        if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(200)))
        {
            int nodeIdx = findNode_local(nodeId);
            if (nodeIdx < 0)
            {
                nodeIdx = addOrUpdateNode_local(nodeId, room, sensorType);
            }

            float val1 = -999, val2 = -999;
            int commaPos = values.indexOf(',');

            if (commaPos > 0)
            {
                val1 = values.substring(0, commaPos).toFloat();
                val2 = values.substring(commaPos + 1).toFloat();
            }
            else
            {
                val1 = values.toFloat();
            }

            if (nodeIdx >= 0)
            {
                updateNodeData_local(nodeIdx, val1, val2);
            }

            xSemaphoreGive(nodeMutex);
        }
        else
        {
            Serial.println("[MESH] Warning: nodeMutex timeout on DATA");
        }

        String ack = "ACK|" + nodeId + "|" + seq;
        mesh.sendSingle(from, ack);
    }
}

void newConnectionCallback(uint32_t nodeId)
{
    Serial.println("[MESH] New connection: " + String(nodeId));
}

void changedConnectionCallback()
{
    Serial.println("[MESH] Connections changed");
}

void nodeTimeAdjustedCallback(int32_t offset)
{
    Serial.println("[MESH] Time adjusted: " + String(offset));
}

// ============ meshTask (Core 1) ============
void meshTask(void *pvParameters)
{
    Serial.printf("[meshTask] Started on core %d\n", xPortGetCoreID());

    // Initialize MESH
    mesh.setDebugMsgTypes(ERROR | STARTUP | CONNECTION);
    mesh.init(MESH_PREFIX, MESH_PASSWORD, &userScheduler, MESH_PORT);
    mesh.setRoot(true);
    mesh.setContainsRoot(true);

    mesh.onReceive(&receivedCallback);
    mesh.onNewConnection(&newConnectionCallback);
    mesh.onChangedConnections(&changedConnectionCallback);
    mesh.onNodeTimeAdjusted(&nodeTimeAdjustedCallback);

    Serial.println("[meshTask] MESH network started as Root");

    // FIX 2: LED blink state machine
    enum LedState
    {
        LED_OFF,
        LED_BLINK_ON,
        LED_BLINK_OFF
    };
    LedState ledState = LED_OFF;
    unsigned long ledStateStartTime = 0;
    const unsigned long BLINK_ON_TIME = 100;  // LED روشن برای 100ms
    const unsigned long BLINK_OFF_TIME = 100; // LED خاموش برای 100ms

    digitalWrite(LED_MESH, HIGH); // خاموش (فرض: active LOW)

    for (;;)
    {
        // اجرای MESH
        mesh.update();

        // FIX 2: مدیریت LED با state machine (non-blocking)
        unsigned long now = millis();

        switch (ledState)
        {
        case LED_OFF:
            // چک کردن notification برای شروع بلینک
            if (ulTaskNotifyTake(pdTRUE, 0) > 0)
            {
                ledState = LED_BLINK_ON;
                ledStateStartTime = now;
                digitalWrite(LED_MESH, LOW); // روشن
            }
            break;

        case LED_BLINK_ON:
            if (now - ledStateStartTime >= BLINK_ON_TIME)
            {
                ledState = LED_BLINK_OFF;
                ledStateStartTime = now;
                digitalWrite(LED_MESH, HIGH); // خاموش
            }
            break;

        case LED_BLINK_OFF:
            if (now - ledStateStartTime >= BLINK_OFF_TIME)
            {
                ledState = LED_OFF;
                digitalWrite(LED_MESH, HIGH); // اطمینان از خاموش بودن
            }
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(5)); // 5ms delay کافیه
    }
}

// ============ simTask (Core 0) ============
void simTask(void *pvParameters)
{
    Serial.printf("[simTask] Started on core %d\n", xPortGetCoreID());

    // LCD init
    lcd.begin(16, 2);
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("NH3 Gateway");
    lcd.setCursor(0, 1);
    lcd.print("Starting...");
    vTaskDelay(pdMS_TO_TICKS(1000));

    // SIM800L init
    lcd.setCursor(0, 1);
    lcd.print("Init GSM...     ");
    if (!initSIM800_Task())
    {
        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print("SIM800 Error!");
        Serial.println("[simTask] Error: SIM800L not initialized");
        gsmReady = false;
    }
    else
    {
        gsmReady = true;
        lcd.setCursor(0, 1);
        lcd.print("GSM Ready       ");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // Timing variables
    unsigned long lastSMSProcess = 0;
    unsigned long lastSave = 0;
    unsigned long lastNodeCheck = 0;     // FIX 3
    unsigned long lastDisplayUpdate = 0; // برای کنترل به‌روزرسانی نمایشگر
    unsigned long lastLedToggle = 0;

    for (;;)
    {
        unsigned long nowMs = millis();

        // اجرای state machine مودم
        sim800.loop();

        // پردازش SMS ورودی
        if (gsmReady && sim800.sms_available)
        {
            String fromNum = String(sim800.receivedNumber);
            String msg = String(sim800.receivedMessage);
            Serial.println("[simTask] Incoming SMS from: " + fromNum);

            processSMS_local(fromNum, msg);
            sim800.sms_available = false;
        }

        // پردازش صف SMS (هر 1.5 ثانیه)
        if ((nowMs - lastSMSProcess) >= SMS_PROCESS_INTERVAL_MS)
        {
            QueuedSMS q;
            // FIX 5: پیام‌های priority اول پردازش می‌شن
            if (dequeueSMS_FREERTOS(q, 0))
            {
                Serial.println("[simTask] Sending queued SMS to: " + String(q.number));

                if (gsmReady)
                {
                    sim800.sendSMS(String(q.number), String(q.message));
                }
                else
                {
                    Serial.println("[simTask] GSM not ready - SMS dropped");
                }
            }
            lastSMSProcess = nowMs;
        }

        // ====== check any node in 30 second
        if ((nowMs - lastNodeCheck) >= NODE_CHECK_INTERVAL_MS)
        {
            if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(300)))
            {
                checkNodeStatus_local();
                xSemaphoreGive(nodeMutex);
            }
            lastNodeCheck = nowMs;
        }

        // Deferred EEPROM save
        if (saveNeeded && (nowMs - lastSave) >= SAVE_INTERVAL_MS)
        {
            if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(500)))
            {
                saveNodeTable_local();
                saveNeeded = false;
                xSemaphoreGive(nodeMutex);
                Serial.println("[simTask] Node table saved to EEPROM");
            }
            lastSave = nowMs;
        }

        // ==== update LCD ====
        if ((nowMs - lastDisplayUpdate) >= DISPLAY_UPDATE_INTERVAL_MS)
        {
            updateDisplay_local();
            lastDisplayUpdate = nowMs;
        }

        // LED_SIM management
        if (gsmReady)
        {
            digitalWrite(LED_SIM, LOW);
        }
        else
        {
            // Blink if modem is not connected
            if (nowMs - lastLedToggle > 500)
            {
                digitalWrite(LED_SIM, !digitalRead(LED_SIM));
                lastLedToggle = nowMs;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50)); // 50ms delay
    }
}

// ============ Helper: init SIM800 ============
bool initSIM800_Task()
{
    Serial.println("[simTask] Initializing SIM800L...");
    sim800.begin(MODEM_BAUD_RATE, MODEM_RX_PIN, MODEM_TX_PIN,
                 MODEM_PWRKEY_PIN, MODEM_RST_PIN, MODEM_PWR_EXT_PIN);

    unsigned long start = millis();
    const unsigned long timeout = 30000;

    while (millis() - start < timeout)
    {
        sim800.loop();
        int signal = sim800.getSignalStrength();
        if (signal > 0)
        {
            Serial.println("[simTask] SIM800L ready, signal: " + String(signal));
            return true;
        }
        Serial.print(".");
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    Serial.println("\n[simTask] SIM800L timeout!");
    return false;
}

// ============ Queue helpers ============
bool enqueueSMS_FREERTOS(const String &num, const String &msg, bool priority)
{
    if (smsQueueHandle == NULL)
        return false;

    QueuedSMS q;
    memset(&q, 0, sizeof(q));

    num.toCharArray(q.number, sizeof(q.number));

    String trimmedMsg = msg;
    if (trimmedMsg.length() >= (int)sizeof(q.message))
    {
        trimmedMsg = trimmedMsg.substring(0, sizeof(q.message) - 1);
    }
    trimmedMsg.toCharArray(q.message, sizeof(q.message));
    q.isPriority = priority;

    // add roule for first send priority msg
    if (priority)
    {
        if (xQueueSendToFront(smsQueueHandle, &q, pdMS_TO_TICKS(50)) != pdTRUE)
        {
            Serial.println("[SMS Queue] CRITICAL: Priority message dropped!");
            return false;
        }
    }
    else
    {
        if (xQueueSend(smsQueueHandle, &q, pdMS_TO_TICKS(50)) != pdTRUE)
        {
            Serial.println("[SMS Queue] Queue full - message dropped");
            return false;
        }
    }

    return true;
}

bool dequeueSMS_FREERTOS(QueuedSMS &out, TickType_t waitTicks)
{
    if (smsQueueHandle == NULL)
        return false;

    return (xQueueReceive(smsQueueHandle, &out, waitTicks) == pdTRUE);
}

// ============ SMS processing ============
void processSMS_local(const String &from, const String &msg)
{
    // Whitelist check
    bool authorized = false;
    for (int i = 0; i < allowedCount; i++)
    {
        if (from.indexOf(allowedNumbers[i]) >= 0)
        {
            authorized = true;
            break;
        }
    }

    // if (!authorized)
    // {
    //     Serial.println("[simTask] Unauthorized number: " + from);
    //     return;
    // }

    String command = msg;
    command.trim();
    command.toUpperCase();

    Serial.println("[simTask] Processing command: " + command);

    String response = processCommand_local(command);

    if (response.length() > 0)
    {
        enqueueSMS_FREERTOS(alertNumber, response, false);
    }
}

// ============ Command processing ============
String processCommand_local(String cmd)
{
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "HELP")
    {
        return "Commands:\nGET ROOM1\nGET ROOM2\nGET ALL\nSTATUS\nHELP";
    }

    if (cmd == "GET ALL")
    {
        String response = "All Rooms:\n";
        int count = 0;

        if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(300)))
        {
            for (int i = 0; i < nodeCount && count < 5; i++)
            {
                if (nodeTable[i].online)
                {
                    response += String(nodeTable[i].room) + ": ";
                    response += String(nodeTable[i].value1, 1) + "C";

                    if (String(nodeTable[i].sensorType).indexOf("hum") >= 0 ||
                        String(nodeTable[i].sensorType).indexOf("DHT") >= 0)
                    {
                        response += "," + String(nodeTable[i].value2, 1) + "%";
                    }

                    response += "\n";
                    count++;
                }
            }
            xSemaphoreGive(nodeMutex);
        }
        else
        {
            return "System busy";
        }

        if (count == 0)
        {
            return "No online nodes";
        }

        return response;
    }

    // FIX GET ROOM
    if (cmd.startsWith("GET "))
    {
        String roomName = cmd.substring(4);
        roomName.trim();
        roomName.toUpperCase(); // برای مقایسه case-insensitive

        if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(300)))
        {
            for (int i = 0; i < nodeCount; i++)
            {
                String nodeRoom = String(nodeTable[i].room);
                nodeRoom.toUpperCase();

                if (nodeRoom == roomName && nodeTable[i].online)
                {
                    String response = String(nodeTable[i].room) + ":\n";
                    response += "NH3: " + String(nodeTable[i].value1, 1) + "ppm\n";

                    if (String(nodeTable[i].sensorType).indexOf("hum") >= 0 ||
                        String(nodeTable[i].sensorType).indexOf("DHT") >= 0)
                    {
                        response += "Hum: " + String(nodeTable[i].value2, 1) + "%\n";
                    }

                    unsigned long secAgo = (millis() - nodeTable[i].lastUpdate) / 1000;
                    response += String(secAgo) + "s ago";

                    xSemaphoreGive(nodeMutex);
                    return response;
                }
            }
            xSemaphoreGive(nodeMutex);
        }
        else
        {
            return "System busy";
        }

        return "Room not found";
    }

    if (cmd == "STATUS")
    {
        String response = "System:\n";

        if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(300)))
        {
            response += String(nodeCount) + " nodes\n";

            int onlineCount = 0;
            for (int i = 0; i < nodeCount; i++)
            {
                if (nodeTable[i].online)
                    onlineCount++;
            }
            response += String(onlineCount) + " online\n";
            xSemaphoreGive(nodeMutex);
        }
        else
        {
            return "System busy";
        }

        int signal = sim800.getSignalStrength();
        response += "Signal: " + String(signal);

        return response;
    }

    return "Invalid command\nSend HELP";
}

// ============ Node management ============
int findNode_local(String nodeId)
{
    for (int i = 0; i < nodeCount; i++)
    {
        if (String(nodeTable[i].nodeId) == nodeId)
        {
            return i;
        }
    }
    return -1;
}

int addOrUpdateNode_local(String nodeId, String room, String sensorType)
{
    int idx = findNode_local(nodeId);

    if (idx < 0 && nodeCount < MAX_NODES)
    {
        idx = nodeCount++;
        Serial.println("\nNew node registered: " + nodeId);
    }
    else if (idx < 0)
    {
        Serial.println("Error: Node table full!");
        return -1;
    }

    nodeId.toCharArray(nodeTable[idx].nodeId, sizeof(nodeTable[idx].nodeId));
    room.toCharArray(nodeTable[idx].room, sizeof(nodeTable[idx].room));
    sensorType.toCharArray(nodeTable[idx].sensorType, sizeof(nodeTable[idx].sensorType));
    nodeTable[idx].online = true;
    nodeTable[idx].lastUpdate = millis();
    nodeTable[idx].alertSent = false;

    Serial.println("  Room: " + room + ", Sensor: " + sensorType);

    saveNeeded = true;
    return idx;
}

void updateNodeData_local(int idx, float val1, float val2)
{
    if (idx < 0 || idx >= nodeCount)
        return;

    nodeTable[idx].value1 = val1;
    nodeTable[idx].value2 = val2;
    nodeTable[idx].lastUpdate = millis();
    nodeTable[idx].online = true;

    Serial.println("Data updated: " + String(nodeTable[idx].room) +
                   " T:" + String(val1, 1));

    checkAlert_local(idx);
    saveNeeded = true;
}

void checkAlert_local(int idx)
{
    if (nodeTable[idx].alertSent)
        return;

    bool alert = false;
    String alertMsg = "ALERT!\n" + String(nodeTable[idx].room) + ":\n";

    float nh3 = nodeTable[idx].value1;
    // float hum = nodeTable[idx].value2;

    if (nh3 > NH3_HIGH)
    {
        alert = true;
        alertMsg += "High NH3: " + String(nh3, 1) + "ppm\n";
    }
    else if (nh3 < NH3_LOW)
    {
        alert = true;
        alertMsg += "Low NH3: " + String(nh3, 1) + "ppm\n";
    }

    // if (hum != -999)
    // {
    //     if (hum > HUM_HIGH)
    //     {
    //         alert = true;
    //         alertMsg += "High hum: " + String(hum, 1) + "%\n";
    //     }
    //     else if (hum < HUM_LOW)
    //     {
    //         alert = true;
    //         alertMsg += "Low hum: " + String(hum, 1) + "%";
    //     }
    // }

    if (alert)
    {
        Serial.println("ALERT: " + alertMsg);
        // SETD Alert with priority
        if (enqueueSMS_FREERTOS(alertNumber, alertMsg, true))
        {
            nodeTable[idx].alertSent = true;
            saveNeeded = true;
        }
    }
}

// Checking Node Status
void checkNodeStatus_local()
{
    unsigned long now = millis();
    bool changed = false;

    for (int i = 0; i < nodeCount; i++)
    {
        if (nodeTable[i].online)
        {
            // if node not send data in Time of OFFLINE_TIME set offline
            if (now - nodeTable[i].lastUpdate > OFFLINE_TIME)
            {
                nodeTable[i].online = false;
                Serial.println("Node offline: " + String(nodeTable[i].room));

                // system say node is offline
                String offlineMsg = "Node OFFLINE:\n" + String(nodeTable[i].room);
                enqueueSMS_FREERTOS(alertNumber, offlineMsg, true);

                changed = true;
            }
        }
    }

    if (changed)
    {
        saveNeeded = true;
    }
}

// ============ EEPROM ============
void saveNodeTable_local()
{
    EEPROM.put(NODE_TABLE_ADDR, nodeTable);
    EEPROM.put(NODE_TABLE_ADDR + sizeof(nodeTable), nodeCount);
    EEPROM.commit();
}

void loadNodeTable_local()
{
    EEPROM.get(NODE_TABLE_ADDR, nodeTable);
    EEPROM.get(NODE_TABLE_ADDR + sizeof(nodeTable), nodeCount);

    if (nodeCount > MAX_NODES || nodeCount < 0)
    {
        nodeCount = 0;
        Serial.println("Node table empty/corrupted - initialized");
    }
    else
    {
        Serial.println(String(nodeCount) + " nodes loaded from EEPROM");
    }
}

// ============ Display update ============
void updateDisplay_local()
{
    NodeData snapshot;
    bool hasSnapshot = false;

    if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(200)))
    {
        if (nodeCount > 0)
        {
            if (displayIndex >= nodeCount)
                displayIndex = 0;

            snapshot = nodeTable[displayIndex];
            displayIndex++;
            hasSnapshot = true;
        }
        xSemaphoreGive(nodeMutex);
    }
    else
    {
        return; // mutex busy, skip
    }

    lcd.clear();

    if (!hasSnapshot)
    {
        lcd.setCursor(0, 0);
        lcd.print("No Nodes");
        lcd.setCursor(0, 1);
        lcd.print("Connected");
        return;
    }

    // Line 1: Room name + status
    lcd.setCursor(0, 0);
    String roomStr = String(snapshot.room);
    if (roomStr.length() > 10)
        roomStr = roomStr.substring(0, 10);

    lcd.print(roomStr);

    // Pad to 10 chars
    for (int i = roomStr.length(); i < 10; i++)
    {
        lcd.print(" ");
    }

    lcd.print(snapshot.online ? " [ON]" : "[OFF]");

    // Line 2: Sensor data
    lcd.setCursor(0, 1);

    String sensorStr = String(snapshot.sensorType);
    if (sensorStr.indexOf("hum") >= 0 || sensorStr.indexOf("DHT") >= 0)
    {
        lcd.print("T:");
        lcd.print(snapshot.value1, 1);
        lcd.print("C H:");
        lcd.print((int)snapshot.value2);
        lcd.print("%");
    }
    else
    {
        lcd.print("NH3: ");
        lcd.print(snapshot.value1, 1);
        lcd.print("ppm");
    }
}

// ============ Setup ============
void setup()
{
    Serial.begin(115200);
    delay(500);

    Serial.println("\n\n========================================");
    Serial.println("NH3 Gateway - Dual Core");
    Serial.println("========================================\n");

    // LED pins
    pinMode(LED_SIM, OUTPUT);
    pinMode(LED_MESH, OUTPUT);
    digitalWrite(LED_SIM, HIGH);
    digitalWrite(LED_MESH, HIGH);

    // EEPROM init
    EEPROM.begin(EEPROM_SIZE);

    // Create mutex
    nodeMutex = xSemaphoreCreateMutex();
    if (nodeMutex == NULL)
    {
        Serial.println("[FATAL] Failed to create nodeMutex!");
        while (1)
        {
            delay(1000);
        }
    }

    // Create SMS queue
    smsQueueHandle = xQueueCreate(10, sizeof(QueuedSMS)); // update sms queue to 10 message
    if (smsQueueHandle == NULL)
    {
        Serial.println("[FATAL] Failed to create smsQueue!");
        while (1)
        {
            delay(1000);
        }
    }

    // Load node table
    if (xSemaphoreTake(nodeMutex, pdMS_TO_TICKS(1000)))
    {
        loadNodeTable_local();
        xSemaphoreGive(nodeMutex);
    }

    // add stack size
    BaseType_t ok;

    ok = xTaskCreatePinnedToCore(
        meshTask,
        "meshTask",
        16384, // 16KB stack ( added )
        NULL,
        2, // priority
        &meshTaskHandle,
        1); // core 1

    if (ok != pdPASS)
    {
        Serial.println("[FATAL] meshTask creation failed!");
        while (1)
        {
            delay(1000);
        }
    }

    ok = xTaskCreatePinnedToCore(
        simTask,
        "simTask",
        12288, // 12KB stack ( added )
        NULL,
        2,
        &simTaskHandle,
        0); // core 0

    if (ok != pdPASS)
    {
        Serial.println("[FATAL] simTask creation failed!");
        while (1)
        {
            delay(1000);
        }
    }

    Serial.println("\n[Setup] Tasks started successfully");
    Serial.println("Core 0: SIM800L + LCD + SMS");
    Serial.println("Core 1: MESH network\n");
}

void loop()
{
    // Any task processed in DualCore
    vTaskDelay(pdMS_TO_TICKS(1000));
}
