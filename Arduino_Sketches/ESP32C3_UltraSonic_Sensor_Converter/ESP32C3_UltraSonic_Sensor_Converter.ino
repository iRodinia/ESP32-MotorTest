#include <Arduino.h>
#include <WiFi.h>

// ==================== 调试与功能宏配置 ====================
#define ENABLE_DEBUG 0

#if ENABLE_DEBUG
  #define DEBUG_PRINT(...)   Serial.print(__VA_ARGS__)
  #define DEBUG_PRINTLN(...) Serial.println(__VA_ARGS__)
  #define DEBUG_PRINTF(...)  Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(...)
  #define DEBUG_PRINTLN(...)
  #define DEBUG_PRINTF(...)
#endif

// ==================== 引脚与外设定义 ====================
const int PIN_TRIG = 4;
const int PIN_ECHO = 3;

// 针对 ESP32-C3 Super mini 的板载 LED
#define LED_PIN 8
bool led_state = false;

// 与 PX4 连接的硬件串口 (Serial1)
#define PX4_SERIAL_TX_PIN 7
#define PX4_SERIAL_RX_PIN 6
HardwareSerial Px4Serial(1);

// FreeRTOS 句柄
QueueHandle_t distanceQueue = nullptr;
TaskHandle_t triggerTaskHandle = nullptr;
TaskHandle_t telemetryTaskHandle = nullptr;

volatile int64_t echoRiseTime = 0;

// ==================== 中断服务函数 ====================
void IRAM_ATTR echoIsrHandler() {
    int level = digitalRead(PIN_ECHO);
    int64_t now = esp_timer_get_time();

    if (level == HIGH) {
        echoRiseTime = now;
    } else {
        if (echoRiseTime > 0) {
            uint32_t pulseDurationUs = (uint32_t)(now - echoRiseTime);
            echoRiseTime = 0;

            uint16_t distCm = 0;
            if (pulseDurationUs >= 150 && pulseDurationUs < 30000) {
                distCm = (uint16_t)((pulseDurationUs * 10) / 575);
            } else {
                distCm = 0; 
            }

            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            xQueueSendFromISR(distanceQueue, &distCm, &xHigherPriorityTaskWoken);
            if (xHigherPriorityTaskWoken) {
                portYIELD_FROM_ISR();
            }
        }
    }
}

// ==================== 任务1：传感器触发任务 ====================
void triggerTask(void *pvParameters) {
    while (true) {
        int64_t now = esp_timer_get_time();

        if (echoRiseTime > 0 && (now - echoRiseTime) > 50000) {
            echoRiseTime = 0;
            DEBUG_PRINTLN("[WARN] Echo 下降沿丢失，已强制复位状态机");
        }

        digitalWrite(PIN_TRIG, LOW);
        delayMicroseconds(50);
        digitalWrite(PIN_TRIG, HIGH);

        vTaskDelay(pdMS_TO_TICKS(80));
    }
}

// ==================== 任务2：数据发送任务 ====================
void telemetryTask(void *pvParameters) {
    uint16_t distCm = 0;
    uint8_t tfminiPacket[9] = {0x59, 0x59, 0, 0, 0, 0, 0, 0, 0};
    uint32_t lastLedToggle = 0;

    while (true) {
        bool dataReceived = (xQueueReceive(distanceQueue, &distCm, pdMS_TO_TICKS(150)) == pdTRUE);
        
        if (!dataReceived) {
            distCm = 0; // 超时无数据，强制置0进入保护逻辑
        }

        uint16_t outDist = distCm;
        uint16_t strength = 100;

        if (outDist == 0 || outDist > 450) {
            outDist = 450;
            strength = 0;
        }

        tfminiPacket[2] = outDist & 0xFF;
        tfminiPacket[3] = (outDist >> 8) & 0xFF;
        tfminiPacket[4] = strength & 0xFF;
        tfminiPacket[5] = (strength >> 8) & 0xFF;
        tfminiPacket[6] = 0x00;
        tfminiPacket[7] = 0x00;

        uint16_t checksum = 0;
        for (int i = 0; i < 8; i++) {
            checksum += tfminiPacket[i];
        }
        tfminiPacket[8] = checksum & 0xFF;

        Px4Serial.write(tfminiPacket, sizeof(tfminiPacket));

        // --- LED 状态指示逻辑 ---
        uint32_t currentMillis = millis();
        uint32_t blinkInterval = dataReceived ? 100 : 500; // 正常接收时100ms快闪，超时无数据时500ms慢闪

        if (currentMillis - lastLedToggle >= blinkInterval) {
            led_state = !led_state;
            // 注意：Super mini 的板载 LED 通常是低电平点亮 (LOW = ON)
            digitalWrite(LED_PIN, led_state ? HIGH : LOW);
            lastLedToggle = currentMillis;
        }

        #if ENABLE_DEBUG
        if (dataReceived && strength > 0) {
            DEBUG_PRINTF("[OK] 目标距离: %3d cm | 强度: %3d | 原始测量值: %3d cm\n", outDist, strength, distCm);
        } else {
            DEBUG_PRINTF("[OUT] 超出量程/未检测到物体 | 保持发送默认值: %d cm\n", outDist);
        }
        #endif
    }
}

// ==================== 主配置程序 ====================
void setup() {
    WiFi.mode(WIFI_OFF);
    btStop();

    // 初始化 LED
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH); // 默认熄灭

    #if ENABLE_DEBUG
    Serial.begin(115200);
    delay(1000); 
    DEBUG_PRINTLN("\n=== ESP32-C3 超声波转接模块启动 ===");
    #endif

    Px4Serial.begin(115200, SERIAL_8N1, PX4_SERIAL_RX_PIN, PX4_SERIAL_TX_PIN);

    pinMode(PIN_TRIG, OUTPUT);
    digitalWrite(PIN_TRIG, HIGH); 

    pinMode(PIN_ECHO, INPUT_PULLDOWN); 
    attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoIsrHandler, CHANGE);

    distanceQueue = xQueueCreate(2, sizeof(uint16_t));

    xTaskCreate(triggerTask, "TriggerTask", 3072, nullptr, 3, &triggerTaskHandle);
    xTaskCreate(telemetryTask, "TelemetryTask", 3072, nullptr, 2, &telemetryTaskHandle);

    DEBUG_PRINTLN("[INFO] 系统任务已启动，进入正常工作模式");
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}