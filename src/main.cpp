#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include <BleMouse.h>
#include "esp_system.h"     // for esp_base_mac_addr_set

// ---------------- Hardware setup ----------------
#define LEFT_BUTTON_PIN 4
#define SDA_PIN 21
#define SCL_PIN 22

MPU6050 mpu;
BleMouse bleMouse("AirMouse", "ESP32", 100);

// --------------- Tunable parameters --------------
const float GYRO_SCALE = 0.0010;   // rad/s -> pixelso
const float SMOOTHING  = 1.55f;    // 0=raw, 1=very smooth
const int   DEAD_ZONE  = 0.5;        // pixels; lower = more responsive

// BLE safety
const unsigned long REPORT_INTERVAL    = 12;    // ms (limit ~80 reports/sec)
unsigned long lastReport               = 0;
const unsigned long RECONNECT_INTERVAL = 5000;  // ms
unsigned long lastReconnectCheck       = 0;

// ------------ Functions --------------------------
void ensureBleConnected() {
    unsigned long now = millis();
    if (now - lastReconnectCheck < RECONNECT_INTERVAL) return;
    lastReconnectCheck = now;

    if (!bleMouse.isConnected()) {
        Serial.println("BLE lost, restarting advertising...");
        bleMouse.end();
        delay(200);
        bleMouse.begin();
    }
}

// safe read wrapper to avoid I²C spam
bool safeGetMotion6(int16_t* ax, int16_t* ay, int16_t* az,
                    int16_t* gx, int16_t* gy, int16_t* gz) {
    const uint8_t MPU_ADDR = MPU6050_ADDRESS_AD0_LOW;
    if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) {
        static unsigned long lastErr = 0;
        if (millis() - lastErr > 1000) {
            Serial.println("I2C read failed");
            lastErr = millis();
        }
        return false;
    }
    mpu.getMotion6(ax, ay, az, gx, gy, gz);
    return true;
}

// -------------------- Setup ----------------------
void setup() {
    Serial.begin(115200);

    // Set a static BLE MAC (locally administered 02:xx:xx...)
    uint8_t customMac[6] = {0x02, 0x1A, 0x11, 0xAC, 0xEF, 0x55};
    esp_base_mac_addr_set(customMac);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);    // 100 kHz for stability

    mpu.initialize();
    Serial.println(mpu.testConnection() ?
                   "MPU6050 connected" : "MPU6050 connection failed");

    bleMouse.begin();
    pinMode(LEFT_BUTTON_PIN, INPUT_PULLUP);

    Serial.print("Static BLE MAC: ");
    for (int i = 0; i < 6; i++) { 
        if(i) Serial.print(":"); 
        Serial.printf("%02X", customMac[i]); 
    }
    Serial.println();
}

// -------------------- Loop -----------------------
void loop() {
    ensureBleConnected();
    if (!bleMouse.isConnected()) { delay(5); return; }

    int16_t ax, ay, az, gx, gy, gz;
    if (!safeGetMotion6(&ax, &ay, &az, &gx, &gy, &gz)) {
        delay(10);
        return;
    }

    // Gyro to pixels
    float dx =  gx * GYRO_SCALE;
    float dy = gy * GYRO_SCALE;   // flipped for natural motion

    // Exponential smoothing
    static float avgDx = 0, avgDy = 0;
    avgDx = avgDx * (1.0f - SMOOTHING) + dx * SMOOTHING;
    avgDy = avgDy * (1.0f - SMOOTHING) + dy * SMOOTHING;

    // Dead-zone filter
    int moveX = (fabs(avgDx) < DEAD_ZONE) ? 0 : (int)avgDx;
    int moveY = (fabs(avgDy) < DEAD_ZONE) ? 0 : (int)avgDy;

    // Rate-limited BLE move
    if (moveX || moveY) {
        unsigned long now = millis();
        if (now - lastReport >= REPORT_INTERVAL) {
            bleMouse.move(moveX, moveY);
            lastReport = now;
        }
    }

    // --- Single / double click & long-press detection ---
    static unsigned long lastClickTime = 0;
    static int clickCount = 0;
    static bool buttonPrev = HIGH;
    static unsigned long buttonPressStart = 0;
    const unsigned long dblThresh = 500;
    const unsigned long longPressTime = 10000; // 10 se

    bool buttonNow = digitalRead(LEFT_BUTTON_PIN);

    // Detect button press start for long press
    if (buttonPrev == HIGH && buttonNow == LOW) {
        buttonPressStart = millis();
        unsigned long now = millis();
        clickCount = (now - lastClickTime < dblThresh) ? clickCount + 1 : 1;
        lastClickTime = now;
    }

    // Long press reset
    if (buttonNow == LOW && (millis() - buttonPressStart >= longPressTime)) {
        Serial.println("Button held 10 sec. Resetting ESP32...");
        delay(200);
        ESP.restart();
    }

    // Button released actions
    if (buttonPrev == LOW && buttonNow == HIGH) {
        if (clickCount == 2) { 
            bleMouse.click(MOUSE_RIGHT); 
            clickCount = 0; 
        }
        buttonPressStart = 0; // reset long press counter
    }

    // Single click after dblThresh timeout
    if (clickCount == 1 && millis() - lastClickTime > dblThresh) {
        bleMouse.click(MOUSE_LEFT);
        clickCount = 0;
    }

    buttonPrev = buttonNow;

    Serial.printf("dx:%.1f dy:%.1f L:%d\n", avgDx, avgDy, buttonNow);
    delay(5);
}
