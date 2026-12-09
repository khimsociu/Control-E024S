/**
 * @file esp32_dual_relay_sensor.ino
 * @brief Điều khiển 2 Relay (GPIO 4, GPIO 19) và Cảm biến từ NC (GPIO 16)
 */
#include <dtg.h>
#include <Arduino.h>
#include <string.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#include "driver/gpio.h"
#include "secrect.h"

// 3) Định nghĩa chân phần cứng
const int relay1pin = 4;   // Relay 1 (Kích HIGH trong 1s rồi về LOW)
const int relay2pin = 19;  // Relay 2 (Kích HIGH trong 1s rồi về LOW)
const int sensorpin = 16;  // Cảm biến từ MC52 (NC) trên GPIO 16

// --- Nghe log cua thu vien DTG de biet khi Hub day cau hinh (full_sync) ---
class LogTap : public Stream {
 public:
  volatile bool cfgSync = false;

  size_t write(uint8_t c) override {
    Serial.write(c);
    if (c == '\n') {
      line[len] = '\0';
      if (strstr(line, "apply desired") || strstr(line, "action=full_sync")) {
        cfgSync = true;
      }
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = (char)c;
    }
    return 1;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override { Serial.flush(); }

 private:
  char line[200];
  size_t len = 0;
};

LogTap logTap;
DtgWiFi dtg(projectid, gwalias, mqttuser, mqttpass, clientid);

// --- Quản lý xung relay ---
unsigned long pulsetimer1 = 0;
bool pulseactive1 = false;
unsigned long pulsetimer2 = 0;
bool pulseactive2 = false;
const unsigned long pulsedurationms = 1000;
int lastpinstate1 = LOW;
int lastpinstate2 = LOW;
 
// --- Chống nhiễu cảm biến MC52 ---
unsigned long lastsensortime = 0;
const unsigned long sensordebouncems = 50;
int lastconfirmedstate = -1;

// --- Gửi định kỳ ---
unsigned long lastUplinkTime = 0;
const unsigned long uplinkInterval = 5000;

// --- Chặn lệnh cũ từ Hub sau khi vừa kết nối ---
bool wasConnected = false;
unsigned long connectedAt = 0;
const unsigned long ignoreAfterConnectMs = 5000;
bool wasArmed = false;
 
// Doc gia tri thu vien DTG da ghi (thanh ghi output), ke ca khi chan dang o che do INPUT
inline int latchLevel(int pin) {
  return (REG_READ(GPIO_OUT_REG) >> pin) & 1;
}

// KHOA chan o LOW: thu vien co ghi gi cung khong ra duoc chan that
void releasePin(int pin) {
  gpio_set_level((gpio_num_t)pin, 0);
  pinMode(pin, OUTPUT);
  gpio_hold_en((gpio_num_t)pin);
}
 
// MO KHOA: xoa gia tri cu (van dang khoa) roi moi nha khoa, chan ra LOW sach
void drivePin(int pin) {
  digitalWrite(pin, LOW);
  gpio_hold_dis((gpio_num_t)pin);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

void setup() {
  // Khoa 2 chan relay o LOW ngay lap tuc, truoc ca khi bat Wi-Fi
  releasePin(relay1pin);
  releasePin(relay2pin);

  Serial.begin(115200);
  delay(300);

  pinMode(sensorpin, INPUT_PULLUP);
 
  dtg.setLogStream(&Serial);
  dtg.begin(wifissid, wifipass);

  dtg.enableHubCmd();
  dtg.enablePlatformFeatures();

  releasePin(relay1pin);
  releasePin(relay2pin);

  lastconfirmedstate = digitalRead(sensorpin);
}

void loop() {
  dtg.run();

  unsigned long currentmillis = millis();
 
  // ==========================================
  // THEO DÕI KẾT NỐI HUB
  // ==========================================
  bool nowConnected = dtg.connected();
  if (nowConnected && !wasConnected) {
    connectedAt = currentmillis;
    Serial.println("[DTG] Vua ket noi - bo qua lenh cu trong 5s");
  }
  if (!nowConnected && wasConnected) {
    Serial.println("[DTG] MAT KET NOI - khoa relay");
  }
  wasConnected = nowConnected;

  bool relayArmed = nowConnected && (currentmillis - connectedAt >= ignoreAfterConnectMs);
 
  // ==========================================
  // GỬI ĐỊNH KỲ TRẠNG THÁI CẢM BIẾN
  // ==========================================
  if (nowConnected && (currentmillis - lastUplinkTime >= uplinkInterval)) {
    lastUplinkTime = currentmillis;
    lastconfirmedstate = digitalRead(sensorpin);
    dtg.publish("sensorpin", (int)lastconfirmedstate);
  }

  // ==========================================
  // RELAY 1 & 2
  // ==========================================
  if (!relayArmed) {
    // Ghi log neu thu vien DTG vua ghi lenh cu vao chan (de biet nguyen nhan)
    if (latchLevel(relay1pin)) Serial.println("[RELAY1] Bo qua lenh cu tu Hub");
    if (latchLevel(relay2pin)) Serial.println("[RELAY2] Bo qua lenh cu tu Hub");
 
    // Giu 2 chan bi khoa o LOW (lam moi moi vong lap de chac chan)
    releasePin(relay1pin);
    releasePin(relay2pin);
    pulseactive1 = false;
    pulseactive2 = false;
    lastpinstate1 = LOW;
    lastpinstate2 = LOW;
    wasArmed = false;
  } else {
    // Vua mo khoa: chuyen 2 chan sang OUTPUT (gia tri dang la LOW)
    if (!wasArmed) {
      drivePin(relay1pin);
      drivePin(relay2pin);
      lastpinstate1 = LOW;
      lastpinstate2 = LOW;
      wasArmed = true;
      Serial.println("[RELAY] Da mo khoa - san sang nhan lenh");
    }
 
    // ----- Relay 1 (xung 1s) -----
    if (pulseactive1) {
      if (currentmillis - pulsetimer1 >= pulsedurationms) {
        digitalWrite(relay1pin, LOW);
        pulseactive1 = false;
        lastpinstate1 = LOW;
      }
    } else {
      int cur1 = latchLevel(relay1pin);
      if (cur1 == HIGH && lastpinstate1 == LOW) {
        pulsetimer1 = currentmillis;
        pulseactive1 = true;
      }
      lastpinstate1 = cur1;
    }
 
    // ----- Relay 2 (xung 1s) -----
    if (pulseactive2) {
      if (currentmillis - pulsetimer2 >= pulsedurationms) {
        digitalWrite(relay2pin, LOW);
        pulseactive2 = false;
        lastpinstate2 = LOW;
      }
    } else {
      int cur2 = latchLevel(relay2pin);
      if (cur2 == HIGH && lastpinstate2 == LOW) {
        pulsetimer2 = currentmillis;
        pulseactive2 = true;
      }
      lastpinstate2 = cur2;
    }
  }
 
  // ==========================================
  // CẢM BIẾN: PUBLISH NGAY KHI THAY ĐỔI
  // ==========================================
  int readingsensor = digitalRead(sensorpin);

  if (readingsensor != lastconfirmedstate) {
    if (currentmillis - lastsensortime > sensordebouncems) {
      lastconfirmedstate = readingsensor;
      lastsensortime = currentmillis;

      if (dtg.connected()) {
        dtg.publish("sensorpin", (int)lastconfirmedstate);
      }

      Serial.print("[MC52] Trang thai thay doi: ");
      Serial.println(lastconfirmedstate);
    }
  } else {
    lastsensortime = currentmillis;
  }
}