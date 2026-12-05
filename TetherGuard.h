#pragma once

#include <Arduino.h>

// Bien tro day dan: ADC1 GPIO34, ESP32 classic, do phan giai 12-bit.
// Chi ap dung he so gioi han toc do trong NAVIGATION (TetherModePolicy.h).
// Canh bao: ADC=0 cung co the la dut day/cham GND; khong duoc coi day la
// mach bao ve an toan doc lap. Khong bo nut dung khan cap va day quick-release.
class TetherGuard {
 public:
  enum State : uint8_t {
    NORMAL = 0,
    SLOW = 1,
    STOP = 2,
    SENSOR_FAULT = 3  // Giu enum cho tuong thich giao thuc, khong tao tu nguong >600.
  };

  // Nguong ADC do nguoi dung yeu cau, bao gom ca hai dau moi khoang.
  static constexpr int NORMAL_MAX = 450;       // 0..400: x1.00
  static constexpr int SLOW_MAX = 600;         // 401..600: x0.70
  static constexpr int SATURATED_ADC = 4090;  // Gan 4095: STOP khoa den khi reset
  static constexpr uint32_t RELEASE_MS = 500; // Nha day on dinh moi cho chay lai

  explicit TetherGuard(uint8_t adcPin = 34) : pin_(adcPin) {}

  void begin() {
    pinMode(pin_, INPUT);
    analogReadResolution(12);
    // Giu nguyen attenuation cua firmware da hieu chinh truoc do.
    raw_ = analogRead(pin_);
    filtered_ = static_cast<float>(raw_);
    saturatedLatched_ = (raw_ >= SATURATED_ADC);
    state_ = STOP;  // Khoi dong dung truoc, doi mau ADC on dinh.
    changed_ = false;
    releaseSince_ = 0;
    lastSampleMs_ = millis();
  }

  // Goi nhanh trong loop() - KHONG dung delay(), khong tac dong PID/encoder.
  void update() {
    changed_ = false;
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - lastSampleMs_) < 10U) return;
    lastSampleMs_ = now;

    raw_ = analogRead(pin_);
    filtered_ = 0.65f * filtered_ + 0.35f * static_cast<float>(raw_);

    // Day do tang cao, bao gom 4095, luon STOP ngay lap tuc.
    // 4095 bat thuong tung xuat hien thuc te: luu khoa STOP cho den khi
    // nguoi dung KIEM TRA PHAN CUNG va khoi dong lai ESP32.
    if (raw_ >= SATURATED_ADC) saturatedLatched_ = true;
    if (saturatedLatched_ || raw_ > SLOW_MAX) {
      setState(STOP);
      releaseSince_ = 0;
      return;
    }

    if (state_ == STOP) {
      // Sau STOP: ADC phai nam trong 0..600 lien tuc >=500 ms de nhan lai lenh.
      if (releaseSince_ == 0U) releaseSince_ = now;
      if (static_cast<uint32_t>(now - releaseSince_) >= RELEASE_MS) {
        setState(raw_ <= NORMAL_MAX ? NORMAL : SLOW);
        releaseSince_ = 0;
      }
      return;
    }

    if (raw_ > NORMAL_MAX) {
      // Tang tu 400 sang 401: gioi han x0.70 ngay, khong can bo loc tre.
      setState(SLOW);
      releaseSince_ = 0;
      return;
    }

    // Tu SLOW ve NORMAL: cho 500ms de chong nhap nhay tai nguong 400/401.
    if (state_ == SLOW) {
      if (releaseSince_ == 0U) releaseSince_ = now;
      if (static_cast<uint32_t>(now - releaseSince_) >= RELEASE_MS) {
        setState(NORMAL);
        releaseSince_ = 0;
      }
    } else {
      releaseSince_ = 0;
    }
  }

  State state() const { return state_; }
  bool changed() const { return changed_; }
  uint32_t lastSampleMs() const { return lastSampleMs_; }
  int raw() const { return raw_; }
  int filtered() const { return static_cast<int>(filtered_ + 0.5f); }
  bool saturatedLatched() const { return saturatedLatched_; }

  float speedFactor() const {
    if (state_ == NORMAL) return 1.0f;
    if (state_ == SLOW) return 0.70f;
    return 0.0f;  // STOP/SENSOR_FAULT: zero motor commands.
  }

  const char* stateName() const {
    switch (state_) {
      case NORMAL: return "NORMAL";
      case SLOW: return "SLOW";
      case STOP: return "STOP";
      case SENSOR_FAULT: return "SENSOR_FAULT";
    }
    return "UNKNOWN";
  }

 private:
  void setState(State next) {
    if (next != state_) {
      state_ = next;
      changed_ = true;
    }
  }

  uint8_t pin_;
  int raw_ = 0;
  float filtered_ = 0.0f;
  State state_ = STOP;
  bool changed_ = false;
  bool saturatedLatched_ = false;
  uint32_t lastSampleMs_ = 0;
  uint32_t releaseSince_ = 0;
};
