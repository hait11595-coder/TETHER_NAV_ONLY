/*
  ROS2_CONTROL V1 VARIANT: DATA telemetry 20 Hz (50 ms). PID/FF, encoder, IMU compensation and watchdog logic retained.
  T7_MDD3A_BNO055_Raspberry.ino — MOT FILE DUY NHAT
  ESP32-WROOM / ESP32 Dev Module, Arduino-ESP32 core 3.x.
  Thu vien: Adafruit BNO055, Adafruit Unified Sensor, Adafruit BusIO.
  Wire va driver/pulse_cnt.h co san trong goi ESP32.

  CAU HINH XE
  - Tam hai banh: 19.4 cm = 0.194 m (da xac nhan).
  - Duong kinh banh: 6.5 cm; encoder 1320 counts/vong, quadrature 4x.
  - Motor trai A/B: 27/13 (M2); motor phai A/B: 25/26 (M1).
  - Encoder trai A/B: 18/19; encoder phai A/B: 32/33.
  - BNO055 SDA=21, SCL=22, dia chi 0x28.
  - Quay trai: gyro Z duong; quay phai: gyro Z am.

  CACH DOC
  1..7: cau hinh phan cung, PID, bu IMU, bao ve.
  A: du lieu; B: phan cung; C: toc do/FF/PID/stall; D: bu IMU;
  E: vong motor; F: doc IMU; G: serial; H: setup va loop.
  Chi can sua cac thong so trong phan cau hinh dau file.

  LUONG DIEU KHIEN
  Raspberry gui target L/R -> ramp -> bu gyro -> FF + PID -> PWM.
  Encoder -> tinh toc do -> loc -> phan hoi PID.
  IMU khong sua count encoder. EKF van chay tren Raspberry Pi.
  Task motor 50 Hz rieng; task IMU rieng de I2C khong chan motor.

  GIAO TIEP USB SERIAL: 115200 baud, giu thu tu truong cua bo Python cu.
  @HELLO#                    mo phien, khong tu xoa loi da chot
  @HB,SEQ#                   Pi gui moi 100 ms; timeout 500 ms
  @CMD,SEQ,L,R#              m/s; gui moi 100 ms; timeout 350 ms
  @STOP,SEQ#                 dung motor
  @CLEAR,SEQ#                xoa loi khi da dung va du dieu kien
  @IMU_ON# / @IMU_OFF#       bat/tat luong IMU cho Pi
  @IMU_STATUS#               khao sat 10 Hz, tung dong, khong can HB
  @DIAG#                     trang thai mot lan
  @COMP_ON# / @COMP_OFF#     bat/tat bu khi da dung
  @HOLD_ON# / @HOLD_OFF#     bat/tat giu huong khi da dung

  @DATA,ms,countL,countR,speedL,speedR,pwmL,pwmR,targetL,targetR#
  @IMU,ms,valid,qw,qx,qy,qz,gx,gy,gz,ax,ay,az,calib#
  Gyro rad/s, gia toc tuyen tinh m/s^2, quaternion thu tu w,x,y,z.
  @DIAG,ms,fault,configReady,imuReady,compOn,holdOn,holding,
        omegaCmd,omegaImu,omegaEncoder,yawError,trim,effectiveL,effectiveR,txDropped#
  DIAG thuc te la mot khung lien tuc, khong xuong dong giua khung.

  TEST VA KHOI DONG
  - Mac dinh bu gyro BAT, giu huong doan di thang BAT.
  - Test tren gia ke: ENABLE_IMU_COMPENSATION=false; IMU van doc duoc.
  - Test bu tren mat dat: dat lai true va nap lai.
  - Pi: wheel_base=0.194; chi motor_node duoc mo cong USB serial.
  - Khi compOn=1: configReady va imuReady phai bang 1.
  - Neu co loi: dung publisher CMD, giu motor_node chay, goi service
    ros2 service call /mission/recover std_srvs/srv/Trigger '{}'
    Cho mission PAUSED, sau do bam Resume. success=True chi la nhan yeu cau.
  - Ma loi: 1 HB, 2 CMD, 4/8 stall L/R, 16 IMU, 32 encoder,
    64 vong motor tre, 128 khoi tao phan cung, 256 cau hinh.

  KIEM TRA: da doi chieu logic voi ban nhieu file va test phep tinh C++
  tren may tinh; chua build toan bo bang Arduino toolchain/chay tren xe.
  FF/PI lay tu anh bo chinh he so tren giao dien; giu huong duoc bat.
  Can danh gia tren xe co tai, dac biet dau gyro Z va huong re thuc te.
*/
#include <Arduino.h>
#include "TetherGuard.h"  // ADC1 GPIO34
#include "TetherModePolicy.h"  // Explicit launch phase; Mapping ignores tether
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <esp_arduino_version.h>
#include <driver/pulse_cnt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <stdarg.h>
#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Select Arduino-ESP32 core 3.x (ESP32 Dev Module)."
#endif
#if !CONFIG_IDF_TARGET_ESP32
#error "This pin map is for classic ESP32-WROOM-32, not ESP32-S3."
#endif

// 1. CHAN NOI DAY: mang [0] la trai, [1] la phai.
#define SDA_PIN 21
#define SCL_PIN 22
constexpr uint8_t IMU_ADDR = 0x28;
constexpr int MOTOR_A[2] = {27, 25}, MOTOR_B[2] = {13, 26};
constexpr int ENC_A[2] = {18, 33}, ENC_B[2] = {19, 32};
// Only new pin; all previous motor/encoder/I2C pins remain unchanged.
constexpr uint8_t TETHER_ADC_PIN = 34;
static TetherGuard tether(TETHER_ADC_PIN);
// 2. BANH XE VA ENCODER: don vi met, PCNT giai ma 4x.
const float WHEEL_DIAMETER = 0.065f;
const float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER;

const float ENCODER_PPR = 11.0f;
const float GEAR_RATIO = 30.0f;
const float COUNTS_PER_WHEEL_REV = ENCODER_PPR * 4.0f * GEAR_RATIO;

const float MAX_TARGET_SPEED = 0.40f;

// Tien phai cho count duong; chi doi dau sau khi test tung banh.
const int ENCODER_LEFT_SIGN = +1;
const int ENCODER_RIGHT_SIGN = +1;
const int MOTOR_LEFT_SIGN = +1;
const int MOTOR_RIGHT_SIGN = +1;

// 3. CHU KY, LOC TOC DO VA TANG TOC
const unsigned long PID_PERIOD_MS = 20;
const unsigned long TELEMETRY_PERIOD_MS = 50;
const unsigned long HEARTBEAT_TIMEOUT_MS = 500;
const float INTEGRAL_LIMIT = 1.0f;

const float SPEED_FILTER_ALPHA = 0.30f;

const float MAX_TARGET_ACCEL = 0.30f;

// 4. FEED-FORWARD: PWM nen. PID bu phan sai so con lai.
const int FF_MIN_PWM = 13;
const int FF_MAX_PWM = 255;
const float FF_START_SPEED = 0.02f;
const float FF_FULL_SPEED = 0.40f;

const float FF_PWM_AT_START_L = 18.0f;
const float FF_PWM_AT_FULL_L = 97.0f;

const float FF_PWM_AT_START_R = 17.0f;
const float FF_PWM_AT_FULL_R = 108.0f;
const float TARGET_DEADZONE = 0.005f;

// 5. PI: he so theo anh tuner, Kd=0. Xac minh bang test tren san co tai.
float Kp_L = 450.0f;
float Ki_L = 5.0f;
float Kd_L = 0.0f;

float Kp_R = 350.0f;
float Ki_R = 6.0f;
float Kd_R = 0.0f;

const int MOTOR_SIGN[2] = {MOTOR_LEFT_SIGN, MOTOR_RIGHT_SIGN};
const int ENC_SIGN[2] = {ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN};

// 6. BU IMU
// Khoang cach tam hai banh = 19.4 cm, ban da xac nhan.
// Quay phai: gyro Z am. Quay trai: gyro Z duong.
// De test banh tren gia ke: doi ENABLE_IMU_COMPENSATION thanh false.
// IMU van duoc doc va gui ve Pi khi bu tat.
const bool ENABLE_IMU_COMPENSATION = true;
// Giu moc huong sau 300 ms di thang; tu nha khi Pi lenh re.
const bool ENABLE_HEADING_HOLD = true;
const float WHEEL_BASE_M = 0.194f;

const int IMU_YAW_AXIS = 2;

const int IMU_YAW_SIGN = +1;
const bool IMU_MOUNT_CONFIRMED = true;

const float GYRO_BIAS_RAD_S = 0.0f;

const float YAW_RATE_KP = 0.40f;
const float HEADING_KP = 0.80f;
const float MAX_HEADING_RATE = 0.15f;
const float MAX_WHEEL_TRIM = 0.03f;
const float MAX_TRIM_ACCEL = 0.10f;
const float STRAIGHT_RATE_EPS = 0.01f;
const unsigned long HOLD_ENTER_MS = 300;
// 7. BAO VE: khong bo heartbeat, CMD timeout hay stall.
const float STALL_TARGET_THRESHOLD = 0.06f;
const float STALL_SPEED_THRESHOLD = 0.01f;
const unsigned long STALL_TIMEOUT_MS = 1500;
const float MAX_SPEED = MAX_TARGET_SPEED;
const uint32_t HB_MS = HEARTBEAT_TIMEOUT_MS, CMD_MS = 350, IMU_STALE_MS = 100;
const uint32_t PWM_HZ = 18000;
const uint32_t F_HB = 1, F_CMD = 2, F_STALL_L = 4, F_STALL_R = 8;
const uint32_t F_IMU = 16, F_ENCODER = 32, F_LATE = 64, F_HW = 128, F_CONFIG = 256;

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);
// ============================================================
// A. DU LIEU CHUNG VA KHAI BAO HAM
// ============================================================
// Types and explicit prototypes avoid Arduino auto-prototype ordering issues.
struct ImuSample {
  uint32_t ms = 0;
  bool valid = false;
  float q[4] = {0, 0, 0, 0};
  float g[3] = {0, 0, 0}, a[3] = {0, 0, 0};
  uint8_t calib = 0;
};
struct ControlData {
  uint32_t ms = 0;
  int64_t count[2] = {0, 0};
  float speed[2] = {0, 0};
  float target[2] = {0, 0};
  int pwm[2] = {0, 0};
  float effective[2] = {0, 0};
  float omegaCmd = 0, omegaImu = 0, omegaEncoder = 0, yawError = 0, trim = 0;
  bool holding = false;
};
struct SharedState {
  bool connected = false, active = false, clear = false;
  bool clearHeartbeatOnly = false;
  bool compensation = ENABLE_IMU_COMPENSATION,
       heading = ENABLE_IMU_COMPENSATION &&
                 ENABLE_HEADING_HOLD; // Rate compensation and straight heading hold on by default
  uint32_t hb = 0, cmd = 0, fault = 0, stopEpoch = 0;
  float target[2] = {0, 0};
  ImuSample imu;
  ControlData data;
  uint8_t tetherState = TetherGuard::STOP;
  TetherRunMode tetherMode = TETHER_MODE_UNSET;  // Mandatory Pi mode handshake
  int tetherAdc = 0;
  float tetherFactor = 0.0f;
  uint32_t tetherSampleMs = 0;
};
static SharedState shared;
static portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
static pcnt_unit_handle_t encoder[2] = {nullptr, nullptr};
static bool motorReady = false;
static uint32_t txDropped = 0;
static bool imuStream = false, diagStream = false;
static bool imuSurvey = false; // Standalone 10Hz Serial Monitor survey
static uint32_t imuSurveyTime = 0;
static float clip(float x, float lo, float hi);
static SharedState snapshot();
static bool imuFresh(const ImuSample &s, uint32_t now);
static void tx(const char *fmt, ...);
static bool readRegs(uint8_t reg, uint8_t *dst, size_t n);
static bool writeReg(uint8_t reg, uint8_t val);
static int16_t signed16(const uint8_t *b);
static bool encoderSetup(int i);
static void setMotor(int i, int pwm);
static void controlTask(void *);
static void imuTask(void *);
static bool parseU32(const char *s, uint32_t &v);
static bool parseFloat(const char *s, float &v);
struct YawState {
  float yaw = 0, reference = 0, trim = 0;
  uint32_t straightSince = 0;
  int direction = 0;
  bool holding = false, waiting = false;
};
static bool configReady();
static bool imuReady(const ImuSample &s, uint32_t now);
static float wrapAngle(float angle);
static void yawTargets(YawState &state, float rawL, float rawR, float rampL, float rampR,
                       float omega, float dt, uint32_t now, float wheelBase, bool useHeading,
                       ControlData &out);
static void sendStatus();
static void sendImu(bool newline);
static void sendDiagnostics();
static void frame(char *s);
static void readSerialBounded();

// ============================================================
// B. HAM HO TRO VA PHAN CUNG MOTOR / PCNT
// ============================================================
static float clip(float x, float lo, float hi) {
  return fminf(hi, fmaxf(lo, x));
}
static SharedState snapshot() {
  portENTER_CRITICAL(&stateMux);
  SharedState s = shared;
  portEXIT_CRITICAL(&stateMux);
  return s;
}
static bool imuFresh(const ImuSample &s, uint32_t now) {
  return s.valid && uint32_t(now - s.ms) <= IMU_STALE_MS;
}
static void tx(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0 || n >= int(sizeof(buf)) || Serial.availableForWrite() < n) {
    ++txDropped;
    return;
  }
  Serial.write(reinterpret_cast<const uint8_t *>(buf), n);
}
static void setMotor(int i, int pwm) {
  if (!motorReady)
    return;
  pwm = int(clip(float(pwm), -255, 255)) * MOTOR_SIGN[i];
  // Disable the opposite direction first, including during reversals.
  if (pwm > 0) {
    ledcWrite(MOTOR_B[i], 0);
    ledcWrite(MOTOR_A[i], pwm);
  } else {
    ledcWrite(MOTOR_A[i], 0);
    ledcWrite(MOTOR_B[i], -pwm);
  }
}
static bool encoderSetup(int i) {
  pcnt_unit_config_t uc = {};
  uc.low_limit = -30000;
  uc.high_limit = 30000;
  uc.flags.accum_count = 1;
  if (pcnt_new_unit(&uc, &encoder[i]) != ESP_OK)
    return false;
  pcnt_glitch_filter_config_t filter = {};
  filter.max_glitch_ns = 3000;
  if (pcnt_unit_set_glitch_filter(encoder[i], &filter) != ESP_OK)
    return false;
  for (int c = 0; c < 2; c++) {
    pcnt_chan_config_t cc = {};
    cc.edge_gpio_num = c ? ENC_B[i] : ENC_A[i];
    cc.level_gpio_num = c ? ENC_A[i] : ENC_B[i];
    pcnt_channel_handle_t ch = nullptr;
    if (pcnt_new_channel(encoder[i], &cc, &ch) != ESP_OK)
      return false;
    if (pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                     PCNT_CHANNEL_EDGE_ACTION_DECREASE) != ESP_OK)
      return false;
    if (pcnt_channel_set_level_action(
            ch, c ? PCNT_CHANNEL_LEVEL_ACTION_INVERSE : PCNT_CHANNEL_LEVEL_ACTION_KEEP,
            c ? PCNT_CHANNEL_LEVEL_ACTION_KEEP : PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK)
      return false;
  }
  // Both limits must be watch points for the driver's overflow accumulator.
  if (pcnt_unit_add_watch_point(encoder[i], -30000) != ESP_OK ||
      pcnt_unit_add_watch_point(encoder[i], 30000) != ESP_OK)
    return false;
  pinMode(ENC_A[i], INPUT_PULLUP);
  pinMode(ENC_B[i], INPUT_PULLUP);
  return pcnt_unit_enable(encoder[i]) == ESP_OK &&
         pcnt_unit_clear_count(encoder[i]) == ESP_OK && pcnt_unit_start(encoder[i]) == ESP_OK;
}
// ============================================================
// C. TOC DO ENCODER, RAMP, FF, PID VA STALL
// ============================================================
float calculateSpeed(int64_t deltaCount, float dt) {
  if (dt <= 0.0f)
    return 0.0f;

  float revolutions = ((float)deltaCount) / COUNTS_PER_WHEEL_REV;

  float distance = revolutions * WHEEL_CIRCUMFERENCE;

  return distance / dt;
}

float rampTarget(float current, float target, float dt) {
  if (dt <= 0.0f)
    return current;

  float maxStep = MAX_TARGET_ACCEL * dt;

  if (target > current + maxStep)
    return current + maxStep;

  if (target < current - maxStep)
    return current - maxStep;

  return target;
}

float calculateFeedForwardPWM(float targetSpeed, float pwmAtStart, float pwmAtFull) {
  float absTarget = fabsf(targetSpeed);

  if (absTarget < FF_START_SPEED)
    return 0.0f;

  float t = (absTarget - FF_START_SPEED) / (FF_FULL_SPEED - FF_START_SPEED);

  t = constrain(t, 0.0f, 1.0f);

  float pwm = pwmAtStart + t * (pwmAtFull - pwmAtStart);

  pwm = constrain(pwm, (float)FF_MIN_PWM, (float)FF_MAX_PWM);

  return (targetSpeed >= 0.0f) ? pwm : -pwm;
}

float applyTargetDeadzone(float targetSpeed) {
  return (fabs(targetSpeed) < TARGET_DEADZONE) ? 0.0f : targetSpeed;
}

float computePID(float target, float actual, float &integral, float &previousError, float Kp,
                 float Ki, float Kd, float dt) {
  if (dt <= 0.0f)
    return 0.0f;

  // Target zero = hard controller reset.
  if (fabsf(target) < 0.001f) {
    integral = 0.0f;
    previousError = 0.0f;
    return 0.0f;
  }

  float error = target - actual;

  integral += error * dt;

  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float derivative = (error - previousError) / dt;

  previousError = error;

  float output = Kp * error + Ki * integral + Kd * derivative;

  return constrain(output, -255.0f, 255.0f);
}

bool updateStallProtection(float target, float actual, unsigned long now,
                           unsigned long &startTime, bool &fault) {
  if (fabsf(target) < STALL_TARGET_THRESHOLD || fabsf(actual) >= STALL_SPEED_THRESHOLD) {
    startTime = 0;
    fault = false;
    return false;
  }

  if (startTime == 0)
    startTime = now;

  if (now - startTime >= STALL_TIMEOUT_MS) {
    fault = true;
    return true;
  }

  return false;
}

// ============================================================
// D. BU TOC DO QUAY VA GIU HUONG
// ============================================================
static bool configReady() {
  return isfinite(WHEEL_BASE_M) && WHEEL_BASE_M > 0.0f && IMU_MOUNT_CONFIRMED &&
         IMU_YAW_AXIS >= 0 && IMU_YAW_AXIS < 3 && (IMU_YAW_SIGN == 1 || IMU_YAW_SIGN == -1) &&
         isfinite(GYRO_BIAS_RAD_S);
}
static bool imuReady(const ImuSample &s, uint32_t now) {
  return imuFresh(s, now) && ((s.calib >> 4) & 3) == 3;
}
static float wrapAngle(float angle) {
  return remainderf(angle, 2.0f * PI);
}
// Pure yaw layer: receives speed commands and measured body yaw rate.
// Positive omega is LEFT/CCW; positive trim slows L and accelerates R.
static void yawTargets(YawState &state, float rawL, float rawR, float rampL, float rampR,
                       float omega, float dt, uint32_t now, float wheelBase, bool useHeading,
                       ControlData &out) {
  out.effective[0] = rampL;
  out.effective[1] = rampR;
  if (wheelBase <= 0 || !isfinite(wheelBase) || dt <= 0 || !isfinite(omega)) {
    state = YawState{};
    return;
  }
  const float omegaRaw = (rawR - rawL) / wheelBase;
  const float omegaCmd = (rampR - rampL) / wheelBase;
  const float meanRaw = (rawL + rawR) * 0.5f;
  const int dir = meanRaw > 0.01f ? 1 : (meanRaw < -0.01f ? -1 : 0);
  state.yaw = wrapAngle(state.yaw + omega * dt);
  const bool straight = useHeading && dir != 0 && fabsf(omegaRaw) < STRAIGHT_RATE_EPS &&
                        fabsf(omegaCmd) < STRAIGHT_RATE_EPS;
  if (!straight || dir != state.direction) {
    state.holding = false;
    state.waiting = false;
    state.reference = state.yaw;
  }
  state.direction = dir;
  if (straight && !state.holding) {
    if (!state.waiting) {
      state.waiting = true;
      state.straightSince = now;
    }
    if (uint32_t(now - state.straightSince) >= HOLD_ENTER_MS) {
      state.reference = state.yaw;
      state.holding = true;
    }
  }
  const float error = state.holding ? wrapAngle(state.reference - state.yaw) : 0;
  const float headingRate = clip(HEADING_KP * error, -MAX_HEADING_RATE, MAX_HEADING_RATE);
  // Heading requests a yaw rate; gyro feedback corrects rate error.
  const float correction = headingRate + YAW_RATE_KP * (omegaCmd + headingRate - omega);
  // Reduce authority near zero. At full wheel speed, available headroom may be zero.
  const float moving = fmaxf(fabsf(rampL), fabsf(rampR));
  const float limit = fminf(MAX_WHEEL_TRIM, 0.25f * moving);
  const float lo = fmaxf(-limit, fmaxf(rampL - MAX_SPEED, -MAX_SPEED - rampR));
  const float hi = fminf(limit, fminf(rampL + MAX_SPEED, MAX_SPEED - rampR));
  const float desired = clip(0.5f * wheelBase * correction, lo, hi);
  state.trim += clip(desired - state.trim, -MAX_TRIM_ACCEL * dt, MAX_TRIM_ACCEL * dt);
  state.trim = clip(state.trim, lo, hi);
  if (moving < TARGET_DEADZONE)
    state.trim = 0;
  out.effective[0] = rampL - state.trim;
  out.effective[1] = rampR + state.trim;
  out.omegaCmd = omegaCmd;
  out.omegaImu = omega;
  out.yawError = error;
  out.trim = state.trim;
  out.holding = state.holding;
}

// Motor task alone writes PWM. Serial and I2C cannot block this task directly.
// ============================================================
// E. VONG DIEU KHIEN MOTOR 50 HZ
// ============================================================
static void controlTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  int64_t previousUs = esp_timer_get_time();
  uint32_t previousCount[2] = {0, 0}, seenStop = 0;
  int64_t totals[2] = {0, 0};
  float ramp[2] = {0, 0}, speed[2] = {0, 0}, integral[2] = {0, 0}, previousError[2] = {0, 0};
  unsigned long stallMs[2] = {0, 0};
  bool stallFlag[2] = {false, false};
  bool filterInitialized = false;
  YawState yaw;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(PID_PERIOD_MS));
    const int64_t us = esp_timer_get_time();
    const float dt = (us - previousUs) * 1e-6f;
    previousUs = us;
    const uint32_t now = millis();
    SharedState s = snapshot();
    uint32_t newFault = 0;
    if (s.stopEpoch != seenStop) {
      seenStop = s.stopEpoch;
      ramp[0] = ramp[1] = 0;
      integral[0] = integral[1] = 0;
      previousError[0] = previousError[1] = 0;
      stallMs[0] = stallMs[1] = 0;
      yaw = YawState{};
    }
    bool countsOK = true;
    for (int i = 0; i < 2; i++) {
      int count = 0;
      if (pcnt_unit_get_count(encoder[i], &count) != ESP_OK) {
        newFault |= F_ENCODER;
        countsOK = false;
        continue;
      }
      const uint32_t diff = uint32_t(count) - previousCount[i];
      previousCount[i] = uint32_t(count);
      int64_t delta = diff <= INT32_MAX ? int64_t(diff) : int64_t(diff) - 4294967296LL;
      delta *= ENC_SIGN[i];
      totals[i] += delta;
      const float raw = calculateSpeed(delta, dt);
      speed[i] = filterInitialized
                     ? SPEED_FILTER_ALPHA * raw + (1.0f - SPEED_FILTER_ALPHA) * speed[i]
                     : raw;
    }
    if (countsOK)
      filterInitialized = true;
    if (s.connected && uint32_t(now - s.hb) > HB_MS)
      newFault |= F_HB;
    if (s.active && uint32_t(now - s.cmd) > CMD_MS)
      newFault |= F_CMD;
    if (s.active && s.compensation && !configReady())
      newFault |= F_CONFIG;
    if (s.active && s.compensation && !imuReady(s.imu, now))
      newFault |= F_IMU;
    if (s.active && (dt > 0.10f || dt <= 0))
      newFault |= F_LATE;
    // Fast motor-side tether stop: bypass all motion paths if ADC is stale or pulled.
    // This does not alter incoming Pi commands, encoder counts or existing PI gains.
    const bool tetherFresh = s.tetherSampleMs != 0U &&
      uint32_t(now - s.tetherSampleMs) <= 150U;
    const float tetherFactor = tetherDriveFactor(s.tetherMode, s.tetherFactor, tetherFresh);
    const bool tetherStop = tetherFactor <= 0.001f;
    bool allow = s.connected && s.active && !s.fault && !newFault && !s.clear && !tetherStop;
    ControlData d;
    d.ms = now;
    for (int i = 0; i < 2; i++) {
      d.count[i] = totals[i];
      d.speed[i] = speed[i];
      d.target[i] = s.target[i];
    }
    if (allow) {
      // Both wheels scale equally; preserve steering curvature and PID loop.
      const float guardedL = s.target[0] * tetherFactor;
      const float guardedR = s.target[1] * tetherFactor;
      ramp[0] = rampTarget(ramp[0], guardedL, dt);
      ramp[1] = rampTarget(ramp[1], guardedR, dt);
      d.effective[0] = ramp[0];
      d.effective[1] = ramp[1];
      if (s.compensation) {
        const float omega = IMU_YAW_SIGN * s.imu.g[IMU_YAW_AXIS] - GYRO_BIAS_RAD_S;
        yawTargets(yaw, guardedL, guardedR, ramp[0], ramp[1], omega, dt, now,
                   WHEEL_BASE_M, s.heading, d);
      } else
        yaw = YawState{};
      if (WHEEL_BASE_M > 0)
        d.omegaEncoder = (speed[1] - speed[0]) / WHEEL_BASE_M;
      for (int i = 0; i < 2; i++) {
        const float target = applyTargetDeadzone(d.effective[i]);
        const int pid = int(computePID(target, speed[i], integral[i], previousError[i],
                                       i ? Kp_R : Kp_L, i ? Ki_R : Ki_L, i ? Kd_R : Kd_L, dt));
        const int ff =
            int(calculateFeedForwardPWM(target, i ? FF_PWM_AT_START_R : FF_PWM_AT_START_L,
                                        i ? FF_PWM_AT_FULL_R : FF_PWM_AT_FULL_L));
        d.pwm[i] = int(clip(float(pid + ff), -255, 255));
        if (target == 0) {
          d.pwm[i] = 0;
          integral[i] = 0;
          previousError[i] = 0;
        }
        if (updateStallProtection(target, speed[i], now, stallMs[i], stallFlag[i]))
          newFault |= i ? F_STALL_R : F_STALL_L;
      }
    }
    if (!allow || newFault) {
      for (int i = 0; i < 2; i++) {
        d.pwm[i] = 0;
        d.effective[i] = 0;
        ramp[i] = 0;
        integral[i] = 0;
        previousError[i] = 0;
        stallMs[i] = 0;
        stallFlag[i] = false;
      }
      yaw = YawState{};
      d.trim = 0;
      d.holding = false;
    }
    setMotor(0, d.pwm[0]);
    setMotor(1, d.pwm[1]);
    portENTER_CRITICAL(&stateMux);
    shared.fault |= newFault;
    if (newFault) {
      shared.active = false;
      shared.target[0] = shared.target[1] = 0;
    }
    if (newFault & F_HB)
      shared.connected = false;
    if (s.clear) {
      shared.active = false;
      shared.target[0] = shared.target[1] = 0;
      shared.clear = false;
      if ((!s.clearHeartbeatOnly || shared.fault == F_HB) &&
          !newFault && shared.connected && uint32_t(now - shared.hb) <= HB_MS &&
          (!shared.compensation || (configReady() && imuReady(shared.imu, now))) &&
          fabsf(speed[0]) < 0.01f && fabsf(speed[1]) < 0.01f &&
          !(shared.fault & (F_HW | F_ENCODER)))
        shared.fault = 0;
    }
    shared.data = d;
    portEXIT_CRITICAL(&stateMux);
  }
}
// ============================================================
// F. DOC BNO055 RIENG, KHONG CHAN VONG MOTOR
// ============================================================
static bool readRegs(uint8_t reg, uint8_t *dst, size_t n) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom(IMU_ADDR, n, true) != n) {
    while (Wire.available())
      Wire.read();
    return false;
  }
  for (size_t i = 0; i < n; i++)
    dst[i] = uint8_t(Wire.read());
  return true;
}
static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static int16_t signed16(const uint8_t *b) {
  return int16_t(uint16_t(b[0]) | (uint16_t(b[1]) << 8));
}
static void imuTask(void *) {
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(10);
  bool ready = bno.begin(OPERATION_MODE_IMUPLUS);
  if (ready) {
    bno.setMode(OPERATION_MODE_CONFIG);
    // Explicitly select m/s^2, degrees/s, Celsius, Windows orientation convention.
    ready = writeReg(0x3B, 0x00);
    bno.setMode(OPERATION_MODE_IMUPLUS);
    delay(50);
    uint8_t units = 255, mode = 0;
    ready = ready && readRegs(0x3B, &units, 1) && units == 0 && readRegs(0x3D, &mode, 1) &&
            (mode & 15) == 8;
  }
  ImuSample sample;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    uint8_t bytes[26], status[6];
    bool ok = false;
    // 0x14..0x2D: gyro, Euler (unused), quaternion, linear acceleration.
    // 0x35..0x3A: calibration through system error.
    if (ready && readRegs(0x14, bytes, sizeof(bytes)) &&
        readRegs(0x35, status, sizeof(status))) {
      for (int i = 0; i < 3; i++) {
        sample.g[i] = signed16(bytes + 2 * i) * (3.14159265359f / (180.0f * 16.0f));
        sample.a[i] = signed16(bytes + 20 + 2 * i) / 100.0f;
      }
      float norm = 0;
      for (int i = 0; i < 4; i++) {
        sample.q[i] = signed16(bytes + 12 + 2 * i) / 16384.0f;
        norm += sample.q[i] * sample.q[i];
      }
      ok = norm > 0.8f && norm < 1.2f && status[4] == 5 && status[5] == 0;
      if (ok) {
        float inv = 1.0f / sqrtf(norm);
        for (float &q : sample.q)
          q *= inv;
        sample.ms = millis();
        sample.calib = status[0];
      }
    }
    sample.valid = ok;
    portENTER_CRITICAL(&stateMux);
    shared.imu = sample;
    portEXIT_CRITICAL(&stateMux);
  }
}
// ============================================================
// G. GIAO TIEP SERIAL VOI RASPBERRY PI
// ============================================================
static bool parseU32(const char *s, uint32_t &v) {
  if (!s || !*s)
    return false;
  uint64_t n = 0;
  for (const char *p = s; *p; p++) {
    if (*p < '0' || *p > '9')
      return false;
    n = n * 10 + (*p - '0');
    if (n > UINT32_MAX)
      return false;
  }
  v = uint32_t(n);
  return true;
}
static bool parseFloat(const char *s, float &v) {
  if (!s || !*s)
    return false;
  errno = 0;
  char *end = nullptr;
  v = strtof(s, &end);
  return end != s && *end == 0 && errno != ERANGE && isfinite(v);
}

static void sendStatus() {
  const SharedState s = snapshot();
  // Exact old STATUS field order and representation.
  tx("@STATUS,%s,%.3f,%.3f,%.3f,%.3f,%d,%d,%lu#", s.connected ? "CONNECTED" : "DISCONNECTED",
     s.target[0], s.target[1], s.data.speed[0], s.data.speed[1], s.data.pwm[0], s.data.pwm[1],
     (unsigned long)millis());
}
static void sendImu(bool newline) {
  const SharedState s = snapshot();
  const ImuSample &m = s.imu;
  tx("@IMU,%lu,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%u#%s",
     (unsigned long)m.ms, int(imuFresh(m, millis())), m.q[0], m.q[1], m.q[2], m.q[3], m.g[0],
     m.g[1], m.g[2], m.a[0], m.a[1], m.a[2], unsigned(m.calib), newline ? "\r\n" : "");
}
static void sendDiagnostics() {
  const SharedState s = snapshot();
  const ControlData &d = s.data;
  const float w = IMU_YAW_AXIS >= 0 && IMU_YAW_AXIS < 3
                      ? IMU_YAW_SIGN * s.imu.g[IMU_YAW_AXIS] - GYRO_BIAS_RAD_S
                      : 0;
  tx("@DIAG,%lu,%lu,%d,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%lu#",
     (unsigned long)d.ms, (unsigned long)s.fault, int(configReady()),
     int(imuReady(s.imu, millis())), int(s.compensation), int(s.heading), int(d.holding),
     d.omegaCmd, w, d.omegaEncoder, d.yawError, d.trim, d.effective[0], d.effective[1],
     (unsigned long)txDropped);
}
static void frame(char *s) {
  char *part[6] = {s};
  int n = 1;
  for (char *p = s; *p; p++)
    if (*p == ',') {
      if (n == 6) {
        tx("@ERROR,FORMAT#");
        return;
      }
      *p = 0;
      part[n++] = p + 1;
    }
  const uint32_t now = millis();
  SharedState v = snapshot();
  if (n == 1 && !strcmp(part[0], "HELLO")) {
    portENTER_CRITICAL(&stateMux);
    shared.connected = true;
    shared.active = false;
    shared.clear = false;
    shared.target[0] = shared.target[1] = 0;
    shared.hb = now;
    shared.tetherMode = TETHER_MODE_UNSET; // Never carry mode from earlier launch.
    ++shared.stopEpoch;
    portEXIT_CRITICAL(&stateMux);
    imuSurvey = false;
    imuStream = diagStream = false;
    tx("@ESP32_READY#");
    return;
  }
  // STOP works even when disconnected. SEQ is an echoed request ID, as in old code.
  uint32_t seq = 0;
  if (n == 2 && !strcmp(part[0], "STOP") && parseU32(part[1], seq)) {
    portENTER_CRITICAL(&stateMux);
    shared.active = false;
    shared.target[0] = shared.target[1] = 0;
    ++shared.stopEpoch;
    portEXIT_CRITICAL(&stateMux);
    tx("@ACK,STOP,%lu#", (unsigned long)seq);
    return;
  }
  if (n == 1 && !strcmp(part[0], "STATUS")) {
    sendStatus();
    return;
  }
  if (n == 1 && !strcmp(part[0], "DIAG")) {
    sendDiagnostics();
    return;
  }
  if (n == 1 && !strcmp(part[0], "IMU_STATUS")) {
    imuSurvey = true;
    imuStream = false;
    imuSurveyTime = now;
    sendImu(true);
    return;
  }
  if (n == 1 && !strcmp(part[0], "IMU_OFF")) {
    const bool wasSurvey = imuSurvey;
    imuSurvey = false;
    imuStream = false;
    tx("@ACK,IMU_OFF#%s", wasSurvey ? "\r\n" : "");
    return;
  }
  if (!v.connected) {
    tx("@ERROR,NOT_CONNECTED#");
    return;
  }
  // Existing USB owner selects Mapping/Navigation only while stationary.
  // Reasserting the same mode is permitted during motion (idempotent).
  if (n == 2 && !strcmp(part[0], "MODE")) {
    const TetherRunMode requested = !strcmp(part[1], "NAVIGATION")
      ? TETHER_MODE_NAVIGATION
      : (!strcmp(part[1], "MAPPING") ? TETHER_MODE_MAPPING : TETHER_MODE_UNSET);
    if (requested == TETHER_MODE_UNSET) {
      tx("@ERROR,MODE_VALUE#");
      return;
    }
    if (requested != v.tetherMode &&
        (v.active || fabsf(v.data.speed[0]) >= 0.01f ||
         fabsf(v.data.speed[1]) >= 0.01f ||
         v.data.pwm[0] != 0 || v.data.pwm[1] != 0)) {
      tx("@ERROR,STOP_FIRST#");
      return;
    }
    portENTER_CRITICAL(&stateMux);
    if (shared.tetherMode != requested) {
      shared.tetherMode = requested;
      shared.active = false;
      shared.target[0] = shared.target[1] = 0;
      ++shared.stopEpoch;
    }
    portEXIT_CRITICAL(&stateMux);
    tx("@ACK,MODE,%s#", part[1]);
    return;
  }
  if (n == 1) {
    if (!strcmp(part[0], "IMU_ON")) {
      imuSurvey = false;
      imuStream = true;
      tx("@ACK,IMU_ON#");
      return;
    }
    if (!strcmp(part[0], "DIAG_ON")) {
      diagStream = true;
      tx("@ACK,DIAG_ON#");
      return;
    }
    if (!strcmp(part[0], "DIAG_OFF")) {
      diagStream = false;
      tx("@ACK,DIAG_OFF#");
      return;
    }
    const bool compOn = !strcmp(part[0], "COMP_ON"), compOff = !strcmp(part[0], "COMP_OFF");
    const bool holdOn = !strcmp(part[0], "HOLD_ON"), holdOff = !strcmp(part[0], "HOLD_OFF");
    if (compOn || compOff || holdOn || holdOff) {
      if (v.active || fabsf(v.data.speed[0]) >= 0.01f || fabsf(v.data.speed[1]) >= 0.01f ||
          v.data.pwm[0] != 0 || v.data.pwm[1] != 0) {
        tx("@ERROR,STOP_FIRST#");
        return;
      }
      if (compOn || holdOn) {
        if (!configReady()) {
          tx("@ERROR,COMP_CONFIG#");
          return;
        }
        if (!imuReady(v.imu, now)) {
          tx("@ERROR,IMU_NOT_READY#");
          return;
        }
        if (holdOn && !v.compensation) {
          tx("@ERROR,COMP_OFF#");
          return;
        }
      }
      portENTER_CRITICAL(&stateMux);
      if (compOn)
        shared.compensation = true;
      if (compOff) {
        shared.compensation = false;
        shared.heading = false;
      }
      if (holdOn)
        shared.heading = true;
      if (holdOff)
        shared.heading = false;
      ++shared.stopEpoch;
      portEXIT_CRITICAL(&stateMux);
      tx("@ACK,%s#", part[0]);
      return;
    }
  }
  if (n < 2 || !parseU32(part[1], seq)) {
    tx("@ERROR,FORMAT#");
    return;
  }
  if (n == 2 && !strcmp(part[0], "HB")) {
    if (uint32_t(now - v.hb) > HB_MS) {
      tx("@ERROR,HB_EXPIRED#");
      return;
    }
    portENTER_CRITICAL(&stateMux);
    shared.hb = now;
    portEXIT_CRITICAL(&stateMux);
    tx("@HB_ACK,%lu#", (unsigned long)seq);
    return;
  }
  if (n == 2 && !strcmp(part[0], "PING")) {
    tx("@PONG,%lu#", (unsigned long)seq);
    return;
  }
  if (n == 2 && (!strcmp(part[0], "CLEAR") || !strcmp(part[0], "CLEAR_HB"))) {
    if (v.active || fabsf(v.data.speed[0]) >= 0.01f || fabsf(v.data.speed[1]) >= 0.01f ||
        v.data.pwm[0] != 0 || v.data.pwm[1] != 0) {
      tx("@ERROR,STOP_FIRST#");
      return;
    }
    portENTER_CRITICAL(&stateMux);
    shared.clearHeartbeatOnly = !strcmp(part[0], "CLEAR_HB");
    shared.clear = true;
    portEXIT_CRITICAL(&stateMux);
    tx("@CLEAR_PENDING,%lu#", (unsigned long)seq);
    return;
  }
  if (n == 4 && !strcmp(part[0], "CMD")) {
    float l, r;
    if (!parseFloat(part[2], l) || !parseFloat(part[3], r)) {
      tx("@ERROR,CMD_NUMBER#");
      return;
    }
    l = clip(l, -MAX_SPEED, MAX_SPEED);
    r = clip(r, -MAX_SPEED, MAX_SPEED);
    const bool zero = l == 0 && r == 0;
    if (!zero) {
      if (v.fault || v.clear) {
        tx("@ERROR,FAULT_OR_CLEAR#");
        return;
      }
      if (uint32_t(now - v.hb) > HB_MS) {
        tx("@ERROR,HB_EXPIRED#");
        return;
      }
      if (v.compensation && !configReady()) {
        tx("@ERROR,COMP_CONFIG#");
        return;
      }
      if (v.compensation && !imuReady(v.imu, now)) {
        tx("@ERROR,IMU_NOT_READY#");
        return;
      }
    }
    portENTER_CRITICAL(&stateMux);
    const bool accepted = zero || (shared.connected && !shared.fault && !shared.clear);
    if (accepted) {
      shared.target[0] = l;
      shared.target[1] = r;
      shared.cmd = now;
      shared.active = !zero;
      if (zero)
        ++shared.stopEpoch;
    }
    portEXIT_CRITICAL(&stateMux);
    if (!accepted) {
      tx("@ERROR,FAULT_OR_CLEAR#");
      return;
    }
    tx("@ACK,CMD,%lu,%.3f,%.3f#", (unsigned long)seq, l, r);
    return;
  }
  tx("@ERROR,UNKNOWN_COMMAND#");
}
static void readSerialBounded() {
  static char buf[96];
  static size_t len = 0;
  static bool receiving = false;
  static uint32_t started = 0;
  if (receiving && uint32_t(millis() - started) > 100) {
    receiving = false;
    len = 0;
  }
  // At most 64 bytes per iteration. Control task runs independently.
  for (int budget = 64; budget > 0 && Serial.available(); budget--) {
    char c = char(Serial.read());
    if (c == '@') {
      receiving = true;
      len = 0;
      started = millis();
      continue;
    }
    if (!receiving)
      continue;
    if (c == '#') {
      buf[len] = 0;
      receiving = false;
      frame(buf);
      len = 0;
      continue;
    }
    if (c < 32 || c > 126 || len >= sizeof(buf) - 1) {
      receiving = false;
      len = 0;
      tx("@ERROR,FRAME#");
      continue;
    }
    buf[len++] = c;
  }
}
// ============================================================
// H. KHOI DONG VA LAP CHINH
// ============================================================
void setup() {
  // Start in STOP; ADC must settle before wheels may turn.
  tether.begin();
  portENTER_CRITICAL(&stateMux);
  shared.tetherState = tether.state();
  shared.tetherAdc = tether.raw();
  shared.tetherFactor = tether.speedFactor();
  shared.tetherSampleMs = tether.lastSampleMs();
  portEXIT_CRITICAL(&stateMux);
  // Hold all inputs low before doing any peripheral initialization.
  for (int i = 0; i < 2; i++) {
    pinMode(MOTOR_A[i], OUTPUT);
    digitalWrite(MOTOR_A[i], LOW);
    pinMode(MOTOR_B[i], OUTPUT);
    digitalWrite(MOTOR_B[i], LOW);
  }
  Serial.setTxBufferSize(512);
  Serial.setRxBufferSize(512);
  Serial.begin(115200);
  bool ok = true;
  for (int i = 0; i < 2; i++) {
    bool a = ledcAttach(MOTOR_A[i], PWM_HZ, 8), b = ledcAttach(MOTOR_B[i], PWM_HZ, 8);
    ok = ok && a && b;
  }
  motorReady = ok;
  setMotor(0, 0);
  setMotor(1, 0);
  for (int i = 0; i < 2; i++) {
    if (!encoderSetup(i))
      ok = false;
  }
  if (!ok) {
    shared.fault = F_HW;
    tx("@ERROR,HW_INIT#");
    return;
  }
  if (xTaskCreatePinnedToCore(controlTask, "motor", 4096, nullptr, 3, nullptr, 1) != pdPASS) {
    shared.fault = F_HW;
    tx("@ERROR,HW_INIT#");
    return;
  }
  if (xTaskCreatePinnedToCore(imuTask, "bno055", 4096, nullptr, 1, nullptr, 0) != pdPASS) {
    portENTER_CRITICAL(&stateMux);
    shared.fault |= F_HW;
    portEXIT_CRITICAL(&stateMux);
  }
  tx("@ESP32_BOOT#");
}

void loop() {
  // Sample in Arduino loop, not inside the time-sensitive 50-Hz PI task.
  tether.update();
  portENTER_CRITICAL(&stateMux);
  shared.tetherState = tether.state();
  shared.tetherAdc = tether.raw();
  shared.tetherFactor = tether.speedFactor();
  shared.tetherSampleMs = tether.lastSampleMs();
  portEXIT_CRITICAL(&stateMux);
  readSerialBounded();
  static uint32_t dataTime = 0, imuTime = 0, diagTime = 0, tetherTime = 0, reportedFault = 0;
  const uint32_t now = millis();
  const SharedState s = snapshot();
  if (s.fault != reportedFault) {
    reportedFault = s.fault;
    if (s.fault)
      tx("@ERROR,FAULT,%lu#", (unsigned long)s.fault);
  }
  if (!s.connected) {
    imuStream = false;
    diagStream = false;
  }
  if (s.connected && uint32_t(now - dataTime) >= TELEMETRY_PERIOD_MS) {
    dataTime = now;
    // Same old field order: raw encoder counts and original Pi targets, never corrected
    // counts.
    tx("@DATA,%lu,%lld,%lld,%.3f,%.3f,%d,%d,%.3f,%.3f#", (unsigned long)s.data.ms,
       (long long)s.data.count[0], (long long)s.data.count[1], s.data.speed[0],
       s.data.speed[1], s.data.pwm[0], s.data.pwm[1], s.target[0], s.target[1]);
  }
  // Add a separate, backwards-compatible frame. Never change @DATA/@IMU field order.
  if (s.connected && uint32_t(now - tetherTime) >= 100U) {
    tetherTime = now;
    const char* tetherName = "SENSOR_FAULT";
    if (s.tetherState == TetherGuard::NORMAL) tetherName = "NORMAL";
    else if (s.tetherState == TetherGuard::SLOW) tetherName = "SLOW";
    else if (s.tetherState == TetherGuard::STOP) tetherName = "STOP";
    tx("@TETHER,%d,%s#", s.tetherAdc, tetherName);
  }
  if (s.connected && imuStream && uint32_t(now - imuTime) >= 50 &&
      uint32_t(now - dataTime) >= 10) {
    imuTime = now;
    sendImu(false);
  }
  if (s.connected && diagStream && uint32_t(now - diagTime) >= 100 &&
      uint32_t(now - imuTime) >= 10) {
    diagTime = now;
    sendDiagnostics();
  }
  if (imuSurvey && uint32_t(now - imuSurveyTime) >= 100) {
    imuSurveyTime = now;
    sendImu(true);
  }
  delay(1);
}
