#include "motor.h"

static volatile long rawQuadCount = 0;
static volatile uint8_t prevAB = 0;
static portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

static inline long get_enc(void)
{
  long v;
  portENTER_CRITICAL(&encMux);
  v = rawQuadCount;
  portEXIT_CRITICAL(&encMux);
  return v / 4;
}

static inline void set_enc(long val)
{
  portENTER_CRITICAL(&encMux);
  rawQuadCount = val * 4;
  portEXIT_CRITICAL(&encMux);
}

// Shared with main.cpp (created in setup)
QueueHandle_t cmdQueue = NULL;
SemaphoreHandle_t serialMutex = NULL;

// LEDC channel (only used for ESP32 core < 3.x)
#if ESP_ARDUINO_VERSION_MAJOR < 3
static const int LEDC_CH = 0;
#endif

// FSM state
static CamMotorState state = M_IDLE;
static uint8_t current_pos = 0;
static uint8_t target_pos = 0;
static bool isHomed = false;

static int legPulses = 0;       // target pulsa untuk leg aktif
static int legDir = 0;          // +1 CW, -1 CCW
static bool aov = false;        // anti-backlash: leg-1 CCW approach
static bool leg2 = false;       // sedang di leg-2 (CW)

static unsigned long moveStart = 0;   // untuk CAM_MOVE_TIMEOUT_MS
static unsigned long phaseStart = 0;  // untuk brake/settling/kick
static int corrections = 0;
static CamMotorState brakeNext = M_SETTLING;

// Stall / wrong-way tracking (hanya aktif saat motor diberi daya)
static long lastEncForStall = 0;
static unsigned long lastMoveMs = 0;
static int wrongWayCount = 0;

// Limit switch debounce
static bool limitStable = false;
static unsigned long limitLowSince = 0;

static void motor_set_pwm(int pwm)
{
  if (pwm < 0) pwm = 0;
  if (pwm > 255) pwm = 255;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR_ENA, (uint32_t)pwm);
#else
  ledcWrite(LEDC_CH, pwm);
#endif
}

static void motor_drive(int dir)
{
  if (dir > 0) {
    digitalWrite(PIN_MOTOR_IN1, LOW);
    digitalWrite(PIN_MOTOR_IN2, HIGH);
  } else {
    digitalWrite(PIN_MOTOR_IN1, HIGH);
    digitalWrite(PIN_MOTOR_IN2, LOW);
  }
}

static void motor_brake()
{
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  motor_set_pwm(255);
}

static void motor_coast()
{
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  motor_set_pwm(0);
}

static bool motor_powered()
{
  return state == M_HOMING || state == M_KICK ||
         state == M_PRIMARY || state == M_AOV_APPROACH;
}

static void reset_stall(unsigned long now)
{
      lastEncForStall = get_enc();
  lastMoveMs = now;
  wrongWayCount = 0;
}

static void update_limit(unsigned long now)
{
  if (digitalRead(PIN_LIMIT_SW) == LOW) {
    if (limitLowSince == 0) limitLowSince = now;
    if (now - limitLowSince >= CAM_LIMIT_DEBOUNCE_MS) limitStable = true;
  } else {
    limitLowSince = 0;
    limitStable = false;
  }
}

static void fail(uint8_t code)
{
  motor_coast();
  send_ack_cam(ACK_CAM_ERROR, code);
  state = M_IDLE;
}

static void start_move(uint8_t tgt, unsigned long now)
{
  target_pos = tgt;
  corrections = 0;
  moveStart = now;

  int targetPulses = (int)tgt * CAM_PULSES_PER_POS;

  if (tgt > current_pos) {
    // CW
    legDir = +1;
    aov = false;
    leg2 = false;
    legPulses = targetPulses;
  } else {
    // CCW (tgt < current_pos)
    legDir = -1;
    leg2 = false;
    if (tgt >= 1) {
      aov = true;
      legPulses = targetPulses - CAM_BACKLASH_PULSES;
    } else {
      // target 0: auto-rezero, tanpa anti-backlash
      aov = false;
      legPulses = 0;
    }
  }

  reset_stall(now);

  int dist = legPulses - (int)get_enc();
  if (dist < 0) dist = -dist;
  if (dist <= CAM_KICK_SKIP_PULSES) {
    state = M_PRIMARY;
  } else {
    state = M_KICK;
    phaseStart = now;
    motor_drive(legDir);
    motor_set_pwm(CAM_KICK_PWM);
  }
}

static void handle_command(const CamPacket &pkt, unsigned long now)
{
  if (state != M_IDLE) {
    send_ack_cam(ACK_CAM_ERROR, ERR_BUSY);
    return;
  }

  if (pkt.cmd == CMD_CAM_HOME) {
    legDir = -1;
    state = M_HOMING;
    moveStart = now;
    reset_stall(now);
    motor_drive(-1);
    motor_set_pwm(CAM_HOMING_PWM);
    return;
  }

  if (pkt.cmd == CMD_CAM_GOTO) {
    if (!isHomed) { send_ack_cam(ACK_CAM_ERROR, ERR_NOT_HOMED); return; }
    if (pkt.target_pos > 7) { send_ack_cam(ACK_CAM_ERROR, ERR_BAD_TARGET); return; }
    if (pkt.target_pos == current_pos) { send_ack_cam(ACK_CAM_DONE, current_pos); return; }
    start_move(pkt.target_pos, now);
    return;
  }
}

void motor_update(void)
{
  unsigned long now = millis();
  update_limit(now);

  CamPacket pkt;
  if (cmdQueue != NULL && xQueueReceive(cmdQueue, &pkt, 0) == pdTRUE) {
    handle_command(pkt, now);
  }

  switch (state) {
  case M_IDLE:
    motor_coast();
    break;

  case M_HOMING:
    motor_drive(-1);
    motor_set_pwm(CAM_HOMING_PWM);
    if (limitStable) {
      state = M_HOMING_BRAKE;
      phaseStart = now;
      motor_brake();
    } else if (now - moveStart > CAM_HOMING_TIMEOUT_MS) {
      fail(ERR_LIMIT_MISS);
    }
    break;

  case M_HOMING_BRAKE:
    motor_brake();
    if (now - phaseStart >= CAM_BRAKE_MS) {
      set_enc(0);
      current_pos = 0;
      isHomed = true;
      send_ack_cam(ACK_CAM_DONE, 0);
      state = M_IDLE;
      motor_coast();
    }
    break;

  case M_KICK: {
    int err = legPulses - (int)get_enc();
    bool reached = (legDir > 0 && err <= CAM_DEADBAND_PULSES) ||
                   (legDir < 0 && err >= -CAM_DEADBAND_PULSES);
    if (reached) {
      brakeNext = M_SETTLING;
      state = M_BRAKE;
      phaseStart = now;
      motor_brake();
    } else if (now - phaseStart >= CAM_KICK_MS) {
      state = M_PRIMARY;
    }
    break;
  }

  case M_PRIMARY: {
    int err = legPulses - (int)get_enc();
    int dir = legDir;
    // Deteksi crossing target (termasuk overshoot 1 tick)
    bool reached = (dir > 0 && err <= CAM_DEADBAND_PULSES) ||
                   (dir < 0 && err >= -CAM_DEADBAND_PULSES);
    if (reached) {
      if (dir < 0 && target_pos == 0 && limitStable) {
        // auto-rezero di limit switch
        set_enc(0);
        legPulses = 0;
        brakeNext = M_SETTLING;
        state = M_BRAKE;
        phaseStart = now;
        motor_brake();
      } else if (aov && !leg2) {
        brakeNext = M_AOV_APPROACH;
        state = M_BRAKE;
        phaseStart = now;
        motor_brake();
      } else {
        brakeNext = M_SETTLING;
        state = M_BRAKE;
        phaseStart = now;
        motor_brake();
      }
      break;
    }
    int absErr = err < 0 ? -err : err;
    int pwm = (int)(absErr * CAM_KP);
    if (pwm < CAM_MIN_PWM) pwm = CAM_MIN_PWM;
    if (pwm > CAM_MAX_PWM) pwm = CAM_MAX_PWM;
    motor_drive(dir);
    motor_set_pwm(pwm);
    break;
  }

  case M_AOV_APPROACH: {
    int err = legPulses - (int)get_enc();
    // leg-2 selalu CW (dir > 0)
    bool reached = (err <= CAM_DEADBAND_PULSES);
    if (reached) {
      brakeNext = M_SETTLING;
      state = M_BRAKE;
      phaseStart = now;
      motor_brake();
      break;
    }
    int absErr = err < 0 ? -err : err;
    int pwm = (int)(absErr * CAM_KP);
    if (pwm < CAM_MIN_PWM) pwm = CAM_MIN_PWM;
    if (pwm > CAM_MAX_PWM) pwm = CAM_MAX_PWM;
    motor_drive(+1);
    motor_set_pwm(pwm);
    break;
  }

  case M_BRAKE:
    motor_brake();
    if (now - phaseStart >= CAM_BRAKE_MS) {
      if (brakeNext == M_AOV_APPROACH) {
        leg2 = true;
        legDir = +1;
        legPulses = (int)target_pos * CAM_PULSES_PER_POS;
        reset_stall(now);
        state = M_AOV_APPROACH;
      } else {
        // selesai leg terakhir -> coast selama settling
        motor_coast();
        state = M_SETTLING;
        phaseStart = now;
      }
    }
    break;

  case M_SETTLING:
    motor_coast();
    if (now - phaseStart >= CAM_SETTLING_MS) {
      int err = legPulses - (int)get_enc();
      int absErr = err < 0 ? -err : err;
      if (absErr <= CAM_DEADBAND_PULSES) {
        state = M_DONE;
      } else if (corrections < CAM_MAX_CORRECTIONS) {
        corrections++;
        aov = false;
        legDir = (err > 0) ? +1 : -1;
        reset_stall(now);
        if (absErr <= CAM_KICK_SKIP_PULSES) {
          state = M_PRIMARY;
        } else {
          state = M_KICK;
          phaseStart = now;
          motor_drive(legDir);
          motor_set_pwm(CAM_KICK_PWM);
        }
      } else {
        // corrections exhausted -> accept position and return to idle
        state = M_DONE;
      }
    }
    break;

  case M_DONE:
    current_pos = target_pos;
    send_ack_cam(ACK_CAM_DONE, current_pos);
    state = M_IDLE;
    motor_coast();
    break;

  case M_ERROR:
  default:
    motor_coast();
    state = M_IDLE;
    break;
  }

  // Watchdog: hanya saat motor diberi daya
  if (motor_powered()) {
    if (state != M_HOMING && now - moveStart > CAM_MOVE_TIMEOUT_MS) {
      fail(ERR_TIMEOUT);
      return;
    }
    long delta = get_enc() - lastEncForStall;
    if (delta != 0) {
      int s = delta > 0 ? 1 : -1;
      if (s != legDir) {
        wrongWayCount++;
      } else {
        wrongWayCount = 0;
      }
  lastEncForStall = get_enc();
      lastMoveMs = now;
    } else {
      if (now - lastMoveMs > CAM_STALL_TIMEOUT_MS) {
        fail(ERR_STALL);
        return;
      }
    }
    if (wrongWayCount > CAM_WRONG_WAY_LIMIT) {
      fail(ERR_WRONG_WAY);
      return;
    }
  }
}

void motor_enqueue(uint8_t cmd, uint8_t target_pos)
{
  CamPacket pkt;
  pkt.cmd = cmd;
  pkt.target_pos = target_pos;
  if (cmdQueue == NULL || xQueueSend(cmdQueue, &pkt, 0) != pdTRUE) {
    send_ack_cam(ACK_CAM_ERROR, ERR_BUSY);
  }
}

bool motor_is_busy(void)
{
  return state != M_IDLE;
}

void send_ack_cam(uint8_t ack, uint8_t val)
{
  if (serialMutex != NULL) xSemaphoreTake(serialMutex, portMAX_DELAY);
  Serial.write(0xAB);
  Serial.write(0xCD);
  Serial.write(0xFF);
  Serial.write(0x02);
  Serial.write(ack);
  Serial.write(val);
  if (serialMutex != NULL) xSemaphoreGive(serialMutex);
}

void send_ack_cam_status(void)
{
  uint8_t encBuf[4];
  long enc;
  noInterrupts();
  enc = get_enc();
  interrupts();
  encBuf[0] = (uint8_t)(enc & 0xFF);
  encBuf[1] = (uint8_t)((enc >> 8) & 0xFF);
  encBuf[2] = (uint8_t)((enc >> 16) & 0xFF);
  encBuf[3] = (uint8_t)((enc >> 24) & 0xFF);

  uint8_t flags = 0;
  if (isHomed) flags |= 0x01;
  if (limitStable) flags |= 0x02;

  if (serialMutex != NULL) xSemaphoreTake(serialMutex, portMAX_DELAY);
  Serial.write(0xAB);
  Serial.write(0xCD);
  Serial.write(0xFF);
  Serial.write(0x08);
  Serial.write(ACK_CAM_STATUS);
  Serial.write((uint8_t)state);
  Serial.write(current_pos);
  Serial.write(flags);
  Serial.write(encBuf, 4);
  if (serialMutex != NULL) xSemaphoreGive(serialMutex);
}

static void IRAM_ATTR onEncChange(void)
{
  static const int8_t QEM[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
  };
  uint8_t a = (uint8_t)digitalRead(PIN_ENC_A);
  uint8_t b = (uint8_t)digitalRead(PIN_ENC_B);
  uint8_t currAB = (a << 1) | b;
  uint8_t idx = (prevAB << 2) | currAB;
  prevAB = currAB;
  rawQuadCount += QEM[idx];
}

void motor_init(void)
{
  pinMode(PIN_MOTOR_ENA, OUTPUT);
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_LIMIT_SW, INPUT_PULLUP);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_MOTOR_ENA, 1000, 8);
#else
  ledcSetup(LEDC_CH, 1000, 8);
  ledcAttachPin(PIN_MOTOR_ENA, LEDC_CH);
#endif

  prevAB = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  motor_coast();
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEncChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onEncChange, CHANGE);
}