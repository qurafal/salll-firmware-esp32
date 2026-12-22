#include "main.h"
#include "comm.h"
#include "motor.h"
#include <SPI.h>
#include <Preferences.h>

#ifndef BYPASS_CONFLICT_MATRIX
#define BYPASS_CONFLICT_MATRIX 0
#endif

volatile SystemState sysState = FALLBACK_CYCLE;
volatile MicroFSM microFsms[NUM_STREAMS];
volatile SlaveConfig slaveConfig;
volatile uint8_t activeMask = 0;
volatile unsigned long watchdogLastMs = 0;
bool hasSavedConfig = false;
volatile bool resyncPending = false;
uint8_t fallbackPhaseIndex = 0;
unsigned long fallbackPhaseEndMs = 0;
FallbackSubstate fallbackSubstate = FB_IDLE;
uint8_t fallbackPhaseMask = 0;
FallbackEntryMode fallbackEntryMode = FB_ENTRY_NONE;

static const char *NVS_NS = "sigap_cfg";

void update_shift_registers(uint8_t byte_merah, uint8_t byte_kuning, uint8_t byte_hijau)
{
  // Lamp remap: stream i drives physical lamp LAMP_MAP[i]:
  // s0:s3 s1:s2 s2:s1 s3:s0 s4:s4 s5:s7 s6:s6 s7:s5
  static const uint8_t LAMP_MAP[NUM_STREAMS] = {2, 1, 0, 3, 7, 6, 5,4};
  // Map LSB-first (stream 0 = bit 0) to MSB-first (C1 = bit 7, C8 = bit 0),
  // applying the lamp remap so stream i lights physical lamp LAMP_MAP[i].
  uint8_t red_mapped = 0, yellow_mapped = 0, green_mapped = 0;
  for (int i = 0; i < NUM_STREAMS; i++) {
    uint8_t bit = 7 - LAMP_MAP[i];
    if (byte_merah & (1 << i))   red_mapped   |= (1 << bit);
    if (byte_kuning & (1 << i))  yellow_mapped |= (1 << bit);
    if (byte_hijau & (1 << i))   green_mapped  |= (1 << bit);
  }

  digitalWrite(PIN_LATCH, LOW);
  SPI.transfer(green_mapped);   // Furthest register (bits 16-23: Green)
  SPI.transfer(yellow_mapped);  // Middle register   (bits 8-15:  Yellow)
  SPI.transfer(red_mapped);     // Closest register  (bits 0-7:   Red)
  digitalWrite(PIN_LATCH, HIGH);
}

void send_ack(uint8_t cmd)
{
  if (serialMutex != NULL) xSemaphoreTake(serialMutex, portMAX_DELAY);
  Serial.write(0xAB);
  Serial.write(0xCD);
  Serial.write(0xFF);
  Serial.write(0x01);
  Serial.write(cmd);
  if (serialMutex != NULL) xSemaphoreGive(serialMutex);
}

#define WATCHDOG_TIMEOUT_MS 5000UL

static void reset_fallback_scheduler(void)
{
  fallbackPhaseIndex = 0;
  fallbackPhaseEndMs = 0;
  fallbackSubstate = FB_IDLE;
  fallbackPhaseMask = 0;
}

static void start_fallback_phase(uint8_t pairIndex)
{
  uint8_t numPairs = slaveConfig.fallbackLen / 2;
  if (numPairs == 0) {
    fallbackSubstate = FB_IDLE;
    for (int i = 0; i < NUM_STREAMS; i++) microFsms[i].state = DISABLED_RED;
    return;
  }
  fallbackPhaseIndex = pairIndex % numPairs;
  uint8_t mask = slaveConfig.fallbackData[fallbackPhaseIndex * 2];
  uint8_t durS = slaveConfig.fallbackData[fallbackPhaseIndex * 2 + 1];
  // Enforce conflict matrix: only non-conflicting streams in mask go GREEN
  uint8_t greenMask = 0;
  for (int i = 0; i < NUM_STREAMS; i++) {
    if (mask & (1 << i)) {
      if ((slaveConfig.matrix[i] & greenMask) == 0) {
        greenMask |= (1 << i);
      }
    }
  }
  fallbackPhaseMask = greenMask;
  if (durS == 0) {
    uint8_t next = (fallbackPhaseIndex + 1) % numPairs;
    start_fallback_phase(next);
    return;
  }
  for (int i = 0; i < NUM_STREAMS; i++) {
    if (mask & (1 << i)) {
      microFsms[i].state = GREEN;
      microFsms[i].timerStart = millis();
    } else {
      microFsms[i].state = DISABLED_RED;
    }
  }
  fallbackPhaseEndMs = millis() + (unsigned long)durS * 1000UL;
  fallbackSubstate = FB_HOLD_GREEN;
}

static void update_fallback_scheduler(void)
{
  uint8_t numPairs = slaveConfig.fallbackLen / 2;
  if (numPairs == 0 || slaveConfig.fallbackLen < 2) {
    fallbackSubstate = FB_IDLE;
    for (int i = 0; i < NUM_STREAMS; i++) microFsms[i].state = DISABLED_RED;
    return;
  }
  if (fallbackSubstate == FB_IDLE) {
    start_fallback_phase(0);
    return;
  }
  if (fallbackSubstate == FB_HOLD_GREEN) {
    if ((long)(millis() - fallbackPhaseEndMs) >= 0) {
      for (int i = 0; i < NUM_STREAMS; i++) {
        if (fallbackPhaseMask & (1 << i)) {
          if (microFsms[i].state == GREEN) {
            microFsms[i].state = CLEARANCE_YELLOW;
            microFsms[i].timerStart = millis();
          }
        } else {
          microFsms[i].state = DISABLED_RED;
        }
      }
      fallbackSubstate = FB_IN_CLEARANCE;
    } else {
      for (int i = 0; i < NUM_STREAMS; i++) {
        if (fallbackPhaseMask & (1 << i)) {
          if (microFsms[i].state != GREEN && microFsms[i].state != CLEARANCE_YELLOW && microFsms[i].state != CLEARANCE_RED) {
            microFsms[i].state = GREEN;
            microFsms[i].timerStart = millis();
          }
        } else {
          microFsms[i].state = DISABLED_RED;
        }
      }
    }
    return;
  }
  if (fallbackSubstate == FB_IN_CLEARANCE) {
    bool allMaskedDone = true;
    for (int i = 0; i < NUM_STREAMS; i++) {
      if (fallbackPhaseMask & (1 << i)) {
        if (microFsms[i].state != DISABLED_RED) {
          allMaskedDone = false;
          break;
        }
      }
    }
    if (allMaskedDone) {
      uint8_t next = (fallbackPhaseIndex + 1) % numPairs;
      start_fallback_phase(next);
    }
    return;
  }
}

static void Task_FSM_Hardware(void *pv)
{
  static SystemState lastSysState = FALLBACK_CYCLE;
  for (;;)
  {
    if (sysState == FALLBACK_CYCLE && lastSysState != FALLBACK_CYCLE && fallbackEntryMode != FB_ENTRY_DRAINING_FROM_RUN) {
      reset_fallback_scheduler();
    }
    lastSysState = sysState;

    if (sysState == FALLBACK_CYCLE) {
      if (fallbackEntryMode == FB_ENTRY_DRAINING_FROM_RUN) {
        bool anyActive = false;
        for (int i = 0; i < NUM_STREAMS; i++) {
          if (microFsms[i].state == GREEN) {
            microFsms[i].state = CLEARANCE_YELLOW;
            microFsms[i].timerStart = millis();
            anyActive = true;
          } else if (microFsms[i].state == CLEARANCE_YELLOW || microFsms[i].state == CLEARANCE_RED) {
            anyActive = true;
          }
        }
        if (!anyActive) {
          fallbackEntryMode = FB_ENTRY_NONE;
          reset_fallback_scheduler();
        }
      } else {
        update_fallback_scheduler();
      }
    }

    if (resyncPending) {
      bool allDone = true;
      for (int i = 0; i < NUM_STREAMS; i++) {
        if (microFsms[i].state != DISABLED_RED) {
          allDone = false;
          break;
        }
      }
      if (allDone) {
        resyncPending = false;
        sysState = BOOT_CONFIG;
      }
    }

    uint8_t green = 0, yellow = 0, red = 0;
    for (int i = 0; i < NUM_STREAMS; i++)
    {
      switch (microFsms[i].state)
      {
      case GREEN:
        green |= (1 << i);
        break;
      case CLEARANCE_YELLOW:
        yellow |= (1 << i);
        break;
      case CLEARANCE_RED:
      case DISABLED_RED:
        red |= (1 << i);
        break;
      case MANUAL_YELLOW:
        yellow |= (1 << i);
        break;
      case MANUAL_OFF:
        break;
      }
      if (microFsms[i].state == CLEARANCE_YELLOW)
      {
        if (millis() - microFsms[i].timerStart >= (unsigned long)slaveConfig.y_sec * 1000UL)
        {
          microFsms[i].state = CLEARANCE_RED;
          microFsms[i].timerStart = millis();
        }
      }
      else if (microFsms[i].state == CLEARANCE_RED)
      {
        if (millis() - microFsms[i].timerStart >= (unsigned long)slaveConfig.r_sec * 1000UL)
        {
          microFsms[i].state = DISABLED_RED;
          send_ack(ACK_CLEARED);
        }
      }
    }
    for (int i = 0; i < NUM_STREAMS; i++)
      if (microFsms[i].state != DISABLED_RED)
        activeMask |= (1 << i);
    update_shift_registers(red, yellow, green);

    static unsigned long lastDbg = 0;
    if (millis() - lastDbg > 1000)
    {
      const char *stateStr = "UNKNOWN";
      if (sysState == BOOT_CONFIG) stateStr = "BOOT_CONFIG";
      else if (sysState == RUNNING) stateStr = "RUNNING";
      else if (sysState == FALLBACK_CYCLE) stateStr = "FALLBACK_CYCLE";

      Serial.printf("[STATE] %s | R:%02X Y:%02X G:%02X | activeMask:0x%02X | Y:%ds R:%ds | HB:%lums ago\n",
                    stateStr, red, yellow, green, activeMask,
                    slaveConfig.y_sec, slaveConfig.r_sec,
                    sysState == RUNNING ? (millis() - watchdogLastMs) : 0);
      lastDbg = millis();
    }
    if ((sysState == RUNNING || sysState == MANUAL_OVERRIDE) && millis() - watchdogLastMs > WATCHDOG_TIMEOUT_MS)
    {
      for (int i = 0; i < NUM_STREAMS; i++) {
        if (microFsms[i].state == MANUAL_YELLOW) {
          microFsms[i].state = CLEARANCE_YELLOW;
          microFsms[i].timerStart = millis();
        } else if (microFsms[i].state == MANUAL_OFF) {
          microFsms[i].state = DISABLED_RED;
        }
      }
      sysState = FALLBACK_CYCLE;
      fallbackEntryMode = FB_ENTRY_DRAINING_FROM_RUN;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

static void Task_UART_Coordinator(void *pv)
{
  for (;;)
  {
    if (Serial.available())
      serial_recv(on_serial_recv_cb);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

static void Task_Motor_Ctrl(void *pv)
{
  for (;;)
  {
    motor_update();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup()
{
  delay(200);
  Serial.begin(115200);
  Serial.println("INIT-SALLL ESP32");
  pinMode(PIN_LATCH, OUTPUT);
  pinMode(PIN_OE, OUTPUT);
  digitalWrite(PIN_OE, HIGH);
  SPI.begin(PIN_SCK, -1, PIN_MOSI, -1);
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  update_shift_registers(0x00, 0x00, 0x00);
  digitalWrite(PIN_OE, LOW);
  for (int i = 0; i < NUM_STREAMS; i++)
  {
    microFsms[i].state = DISABLED_RED;
    microFsms[i].streamId = i;
  }

  {
    Preferences prefs;
    if (prefs.begin(NVS_NS, true)) {
      if (prefs.isKey("valid") && prefs.getBool("valid", false)) {
        slaveConfig.y_sec = (uint8_t)prefs.getUChar("y_sec", 0);
        slaveConfig.r_sec = (uint8_t)prefs.getUChar("r_sec", 0);
        size_t mlen = prefs.getBytesLength("matrix");
        if (mlen >= 8) {
          prefs.getBytes("matrix", (uint8_t*)slaveConfig.matrix, 8);
        } else {
          memset((uint8_t*)slaveConfig.matrix, 0, sizeof(slaveConfig.matrix));
        }
        size_t flen = prefs.getBytesLength("fbd");
        if (flen > sizeof(slaveConfig.fallbackData)) flen = sizeof(slaveConfig.fallbackData);
        slaveConfig.fallbackLen = (uint8_t)flen;
        if (flen > 0) {
          prefs.getBytes("fbd", (uint8_t*)slaveConfig.fallbackData, flen);
        }
        hasSavedConfig = true;
        Serial.println("[NVS] Loaded saved config");
      } else {
        hasSavedConfig = false;
      }
      prefs.end();
    } else {
      hasSavedConfig = false;
    }
  }

  sysState = FALLBACK_CYCLE;
  reset_fallback_scheduler();
  fallbackEntryMode = FB_ENTRY_NONE;

  serialMutex = xSemaphoreCreateMutex();
  cmdQueue = xQueueCreate(4, sizeof(CamPacket));
  motor_init();

#if BYPASS_CONFLICT_MATRIX
  Serial.println("[WARN] BYPASS_CONFLICT_MATRIX is ENABLED - hardware conflict interlock is bypassed!");
#endif

  xTaskCreate(Task_UART_Coordinator, "uart", 4096, NULL, 2, NULL);
  xTaskCreate(Task_FSM_Hardware, "fsm", 4096, NULL, 3, NULL);
  xTaskCreate(Task_Motor_Ctrl, "motor", 4096, NULL, 1, NULL);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }