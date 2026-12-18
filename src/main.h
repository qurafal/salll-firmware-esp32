#ifndef MAIN_H
#define MAIN_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define PIN_SCK    21
#define PIN_MOSI   5
#define PIN_LATCH  19
#define PIN_OE     18

#define NUM_STREAMS 8

#define CMD_MANUAL_SET 0x60
#define ACK_CLEARED 0x32

enum SystemState : uint8_t { BOOT_CONFIG=0, RUNNING=1, FALLBACK_CYCLE=2, MANUAL_OVERRIDE=3 };
enum MicroFsmState : uint8_t { DISABLED_RED=0, GREEN=1, CLEARANCE_YELLOW=2, CLEARANCE_RED=3, MANUAL_YELLOW=4, MANUAL_OFF=5 };

struct MicroFSM {
  MicroFsmState state;
  unsigned long timerStart;
  uint8_t streamId;
};

struct SlaveConfig {
  uint8_t y_sec;
  uint8_t r_sec;
  uint8_t matrix[8];
  uint8_t fallbackData[64];
  uint8_t fallbackLen;
};

enum FallbackSubstate : uint8_t { FB_IDLE = 0, FB_HOLD_GREEN = 1, FB_IN_CLEARANCE = 2 };
enum FallbackEntryMode : uint8_t { FB_ENTRY_NONE = 0, FB_ENTRY_DRAINING_FROM_RUN = 1 };

void update_shift_registers(uint8_t byte_merah, uint8_t byte_kuning, uint8_t byte_hijau);
void send_ack(uint8_t cmd);
void processing_command(uint8_t *data, int len);
void serial_recv(void (*callback)(const uint8_t *data, int len));
void on_serial_recv_cb(const uint8_t *data, int len);

extern volatile SystemState sysState;
extern volatile MicroFSM microFsms[NUM_STREAMS];
extern volatile SlaveConfig slaveConfig;
extern volatile uint8_t activeMask;
extern volatile unsigned long watchdogLastMs;
extern bool hasSavedConfig;
extern volatile bool resyncPending;
extern uint8_t fallbackPhaseIndex;
extern unsigned long fallbackPhaseEndMs;
extern FallbackSubstate fallbackSubstate;
extern uint8_t fallbackPhaseMask;
extern FallbackEntryMode fallbackEntryMode;

#ifndef MAX_SERIAL_PAYLOAD
#define MAX_SERIAL_PAYLOAD 64
#endif

#endif