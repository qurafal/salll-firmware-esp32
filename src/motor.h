#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// Pin
#define PIN_MOTOR_ENA 27   // LEDC PWM 1000Hz 8-bit
#define PIN_MOTOR_IN1 26
#define PIN_MOTOR_IN2 25
#define PIN_ENC_A     36   // INPUT_PULLUP, ISR RISING
#define PIN_ENC_B     39   // INPUT_PULLUP, dibaca di ISR
#define PIN_LIMIT_SW  34   // INPUT_PULLUP, aktif LOW, debounce 10ms

// Tuning
#define CAM_MAX_PWM 145
#define CAM_MIN_PWM 75
#define CAM_KP 4.0f
#define CAM_KICK_PWM 180
#define CAM_KICK_MS 25
#define CAM_KICK_SKIP_PULSES 12
#define CAM_BRAKE_MS 35
#define CAM_SETTLING_MS 90
#define CAM_DEADBAND_PULSES 3
#define CAM_MOVE_TIMEOUT_MS 4000
#define CAM_STALL_TIMEOUT_MS 300
#define CAM_WRONG_WAY_LIMIT 4
#define CAM_HOMING_PWM 75
#define CAM_HOMING_TIMEOUT_MS 6000
#define CAM_MAX_CORRECTIONS 1
#define CAM_BACKLASH_PULSES 10
#define CAM_BACKLASH_MARGIN_PULSES 141.77
#define CAM_PULSES_PER_POS 141.77   // 360deg / 8 posisi = 45deg = 45 pulsa (1 pulsa = 1deg)
#define CAM_LIMIT_DEBOUNCE_MS 10

#define CAM_ENABLE_IDLE_HOLD 0      // 1 = enable auto re-centering in M_IDLE, 0 = passive hold
#define CAM_HOLD_HYSTERESIS_PULSES 5    // wake from coast only if drifted > 5 pulses from target


// Command/ACK
#define CMD_CAM_HOME 0x70
#define CMD_CAM_GOTO 0x71
#define CMD_CAM_STATUS 0x74
#define ACK_CAM_DONE 0x72
#define ACK_CAM_ERROR 0x73
#define ACK_CAM_STATUS 0x75

// Error codes
#define ERR_NOT_HOMED    0x01
#define ERR_BUSY         0x02
#define ERR_BAD_TARGET   0x03
#define ERR_TIMEOUT      0x04
#define ERR_STALL        0x05
#define ERR_WRONG_WAY    0x06
#define ERR_LIMIT_MISS   0x07

enum CamMotorState {
  M_IDLE, M_HOMING, M_HOMING_BRAKE, M_KICK, M_PRIMARY,
  M_AOV_APPROACH, M_BRAKE, M_SETTLING, M_DONE, M_ERROR
};

typedef struct {
  uint8_t cmd;
  uint8_t target_pos;
} CamPacket;

void motor_init(void);
void motor_update(void);
void motor_enqueue(uint8_t cmd, uint8_t target_pos);
bool motor_is_busy(void);
void send_ack_cam(uint8_t ack, uint8_t val);
void send_ack_cam_status(void);

extern QueueHandle_t cmdQueue;
extern SemaphoreHandle_t serialMutex;

#endif