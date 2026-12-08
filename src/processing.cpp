#include "main.h"
#include "comm.h"
#include "motor.h"
#include <Preferences.h>
#include <string.h>

#ifndef BYPASS_CONFLICT_MATRIX
#define BYPASS_CONFLICT_MATRIX 0
#endif

#define CMD_INIT 0x10
#define CMD_SET_STREAM 0x30
#define CMD_HEARTBEAT 0x40
#define CMD_RESYNC 0x50
#define ACK_INIT_OK 0x11
#define ACK_TRANSITION 0x31
#define ACK_REJECTED 0xFF

static const char *NVS_NS_PROC = "sigap_cfg";

void processing_command(uint8_t *data, int len) {
  if (len < 1) return;
  uint8_t cmd = data[0];

  // CMD_CAM_STATUS: live encoder telemetry, bypasses cmdQueue and busy check
  if (cmd == CMD_CAM_STATUS) { send_ack_cam_status(); return; }

  // CAM commands: global, berlaku di state lampu apa pun
  if (cmd == CMD_CAM_HOME) { motor_enqueue(CMD_CAM_HOME, 0); return; }
  if (cmd == CMD_CAM_GOTO) {
    if (len != 2) { send_ack_cam(ACK_CAM_ERROR, ERR_BAD_TARGET); }
    else motor_enqueue(CMD_CAM_GOTO, data[1]);
    return;
  }

  // CMD_RESYNC: allowed in all states (FALLBACK_CYCLE, RUNNING, BOOT_CONFIG)
  if (cmd == CMD_RESYNC) {
    bool anyGreen = false;
    for (int i = 0; i < NUM_STREAMS; i++) {
      if (microFsms[i].state == GREEN) {
        microFsms[i].state = CLEARANCE_YELLOW;
        microFsms[i].timerStart = millis();
        anyGreen = true;
      }
    }
    if (!anyGreen) {
      for (int i = 0; i < NUM_STREAMS; i++) microFsms[i].state = DISABLED_RED;
      sysState = BOOT_CONFIG;
    } else {
      resyncPending = true;
    }
    return;
  }

  if (sysState == BOOT_CONFIG || sysState == FALLBACK_CYCLE) {
    if (cmd == CMD_INIT) {
      Serial.printf("[CMD_INIT] raw len=%d:", len);
      for (int i = 0; i < len; i++) Serial.printf(" %02X", data[i]);
      Serial.println();

      if (len < 11) { Serial.println("[CMD_INIT] rejected: len < 11"); return; }
      // data[0] == CMD (0x10); payload layout: [CMD][y_sec][r_sec][matrix[8]][fallback...]
      uint8_t new_y = data[1];
      uint8_t new_r = data[2];
      uint8_t new_matrix[8];
      for (int i = 0; i < 8; i++) new_matrix[i] = data[3 + i];
      // Clear self-conflict bits: no stream may conflict with itself (1 << i)
      for (int i = 0; i < 8; i++) new_matrix[i] &= ~(1 << i);
      // Note (opt B): no clamp; relies on len-11 <= MAX_SERIAL_PAYLOAD-11 <= 53 <= sizeof(fallbackData)=64 in practice; if frame limits change, clamp here.
      uint8_t new_fallbackLen = (uint8_t)(len - 11);
      uint8_t new_fallback[64];
      memcpy(new_fallback, data + 11, new_fallbackLen);

      bool changed = false;
      if (!hasSavedConfig) changed = true;
      if (slaveConfig.y_sec != new_y || slaveConfig.r_sec != new_r) changed = true;
      if (memcmp((const void*)slaveConfig.matrix, new_matrix, 8) != 0) changed = true;
      if (slaveConfig.fallbackLen != new_fallbackLen) changed = true;
      if (slaveConfig.fallbackLen > 0 && memcmp((const void*)slaveConfig.fallbackData, new_fallback, new_fallbackLen) != 0) changed = true;

      if (changed) {
        Preferences prefs;
        if (prefs.begin(NVS_NS_PROC, false)) {
          prefs.putBool("valid", true);
          prefs.putUChar("y_sec", new_y);
          prefs.putUChar("r_sec", new_r);
          prefs.putBytes("matrix", new_matrix, 8);
          prefs.putBytes("fbd", new_fallback, new_fallbackLen);
          prefs.end();
        }
      }

      slaveConfig.y_sec = new_y;
      slaveConfig.r_sec = new_r;
      memcpy((uint8_t*)slaveConfig.matrix, new_matrix, 8);
      slaveConfig.fallbackLen = new_fallbackLen;
      if (new_fallbackLen > 0) memcpy((uint8_t*)slaveConfig.fallbackData, new_fallback, new_fallbackLen);
      hasSavedConfig = true;

      Serial.printf("[CMD_INIT] y_sec=%u r_sec=%u matrix:", slaveConfig.y_sec, slaveConfig.r_sec);
      for (int i = 0; i < 8; i++) Serial.printf(" %02X", slaveConfig.matrix[i]);
      Serial.printf(" fallbackLen=%u", slaveConfig.fallbackLen);
      for (int i = 0; i + 1 < slaveConfig.fallbackLen; i += 2) {
        Serial.printf(" [mask=%02X dur=%u]", slaveConfig.fallbackData[i], slaveConfig.fallbackData[i + 1]);
      }
      Serial.println();

      // Reset all micro-FSM states and clear pending/fallback flags so stale
      // states (e.g. latched GREEN / CLEARANCE_YELLOW) do not carry over
      // across re-initialization.
      for (int i = 0; i < NUM_STREAMS; i++) {
        microFsms[i].state = DISABLED_RED;
        microFsms[i].timerStart = 0;
      }
      activeMask = 0;
      resyncPending = false;
      fallbackEntryMode = FB_ENTRY_NONE;
      fallbackPhaseIndex = 0;
      fallbackPhaseEndMs = 0;
      fallbackSubstate = FB_IDLE;
      fallbackPhaseMask = 0;

      sysState = RUNNING;
      watchdogLastMs = millis();
      send_ack(ACK_INIT_OK);
    }
    return;
  }

  if (sysState == RUNNING || sysState == MANUAL_OVERRIDE) {
    if (cmd == CMD_HEARTBEAT) { watchdogLastMs = millis(); return; }
    if (cmd == CMD_MANUAL_SET) {
      if (len != 3 || (data[1] > 7 && data[1] != 0xFF) || data[2] > 3) {
        send_ack(ACK_REJECTED); return;
      }
      sysState = MANUAL_OVERRIDE;
      uint8_t sid = data[1];
      uint8_t color = data[2];
      MicroFsmState st;
      switch (color) {
        case 0x00: st = DISABLED_RED; break;
        case 0x01: st = MANUAL_YELLOW; break;
        case 0x02: st = GREEN; break;
        case 0x03: st = MANUAL_OFF; break;
        default: st = DISABLED_RED; break;
      }
      if (sid == 0xFF) {
        for (int i = 0; i < NUM_STREAMS; i++) microFsms[i].state = st;
      } else {
        microFsms[sid].state = st;
      }
      watchdogLastMs = millis();
      send_ack(ACK_TRANSITION);
      return;
    }
    if (cmd == CMD_SET_STREAM) {
      if (len < 3) { Serial.println("[CMD_SET_STREAM] dropped: len < 3"); return; }
      uint8_t sid = data[1];
      uint8_t tgt = data[2];
      if (sid >= NUM_STREAMS) {
        Serial.printf("[CMD_SET_STREAM] REJECTED sid=%d (>=NUM_STREAMS) tgt=%d activeMask=%02X\n", sid, tgt, activeMask);
        send_ack(ACK_REJECTED); return; }
      if (tgt == 1) {
#if !BYPASS_CONFLICT_MATRIX
        uint8_t conflict = activeMask & slaveConfig.matrix[sid];
        if (conflict) {
          Serial.printf("[CMD_SET_STREAM] REJECTED sid=%d state=%d tgt=%d activeMask=%02X matrix[%d]=%02X (conflict=%02X)\n",
                        sid, microFsms[sid].state, tgt, activeMask, sid, slaveConfig.matrix[sid], conflict);
          send_ack(ACK_REJECTED); return; }
#endif
        microFsms[sid].state = GREEN;
        microFsms[sid].timerStart = millis();
        send_ack(ACK_TRANSITION);
      } else {
        if (microFsms[sid].state == GREEN) {
          microFsms[sid].state = CLEARANCE_YELLOW;
          microFsms[sid].timerStart = millis();
          send_ack(ACK_TRANSITION);
        } else if (microFsms[sid].state == CLEARANCE_YELLOW ||
                   microFsms[sid].state == CLEARANCE_RED ||
                   microFsms[sid].state == DISABLED_RED) {
          send_ack(ACK_TRANSITION);
        } else {
          Serial.printf("[CMD_SET_STREAM] REJECTED sid=%d state=%d tgt=%d activeMask=%02X matrix[%d]=%02X (not GREEN/clearable)\n",
                        sid, microFsms[sid].state, tgt, activeMask, sid, slaveConfig.matrix[sid]);
          send_ack(ACK_REJECTED);
        }
      }
      return;
    }
    return;
  }
}

void on_serial_recv_cb(const uint8_t *data, int len) {
  processing_command((uint8_t*)data, len);
  delete[] data;
}