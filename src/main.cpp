// ============================================================================
// esp_can + SLCAN sniffer  (Luxgen 7 MPV CAN2) — ESP32-S3 built-in TWAI version
//
// Hardware (recovered by disassembling the firmware that was on the board):
//   ESP32-S3 TWAI controller + CAN transceiver, TX = GPIO5, RX = GPIO4, 500 kbit/s.
//   (The GitHub esp_can source uses an MCP2515 over SPI — that is NOT what this
//    board runs; the deployed firmware used TWAI.)
//
// Two jobs at once:
//   1. Original behaviour: CAN ID 0x475 button panel -> USB HID keyboard keys.
//   2. A LAWICEL/SLCAN stream of EVERY received frame over USB CDC, so python-can
//      (interface="slcan"), SavvyCAN, slcand ... can read CAN2.
//
// MODES / SAFETY:
//   * Boot default = ACK mode (TWAI NORMAL), same as the original firmware. On CAN2
//     the surround-view box is removed, so the ESP32 is the only node that ACKs; in
//     listen-only mode every frame (buttons included) dies with an ACK error.
//     'A0' switches to listen-only, 'A1' back to ACK mode.
//   * The general SLCAN transmit commands 't' 'T' 'r' 'R' are ALWAYS refused.
//   * The ONLY thing that can ever be transmitted is the NM heartbeat emulation
//     ('N7xx', see below): one fixed ID in 0x721..0x72F, fixed payload, only right
//     after the NM master 0x720, max ~1/s, OFF at boot, auto-off if the host stops
//     refreshing it for 3 s or on any TX error.
//
// While an SLCAN channel is open the button -> keyboard output is paused (no stray
// key presses on a capturing laptop) and no debug text is printed.
// Non-standard 'D' command prints a TWAI status line for diagnostics.
// ============================================================================
#include <Arduino.h>
#include "driver/twai.h"
#include "soc/twai_struct.h"            // TWAI.error_code_capture_reg (diagnostics)
#include "USB.h"
#include "USBHIDKeyboard.h"
#include "USBHIDConsumerControl.h"

#define CAN_TX_PIN GPIO_NUM_5
#define CAN_RX_PIN GPIO_NUM_4

USBHIDKeyboard Keyboard;
USBHIDConsumerControl ConsumerControl;

static bool slcanOpen = false;
static bool eventsOn  = true;         // JSON vehicle-state lines for the head unit ('E1'/'E0')
static bool hvacRequested = false;    // 'H': app asked for the climate line
static bool canOk     = false;
static char rateCode  = '6';          // SLCAN S-code, '6' = 500 kbit/s (car CAN2)
// ACK mode (non-standard 'A1'/'A0'): TWAI NORMAL mode so the ESP32 ACKs frames,
// exactly like the original firmware did. Needed on CAN2 when the ESP32 is the
// only other node (surround-view box removed): without an ACK every frame is
// destroyed by an ACK error. Boot default ON (= original firmware behaviour).
static bool ackMode = true;

// NM heartbeat emulation (pretend to be the missing node 0x723 on CAN2, probably the surround-view box).
// CAN2 NM: master 0x720 sends "00 06 <nodes 8-15 bitmap> <nodes 0-7 bitmap>" every
// second, every other node answers "00 06 00 00 00 00 00 00" right after it.
#define NM_MASTER_ID   0x720
#define NM_REFRESH_MS  3000             // host must resend 'N7xx' within this
static const uint8_t NM_PAYLOAD[8] = {0x00, 0x06, 0, 0, 0, 0, 0, 0};
static uint16_t nmId = 0;               // 0 = off
static uint32_t nmRefreshedAt = 0, nmLastTx = 0;
static uint32_t nmAttempts = 0, nmOk = 0, nmFailed = 0, nmArbLost = 0, nmBusErr = 0;
static uint32_t nmLastEcc = 0;          // raw ECC register at the last bus error
static bool nmFault = false;            // LATCHED on any TX failure: only 'N0' clears it
static char nmStopReason[24] = "off";

static void nmStop(const char *why) {
  nmId = 0;
  strncpy(nmStopReason, why, sizeof(nmStopReason) - 1);
}

// The real nodes all answer within ~25 ms of the master, at the same time, and the
// lower IDs win arbitration; a single-shot frame that loses arbitration is simply
// dropped. So schedule our reply 40 ms after the master, when the bus is idle.
#define NM_REPLY_DELAY_MS 40
static uint32_t nmDueAt = 0;            // 0 = nothing scheduled

static void nmOnMaster() {              // called when 0x720 is received
  if (!nmId || nmFault || !ackMode || !canOk) return;
  uint32_t now = millis();
  if (now - nmLastTx < 800) return;     // never faster than ~1/s
  nmDueAt = now + NM_REPLY_DELAY_MS;
  if (!nmDueAt) nmDueAt = 1;
}

static void nmTick() {                  // called from loop()
  if (!nmDueAt || (int32_t)(millis() - nmDueAt) < 0) return;
  nmDueAt = 0;
  if (!nmId || nmFault || !ackMode || !canOk) return;
  uint32_t now = millis();
  if (now - nmRefreshedAt > NM_REFRESH_MS) { nmStop("watchdog"); return; }
  twai_status_info_t s;
  if (twai_get_status_info(&s) == ESP_OK && (s.tx_error_counter || s.state != TWAI_STATE_RUNNING)) {
    nmFault = true; nmStop("tx-error"); return;
  }
  twai_message_t m = {};
  m.identifier = nmId; m.data_length_code = 8;
  m.ss = 1;                             // SINGLE SHOT: never auto-retransmit on error
  memcpy(m.data, NM_PAYLOAD, 8);
  nmLastTx = now;                       // rate-limit attempts, not just successes
  nmAttempts++;
  if (twai_transmit(&m, 0) != ESP_OK) { nmFault = true; nmStop("tx-busy"); }
}

// Poll TWAI alerts: count outcomes of our NM transmissions, capture the error
// code register on bus errors, and LATCH the fault on any failure.
static void nmPollAlerts() {
  uint32_t a;
  if (twai_read_alerts(&a, 0) != ESP_OK) return;
  if (a & TWAI_ALERT_TX_SUCCESS) nmOk++;
  if (a & TWAI_ALERT_ARB_LOST)   nmArbLost++;
  if (a & TWAI_ALERT_BUS_ERROR) {
    nmBusErr++;
    uint32_t ecc = TWAI.error_code_capture_reg.val;   // seg[4:0] dir[5] errc[7:6]
    if (ecc) nmLastEcc = ecc;
  }
  if (a & (TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF)) {
    nmFailed++;
    if (nmId) { nmFault = true; nmStop("tx-failed"); }
  }
}

// Debug text only when neither SLCAN nor the JSON event stream owns the serial port.
static void debugln(const char *s) { if (!slcanOpen && !eventsOn) Serial.println(s); }

static bool timingFor(char code, twai_timing_config_t &t) {
  switch (code) {
    case '0': t = TWAI_TIMING_CONFIG_10KBITS();  return true;
    case '1': t = TWAI_TIMING_CONFIG_20KBITS();  return true;
    case '2': t = TWAI_TIMING_CONFIG_50KBITS();  return true;
    case '3': t = TWAI_TIMING_CONFIG_100KBITS(); return true;
    case '4': t = TWAI_TIMING_CONFIG_125KBITS(); return true;
    case '5': t = TWAI_TIMING_CONFIG_250KBITS(); return true;
    case '6': t = TWAI_TIMING_CONFIG_500KBITS(); return true;
    case '7': t = TWAI_TIMING_CONFIG_800KBITS(); return true;
    case '8': t = TWAI_TIMING_CONFIG_1MBITS();   return true;
  }
  return false;
}

static void stopCan() {
  if (!canOk) return;
  twai_stop();
  twai_driver_uninstall();
  canOk = false;
}

static bool startCan(char code) {
  stopCan();
  twai_timing_config_t t;
  if (!timingFor(code, t)) return false;
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN,
      ackMode ? TWAI_MODE_NORMAL : TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 256;               // sniffing: the bus runs ~1000 frames/s
  g.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_ARB_LOST | TWAI_ALERT_BUS_ERROR |
                     TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF;
  g.tx_queue_len = 0;                 // no queue: only the NM heartbeat transmits, directly
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
  canOk = true;
  return true;
}

// --------------------------------------------------------------------------
// Original button decoder (same mapping as before)
// --------------------------------------------------------------------------
static uint8_t lastData[8] = {0};

static void tap(uint8_t key, const char *msg) {
  debugln(msg);
  if (slcanOpen) return;
  Keyboard.press(key); delay(50); Keyboard.releaseAll();
}

static void handleButtons(const uint8_t *rxBuf) {
  if (memcmp(rxBuf, lastData, 8) == 0) return;
  memcpy(lastData, rxBuf, 8);
  bool allZero = true;
  for (int i = 0; i < 8; i++) if (rxBuf[i]) { allZero = false; break; }
  if (allZero) return;

  if (rxBuf[0] == 0x80) tap('1', "左上 -> 1");
  if (rxBuf[0] == 0x40) tap('2', "左中 -> 2");
  if (rxBuf[0] == 0x20) tap('3', "左下 -> 3");
  if (rxBuf[0] == 0x10) tap('4', "右上 -> 4");
  if (rxBuf[0] == 0x08) tap('5', "右中 -> 5");
  if (rxBuf[0] == 0x04) tap('6', "右下 -> 6");

  if (rxBuf[1] == 0x40) tap(',', "飛梭左旋 -> ,");
  if (rxBuf[1] == 0x20) tap('.', "飛梭右旋 -> .");
  if (rxBuf[1] == 0x02) tap(KEY_UP_ARROW, "方向上");
  if (rxBuf[1] == 0x04) tap(KEY_DOWN_ARROW, "方向下");
  if (rxBuf[1] == 0x08) tap(KEY_LEFT_ARROW, "方向左");
  if (rxBuf[1] == 0x10) tap(KEY_RIGHT_ARROW, "方向右");
  if (rxBuf[1] == 0x60) tap(KEY_RETURN, "Enter");
  if (rxBuf[1] == 0x01) tap('r', "Radio -> R");

  if (rxBuf[2] == 0x80) tap('n', "NAVI -> N");

  if (rxBuf[3] == 0x20) {
    debugln("Play/Pause");
    if (!slcanOpen) { ConsumerControl.press(CONSUMER_CONTROL_PLAY_PAUSE); ConsumerControl.release(); }
  }

  if (rxBuf[6] == 0x80) tap('v', "Voice -> V");
  if (rxBuf[6] == 0x40) tap('c', "接通 -> C");
  if (rxBuf[6] == 0x20) tap('d', "掛斷 -> D");
}

// --------------------------------------------------------------------------
// SLCAN (LAWICEL) — receive-only subset
// --------------------------------------------------------------------------
static const char HEX_CHARS[] = "0123456789ABCDEF";
static char cmdBuf[32];
static uint8_t cmdLen = 0;

static void ok()  { Serial.write('\r'); }
static void err() { Serial.write('\a'); }

static void handleCommand(const char *c, uint8_t n) {
  if (n == 0) { ok(); return; }
  switch (c[0]) {
    case 'S': {
      twai_timing_config_t t;
      if (slcanOpen || n < 2 || !timingFor(c[1], t)) { err(); return; }
      rateCode = c[1];
      startCan(rateCode) ? ok() : err();
      return;
    }
    case 'O':                         // open: same as 'L', mode set by A0/A1 (see header)
    case 'L':
      if (slcanOpen) { err(); return; }
      if (!canOk && !startCan(rateCode)) { err(); return; }
      slcanOpen = true; ok(); return;
    case 'C':
      slcanOpen = false; ok(); return;
    case 'A':                         // A1 = ACK mode (NORMAL), A0 = listen-only
      if (slcanOpen || n < 2 || (c[1] != '0' && c[1] != '1')) { err(); return; }
      ackMode = (c[1] == '1');
      if (!ackMode) nmStop("listen-only");
      startCan(rateCode) ? ok() : err();
      return;
    case 'E':                         // E1 = JSON vehicle-state events on, E0 = off
      if (n < 2 || (c[1] != '0' && c[1] != '1')) { err(); return; }
      eventsOn = (c[1] == '1'); ok(); return;
    case 'H':                         // H = send the climate (hvac) line now (non-standard)
      hvacRequested = true; ok(); return;
    case 'V': Serial.print("V0101\r"); return;
    case 'v': Serial.print("vSTD\r"); return;
    case 'N': {
      if (n == 1) { Serial.print("NLX02\r"); return; }      // standard: serial number
      // Non-standard NM emulation: 'N0' = stop, 'N7xx' = start/refresh node 0x7xx.
      // 'N0' also clears a latched fault and the counters (explicit host decision).
      if (n == 2 && c[1] == '0') {
        nmStop("host"); nmFault = false;
        nmAttempts = nmOk = nmFailed = nmArbLost = nmBusErr = 0; nmLastEcc = 0;
        ok(); return;
      }
      if (nmFault) { err(); return; }                       // latched: needs 'N0' first
      if (n != 4 || c[1] != '7' || c[2] != '2') { err(); return; }
      char h = c[3]; uint8_t node;
      if (h >= '1' && h <= '9') node = h - '0';
      else if (h >= 'A' && h <= 'F') node = h - 'A' + 10;
      else if (h >= 'a' && h <= 'f') node = h - 'a' + 10;
      else { err(); return; }                               // 0x720 (master) refused
      if (!ackMode || !canOk) { err(); return; }
      uint16_t id = 0x720 + node;
      nmId = id; nmRefreshedAt = millis(); strcpy(nmStopReason, "running");
      ok(); return;
    }
    case 'F': {                       // status flags: bit3 = data overrun
      twai_status_info_t s; uint8_t f = 0;
      if (canOk && twai_get_status_info(&s) == ESP_OK && (s.rx_overrun_count || s.rx_missed_count))
        f |= 0x08;
      Serial.write('F'); Serial.write(HEX_CHARS[f >> 4]); Serial.write(HEX_CHARS[f & 15]);
      ok(); return;
    }
    case 'D': {                       // diagnostics (non-standard)
      twai_status_info_t s; char out[300];
      if (canOk && twai_get_status_info(&s) == ESP_OK)
        snprintf(out, sizeof(out), "DIAG twai state=%d rx_q=%u rx_missed=%u rx_overrun=%u "
                 "rx_err=%u tx_err=%u bus_err=%u rate=S%c ack=%d | nm=%03X %s fault=%d "
                 "attempts=%u ok=%u failed=%u arblost=%u buserr=%u ecc=%02X\r", (int)s.state,
                 (unsigned)s.msgs_to_rx, (unsigned)s.rx_missed_count, (unsigned)s.rx_overrun_count,
                 (unsigned)s.rx_error_counter, (unsigned)s.tx_error_counter,
                 (unsigned)s.bus_error_count, rateCode, ackMode, nmId, nmStopReason, nmFault,
                 (unsigned)nmAttempts, (unsigned)nmOk, (unsigned)nmFailed, (unsigned)nmArbLost,
                 (unsigned)nmBusErr, (unsigned)(nmLastEcc & 0xFF));
      else
        snprintf(out, sizeof(out), "DIAG twai not running (canOk=%d)\r", canOk);
      Serial.print(out);
      return;
    }
    case 'Z': case 'X': case 'W': case 'M': case 'm': case 's':
      ok(); return;
    case 't': case 'T': case 'r': case 'R':
    default:
      err(); return;                  // transmit refused: sniffer only
  }
}

static void pollSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (ch == '\r' || cmdLen) handleCommand(cmdBuf, cmdLen);
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = ch;
    }
  }
}

static void emitFrame(const twai_message_t &m) {
  bool ext = m.extd, rtr = m.rtr;
  uint8_t len = m.data_length_code > 8 ? 8 : m.data_length_code;
  char out[32]; uint8_t p = 0;
  out[p++] = ext ? (rtr ? 'R' : 'T') : (rtr ? 'r' : 't');
  for (int i = (ext ? 7 : 2); i >= 0; i--) out[p++] = HEX_CHARS[(m.identifier >> (4 * i)) & 0xF];
  out[p++] = HEX_CHARS[len];
  if (!rtr) for (uint8_t i = 0; i < len; i++) {
    out[p++] = HEX_CHARS[m.data[i] >> 4]; out[p++] = HEX_CHARS[m.data[i] & 0xF];
  }
  out[p++] = '\r';
  Serial.write((const uint8_t *)out, p);
}

// --------------------------------------------------------------------------
// --------------------------------------------------------------------------
// Vehicle-state events for the Android head unit (JSON lines over USB CDC)
//
// ON by default (turn off with 'E0', on with 'E1'); suppressed while an SLCAN
// channel is open so the two never mix on the serial port. One line per event:
//   {"door":{"fl":0,"fr":1,"rl":0,"rr":0,"tg":0},"gear":"P","gear_raw":0,"brake":1,"rpm":775,"speed":12.5,"odo":170794,
//    "turn":"L","stalk":{"l":1,"r":0},"blink":{"l":1,"r":0},"light":{"pos":1,"low":1,"high":0},
//    "steer":-12.25,"steer_raw":2831,"yaw":-1.5}
// sent immediately when a door, the gear, the brake, a turn signal or a light changes,
// when the steering angle moves >= 1 deg (every 0x405 frame = 10 Hz while in R), and every 1 s as a
// heartbeat. Sources (all confirmed against CAN1 with simultaneous captures,
// notes/can2_vs_can1.md):
//   0x425: driver b0.0 (b1.4 = "any side door", NOT driver), front passenger b1.6, left rear b2.4, right rear b2.6,
//          tailgate b1.0   (1 = open)
//   0x405 b1 low nibble: gear code 0 = P, 7 = R, 4 = N, 5 = D   (= CAN1 0x340 b1 & 0x0F)
//   0x405 b0 + b1 high nibble: vehicle speed, 12 bit x 0.125 km/h (= CAN1 0x370 wheel speeds / 128).
//          Positive in reverse too. The cluster shows ~3-5 % more (normal speedo over-read).
//   0x405 b2: brake pedal (= CAN1 0x360 bit42)
//   0x465 b1-2 BE16 * 0.125: engine rpm (= CAN1 0x316 b2-3 BE16 * 0.125)
//   0x465 b5-7 BE24: odometer, km (= CAN1 0x450 b1-3)
//   0x405 b2.6 / b2.7: left / right turn stalk (= CAN1 0x410 b0.1 / b0.2)
//   0x405 b2.4 / b2.2: left / right indicator lamp, flashing ~0.7 s period (= CAN1 0x420 b1.2 / b1.1)
//          hazard = both lamps flashing with neither stalk set
//   0x425 b3.4: parking/position lights, b3.6: low beam (both on in AUTO when dark), b6.6: high beam
//          (= CAN1 0x440 b0.1 / b0.4 / b0.3). Fog lights and wipers are NOT on CAN2.
// "turn": "L" / "R" / "H" (hazard) / "" — stalk, else lamps seen within the last 1 s.
//   0x405 b3-4 BE: steering angle, (raw - 2880) x 0.25 deg, right positive (= CAN1 0x380 b1-2).
//          After every engine start it reads 2880 until the car first reaches ~5 km/h:
//          "steer" is null until the raw value has left 2880 (and again after ignition off).
//   0x405 b6-7 BE: yaw rate, (raw - 1000) x 0.1 deg/s, turning right positive.
//   With the ignition in ACC the gateway sends 0x405 = FF FF .. (speed 0xFFF, steering 5762):
//          speed/yaw are reported as -1/null then.
// Climate is a separate line, sent only when it changes or when the app sends 'H':
//   {"hvac":{"temp":24,"mode":"face","mode_raw":1,"fan":1,"intake":"recirc","on":1}}
//   0x425 b5 - 30 = front set temperature (deg C), b3 bits 0-2 = vent mode
//   (1 face, 2 face+feet, 3 feet, 4 feet+defrost, 5 defrost), b4 low nibble = fan speed
//   (0 = climate off), b4 high nibble = intake (1 recirculation, 4 fresh). b4 = 0xFF in ACC.
//   Rear setting, A/C, AUTO and outside temperature are CAN1 only.
// Coolant temperature is NOT on CAN2 (only on CAN1, likely 0x329 b1).
// Never blocks: a line may be dropped/cut if the host isn't reading.
// --------------------------------------------------------------------------
static int8_t doorFl = -1, doorFr = -1, doorRl = -1, doorRr = -1, doorTg = -1;
static int16_t gearRaw = -1;
static int8_t brake = -1;
static int32_t rpm = -1;
static int16_t speedRaw = -1;                  // x0.125 km/h
static int32_t odoKm = -1;                     // 0x465 b5-7 BE24, km
static int8_t stalkL = -1, stalkR = -1, lampL = -1, lampR = -1;
static int8_t lightPos = -1, lightLow = -1, lightHigh = -1;
static uint32_t lampLAt = 0, lampRAt = 0;      // last time each indicator lamp was lit
static const char *lastTurn = "";
static uint32_t lastStateAt = 0;
static int16_t steerRaw = -1, steerSentRaw = -1, yawRaw = -1;
static bool steerValid = false;               // raw has left the 2880 start-up placeholder
static bool vehOff = false;                   // 0x405 "no data" pattern (ignition ACC)
static uint32_t last405At = 0;
static int8_t hvMode = -1, hvFan = -1, hvIntake = -1;
static int16_t hvTempRaw = -1;

static inline int8_t bitOf(const uint8_t *d, int byteIx, int bit) { return (d[byteIx] >> bit) & 1; }

static const char *gearName(int16_t g) {
  switch (g) {
    case 0: return "P"; case 7: return "R"; case 4: return "N"; case 5: return "D";
    case -1: return "?";
  }
  return "-";                         // seen but not yet mapped (see gear_raw)
}

static const char *turnState() {
  if (stalkL == 1) return "L";
  if (stalkR == 1) return "R";
  uint32_t now = millis();
  bool l = lampL == 1 || (lampLAt && now - lampLAt < 1000);
  bool r = lampR == 1 || (lampRAt && now - lampRAt < 1000);
  if (l && r) return "H";
  if (l) return "L";                  // e.g. lane-change tip after the stalk is released
  if (r) return "R";
  return "";
}

static void sendState() {
  lastStateAt = millis();
  lastTurn = turnState();
  if (!eventsOn || slcanOpen || !Serial) return;          // host not connected
  char spd[12];                       // km/h with one decimal, -1 = not received
  if (speedRaw < 0) strcpy(spd, "-1");
  else snprintf(spd, sizeof(spd), "%d.%d", speedRaw / 8, (speedRaw % 8) * 10 / 8);
  char st[16], yw[16];
  if (steerValid && steerRaw >= 0) snprintf(st, sizeof(st), "%.2f", (steerRaw - 2880) * 0.25f);
  else strcpy(st, "null");
  if (yawRaw >= 0) snprintf(yw, sizeof(yw), "%.1f", (yawRaw - 1000) * 0.1f);
  else strcpy(yw, "null");
  steerSentRaw = steerRaw;
  char line[384];
  int n = snprintf(line, sizeof(line),
      "{\"door\":{\"fl\":%d,\"fr\":%d,\"rl\":%d,\"rr\":%d,\"tg\":%d},"
      "\"gear\":\"%s\",\"gear_raw\":%d,\"brake\":%d,\"rpm\":%ld,\"speed\":%s,\"odo\":%ld,"
      "\"turn\":\"%s\",\"stalk\":{\"l\":%d,\"r\":%d},\"blink\":{\"l\":%d,\"r\":%d},"
      "\"light\":{\"pos\":%d,\"low\":%d,\"high\":%d},"
      "\"steer\":%s,\"steer_raw\":%d,\"yaw\":%s}\n",
      doorFl, doorFr, doorRl, doorRr, doorTg, gearName(gearRaw), gearRaw, brake, (long)rpm, spd, (long)odoKm,
      lastTurn, stalkL, stalkR, lampL, lampR, lightPos, lightLow, lightHigh, st, steerRaw, yw);
  // TinyUSB's CDC TX FIFO is only 64 bytes (< one line), so don't wait for room for
  // the whole line: with a 0 ms TX timeout (setup) write() never blocks; if the host
  // stalls, a line may be cut short and the app's JSON parse simply skips it.
  if (n > 0 && Serial.availableForWrite() > 0) Serial.write((const uint8_t *)line, n);
}

static const char *hvacModeName(int8_t m) {
  switch (m) {
    case 1: return "face"; case 2: return "face+feet"; case 3: return "feet";
    case 4: return "feet+defrost"; case 5: return "defrost"; case -1: return "?";
  }
  return "-";
}

static void sendHvac() {
  if (slcanOpen || !Serial) return;
  char tmp[8];
  if (hvTempRaw >= 0) snprintf(tmp, sizeof(tmp), "%d", hvTempRaw - 30); else strcpy(tmp, "null");
  const char *in = hvIntake == 1 ? "recirc" : hvIntake == 4 ? "fresh" : hvIntake < 0 ? "?" : "-";
  char line[160];
  int n = snprintf(line, sizeof(line),
      "{\"hvac\":{\"temp\":%s,\"mode\":\"%s\",\"mode_raw\":%d,\"fan\":%d,\"intake\":\"%s\","
      "\"intake_raw\":%d,\"on\":%d}}\n",
      tmp, hvacModeName(hvMode), hvMode, hvFan, in, hvIntake, hvFan < 0 ? -1 : (hvFan > 0));
  if (n > 0 && Serial.availableForWrite() > 0) Serial.write((const uint8_t *)line, n);
}

static void trackState(const twai_message_t &m) {
  if (m.extd || m.data_length_code < 8) return;
  const uint8_t *d = m.data;
  if (m.identifier == 0x425) {
    int8_t fl = bitOf(d, 0, 0), fr = bitOf(d, 1, 6), rl = bitOf(d, 2, 4),
           rr = bitOf(d, 2, 6), tg = bitOf(d, 1, 0);
    int8_t pos = bitOf(d, 3, 4), low = bitOf(d, 3, 6), high = bitOf(d, 6, 6);
    bool changed = fl != doorFl || fr != doorFr || rl != doorRl || rr != doorRr || tg != doorTg ||
                   pos != lightPos || low != lightLow || high != lightHigh;
    doorFl = fl; doorFr = fr; doorRl = rl; doorRr = rr; doorTg = tg;
    lightPos = pos; lightLow = low; lightHigh = high;
    if (changed) sendState();
    int8_t mode = -1, fan = -1, intake = -1; int16_t temp = -1;
    if (d[4] != 0xFF) { mode = d[3] & 7; fan = d[4] & 0x0F; intake = d[4] >> 4; temp = d[5]; }
    if (mode != hvMode || fan != hvFan || intake != hvIntake || temp != hvTempRaw) {
      hvMode = mode; hvFan = fan; hvIntake = intake; hvTempRaw = temp;
      if (eventsOn) sendHvac();
    }
  } else if (m.identifier == 0x405) {
    int8_t br = d[2] & 1;
    int16_t gear = d[1] & 0x0F;                     // high nibble is part of the speed
    int16_t sp = (d[0] << 4) | (d[1] >> 4);
    last405At = millis();
    vehOff = (sp == 0xFFF);                         // ACC: gateway "no data" pattern
    if (vehOff) sp = -1;
    bool speedStep = (sp < 0) != (speedRaw < 0) || (sp >= 0 && sp / 8 != speedRaw / 8);
    speedRaw = sp;
    int16_t s = (d[3] << 8) | d[4];
    bool wasValid = steerValid;
    if (vehOff) steerValid = false;
    else if (!steerValid && s != 2880) steerValid = true;
    steerRaw = s;
    yawRaw = vehOff ? -1 : (int16_t)((d[6] << 8) | d[7]);
    bool steerMoved = steerValid != wasValid ||
                      (steerValid && (steerSentRaw < 0 || abs(s - steerSentRaw) >= 4 || gear == 7));
    int8_t sl = bitOf(d, 2, 6), sr = bitOf(d, 2, 7), ll = bitOf(d, 2, 4), lr = bitOf(d, 2, 2);
    if (ll) lampLAt = millis();
    if (lr) lampRAt = millis();
    bool changed = gear != gearRaw || br != brake || speedStep || sl != stalkL || sr != stalkR ||
                   ll != lampL || lr != lampR || steerMoved;
    gearRaw = gear; brake = br; stalkL = sl; stalkR = sr; lampL = ll; lampR = lr;
    if (changed || strcmp(turnState(), lastTurn) != 0) sendState();
  } else if (m.identifier == 0x465) {
    rpm = ((d[1] << 8) | d[2]) / 8;   // x0.125
    odoKm = ((int32_t)d[5] << 16) | (d[6] << 8) | d[7];
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);           // never block the CAN loop on a slow/absent USB host
  Keyboard.begin();
  ConsumerControl.begin();
  USB.begin();
  delay(1500);
  debugln("=== ESP32-S3 CAN2 (TWAI TX5/RX4): buttons -> HID + SLCAN sniffer (ACK mode) ===");
  debugln(startCan(rateCode) ? "CAN Init OK" : "CAN Init Failed!");
}

void loop() {
  pollSerial();
  if (!canOk) { delay(1); return; }
  if (nmId && millis() - nmRefreshedAt > NM_REFRESH_MS) nmStop("watchdog");
  nmPollAlerts();
  nmTick();
  twai_message_t m;
  // Drain everything queued, then yield briefly.
  while (twai_receive(&m, 0) == ESP_OK) {
    if (slcanOpen) emitFrame(m);
    if (!m.extd && m.identifier == NM_MASTER_ID) nmOnMaster();
    if (!m.extd && m.identifier == 0x475 && m.data_length_code >= 8) handleButtons(m.data);
    trackState(m);
  }
  if (hvacRequested) { hvacRequested = false; sendHvac(); }
  if (steerValid && millis() - last405At > 2000) steerValid = false;   // bus silent: ignition off
  if (millis() - lastStateAt >= 1000) sendState();       // 1 s heartbeat
  delay(1);
}
