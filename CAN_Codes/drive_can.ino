// Motor node for the ESP32 WROOM DevKitC board. Plain TWAI, no Anveshak library.
//
// ID   = DIP1..DIP5 (switch ON = LOW): DIP1 = 1, DIP2 = 2, DIP3 = 4, DIP4 = 8, DIP5 = 16 -> 0..31.
// CAN  = 500 kbit/s, TX 23, RX 22, standard 11-bit frames.
//
//   0x200 + ID  Pi -> ESP  command:  data[0] = PWM duty 0..255 (GPIO 18)
//                                    data[1] = direction 0/1  (GPIO 19), optional (kept if absent)
//   0x300 + ID  ESP -> Pi  status, every 20 ms (50 Hz), 8 bytes:
//                 data[0..3] int32 encoder ticks, little-endian (x4 quadrature, A = 25, B = 26)
//                 data[4..5] uint16 LE: bits 0..11 = average current in 10 mA units (0..40.95 A),
//                                                      from the DRV8701E SO pin on MO1 (GPIO 39)
//                                       bits 12..15 = TWAI state (1 = OK, 2 = ErrPassive, 3 = BusOff)
//                 data[6]    TX error counter
//                 data[7]    RX error counter
//   0x100 + ID / 0x17F (all)  01 NN = blink the onboard LED (GPIO 2) NN times.
//                             02    = zero the SO offset (motor DISCONNECTED, PWM > 0 first)
//
// Current sensing (same maths as the Uno DRV8701E test): I = (V_SO - offset) / (20 V/V * 3 mOhm).
// SO is only valid while EN is driven, so samples are taken only while PWM > 0 (else 0 A is sent).
// Samples are averaged over each 20 ms status period, then smoothed (alpha 0.3). With PWM below
// 100 % this is the AVERAGE shunt current, about duty x motor current; can_current.py on the Pi
// divides by the commanded duty to estimate the motor current.
//
// Fault recovery:
//   - Task watchdog on loop(): if loop() stalls for WDT_TIMEOUT_MS the chip reboots.
//   - TWAI install/start failure: retried every health tick, reboot after CAN_MAX_INSTALL_FAILS.
//   - TWAI state polled every CAN_HEALTH_PERIOD_MS: STOPPED -> restart, BUS_OFF -> recovery,
//     stuck RECOVERING -> reboot, RUNNING but RX silent -> driver reinstall.
//   - Reset reason printed at boot (look for BROWNOUT after a surge).
#include <Arduino.h>
#include "driver/twai.h"
#include "esp_task_wdt.h"
#include "esp_system.h"
#include "esp_idf_version.h"

const int DIP_PINS[5] = {4, 12, 13, 16, 17};
const int CAN_TX = 23, CAN_RX = 22, LED = 2;
const int PWM_PIN = 18, DIR_PIN = 19, NSLEEP_PIN = 27;
const int ENC_A = 25, ENC_B = 26, CURRENT_PIN = 39;     // MO1
const uint32_t BLINK_BASE = 0x100, BLINK_ALL = 0x17F, CMD_BASE = 0x200, STATUS_BASE = 0x300;
const uint32_t STATUS_PERIOD_MS = 20;
const uint32_t PWM_FREQ_HZ = 20000;                    // above hearing, far from the ADC sample rate

// ---- fault recovery ----
const uint32_t WDT_TIMEOUT_MS = 2000;          // loop() must run at least this often
const uint32_t CAN_HEALTH_PERIOD_MS = 50;
const uint32_t CAN_RECOVER_TIMEOUT_MS = 2000;  // bus-off recovery taking longer -> reboot
const uint32_t CAN_RX_SILENCE_MS = 5000;       // no frame at all for this long -> reinstall driver
const int CAN_MAX_INSTALL_FAILS = 10;          // consecutive install failures -> reboot
const uint32_t CMD_TIMEOUT_MS = 0;             // >0: stop motor if no command for this long (recommended: 500)

// ---- current sensing (DRV8701E SO -> MO1) ----
const float R_SENSE = 0.003;        // shunt, ohms
const float SO_GAIN = 20.0;         // DRV8701 CSA gain, V/V
const float SMOOTH_ALPHA = 0.30;    // 1.0 = no smoothing
const float CURRENT_LSB_A = 0.01;   // CAN unit: 10 mA
float so_offset_v = 0.026;          // SO at zero current; re-measure with blink-ID frame "02"
uint32_t so_sum_mv = 0, so_count = 0;
float i_smooth = 0.0;
bool i_smooth_valid = false;

int node_id = 0;
int blinks_left = 0;
uint32_t next_dip = 0, next_status = 0, next_blink = 0, next_print = 0, next_can_health = 0;
uint8_t cur_pwm = 0, cur_dir = 0;
float last_current_a = 0.0;

// ---- CAN health state ----
bool can_ok = false;
bool can_recovering = false;
int can_install_fails = 0;
uint32_t can_recover_start = 0, last_rx_ms = 0, last_cmd_ms = 0;

// wrap-safe "time t has been reached" (millis() wraps after ~49 days)
static inline bool due(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

// ---- encoder: x4 quadrature decode on both edges of A and B ----
volatile int32_t enc_ticks = 0;
volatile uint8_t enc_prev = 0;
portMUX_TYPE enc_mux = portMUX_INITIALIZER_UNLOCKED;
// index = (prev << 2) | now, value = step (0 for no change or an invalid double jump)
const int8_t QDEC[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

void IRAM_ATTR enc_isr() {
  uint8_t now = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  portENTER_CRITICAL_ISR(&enc_mux);
  enc_ticks += QDEC[(enc_prev << 2) | now];
  enc_prev = now;
  portEXIT_CRITICAL_ISR(&enc_mux);
}

int32_t read_ticks() {
  portENTER_CRITICAL(&enc_mux);
  int32_t t = enc_ticks;
  portEXIT_CRITICAL(&enc_mux);
  return t;
}

void set_motor(uint8_t pwm, uint8_t dir) {
  if (pwm == 0) { so_sum_mv = 0; so_count = 0; }
  cur_pwm = pwm;
  cur_dir = dir ? 1 : 0;
  digitalWrite(DIR_PIN, cur_dir ? HIGH : LOW);
  analogWrite(PWM_PIN, cur_pwm);
}

// One SO sample per loop pass while driving; thrown away while braking (SO invalid).
void sample_so() {
  if (cur_pwm == 0) { so_sum_mv = 0; so_count = 0; i_smooth_valid = false; return; }
  so_sum_mv += analogReadMilliVolts(CURRENT_PIN);
  so_count++;
}

// Average current since the last call, in amps (0 when not driving).
float take_current_a() {
  if (cur_pwm == 0 || so_count == 0) { so_sum_mv = 0; so_count = 0; return 0.0; }
  float v = (float)so_sum_mv / so_count / 1000.0;
  so_sum_mv = 0; so_count = 0;
  float i = (v - so_offset_v) / (SO_GAIN * R_SENSE);
  if (!i_smooth_valid) { i_smooth = i; i_smooth_valid = true; }
  else i_smooth += SMOOTH_ALPHA * (i - i_smooth);
  return i_smooth;
}

void zero_offset() {
  if (cur_pwm == 0) { Serial.println("zero: not driving, SO invalid. Disconnect motor, set PWM > 0 first"); return; }
  uint32_t sum = 0;
  for (int i = 0; i < 256; i++) sum += analogReadMilliVolts(CURRENT_PIN);
  so_offset_v = sum / 256.0 / 1000.0;
  i_smooth_valid = false;
  Serial.printf("SO offset = %.3f V\n", so_offset_v);
}

int read_dip() {
  int id = 0;
  for (int i = 0; i < 5; i++)
    if (digitalRead(DIP_PINS[i]) == LOW) id |= 1 << i;
  return id;
}

const char *reset_reason_str(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT (EN pin)";
    case ESP_RST_SW:       return "SW (ESP.restart)";
    case ESP_RST_PANIC:    return "PANIC (crash)";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT (loop hung)";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT (supply dipped)";
    case ESP_RST_DEEPSLEEP:return "DEEPSLEEP";
    default:               return "UNKNOWN";
  }
}

// ---- TWAI bring-up: tears down whatever is left and starts clean ----
bool can_install() {
  twai_stop();                 // errors ignored: may not be installed / running
  twai_driver_uninstall();

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX, TWAI_MODE_NORMAL);
  g.alerts_enabled = TWAI_ALERT_NONE;      // state is polled in can_health()
  g.tx_queue_len = 10;
  g.rx_queue_len = 32;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
  return true;
}

void can_health(uint32_t now) {
  if (!can_ok) {
    if (can_install()) {
      can_ok = true;
      can_recovering = false;
      can_install_fails = 0;
      last_rx_ms = now;
      Serial.println("CAN: started");
    } else if (++can_install_fails >= CAN_MAX_INSTALL_FAILS) {
      Serial.println("CAN: install keeps failing, rebooting");
      delay(20);
      ESP.restart();
    }
    return;
  }

  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) { can_ok = false; return; }   // driver gone -> reinstall

  switch (s.state) {
    case TWAI_STATE_STOPPED:                 // e.g. recovery finished
      Serial.println("CAN: stopped, restarting");
      if (twai_start() != ESP_OK) can_ok = false;
      can_recovering = false;
      last_rx_ms = now;
      break;

    case TWAI_STATE_BUS_OFF:
      Serial.println("CAN: BUS-OFF, recovering (motor stopped)");
      set_motor(0, cur_dir);
      twai_initiate_recovery();
      can_recovering = true;
      can_recover_start = now;
      break;

    case TWAI_STATE_RECOVERING:
      if (!can_recovering) { can_recovering = true; can_recover_start = now; }
      if (now - can_recover_start > CAN_RECOVER_TIMEOUT_MS) {
        Serial.println("CAN: recovery stuck (bus held dominant?), rebooting");
        set_motor(0, cur_dir);
        delay(20);
        ESP.restart();
      }
      break;

    case TWAI_STATE_RUNNING:
      can_recovering = false;
      if (now - last_rx_ms > CAN_RX_SILENCE_MS) {
        Serial.println("CAN: RX silent, reinstalling driver");
        set_motor(0, cur_dir);
        can_ok = false;                      // next tick reinstalls
        last_rx_ms = now;
      }
      break;
  }
}

uint8_t twai_state_code(const twai_status_info_t &s) {
  if (s.state == TWAI_STATE_BUS_OFF || s.state == TWAI_STATE_RECOVERING) return 3;
  if (s.tx_error_counter > 127 || s.rx_error_counter > 127) return 2;
  return 1;
}

void send_status() {
  int32_t ticks = read_ticks();
  float amps = take_current_a();
  last_current_a = amps;
  if (!can_ok) return;

  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return;
  if (s.state != TWAI_STATE_RUNNING) return;

  long units = lroundf(amps / CURRENT_LSB_A);
  units = units < 0 ? 0 : (units > 4095 ? 4095 : units);
  uint16_t cs = (uint16_t)units | ((uint16_t)twai_state_code(s) << 12);

  twai_message_t m = {};
  m.identifier = STATUS_BASE + node_id;
  m.data_length_code = 8;
  m.data[0] = ticks & 0xFF;
  m.data[1] = (ticks >> 8) & 0xFF;
  m.data[2] = (ticks >> 16) & 0xFF;
  m.data[3] = (ticks >> 24) & 0xFF;
  m.data[4] = cs & 0xFF;
  m.data[5] = cs >> 8;
  m.data[6] = s.tx_error_counter > 255 ? 255 : s.tx_error_counter;
  m.data[7] = s.rx_error_counter > 255 ? 255 : s.rx_error_counter;
  twai_transmit(&m, 0);        // queue full (no ACK) is fine; state issues handled in can_health()
}

void setup_watchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdt = {
    .timeout_ms = WDT_TIMEOUT_MS,
    .idle_core_mask = 0,
    .trigger_panic = true,
  };
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
#else
  esp_task_wdt_init(WDT_TIMEOUT_MS / 1000 + 1, true);
#endif
  esp_task_wdt_add(NULL);      // watch the loop() task
}

void setup() {
  // motor safe first, before anything that can fail
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(DIR_PIN, LOW);
  analogWriteFrequency(PWM_PIN, PWM_FREQ_HZ);
  analogWrite(PWM_PIN, 0);
  pinMode(NSLEEP_PIN, OUTPUT);
  digitalWrite(NSLEEP_PIN, HIGH);     // driver awake

  Serial.begin(115200);
  for (int i = 0; i < 5; i++) pinMode(DIP_PINS[i], INPUT_PULLUP);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(CURRENT_PIN, ADC_11db);   // full 0..~3.1 V range

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  enc_prev = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), enc_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), enc_isr, CHANGE);

  delay(50);
  node_id = read_dip();

  Serial.printf("\nreset reason: %s\n", reset_reason_str(esp_reset_reason()));

  setup_watchdog();
  can_ok = can_install();             // on failure loop() keeps retrying, never hangs here
  if (!can_ok) Serial.println("TWAI failed to start, will retry");

  uint32_t now = millis();
  last_rx_ms = last_cmd_ms = now;
  Serial.printf("motor node: ID %d, cmd 0x%03X, status 0x%03X @ %lu ms\n",
                node_id, CMD_BASE + node_id, STATUS_BASE + node_id, (unsigned long)STATUS_PERIOD_MS);
}

void loop() {
  esp_task_wdt_reset();
  uint32_t now = millis();

  if (due(now, next_can_health)) {
    next_can_health = now + CAN_HEALTH_PERIOD_MS;
    can_health(now);
  }

  if (due(now, next_dip)) {
    next_dip = now + 2000;
    int id = read_dip();
    if (id != node_id) Serial.printf("ID changed %d -> %d\n", node_id, id);
    node_id = id;
  }

  if (due(now, next_status)) {
    next_status = now + STATUS_PERIOD_MS;
    send_status();
  }

  if (due(now, next_print)) {
    next_print = now + 1000;
    Serial.printf("ID %d | pwm %u dir %u | ticks %ld | I_avg %.2f A | CAN %s\n", node_id, cur_pwm, cur_dir,
                  (long)read_ticks(), last_current_a, can_ok ? "ok" : "down");
  }

  if (can_ok) {
    twai_message_t r;
    while (twai_receive(&r, 0) == ESP_OK) {
      last_rx_ms = now;
      if (r.extd || r.rtr || r.data_length_code < 1) continue;
      if (r.identifier == CMD_BASE + (uint32_t)node_id) {
        last_cmd_ms = now;
        set_motor(r.data[0], r.data_length_code >= 2 ? r.data[1] : cur_dir);
        continue;
      }
      if (r.identifier == BLINK_BASE + (uint32_t)node_id && r.data[0] == 0x02) {
        zero_offset();
        continue;
      }
      if ((r.identifier == BLINK_BASE + (uint32_t)node_id || r.identifier == BLINK_ALL) && r.data[0] == 0x01) {
        int n = r.data_length_code >= 2 ? r.data[1] : 3;
        blinks_left = n * 2;
        next_blink = now;
      }
    }
  }

  if (CMD_TIMEOUT_MS > 0 && cur_pwm > 0 && now - last_cmd_ms > CMD_TIMEOUT_MS) {
    Serial.println("command timeout, motor stopped");
    set_motor(0, cur_dir);
  }

  if (blinks_left > 0 && due(now, next_blink)) {
    next_blink = now + 200;
    blinks_left--;
    digitalWrite(LED, blinks_left % 2 ? HIGH : LOW);
  }

  sample_so();                        // no delay(): sample SO as often as the loop runs
}
