// ESP32-S3-DevKitM-1: speed control of one wheel (design doc 4.4, 5.6), the week 2 test
// "single-wheel PID: step command, 90 % of the target speed within 100 ms".
// Board: ESP32S3 Dev Module. Serial monitor 115200 (the USB-UART port, UART0).
//
// Same breadboard as motor_test (notes/experiments/E10): TB6612 AIN1 <- GPIO 4, AIN2 <- GPIO 5 (VCC, STBY,
// PWMA <- 3V3), encoder at 3.3 V straight to GPIO 8 (A) and 9 (B), pull-ups off. Wheel in the air.
//
// Every 1 ms (hardware timer -> control task):
//   speed     counts over the last 10 ms (design doc 5.6: 1 ms holds only 3-4 counts at 1 m/s)
//   duty      feedforward ks*sign(ref) + kv*ref, plus PI on (ref - speed)
//   limit     the duty stays within speed/w0 +- I_lim*R/V_bat (design doc 4.4), so the motor
//             current stays under I_lim whether driving or braking. Measured 11-17: no-load
//             about 400 rpm at 12.4 V, stall 2.6 A at 100 % (loop about 4 ohm, R below).
//   output    slow decay, 20 kHz, as in motor_test
// The integral stops growing while the duty sits on a limit (anti-windup).
//
// Commands (end with Enter):
//   v <rpm>        target wheel speed (signed); 0 stops with the controller holding 0
//   s              stop: target 0 and outputs off (coast)
//   t <rpm>        step test: from rest to <rpm>, logs 400 ms at 1 ms, then prints the samples
//                  every 5 ms and the time to 90 %; the wheel stops after
//   g <kp> <ki>    PI gains (duty per rad/s, duty per rad)
//   f <kv> <ks>    feedforward (duty per rad/s, static duty)
//   i <A>          current limit (starts at 0.9 A; TB6612 is 1.2 A per channel)
//   b <V>          battery voltage used in the limit and feedforward (no ADC yet, starts 12.4)
//   n              flip the encoder sign (if positive duty counts down)
//   p              print the settings
// While a target is set, prints every 200 ms: target, speed, duty, duty limits.

#include <driver/pcnt.h>

#define PIN_IN1 4
#define PIN_IN2 5
#define PIN_ENC_A 8
#define PIN_ENC_B 9
#define PWM_HZ 20000
#define PWM_BITS 10
#define CH_IN1 0
#define CH_IN2 1
#define PCNT_UNIT PCNT_UNIT_0
#define PCNT_LIM 30000
#define WINDOW_MS 10
#define LOG_MS 400

static const float COUNTS_PER_REV = 936.5f;              // measured 11-16 (notes/experiments/E10)
static const float RAD_PER_COUNT = 2 * PI / COUNTS_PER_REV;
static const float W0_PER_VOLT = 400.0f / 12.4f * 2 * PI / 60;  // no-load rad/s per volt
static const int PWM_MAX = (1 << PWM_BITS) - 1;

// settings (changed from the serial monitor; the control task reads them)
static volatile float kp = 0.02f, ki = 0.6f;
static volatile float kv = 1.0f / (W0_PER_VOLT * 12.4f), ks = 0.02f;  // from the 11-17 ramp
static volatile float iLim = 0.9f, rLoop = 4.0f, vBat = 12.4f;
static volatile int encSign = 1;   // 11-17 15:06 on: positive duty counts up

// shared with the control task
static volatile float target = 0;      // rad/s
static volatile bool enabled = false;
static volatile float speedNow = 0, dutyNow = 0, dutyLo = 0, dutyHi = 0;
static volatile int64_t total = 0;

// step log
struct Sample { float ref, w, duty; };
static Sample logBuf[LOG_MS];
static volatile int logN = -1;   // -1 idle, 0..LOG_MS-1 recording, LOG_MS done

static TaskHandle_t controlTask;
static hw_timer_t *timer;

static void IRAM_ATTR onTimer() {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(controlTask, &woken);
  if (woken) portYIELD_FROM_ISR();
}

static void encoderInit() {
  pcnt_config_t ch0 = {};
  ch0.pulse_gpio_num = PIN_ENC_A; ch0.ctrl_gpio_num = PIN_ENC_B;
  ch0.channel = PCNT_CHANNEL_0; ch0.unit = PCNT_UNIT;
  ch0.pos_mode = PCNT_COUNT_DEC; ch0.neg_mode = PCNT_COUNT_INC;
  ch0.lctrl_mode = PCNT_MODE_REVERSE; ch0.hctrl_mode = PCNT_MODE_KEEP;
  ch0.counter_h_lim = PCNT_LIM; ch0.counter_l_lim = -PCNT_LIM;
  pcnt_unit_config(&ch0);
  pcnt_config_t ch1 = ch0;
  ch1.pulse_gpio_num = PIN_ENC_B; ch1.ctrl_gpio_num = PIN_ENC_A;
  ch1.channel = PCNT_CHANNEL_1;
  ch1.pos_mode = PCNT_COUNT_INC; ch1.neg_mode = PCNT_COUNT_DEC;
  pcnt_unit_config(&ch1);
  // pcnt_unit_config turns the pull-ups on; the encoder board has its own (notes/experiments/E10)
  gpio_pullup_dis((gpio_num_t)PIN_ENC_A);
  gpio_pullup_dis((gpio_num_t)PIN_ENC_B);
  pcnt_set_filter_value(PCNT_UNIT, 100);
  pcnt_filter_enable(PCNT_UNIT);
  pcnt_counter_pause(PCNT_UNIT);
  pcnt_counter_clear(PCNT_UNIT);
  pcnt_counter_resume(PCNT_UNIT);
}

// The counter is read, never cleared (no counts lost between a read and a clear); it goes
// back to 0 at +-PCNT_LIM, which the difference undoes.
static int encoderDelta() {
  static int16_t last = 0;
  int16_t v;
  pcnt_get_counter_value(PCNT_UNIT, &v);
  int d = v - last;
  last = v;
  if (d > PCNT_LIM / 2) d -= PCNT_LIM;
  if (d < -PCNT_LIM / 2) d += PCNT_LIM;
  return d * encSign;
}

static void writeDuty(float d) {
  int on = (int)(fabsf(d) * PWM_MAX + 0.5f);
  if (d >= 0) { ledcWrite(CH_IN1, PWM_MAX); ledcWrite(CH_IN2, PWM_MAX - on); }
  else        { ledcWrite(CH_IN1, PWM_MAX - on); ledcWrite(CH_IN2, PWM_MAX); }
}

static void coast() { ledcWrite(CH_IN1, 0); ledcWrite(CH_IN2, 0); }

static void controlLoop(void *) {
  int window[WINDOW_MS] = {0};
  int wi = 0, wsum = 0;
  float integ = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    int d = encoderDelta();
    total += d;
    wsum += d - window[wi];
    window[wi] = d;
    wi = (wi + 1) % WINDOW_MS;
    float w = wsum * RAD_PER_COUNT * (1000.0f / WINDOW_MS);
    speedNow = w;

    if (!enabled) { integ = 0; dutyNow = 0; coast(); continue; }

    float ref = target;
    float v = vBat;
    float back = w / (W0_PER_VOLT * v);          // duty that only matches the back EMF
    float span = iLim * rLoop / v;
    float lo = max(-1.0f, back - span), hi = min(1.0f, back + span);
    float err = ref - w;
    float ff = kv * ref * (12.4f / v) + (ref > 0 ? ks : ref < 0 ? -ks : 0);
    float u = ff + kp * err + integ;
    if (u > hi) u = hi;
    else if (u < lo) u = lo;
    else integ += ki * err * 0.001f;             // anti-windup: only when not limited
    writeDuty(u);
    dutyNow = u; dutyLo = lo; dutyHi = hi;

    int n = logN;
    if (n >= 0 && n < LOG_MS) { logBuf[n] = {ref, w, u}; logN = n + 1; }
  }
}

static float rpm(float w) { return w * 60 / (2 * PI); }

static void printSettings() {
  Serial.printf("kp %.4f  ki %.3f  kv %.4f  ks %.3f  I_lim %.2f A  R %.1f ohm  V_bat %.2f V  enc sign %d\n",
                kp, ki, kv, ks, iLim, rLoop, vBat, encSign);
}

static void stepTest(float r) {
  enabled = false;
  delay(300);                                    // let the wheel stop
  logN = 0;
  target = r * 2 * PI / 60;
  enabled = true;
  while (logN < LOG_MS) delay(5);
  target = 0;
  delay(300);
  enabled = false;
  Serial.printf("step 0 -> %.0f rpm, every 5 ms: t_ms  target  speed  duty\n", r);
  int t90 = -1;
  for (int i = 0; i < LOG_MS; i++) {
    if (t90 < 0 && fabsf(rpm(logBuf[i].w)) >= 0.9f * fabsf(r)) t90 = i + 1;
    if (i % 5 == 4) Serial.printf("%4d  %6.0f  %6.1f  %6.3f\n", i + 1, rpm(logBuf[i].ref),
                                  rpm(logBuf[i].w), logBuf[i].duty);
  }
  float sum = 0;
  for (int i = LOG_MS - 100; i < LOG_MS; i++) sum += rpm(logBuf[i].w);
  if (t90 > 0) Serial.printf("90 %% reached at %d ms (gate: 100 ms)", t90);
  else Serial.print("90 % not reached within 400 ms");
  Serial.printf("; last 100 ms average %.1f rpm\n", sum / 100);
  logN = -1;
}

static void command(String line) {
  line.trim();
  if (!line.length()) return;
  char c = line[0];
  String rest = line.substring(1);
  rest.trim();
  float a = rest.toFloat(), b = 0;
  int sp = rest.indexOf(' ');
  if (sp > 0) b = rest.substring(sp + 1).toFloat();
  switch (c) {
    case 'v': target = a * 2 * PI / 60; enabled = true; Serial.printf("target %.0f rpm\n", a); break;
    case 's': enabled = false; target = 0; Serial.println("stopped (coast)"); break;
    case 't': stepTest(a); break;
    case 'g': kp = a; ki = b; printSettings(); break;
    case 'f': kv = a; ks = b; printSettings(); break;
    case 'i': iLim = constrain(a, 0.1f, 1.2f); printSettings(); break;
    case 'b': if (a > 6) vBat = a; printSettings(); break;
    case 'n': encSign = -encSign; printSettings(); break;
    case 'p': printSettings(); break;
    default: Serial.println("commands: v <rpm>, s, t <rpm>, g <kp> <ki>, f <kv> <ks>, i <A>, b <V>, n, p");
  }
}

void setup() {
  Serial.begin(115200);
  ledcSetup(CH_IN1, PWM_HZ, PWM_BITS);
  ledcSetup(CH_IN2, PWM_HZ, PWM_BITS);
  ledcAttachPin(PIN_IN1, CH_IN1);
  ledcAttachPin(PIN_IN2, CH_IN2);
  coast();
  encoderInit();
  xTaskCreatePinnedToCore(controlLoop, "control", 4096, nullptr, configMAX_PRIORITIES - 1,
                          &controlTask, 1);
  timer = timerBegin(0, 80, true);               // 1 MHz
  timerAttachInterrupt(timer, onTimer, true);
  timerAlarmWrite(timer, 1000, true);            // 1 ms
  timerAlarmEnable(timer);
  delay(500);
  Serial.println("wheel_pid: 1 kHz speed control of one wheel");
  printSettings();
  Serial.println("commands: v <rpm>, s, t <rpm>, g <kp> <ki>, f <kv> <ks>, i <A>, b <V>, n, p");
}

void loop() {
  static uint32_t lastPrint = 0;
  if (Serial.available()) command(Serial.readStringUntil('\n'));
  if (enabled && logN < 0 && millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.printf("target %6.0f  speed %6.1f rpm  duty %6.3f  limits %6.3f..%6.3f  count %lld\n",
                  rpm(target), rpm(speedNow), dutyNow, dutyLo, dutyHi, total);
  }
  delay(2);
}
