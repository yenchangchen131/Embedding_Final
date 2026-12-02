// ESP32-S3-DevKitM-1: the four-wheel base (design doc 4.5, 5.6), for the week 3 gate
// "from rest, move 30 cm in <= 0.55 s, forward and sideways".
// Board: ESP32S3 Dev Module. Serial monitor 115200 (the USB-UART port, UART0).
//
// Wiring: mechanical/perfboard_wiring.md. Pins (design doc 4.5):
//   FL  IN 4, 5    encoder 8, 9        FR  IN 6, 7    encoder 10, 11
//   RL  IN 15, 16  encoder 12, 13      RR  IN 17, 18  encoder 14, 21
//   battery voltage on GPIO 1 through 100k/20k (falls back to 12.4 V if it reads under 6 V)
// Encoders at 3.3 V, pins' pull-ups off (notes/experiments/E10).
//
// Each wheel runs the speed control of wheel_pid (notes/experiments/E11): 10 ms speed window, feedforward
// plus PI, duty kept within back-EMF duty +- I_lim*R/V_bat. On top, every 1 ms:
//   planner    target speed toward the goal, sqrt(2*a*remaining) capped at v_max, its change
//              limited to a per second; the heading is held at 0 with a P term (no turning)
//   kinematics car (vx forward, vy left, w) -> wheel speeds (design doc 5.6), r = 0.04 m,
//              L = 0.110 + 0.180 m (axle to centre, wheel to centre, from plate_layout)
//   odometry   from the counts of each wheel, so no count is lost to the speed window
//   stall      a wheel at >= 80 % of its duty limit and under 10 rpm for 300 ms stops all
//   low battery  V_bat under 9.9 V (3.3 V a cell) for 2 s in a row stops all and refuses c, w, m, v
//              until reset; there is no protection board (notes/decisions.md 11/30). A reading under
//              6 V means the switch is off and is ignored. 'k <V>' moves the cutoff for a test only.
//
// First time on the car (wheels in the air):
//   c          checks each wheel: drives it forward briefly and flips its encoder sign if the
//              count goes down (saved)
//   w <i> <rpm> turns one wheel (0 FL, 1 FR, 2 RL, 3 RR); look whether it rolls the car forward
//   x <i>      flips that wheel's motor direction (and its encoder sign with it; saved)
// Then on the floor:
//   m <dx> <dy> move by dx cm forward, dy cm left; logs and prints the time to 90 % and to
//              within 1 cm, and the end position from odometry
//   v <vx> <vy> drive at vx, vy m/s until s
//   s          stop (coast)
//   a <m/s2>, u <m/s>   acceleration and top speed of the planner
//   g <kp> <ki>, f <kv> <ks>, i <A>, b <V>   as in wheel_pid
//   o          print the odometry; z zeroes it
//   p          print the settings

#include <driver/pcnt.h>
#include <Preferences.h>

#define PWM_HZ 20000
#define PWM_BITS 10
#define PCNT_LIM 30000
#define WINDOW_MS 10
#define PIN_VBAT 1
#define LOG_N 1500                 // 1.5 s at 1 ms

enum { FL, FR, RL, RR, NW };
static const char *NAMES[NW] = {"FL", "FR", "RL", "RR"};
static const uint8_t PIN_IN1[NW] = {4, 6, 15, 17}, PIN_IN2[NW] = {5, 7, 16, 18};
static const uint8_t PIN_A[NW] = {8, 10, 12, 14}, PIN_B[NW] = {9, 11, 13, 21};

static const float R_WHEEL = 0.04f, L_SUM = 0.110f + 0.180f;
static const float COUNTS_PER_REV = 936.5f;               // notes/experiments/E10
static const float RAD_PER_COUNT = 2 * PI / COUNTS_PER_REV;
static const float W0_PER_VOLT = 400.0f / 12.4f * 2 * PI / 60;
static const int PWM_MAX = (1 << PWM_BITS) - 1;

static volatile float kp = 0.02f, ki = 0.6f, kv = 1.0f / (W0_PER_VOLT * 12.4f), ks = 0.02f;
static volatile float iLim = 0.9f, rLoop = 4.0f, vBat = 12.4f;
static volatile float accel = 2.5f, vMax = 1.2f, kTheta = 3.0f;
static int motDir[NW] = {1, 1, 1, 1}, encSign[NW] = {1, 1, 1, 1};

enum Mode { IDLE, RAW, WHEEL, VEL, MOVE };
static volatile Mode mode = IDLE;
static volatile float wheelRef[NW];            // rad/s, for WHEEL mode
static volatile float rawDuty[NW];             // for RAW mode (wheel check)
static volatile float cmdVx, cmdVy;            // m/s, for VEL mode
static volatile float goalX, goalY;            // m, for MOVE mode
static volatile bool moveDone = false, stalled = false, lowBat = false;
static float vCut = 9.9f;          // V, 3 cells x 3.3 V
static uint8_t lowCount = 0;       // 100 ms readings in a row under vCut

// state written by the control task
static volatile float wNow[NW], dutyNow[NW];
static volatile int64_t counts[NW];
static volatile float odoX = 0, odoY = 0, odoTh = 0;

struct Sample { float x, y, v; };
static Sample logBuf[LOG_N];
static volatile int logN = -1;

static TaskHandle_t controlTask;
static hw_timer_t *timer;
static Preferences prefs;

static void IRAM_ATTR onTimer() {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(controlTask, &woken);
  if (woken) portYIELD_FROM_ISR();
}

static void encoderInit(int i) {
  pcnt_unit_t u = (pcnt_unit_t)i;
  pcnt_config_t ch0 = {};
  ch0.pulse_gpio_num = PIN_A[i]; ch0.ctrl_gpio_num = PIN_B[i];
  ch0.channel = PCNT_CHANNEL_0; ch0.unit = u;
  ch0.pos_mode = PCNT_COUNT_DEC; ch0.neg_mode = PCNT_COUNT_INC;
  ch0.lctrl_mode = PCNT_MODE_REVERSE; ch0.hctrl_mode = PCNT_MODE_KEEP;
  ch0.counter_h_lim = PCNT_LIM; ch0.counter_l_lim = -PCNT_LIM;
  pcnt_unit_config(&ch0);
  pcnt_config_t ch1 = ch0;
  ch1.pulse_gpio_num = PIN_B[i]; ch1.ctrl_gpio_num = PIN_A[i];
  ch1.channel = PCNT_CHANNEL_1;
  ch1.pos_mode = PCNT_COUNT_INC; ch1.neg_mode = PCNT_COUNT_DEC;
  pcnt_unit_config(&ch1);
  // pcnt_unit_config turns the pull-ups on; the encoder boards have their own (notes/experiments/E10)
  gpio_pullup_dis((gpio_num_t)PIN_A[i]);
  gpio_pullup_dis((gpio_num_t)PIN_B[i]);
  pcnt_set_filter_value(u, 100);
  pcnt_filter_enable(u);
  pcnt_counter_pause(u);
  pcnt_counter_clear(u);
  pcnt_counter_resume(u);
}

// read, never cleared; the counter goes back to 0 at +-PCNT_LIM, which the difference undoes
static int encoderDelta(int i) {
  static int16_t last[NW];
  int16_t v;
  pcnt_get_counter_value((pcnt_unit_t)i, &v);
  int d = v - last[i];
  last[i] = v;
  if (d > PCNT_LIM / 2) d -= PCNT_LIM;
  if (d < -PCNT_LIM / 2) d += PCNT_LIM;
  return d * encSign[i];
}

// slow decay, 20 kHz; d in -1..1, positive = this wheel's forward
static void writeDuty(int i, float d) {
  d *= motDir[i];
  int on = (int)(fabsf(d) * PWM_MAX + 0.5f);
  if (d >= 0) { ledcWrite(2 * i, PWM_MAX); ledcWrite(2 * i + 1, PWM_MAX - on); }
  else        { ledcWrite(2 * i, PWM_MAX - on); ledcWrite(2 * i + 1, PWM_MAX); }
}

static void coastAll() { for (int c = 0; c < 2 * NW; c++) ledcWrite(c, 0); }

static void controlLoop(void *) {
  int window[NW][WINDOW_MS] = {};
  int wsum[NW] = {}, wi = 0;
  float integ[NW] = {};
  int stallMs[NW] = {};
  float vx = 0, vy = 0;          // planner output, m/s
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    // encoders, speed, odometry
    float dphi[NW];
    for (int i = 0; i < NW; i++) {
      int d = encoderDelta(i);
      counts[i] += d;
      dphi[i] = d * RAD_PER_COUNT;
      wsum[i] += d - window[i][wi];
      window[i][wi] = d;
      wNow[i] = wsum[i] * RAD_PER_COUNT * (1000.0f / WINDOW_MS);
    }
    wi = (wi + 1) % WINDOW_MS;
    float dxc = R_WHEEL * (dphi[FL] + dphi[FR] + dphi[RL] + dphi[RR]) / 4;
    float dyc = R_WHEEL * (-dphi[FL] + dphi[FR] + dphi[RL] - dphi[RR]) / 4;
    float dth = R_WHEEL * (-dphi[FL] + dphi[FR] - dphi[RL] + dphi[RR]) / (4 * L_SUM);
    float th = odoTh + dth / 2;
    odoX += dxc * cosf(th) - dyc * sinf(th);
    odoY += dxc * sinf(th) + dyc * cosf(th);
    odoTh += dth;

    if (mode == IDLE || stalled || lowBat) {
      for (int i = 0; i < NW; i++) { integ[i] = 0; dutyNow[i] = 0; stallMs[i] = 0; }
      vx = vy = 0;
      coastAll();
      continue;
    }

    if (mode == RAW) {
      for (int i = 0; i < NW; i++) { writeDuty(i, rawDuty[i]); dutyNow[i] = rawDuty[i]; }
      continue;
    }

    // wheel targets
    float ref[NW];
    if (mode == WHEEL) {
      for (int i = 0; i < NW; i++) ref[i] = wheelRef[i];
    } else {
      float tx, ty;                                  // desired velocity, world frame
      if (mode == VEL) { tx = cmdVx; ty = cmdVy; }
      else {
        float ex = goalX - odoX, ey = goalY - odoY, dist = sqrtf(ex * ex + ey * ey);
        float sp = min((float)vMax, sqrtf(2 * accel * dist));
        if (dist < 0.003f) { sp = 0; moveDone = true; }
        tx = dist > 1e-6f ? ex / dist * sp : 0;
        ty = dist > 1e-6f ? ey / dist * sp : 0;
      }
      float dvx = tx - vx, dvy = ty - vy, dv = sqrtf(dvx * dvx + dvy * dvy), dvMax = accel * 0.001f;
      if (dv > dvMax) { dvx *= dvMax / dv; dvy *= dvMax / dv; }
      vx += dvx; vy += dvy;
      // world -> car frame, and hold the heading at 0
      float c = cosf(odoTh), s = sinf(odoTh);
      float bx = c * vx + s * vy, by = -s * vx + c * vy, w = -kTheta * odoTh;
      ref[FL] = (bx - by - L_SUM * w) / R_WHEEL;
      ref[FR] = (bx + by + L_SUM * w) / R_WHEEL;
      ref[RL] = (bx + by - L_SUM * w) / R_WHEEL;
      ref[RR] = (bx - by + L_SUM * w) / R_WHEEL;
    }

    // speed control per wheel
    float v = vBat, span = iLim * rLoop / v;
    for (int i = 0; i < NW; i++) {
      float back = wNow[i] / (W0_PER_VOLT * v);
      float lo = max(-1.0f, back - span), hi = min(1.0f, back + span);
      float err = ref[i] - wNow[i];
      float ff = kv * ref[i] * (12.4f / v) + (ref[i] > 0 ? ks : ref[i] < 0 ? -ks : 0);
      float u = ff + kp * err + integ[i];
      if (u > hi) u = hi;
      else if (u < lo) u = lo;
      else integ[i] += ki * err * 0.001f;
      writeDuty(i, u);
      dutyNow[i] = u;
      // stall: pushing near the limit while hardly turning
      bool pushing = (u > 0 && u >= 0.8f * hi) || (u < 0 && u <= 0.8f * lo);
      stallMs[i] = (pushing && fabsf(wNow[i]) < 1.0f && fabsf(ref[i]) > 1.0f) ? stallMs[i] + 1 : 0;
      if (stallMs[i] >= 300) stalled = true;
    }

    int n = logN;
    if (n >= 0 && n < LOG_N) { logBuf[n] = {odoX, odoY, sqrtf(vx * vx + vy * vy)}; logN = n + 1; }
  }
}

static float rpm(float w) { return w * 60 / (2 * PI); }

static void saveSigns() {
  for (int i = 0; i < NW; i++) {
    prefs.putChar((String("m") + i).c_str(), motDir[i]);
    prefs.putChar((String("e") + i).c_str(), encSign[i]);
  }
}

static void printSettings() {
  Serial.printf("kp %.4f ki %.3f kv %.4f ks %.3f  I_lim %.2f A  R %.1f ohm  V_bat %.2f V  a %.2f m/s2  v_max %.2f m/s\n",
                kp, ki, kv, ks, iLim, rLoop, vBat, accel, vMax);
  Serial.printf("  cutoff %.2f V%s\n", vCut, lowBat ? "  LOW BATTERY: stopped until reset" : "");
  for (int i = 0; i < NW; i++) Serial.printf("  %s motor %+d encoder %+d\n", NAMES[i], motDir[i], encSign[i]);
}

static void stopAll() { mode = IDLE; delay(5); }

// Drive each wheel forward at 25 % duty for 0.6 s; if the count goes down the encoder is
// backwards. Plain duty, not the speed loop, which would push harder and harder in that case.
static void checkWheels() {
  stopAll();
  Serial.println("checking each wheel (wheels in the air): 25 % duty for 0.6 s");
  for (int i = 0; i < NW; i++) {
    int64_t c0 = counts[i];
    for (int k = 0; k < NW; k++) rawDuty[k] = 0;
    rawDuty[i] = 0.25f;
    mode = RAW;
    delay(600);
    stopAll();
    delay(400);
    int64_t d = counts[i] - c0;
    if (d < 0) encSign[i] = -encSign[i];
    Serial.printf("  %s: %lld counts%s\n", NAMES[i], d, d < 0 ? " -> encoder sign flipped" :
                  d == 0 ? "  (nothing: check the encoder wires)" : "");
  }
  saveSigns();
  Serial.println("now 'w <i> 60' each wheel and check that it would roll the car forward; 'x <i>' if not");
}

static void moveTest(float dxcm, float dycm) {
  stopAll();
  stalled = false;
  odoX = odoY = odoTh = 0;
  float dx = dxcm / 100, dy = dycm / 100, dist = sqrtf(dx * dx + dy * dy);
  goalX = dx; goalY = dy; moveDone = false;
  logN = 0;
  mode = MOVE;
  while (logN < LOG_N && !stalled) delay(5);
  mode = IDLE;
  int t90 = -1, t1cm = -1;
  for (int i = 0; i < logN; i++) {
    float ex = dx - logBuf[i].x, ey = dy - logBuf[i].y, rem = sqrtf(ex * ex + ey * ey);
    if (t90 < 0 && rem <= 0.1f * dist) t90 = i + 1;
    if (t1cm < 0 && rem <= 0.01f) t1cm = i + 1;
  }
  Serial.printf("move %.0f cm forward, %.0f cm left; every 20 ms: t_ms  x_cm  y_cm  v_plan_m/s\n", dxcm, dycm);
  for (int i = 19; i < logN; i += 20)
    Serial.printf("%5d  %6.1f  %6.1f  %5.2f\n", i + 1, logBuf[i].x * 100, logBuf[i].y * 100, logBuf[i].v);
  if (stalled) Serial.println("STOPPED: a wheel stalled");
  Serial.printf("90 %% at %d ms, within 1 cm at %d ms (gate: 30 cm <= 550 ms); end x %.1f y %.1f cm, heading %.1f deg\n",
                t90, t1cm, odoX * 100, odoY * 100, odoTh * 180 / PI);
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
  int i = constrain((int)a, 0, NW - 1);
  if (lowBat && strchr("cwmv", c)) {
    Serial.printf("refused: low battery (cutoff %.2f V); charge it, then reset\n", vCut);
    return;
  }
  switch (c) {
    case 'c': checkWheels(); break;
    case 'w':
      for (int k = 0; k < NW; k++) wheelRef[k] = 0;
      wheelRef[i] = b * 2 * PI / 60; stalled = false; mode = WHEEL;
      Serial.printf("%s at %.0f rpm\n", NAMES[i], b); break;
    case 'x': motDir[i] = -motDir[i]; encSign[i] = -encSign[i]; saveSigns(); printSettings(); break;
    case 'm': moveTest(a, b); break;
    case 'v': cmdVx = a; cmdVy = b; odoTh = 0; stalled = false; mode = VEL;
      Serial.printf("driving at %.2f, %.2f m/s\n", a, b); break;
    case 's': stopAll(); Serial.println("stopped (coast)"); break;
    case 'a': if (a > 0) accel = a; printSettings(); break;
    case 'u': if (a > 0) vMax = a; printSettings(); break;
    case 'g': kp = a; ki = b; printSettings(); break;
    case 'f': kv = a; ks = b; printSettings(); break;
    case 'i': iLim = constrain(a, 0.1f, 1.2f); printSettings(); break;
    case 'b': if (a > 6) vBat = a; printSettings(); break;
    case 'o': Serial.printf("x %.1f cm  y %.1f cm  heading %.1f deg\n", odoX * 100, odoY * 100, odoTh * 180 / PI); break;
    case 'z': odoX = odoY = odoTh = 0; Serial.println("odometry zeroed"); break;
    case 'p': printSettings(); break;
    case 'k': if (a > 6 && a < 13) vCut = a; lowCount = 0; printSettings(); break;
    default: Serial.println("commands: c, w <i> <rpm>, x <i>, m <dx> <dy>, v <vx> <vy>, s, a, u, g, f, i, b, k, o, z, p");
  }
}

void setup() {
  Serial.begin(115200);
  prefs.begin("base", false);
  for (int i = 0; i < NW; i++) {
    motDir[i] = prefs.getChar((String("m") + i).c_str(), 1);
    encSign[i] = prefs.getChar((String("e") + i).c_str(), 1);
  }
  for (int i = 0; i < NW; i++) {
    ledcSetup(2 * i, PWM_HZ, PWM_BITS);
    ledcSetup(2 * i + 1, PWM_HZ, PWM_BITS);
    ledcAttachPin(PIN_IN1[i], 2 * i);
    ledcAttachPin(PIN_IN2[i], 2 * i + 1);
    encoderInit(i);
  }
  coastAll();
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
  xTaskCreatePinnedToCore(controlLoop, "control", 6144, nullptr, configMAX_PRIORITIES - 1,
                          &controlTask, 1);
  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, onTimer, true);
  timerAlarmWrite(timer, 1000, true);
  timerAlarmEnable(timer);
  delay(500);
  Serial.println("base_test: four-wheel base");
  printSettings();
  Serial.println("commands: c, w <i> <rpm>, x <i>, m <dx> <dy>, v <vx> <vy>, s, a, u, g, f, i, b, k, o, z, p");
}

void loop() {
  static uint32_t lastPrint = 0, lastAdc = 0;
  if (Serial.available()) command(Serial.readStringUntil('\n'));
  if (millis() - lastAdc >= 100) {
    lastAdc = millis();
    float v = analogReadMilliVolts(PIN_VBAT) / 1000.0f * 6;   // 100k over 20k
    vBat = v > 6 ? v : 12.4f;
    if (v > 6 && v < vCut) {
      if (lowCount < 255) lowCount++;
      if (lowCount >= 20 && !lowBat) {
        lowBat = true;
        mode = IDLE;
        Serial.printf("STOPPED: battery %.2f V, under %.2f V for 2 s; charge it, then reset\n", v, vCut);
      }
    } else {
      lowCount = 0;
    }
  }
  if (stalled && mode != IDLE) { mode = IDLE; Serial.println("STOPPED: a wheel stalled"); }
  if ((mode == WHEEL || mode == VEL) && millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.printf("rpm FL %6.1f FR %6.1f RL %6.1f RR %6.1f  duty %5.2f %5.2f %5.2f %5.2f  x %.1f y %.1f cm  V %.1f\n",
                  rpm(wNow[FL]), rpm(wNow[FR]), rpm(wNow[RL]), rpm(wNow[RR]),
                  dutyNow[FL], dutyNow[FR], dutyNow[RL], dutyNow[RR], odoX * 100, odoY * 100, vBat);
  }
  delay(2);
}
