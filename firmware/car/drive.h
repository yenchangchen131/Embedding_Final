// Four-wheel base: encoders, 1 kHz control loop, planner, odometry, pose history (design doc 5.6).
// Taken from firmware/base_test (same pins, gains and commands); see its header for the details
// of the speed control. Added here: the pose history for the fit (design doc 5.2), the goal
// mailbox the vision task writes, and a dead-man timeout for driving from the phone.
#pragma once
#include <driver/pcnt.h>
#include <Preferences.h>

#define PWM_HZ 20000
#define PWM_BITS 10
#define PCNT_LIM 30000
#define WINDOW_MS 10
#define PIN_VBAT 1
#define LOG_N 1500                 // 1.5 s at 1 ms
#define HIST_N 1024                // pose history, about 1 s at 1 ms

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
// iLim 1.1 A since 12-07 (was 0.9): the right wheels hit the limit when accelerating; with 1.1 a
// 30 cm move reached 90 % in 516-524 ms (gate 550), TB6612 not hot after the runs.
static volatile float iLim = 1.1f, rLoop = 4.0f, vBat = 12.4f;
// accel 3.0 since 12-07 (2.0 earlier that day was measured with the front left wheel loose).
// kTheta 8 since 12-07 (was 3): in strafes the wheels turned the car 8-9 deg before the heading hold
// pulled it back; 8 held it to about 2-4 deg, no oscillation.
static volatile float accel = 3.0f, vMax = 1.2f, kTheta = 8.0f;
// Strafe slip correction for the odometry (12-07, see the encoder loop): real sideways distance
// per sideways wheel distance, and extra turn (rad, + = left) per metre of sideways wheel motion.
// Off (1, 0) since 12-07: the 0.678 / -0.704 measured that day (20.3 cm and 13 deg right for
// 30 cm) came from the front left wheel being loose on its shaft; tightened, a 30 cm strafe went
// 29 cm and 2 deg. 'e <scale> <yaw>' sets them until restart if a floor ever needs it.
static volatile float strafeScale = 1.0f, strafeYaw = 0.0f;
static int motDir[NW] = {1, 1, 1, 1}, encSign[NW] = {1, 1, 1, 1};

enum DriveMode { M_IDLE, M_RAW, M_WHEEL, M_VEL, M_MOVE };
static volatile DriveMode mode = M_IDLE;
static volatile float wheelRef[NW];            // rad/s, M_WHEEL
static volatile float rawDuty[NW];             // M_RAW (wheel check)
static volatile float cmdVx, cmdVy;            // m/s, world frame, M_VEL
static volatile bool moveDone = false, stalled = false, lowBat = false;
static volatile float goalX, goalY;            // m, world frame, M_MOVE; set with setGoal()
static portMUX_TYPE goalMux = portMUX_INITIALIZER_UNLOCKED;
static float vCut = 9.9f;          // V, 3 cells x 3.3 V
static uint8_t lowCount = 0;       // 100 ms readings in a row under vCut
static uint8_t okCount = 0;        // 100 ms readings in a row at or over V_RECOVER
// Low battery clears again after 2 s at 11.0 V or more. Turning the switch off leaves VM decaying
// slowly through the 120 k divider and the 330 uF capacitors, through 9.9 V for well over 2 s,
// which latched lowBat for good on 12-02 although the battery was at 12.4 V. A 3S pack that really
// ran down does not rest back up to 11.0 V (3.67 V a cell).
static const float V_RECOVER = 11.0f;
static bool batteryOn = false;     // the switch is on (GPIO 1 reads over 6 V)

// state written by the control task
static volatile float wNow[NW], dutyNow[NW];
static volatile int64_t counts[NW];
static volatile float odoX = 0, odoY = 0, odoTh = 0;

struct Pose { int64_t t; float x, y, th; };
static Pose hist[HIST_N];
static volatile uint32_t histHead = 0;   // next slot; entries below it are complete

struct Sample {
  float x, y, v, th, encTh;
  int16_t ref[4], act[4];  // wheel speed asked and measured, rpm (FL FR RL RR)
  int8_t duty[4];          // duty, percent
};
static volatile float encTh = 0;  // heading from the wheels alone, without the strafe correction
static Sample logBuf[LOG_N];
static volatile int logN = -1;

static TaskHandle_t controlTask;
static hw_timer_t *timer;
static Preferences prefs;

static void setGoal(float x, float y) {
  portENTER_CRITICAL(&goalMux);
  goalX = x;
  goalY = y;
  moveDone = false;
  portEXIT_CRITICAL(&goalMux);
}

// Where the car was at time t (esp_timer us), interpolated from the history. Called from the
// vision task; the control task only ever writes the slot at histHead, which is not read here.
static Pose poseAt(int64_t t) {
  uint32_t h = histHead;
  if (h == 0) return {t, odoX, odoY, odoTh};
  uint32_t oldest = h > HIST_N - 8 ? h - (HIST_N - 8) : 0;
  for (uint32_t k = h - 1; k > oldest; k--) {
    const Pose &a = hist[(k - 1) % HIST_N], &b = hist[k % HIST_N];
    if (a.t <= t) {
      if (t >= b.t) return b;
      float f = (float)(t - a.t) / (float)(b.t - a.t);
      return {t, a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), a.th + f * (b.th - a.th)};
    }
  }
  return hist[oldest % HIST_N];
}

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
    // Strafe slip correction (off by default, see strafeScale): puts a known sideways slip into
    // the odometry, so the heading hold sees the turn and the planner goes the real distance.
    encTh += dth;
    dth += strafeYaw * dyc;
    dyc *= strafeScale;
    float th = odoTh + dth / 2;
    odoX += dxc * cosf(th) - dyc * sinf(th);
    odoY += dxc * sinf(th) + dyc * cosf(th);
    odoTh += dth;
    uint32_t h = histHead;
    hist[h % HIST_N] = {esp_timer_get_time(), odoX, odoY, odoTh};
    histHead = h + 1;

    if (mode == M_IDLE || stalled || lowBat) {
      for (int i = 0; i < NW; i++) { integ[i] = 0; dutyNow[i] = 0; stallMs[i] = 0; }
      vx = vy = 0;
      coastAll();
      continue;
    }

    if (mode == M_RAW) {
      for (int i = 0; i < NW; i++) { writeDuty(i, rawDuty[i]); dutyNow[i] = rawDuty[i]; }
      continue;
    }

    // wheel targets
    float ref[NW];
    if (mode == M_WHEEL) {
      for (int i = 0; i < NW; i++) ref[i] = wheelRef[i];
    } else {
      float tx, ty;                                  // desired velocity, world frame
      if (mode == M_VEL) { tx = cmdVx; ty = cmdVy; }
      else {
        portENTER_CRITICAL(&goalMux);
        float gx = goalX, gy = goalY;
        portEXIT_CRITICAL(&goalMux);
        float ex = gx - odoX, ey = gy - odoY, dist = sqrtf(ex * ex + ey * ey);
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
    if (n >= 0 && n < LOG_N) {
      Sample &sm = logBuf[n];
      sm = {odoX, odoY, sqrtf(vx * vx + vy * vy), odoTh, encTh};
      for (int i = 0; i < NW; i++) {
        sm.ref[i] = (int16_t)lroundf(ref[i] * 60 / (2 * PI));
        sm.act[i] = (int16_t)lroundf(wNow[i] * 60 / (2 * PI));
        sm.duty[i] = (int8_t)lroundf(dutyNow[i] * 100);
      }
      logN = n + 1;
    }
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
  Log.printf("kp %.4f ki %.3f kv %.4f ks %.3f  I_lim %.2f A  R %.1f ohm  V_bat %.2f V  a %.2f m/s2  v_max %.2f m/s\n",
                kp, ki, kv, ks, iLim, rLoop, vBat, accel, vMax);
  Log.printf("  strafe scale %.3f, yaw %.3f rad/m, heading gain %.1f\n", strafeScale, strafeYaw, kTheta);
  Log.printf("  cutoff %.2f V%s\n", vCut, lowBat ? "  LOW BATTERY: stopped until the switch is turned off or 11.0 V" : "");
  for (int i = 0; i < NW; i++) Log.printf("  %s motor %+d encoder %+d\n", NAMES[i], motDir[i], encSign[i]);
}

static void stopDrive() { mode = M_IDLE; delay(5); }

static void zeroOdometry() {
  odoX = odoY = odoTh = encTh = 0;
  setGoal(0, 0);
}

// Drive each wheel forward at 25 % duty for 0.6 s; if the count goes down the encoder is
// backwards. Plain duty, not the speed loop, which would push harder and harder in that case.
static void checkWheels() {
  stopDrive();
  Log.println("checking each wheel (wheels in the air): 25 % duty for 0.6 s");
  for (int i = 0; i < NW; i++) {
    int64_t c0 = counts[i];
    for (int k = 0; k < NW; k++) rawDuty[k] = 0;
    rawDuty[i] = 0.25f;
    mode = M_RAW;
    delay(600);
    stopDrive();
    delay(400);
    int64_t d = counts[i] - c0;
    if (d < 0) encSign[i] = -encSign[i];
    Log.printf("  %s: %lld counts%s\n", NAMES[i], d, d < 0 ? " -> encoder sign flipped" :
                  d == 0 ? "  (nothing: check the encoder wires)" : "");
  }
  saveSigns();
}

// Move by dx, dy cm from here (odometry zeroed first) and print the log, as base_test's 'm'.
static void moveTest(float dxcm, float dycm) {
  stopDrive();
  stalled = false;
  zeroOdometry();
  float dx = dxcm / 100, dy = dycm / 100, dist = sqrtf(dx * dx + dy * dy);
  setGoal(dx, dy);
  logN = 0;
  mode = M_MOVE;
  while (logN < LOG_N && !stalled) delay(5);
  mode = M_IDLE;
  int t90 = -1, t1cm = -1;
  for (int i = 0; i < logN; i++) {
    float ex = dx - logBuf[i].x, ey = dy - logBuf[i].y, rem = sqrtf(ex * ex + ey * ey);
    if (t90 < 0 && rem <= 0.1f * dist) t90 = i + 1;
    if (t1cm < 0 && rem <= 0.01f) t1cm = i + 1;
  }
  Log.printf("move %.0f cm forward, %.0f cm left; every 20 ms: t_ms  x_cm  y_cm  v_plan_m/s  heading_deg  wheel_heading_deg  | rpm asked FL FR RL RR | rpm measured FL FR RL RR | duty %% FL FR RL RR\n", dxcm, dycm);
  for (int i = 19; i < logN; i += 20) {
    const Sample &q = logBuf[i];
    Log.printf("%5d  %6.1f  %6.1f  %5.2f  %6.1f  %6.1f  | %4d %4d %4d %4d | %4d %4d %4d %4d | %4d %4d %4d %4d\n",
               i + 1, q.x * 100, q.y * 100, q.v, q.th * 180 / PI, q.encTh * 180 / PI,
               q.ref[0], q.ref[1], q.ref[2], q.ref[3], q.act[0], q.act[1], q.act[2], q.act[3],
               q.duty[0], q.duty[1], q.duty[2], q.duty[3]);
  }
  if (stalled) Log.println("STOPPED: a wheel stalled");
  Log.printf("90 %% at %d ms, within 1 cm at %d ms (gate: 30 cm <= 550 ms); end x %.1f y %.1f cm, heading %.1f deg\n",
                t90, t1cm, odoX * 100, odoY * 100, odoTh * 180 / PI);
  logN = -1;
}

// Every 100 ms from loop(): battery voltage; sets lowBat after 2 s under the cutoff and clears it
// after 2 s at V_RECOVER or more, or when the switch is turned off.
// Switch off (12-07): VM then falls slowly through the 120 kOhm divider and passes 9.9-6 V for
// longer than 2 s, so turning the switch off with the main board on set lowBat ("battery under
// 9.9 V" right after flashing). Clearing it under 6 V fixes that and keeps the protection: a
// battery that is really low trips again 2 s after the switch is back on.
static void readBattery() {
  float v = analogReadMilliVolts(PIN_VBAT) / 1000.0f * 6;   // 100k over 20k
  batteryOn = v > 6;
  vBat = batteryOn ? v : 12.4f;
  if (!batteryOn) {
    if (lowBat) Log.println("battery switch off: low-battery stop cleared");
    lowBat = false;
    lowCount = okCount = 0;
    return;
  }
  if (v < vCut) {
    if (lowCount < 255) lowCount++;
    if (lowCount >= 20) lowBat = true;
  } else {
    lowCount = 0;
  }
  if (lowBat && batteryOn && v >= V_RECOVER) {
    if (++okCount >= 20) { lowBat = false; okCount = 0; Log.printf("battery back at %.2f V\n", v); }
  } else {
    okCount = 0;
  }
}

static void driveSetup() {
  prefs.begin("base", false);    // same keys as base_test, so the wheel directions carry over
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
}
