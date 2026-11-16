// ESP32-S3-DevKitM-1: one motor through a TB6612, with its encoder counted by the PCNT.
// Board: ESP32S3 Dev Module. Serial monitor 115200 (the USB-UART port, UART0).
//
// What it is for (design doc 3.4, 4.4): before soldering the perfboards, check that
//   - the encoder counts, in the right direction, and how many counts one output turn is;
//   - the motor starts at what duty, and how fast it turns with no load (wheel in the air);
//   - the start current stays under the TB6612's 1.2 A (read on a multimeter in series with VM).
//
// Do this first with a multimeter, not this sketch: power the encoder from 5 V, turn the shaft
// slowly by hand and read A and B against GND. If the high level is near 5 V, A and B must go
// through the dividers (design doc 4.3) before they reach GPIO 8 and 9. If it is near 0 V or
// nothing (open collector), connect them straight and turn the pins' pull-ups back on.
//
// Wiring (design doc 4.4, 4.5; motor FL):
//   TB6612 VM <- 3S battery + (through the fuse and switch), GND <- battery - and DevKitM-1 GND
//   TB6612 VCC, STBY, PWMA <- 3V3;  AIN1 <- GPIO 4, AIN2 <- GPIO 5;  AO1, AO2 -> motor M+, M-
//   encoder VCC <- 5V, GND <- GND, A -> GPIO 8, B -> GPIO 9
// Slow decay as in the design: forward is IN1 high and IN2 low for the "on" part of the PWM;
// reverse swaps them. 20 kHz.
//
// Commands (end with Enter):
//   d <-100..100>  duty in %, the sign is the direction (limited to the max below)
//   s              stop (both inputs high: short brake)
//   r              ramp 0 -> max in 5 % steps, 1 s each; prints the average rpm of each step
//   m <0..100>     max duty in % (starts at 50: keep the start current down until it is measured)
//   c <counts>     counts per output turn (starts at 937 = 11 pulses x 4 edges x 21.3, unverified)
//   z              zero the count; then turn the wheel 10 turns by hand and divide by 10
//   p              print the count once
//   l              for 10 s, print the A and B pin levels each time they change (wiring check)
//   f <0..1023>    encoder glitch filter in 12.5 ns cycles (starts at 100 = 1.25 us)
// Every 200 ms while the motor runs: time, duty, count, counts/s, rpm of the output shaft.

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
#define PRINT_MS 200

static const int PWM_MAX = (1 << PWM_BITS) - 1;
static float maxDuty = 50, duty = 0, countsPerRev = 11 * 4 * 21.3f;
static int64_t total = 0;    // counts since zero
static bool braking = false;
// Edges on each pin, counted by GPIO interrupts beside the PCNT: if these keep rising with speed
// while the PCNT count falls, the decoding is at fault, not the signals.
static volatile uint32_t edgesA = 0, edgesB = 0;
static void IRAM_ATTR onA() { edgesA++; }
static void IRAM_ATTR onB() { edgesB++; }

static void encoderInit() {
  // quadrature x4: each channel counts both edges of its pin, direction from the other pin
  pcnt_config_t ch0 = {};
  ch0.pulse_gpio_num = PIN_ENC_A; ch0.ctrl_gpio_num = PIN_ENC_B;
  ch0.channel = PCNT_CHANNEL_0; ch0.unit = PCNT_UNIT;
  ch0.pos_mode = PCNT_COUNT_DEC; ch0.neg_mode = PCNT_COUNT_INC;
  ch0.lctrl_mode = PCNT_MODE_REVERSE; ch0.hctrl_mode = PCNT_MODE_KEEP;
  ch0.counter_h_lim = 32000; ch0.counter_l_lim = -32000;
  pcnt_unit_config(&ch0);
  pcnt_config_t ch1 = ch0;
  ch1.pulse_gpio_num = PIN_ENC_B; ch1.ctrl_gpio_num = PIN_ENC_A;
  ch1.channel = PCNT_CHANNEL_1;
  ch1.pos_mode = PCNT_COUNT_INC; ch1.neg_mode = PCNT_COUNT_DEC;
  pcnt_unit_config(&ch1);
  // pcnt_unit_config turns on the pins' pull-ups. With the 20k/40k divider in front, the pull-up
  // (about 45k to 3.3 V) lifts a low A or B to about 0.8-0.9 V (measured 0.9 V on 11-16), above
  // the ESP32-S3's 0.825 V low limit, and the pin stops seeing lows. The encoder board has its
  // own 5.1k pull-ups, so turn them off.
  gpio_pullup_dis((gpio_num_t)PIN_ENC_A);
  gpio_pullup_dis((gpio_num_t)PIN_ENC_B);
  pcnt_set_filter_value(PCNT_UNIT, 100);   // ignore pulses under 1.25 us
  pcnt_filter_enable(PCNT_UNIT);
  pcnt_counter_pause(PCNT_UNIT);
  pcnt_counter_clear(PCNT_UNIT);
  pcnt_counter_resume(PCNT_UNIT);
}

// Read and clear every few ms, well before the 32000 limit (about 6,200 counts/s at 399 rpm).
// A count landing between the read and the clear is lost; fine for this test.
static void encoderPoll() {
  int16_t v;
  pcnt_get_counter_value(PCNT_UNIT, &v);
  pcnt_counter_clear(PCNT_UNIT);
  total += v;
}

static void setDuty(float d) {
  d = constrain(d, -maxDuty, maxDuty);
  duty = d;
  braking = false;
  int on = (int)(fabsf(d) / 100 * PWM_MAX + 0.5f);
  // slow decay: the driving input stays high, the other one is high for the "off" part
  if (d >= 0) { ledcWrite(CH_IN1, PWM_MAX); ledcWrite(CH_IN2, PWM_MAX - on); }
  else        { ledcWrite(CH_IN1, PWM_MAX - on); ledcWrite(CH_IN2, PWM_MAX); }
}

static void brake() {
  duty = 0;
  braking = true;
  ledcWrite(CH_IN1, PWM_MAX);
  ledcWrite(CH_IN2, PWM_MAX);
}

static float rpm(float countsPerSec) { return countsPerSec / countsPerRev * 60; }

// Run at duty d for ms, return the average counts/s over the second half (after it settles).
// Also returns the edges per second on A and B over the same half.
static float holdAndMeasure(float d, uint32_t ms, float *ea = nullptr, float *eb = nullptr) {
  setDuty(d);
  uint32_t t0 = millis();
  int64_t c0 = 0;
  uint32_t tHalf = 0, a0 = 0, b0 = 0;
  while (millis() - t0 < ms) {
    encoderPoll();
    if (!tHalf && millis() - t0 >= ms / 2) { tHalf = millis(); c0 = total; a0 = edgesA; b0 = edgesB; }
    delay(2);
  }
  float dt = (millis() - tHalf) / 1000.0f;
  if (ea) *ea = (edgesA - a0) / dt;
  if (eb) *eb = (edgesB - b0) / dt;
  return (total - c0) / dt;
}

static void ramp() {
  Serial.printf("ramp 0 -> %.0f %%, 5 %% steps, 1 s each\n", maxDuty);
  Serial.println("duty%  counts/s  rpm     A edges/s  B edges/s  rpm from A+B edges");
  for (float d = 0; d <= maxDuty + 0.01f; d += 5) {
    float ea, eb;
    float cps = holdAndMeasure(d, 1000, &ea, &eb);
    Serial.printf("%5.0f  %8.0f  %6.1f  %9.0f  %9.0f  %6.1f\n", d, cps, rpm(cps), ea, eb, rpm(ea + eb));
    if (Serial.available()) break;   // any key stops it
  }
  brake();
  Serial.println("ramp done, braked");
}

// For checking the encoder wiring: for 10 s, print A and B (as the pins read them) each time
// either changes. Turned slowly by hand, they should go 00 01 11 10 00 ... (or the reverse).
static void levels() {
  Serial.println("A B levels for 10 s; turn the wheel slowly by hand");
  int lastA = -1, lastB = -1;
  uint32_t t0 = millis(), changes = 0;
  while (millis() - t0 < 10000) {
    int a = gpio_get_level((gpio_num_t)PIN_ENC_A), b = gpio_get_level((gpio_num_t)PIN_ENC_B);
    if (a != lastA || b != lastB) {
      encoderPoll();
      if (changes++ < 60) Serial.printf("%6lu  A %d  B %d  count %lld\n", millis() - t0, a, b, total);
      lastA = a; lastB = b;
    }
    delay(1);
  }
  Serial.printf("%lu changes\n", changes);
}

static void command(String line) {
  line.trim();
  if (!line.length()) return;
  char c = line[0];
  float v = line.length() > 1 ? line.substring(1).toFloat() : 0;
  switch (c) {
    case 'd': setDuty(v); Serial.printf("duty %.0f %%\n", duty); break;
    case 's': brake(); Serial.println("braked"); break;
    case 'r': ramp(); break;
    case 'm': maxDuty = constrain(v, 0, 100); Serial.printf("max duty %.0f %%\n", maxDuty); break;
    case 'c': if (v > 0) countsPerRev = v; Serial.printf("counts per turn %.1f\n", countsPerRev); break;
    case 'z': total = 0; Serial.println("count zeroed"); break;
    case 'p': Serial.printf("count %lld = %.2f turns\n", total, total / countsPerRev); break;
    case 'l': levels(); break;
    case 'f': {
      int n = constrain((int)v, 0, 1023);
      pcnt_set_filter_value(PCNT_UNIT, n);
      if (n) pcnt_filter_enable(PCNT_UNIT); else pcnt_filter_disable(PCNT_UNIT);
      Serial.printf("encoder filter %d cycles = %.2f us\n", n, n / 80.0f);
      break;
    }
    default: Serial.println("commands: d <duty>, s, r, m <max>, c <counts>, z, p");
  }
}

void setup() {
  Serial.begin(115200);
  ledcSetup(CH_IN1, PWM_HZ, PWM_BITS);
  ledcSetup(CH_IN2, PWM_HZ, PWM_BITS);
  ledcAttachPin(PIN_IN1, CH_IN1);
  ledcAttachPin(PIN_IN2, CH_IN2);
  brake();
  encoderInit();
  attachInterrupt(PIN_ENC_A, onA, CHANGE);
  attachInterrupt(PIN_ENC_B, onB, CHANGE);
  delay(500);
  Serial.printf("motor_test: IN1 %d, IN2 %d, encoder A %d, B %d; max duty %.0f %%, %.1f counts/turn\n",
                PIN_IN1, PIN_IN2, PIN_ENC_A, PIN_ENC_B, maxDuty, countsPerRev);
  Serial.println("commands: d <duty>, s, r, m <max>, c <counts>, z, p");
}

void loop() {
  static uint32_t lastPrint = 0;
  static int64_t lastTotal = 0;
  encoderPoll();
  if (Serial.available()) command(Serial.readStringUntil('\n'));
  uint32_t now = millis();
  if (now - lastPrint >= PRINT_MS) {
    float cps = (total - lastTotal) * 1000.0f / (now - lastPrint);
    if (duty != 0 || cps != 0)
      Serial.printf("%8lu  duty %5.0f  count %8lld  %7.0f /s  %6.1f rpm\n",
                    now, duty, total, cps, rpm(cps));
    lastPrint = now;
    lastTotal = total;
  }
  delay(2);
}
