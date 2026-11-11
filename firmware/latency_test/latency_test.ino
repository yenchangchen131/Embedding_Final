// ESP32-S3-DevKitM-1: LED latency test (design doc 5.1), the week 2 gate "captured to received
// by the main board <= 60 ms".
// Board: ESP32S3 Dev Module. Serial monitor 115200 (the USB-UART port, UART0).
//
// The LED (the board's own RGB LED, lit red) sits in front of the camera(s). Each trial waits until the cameras report
// nothing, turns the LED on at a random moment (so it lands anywhere within a frame), and logs
// for each camera:
//   total    LED on -> first BLOB with "seen" received
//   pulse    LED on -> rising edge of that frame's pulse
//   rx       that pulse -> its BLOB received
//   frame    how many frame pulses after LED on (1 = the first frame that could see it)
//   px       size of the reported blob (the XIAO drops blobs over 150 px)
// The LED can turn on at any point of a frame, so "total" spreads over one frame period
// (about 34 ms); its minimum is when the LED came on just as the frame was being captured, which
// is the latency the gate means. A summary is printed every TRIALS trials.
//
// XIAO side: trash_detect as is, red LED found in color mode. Before the test send 'v' and 'b'
// over the XIAO's USB (a still LED must count, and must not be ignored as static) and 'i' (the
// Wi-Fi stream costs fps). Send 'h' here to hold the LED on and check on the XIAO that it is
// "seen" (6-150 px); 'h' again resumes the trials. 'r n' sets the LED brightness (0-255) until
// the next boot.
//
// Wiring per camera (design doc 4.4, 4.5): XIAO D6 TX -> RX, D7 RX <- TX, D0 pulse -> pulse pin,
// GND - GND. Camera B is optional; it is left out of the results while nothing arrives from it.
// LED: no red LED on hand (11-11), so the board's WS2812 on GPIO 48 is used. Its 24 bits take
// about 30 us to send, which the timestamp ignores. LED_EXTERNAL 1 uses a plain LED on GPIO 2
// (-> 330 ohm to 1 kohm -> LED -> GND) instead.

#define LED_EXTERNAL 0
#define PIN_LED_EXT 2
#define PIN_LED_RGB 48
// 0-255, changed with 'r'. On 11-11, 20-25 cm away: at 40 the glow was 166-236 px, over the
// XIAO's 150 px limit, so the lit LED was dropped (run 1); at 10 it was 4-8 px, and mostly found
// one frame late (run 2).
#define RGB_RED 20
#define PIN_RX_A 33
#define PIN_TX_A 34
#define PIN_RX_B 35
#define PIN_TX_B 36
#define PIN_PULSE_A 37
#define PIN_PULSE_B 38
#define UART_BAUD 921600

#define TRIALS 50
#define ON_MS 300        // LED on time
#define OFF_MIN_MS 500   // LED off at least this long, and until both cameras see nothing
#define TIMEOUT_MS 500   // no "seen" this long after LED on: missed

enum : uint8_t { T_BLOB = 0x31, T_CAM_STATUS = 0x32 };

struct Cam {
  const char *name;
  HardwareSerial &uart;
  uint8_t rxPin, txPin, pulsePin;
  // written by the pulse interrupt
  volatile int64_t lastPulse;
  volatile uint32_t pulses;
  // packet parser
  uint8_t buf[32];
  size_t n;
  // per second, for checking the wiring
  uint32_t blobs, crcErrors, seqJumps, pulsesAtStat;
  uint16_t lastFrameSeq;
  uint8_t camFps;
  bool alive;  // a BLOB in the last second
  int64_t lastBlob;
  bool lastSeen;
  // the current trial
  uint32_t pulsesAtOn;
  bool done;
  int64_t tRx, tPulse;
  uint32_t frame;
  uint16_t px;
  // results
  uint32_t hits, misses;
  float sumTotal, minTotal, maxTotal, sumPulse, minPulse, maxPulse, sumRx, minRx, maxRx;
};

static Cam cams[2] = {
  {"A", Serial1, PIN_RX_A, PIN_TX_A, PIN_PULSE_A},
  {"B", Serial2, PIN_RX_B, PIN_TX_B, PIN_PULSE_B},
};

static void IRAM_ATTR pulseA() { cams[0].lastPulse = esp_timer_get_time(); cams[0].pulses++; }
static void IRAM_ATTR pulseB() { cams[1].lastPulse = esp_timer_get_time(); cams[1].pulses++; }

static uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)*d++ << 8;
    for (int i = 0; i < 8; i++) crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

static void resetResults(Cam &c) {
  c.hits = c.misses = 0;
  c.sumTotal = c.sumPulse = c.sumRx = 0;
  c.minTotal = c.minPulse = c.minRx = 1e9;
  c.maxTotal = c.maxPulse = c.maxRx = 0;
}

static uint8_t ledRed = RGB_RED;

static void setLed(bool on) {
#if LED_EXTERNAL
  digitalWrite(PIN_LED_EXT, on);
#else
  neopixelWrite(PIN_LED_RGB, on ? ledRed : 0, 0, 0);
#endif
}

static enum { LED_OFF, LED_ON } phase = LED_OFF;
static int64_t tOn = 0, tOff = 0;
static uint32_t offMs = OFF_MIN_MS, trial = 0;

static void onBlob(Cam &c, const uint8_t *p, int64_t now) {
  uint16_t seq = p[0] | p[1] << 8;
  bool seen = p[8];
  if (c.alive && seq != (uint16_t)(c.lastFrameSeq + 1)) c.seqJumps++;
  c.lastFrameSeq = seq;
  c.blobs++;
  c.lastBlob = now;
  c.lastSeen = seen;
  if (phase != LED_ON || c.done || !seen) return;
  // The XIAO pulses, finds the blob (about 13 ms) and then sends, well within a frame (34 ms),
  // so the last pulse before this packet is the frame it describes.
  noInterrupts();
  int64_t pulse = c.lastPulse;
  uint32_t pulses = c.pulses;
  interrupts();
  if (pulse < tOn) return;  // captured before the LED came on, or no pulse at all
  c.done = true;
  c.tRx = now;
  c.px = p[6] | p[7] << 8;
  c.tPulse = pulse;
  c.frame = pulses - c.pulsesAtOn;
}

static void readCam(Cam &c) {
  while (c.uart.available()) {
    uint8_t b = c.uart.read();
    if ((c.n == 0 && b != 0xA5) || (c.n == 1 && b != 0x5A)) { c.n = 0; continue; }
    c.buf[c.n++] = b;
    if (c.n >= 3 && c.buf[2] > sizeof c.buf - 7) { c.n = 0; continue; }
    if (c.n < 3 || c.n < (size_t)c.buf[2] + 7) continue;
    int64_t now = esp_timer_get_time();
    uint8_t len = c.buf[2], type = c.buf[3];
    uint16_t crc = c.buf[5 + len] | c.buf[6 + len] << 8;
    c.n = 0;
    if (crc != crc16(c.buf + 2, len + 3)) { c.crcErrors++; continue; }
    if (type == T_BLOB && len == 9) onBlob(c, c.buf + 5, now);
    else if (type == T_CAM_STATUS && len == 4) c.camFps = c.buf[5];
  }
}

static void addResult(Cam &c) {
  float total = (c.tRx - tOn) / 1000.0f, pulse = (c.tPulse - tOn) / 1000.0f;
  float rx = (c.tRx - c.tPulse) / 1000.0f;
  c.hits++;
  c.sumTotal += total; c.minTotal = min(c.minTotal, total); c.maxTotal = max(c.maxTotal, total);
  c.sumPulse += pulse; c.minPulse = min(c.minPulse, pulse); c.maxPulse = max(c.maxPulse, pulse);
  c.sumRx += rx; c.minRx = min(c.minRx, rx); c.maxRx = max(c.maxRx, rx);
  Serial.printf(" | %s total %.1f pulse %.1f rx %.1f frame %u px %u", c.name, total, pulse, rx,
                c.frame, c.px);
}

static void printSummary() {
  Serial.printf("== %u trials\n", trial);
  for (Cam &c : cams) {
    if (c.hits + c.misses == 0) continue;
    Serial.printf("%s: seen %u, missed %u\n", c.name, c.hits, c.misses);
    if (c.hits == 0) continue;
    Serial.printf("  total min %.1f mean %.1f max %.1f ms\n", c.minTotal, c.sumTotal / c.hits, c.maxTotal);
    Serial.printf("  pulse min %.1f mean %.1f max %.1f ms\n", c.minPulse, c.sumPulse / c.hits, c.maxPulse);
    Serial.printf("  rx    min %.1f mean %.1f max %.1f ms\n", c.minRx, c.sumRx / c.hits, c.maxRx);
    resetResults(c);
  }
}

void setup() {
  Serial.setTxBufferSize(2048);  // printing must not stall the loop that timestamps packets
  Serial.begin(115200);
#if LED_EXTERNAL
  pinMode(PIN_LED_EXT, OUTPUT);
#endif
  setLed(false);  // also sets up the RMT channel, so later writes are quick
  for (Cam &c : cams) {
    c.uart.setRxBufferSize(1024);
    c.uart.begin(UART_BAUD, SERIAL_8N1, c.rxPin, c.txPin);
    c.uart.setRxTimeout(1);  // hand bytes over after 1 idle symbol, not when the FIFO fills
    pinMode(c.pulsePin, INPUT_PULLDOWN);
    resetResults(c);
  }
  attachInterrupt(PIN_PULSE_A, pulseA, RISING);
  attachInterrupt(PIN_PULSE_B, pulseB, RISING);
  tOff = esp_timer_get_time();
  delay(500);
  Serial.printf("latency_test: LED on GPIO %d, camera A UART 33/34 pulse 37, B UART 35/36 pulse 38; "
                "'h' holds the LED on, 'r n' sets its brightness (now %u)\n",
                LED_EXTERNAL ? PIN_LED_EXT : PIN_LED_RGB, ledRed);
}

void loop() {
  static int64_t statStart = esp_timer_get_time();
  static bool hold = false;
  int64_t now = esp_timer_get_time();
  for (Cam &c : cams) readCam(c);

  static char line[16];
  static size_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') {
      if (n < sizeof line - 1) line[n++] = ch;
      continue;
    }
    if (n == 0) continue;
    line[n] = 0;
    n = 0;
    int v;
    if (line[0] == 'h') {
      hold = !hold;
      setLed(hold);
      Serial.println(hold ? "LED held on" : "trials resumed");
      // a trial cut short by 'h' is dropped
      phase = LED_OFF;
      tOff = now;
    } else if (line[0] == 'r' && sscanf(line + 1, "%d", &v) == 1) {
      ledRed = constrain(v, 0, 255);
      if (hold) setLed(true);
      Serial.printf("LED brightness %u\n", ledRed);
    }
  }

  if (hold) {
    // trials paused
  } else if (phase == LED_OFF) {
    bool ready = (now - tOff) / 1000 >= offMs;
    bool any = false;
    for (Cam &c : cams) {
      if (!c.alive) continue;
      any = true;
      if (c.lastSeen) ready = false;  // still sees something with the LED off
    }
    if (ready && any) {
      for (Cam &c : cams) {
        noInterrupts();
        c.pulsesAtOn = c.pulses;
        interrupts();
        c.done = !c.alive;
      }
      tOn = esp_timer_get_time();
      setLed(true);
      phase = LED_ON;
    }
  } else {
    bool allDone = true;
    for (Cam &c : cams) allDone &= c.done;
    bool timeout = (now - tOn) / 1000 >= TIMEOUT_MS;
    if ((allDone && (now - tOn) / 1000 >= ON_MS) || timeout) {
      setLed(false);
      tOff = esp_timer_get_time();
      offMs = OFF_MIN_MS + esp_random() % 300;  // random start, so the LED lands anywhere in a frame
      phase = LED_OFF;
      trial++;
      Serial.printf("trial %u", trial);
      for (Cam &c : cams) {
        if (!c.alive) continue;
        if (c.done) addResult(c);
        else { c.misses++; Serial.printf(" | %s missed", c.name); }
      }
      Serial.println();
      if (trial % TRIALS == 0) printSummary();
    }
  }

  // once a second: is each camera there, and are the pulses and packets consistent
  if (now - statStart >= 1000000) {
    for (Cam &c : cams) {
      uint32_t pulses = c.pulses, dp = pulses - c.pulsesAtStat;
      bool wasAlive = c.alive;
      c.alive = c.blobs > 0;
      if (c.alive != wasAlive)
        Serial.printf("camera %s %s\n", c.name, c.alive ? "connected" : "lost");
      if (c.alive && (c.crcErrors || c.seqJumps || dp != c.blobs))
        Serial.printf("camera %s: %u pulses, %u BLOBs, %u CRC errors, %u frame jumps, cam %u fps\n",
                      c.name, dp, c.blobs, c.crcErrors, c.seqJumps, c.camFps);
      c.pulsesAtStat = pulses;
      c.blobs = c.crcErrors = c.seqJumps = 0;
    }
    statStart = now;
  }
}
