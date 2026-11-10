// XIAO ESP32S3 Sense: find a camera setting that reaches 25 fps.
// Board: XIAO_ESP32S3, PSRAM: OPI PSRAM. Serial monitor 115200.
// No Wi-Fi. Raw output of each run is in results/.
// Run 2 (11-09): RGB565 fps scales with XCLK; 240x176 and 160x120 both 22.2 fps
// at 20 MHz; decoding JPEG takes about 52 ms per frame.
// Run 3 (11-09): RGB565 240x176 and 160x120 at XCLK 24 MHz: 29.6 fps, 0 grab fails
// in 30 s.
// Run 4: YUV422 (the design uses U, V for color) vs RGB565 at 240x176, XCLK 24 MHz.

#include "esp_camera.h"
#include "img_converters.h"

#define TEST_MS 10000

static bool initCamera(pixformat_t fmt, framesize_t size, int xclkMhz) {
  camera_config_t c = {};
  c.pin_pwdn = -1;
  c.pin_reset = -1;
  c.pin_xclk = 10;
  c.pin_sccb_sda = 40;
  c.pin_sccb_scl = 39;
  c.pin_d7 = 48;
  c.pin_d6 = 11;
  c.pin_d5 = 12;
  c.pin_d4 = 14;
  c.pin_d3 = 16;
  c.pin_d2 = 18;
  c.pin_d1 = 17;
  c.pin_d0 = 15;
  c.pin_vsync = 38;
  c.pin_href = 47;
  c.pin_pclk = 13;
  c.xclk_freq_hz = xclkMhz * 1000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = fmt;
  c.frame_size = size;
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

// decodeScale < 0: no decode. Otherwise decode each JPEG to RGB565 at that scale,
// the way color detection would use it.
static void measure(const char *name, pixformat_t fmt, framesize_t size, int xclkMhz,
                    int decodeScale = -1) {
  Serial.printf("\n=== %s, XCLK %d MHz ===\n", name, xclkMhz);
  if (!initCamera(fmt, size, xclkMhz)) return;

  uint8_t *rgb = nullptr;
  if (decodeScale >= 0) rgb = (uint8_t *)ps_malloc(320 * 240 * 2);

  // Let auto exposure settle and drop the first frames.
  for (int i = 0; i < 20; i++) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
  }

  uint32_t frames = 0, maxGapUs = 0, decodeUs = 0, decodeFails = 0, grabFails = 0;
  uint32_t start = millis();
  uint32_t last = micros();
  while (millis() - start < TEST_MS) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      grabFails++;
      continue;
    }
    uint32_t now = micros();
    if (frames > 0 && now - last > maxGapUs) maxGapUs = now - last;
    last = now;
    if (frames == 0) Serial.printf("Frame: %ux%u, %u bytes\n", fb->width, fb->height, fb->len);
    if (rgb) {
      uint32_t t0 = micros();
      if (!jpg2rgb565(fb->buf, fb->len, rgb, (jpg_scale_t)decodeScale)) decodeFails++;
      decodeUs += micros() - t0;
    }
    frames++;
    esp_camera_fb_return(fb);
  }
  float sec = (millis() - start) / 1000.0f;
  Serial.printf("%.1f fps, max gap %.1f ms, %u grab fails", frames / sec, maxGapUs / 1000.0f, grabFails);
  if (rgb) Serial.printf(", decode %.1f ms/frame, %u fails", decodeUs / 1000.0f / frames, decodeFails);
  Serial.println();

  free(rgb);
  esp_camera_deinit();
  delay(500);
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  measure("YUV422 HQVGA 240x176", PIXFORMAT_YUV422, FRAMESIZE_HQVGA, 24);
  measure("RGB565 HQVGA 240x176", PIXFORMAT_RGB565, FRAMESIZE_HQVGA, 24);
  Serial.println("\nDone. Press R to run again.");
}

void loop() {}
