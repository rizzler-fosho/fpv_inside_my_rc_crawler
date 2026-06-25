// XIAO ESP32-S3 Sense — board diagnostic
// Tests: PSRAM, Camera, SD card, PDM mic, LEDs, Button
// All results printed to Serial at 115200 baud.

#include "esp_camera.h"
#include "SD_MMC.h"
#include "driver/i2s_pdm.h"
#include "esp_heap_caps.h"
#include <cstdlib>

#define BUTTON_PIN    1
#define LED_GREEN     2
#define LED_RED       3

#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   10
#define SIOD_GPIO_NUM   40
#define SIOC_GPIO_NUM   39
#define Y9_GPIO_NUM     48
#define Y8_GPIO_NUM     11
#define Y7_GPIO_NUM     12
#define Y6_GPIO_NUM     14
#define Y5_GPIO_NUM     16
#define Y4_GPIO_NUM     18
#define Y3_GPIO_NUM     17
#define Y2_GPIO_NUM     15
#define VSYNC_GPIO_NUM  38
#define HREF_GPIO_NUM   47
#define PCLK_GPIO_NUM   13
#define MIC_CLK_PIN     42
#define MIC_DATA_PIN    41

static void pass(const char *label) { Serial.printf("  [PASS] %s\n", label); }
static void fail(const char *label, const char *reason) { Serial.printf("  [FAIL] %s — %s\n", label, reason); }

// ── PSRAM ──────────────────────────────────────────────────────────────────────
static void testPsram() {
    Serial.println("\n=== PSRAM ===");
    if (!psramFound()) { fail("PSRAM detect", "psramFound() returned false"); return; }
    size_t total = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    size_t free  = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    Serial.printf("  total=%uKB  free=%uKB\n", total/1024, free/1024);
    if (total < 4*1024*1024) { fail("PSRAM size", "less than 4MB detected"); return; }

    // write/read pattern test
    const size_t SZ = 256*1024;
    uint8_t *buf = (uint8_t *)ps_malloc(SZ);
    if (!buf) { fail("PSRAM alloc", "ps_malloc(256KB) returned null"); return; }
    for (size_t i = 0; i < SZ; i++) buf[i] = (uint8_t)(i & 0xFF);
    bool ok = true;
    for (size_t i = 0; i < SZ; i++) if (buf[i] != (uint8_t)(i & 0xFF)) { ok = false; break; }
    heap_caps_free(buf);
    if (!ok) { fail("PSRAM r/w", "data mismatch"); return; }
    pass("PSRAM");
}

// ── Camera ─────────────────────────────────────────────────────────────────────
static bool g_camOk = false;
static void testCamera() {
    Serial.println("\n=== Camera ===");
    camera_config_t c{};
    c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
    c.pin_d0=Y2_GPIO_NUM; c.pin_d1=Y3_GPIO_NUM; c.pin_d2=Y4_GPIO_NUM; c.pin_d3=Y5_GPIO_NUM;
    c.pin_d4=Y6_GPIO_NUM; c.pin_d5=Y7_GPIO_NUM; c.pin_d6=Y8_GPIO_NUM; c.pin_d7=Y9_GPIO_NUM;
    c.pin_xclk=XCLK_GPIO_NUM; c.pin_pclk=PCLK_GPIO_NUM;
    c.pin_vsync=VSYNC_GPIO_NUM; c.pin_href=HREF_GPIO_NUM;
    c.pin_sccb_sda=SIOD_GPIO_NUM; c.pin_sccb_scl=SIOC_GPIO_NUM;
    c.pin_pwdn=PWDN_GPIO_NUM; c.pin_reset=RESET_GPIO_NUM;
    c.xclk_freq_hz = 20000000;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size   = FRAMESIZE_QVGA;
    c.jpeg_quality = 12;
    c.fb_count     = 2;
    c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
    c.fb_location  = CAMERA_FB_IN_PSRAM;
    if (esp_camera_init(&c) != ESP_OK) { fail("Camera init", "esp_camera_init failed"); return; }
    pass("Camera init");

    // grab and return 3 frames, check they're non-empty JPEG
    for (int i = 0; i < 3; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { fail("Camera frame grab", "esp_camera_fb_get returned null"); esp_camera_deinit(); return; }
        bool isJpeg = (fb->len >= 2 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8);
        uint32_t len = fb->len;
        esp_camera_fb_return(fb);
        if (!isJpeg) { fail("Camera JPEG", "frame does not start with FFD8"); esp_camera_deinit(); return; }
        Serial.printf("  frame %d: %u bytes OK\n", i, len);
    }
    pass("Camera frames");
    g_camOk = true;
}

// ── SD card ────────────────────────────────────────────────────────────────────
static void testSD() {
    Serial.println("\n=== SD Card ===");
    SD_MMC.setPins(7, 9, 8);
    if (!SD_MMC.begin("/sdcard", true, false, 20000)) { fail("SD mount", "SD_MMC.begin failed"); return; }
    pass("SD mount");
    uint64_t total = SD_MMC.totalBytes();
    uint64_t used  = SD_MMC.usedBytes();
    Serial.printf("  total=%lluMB  used=%lluMB\n", total/1024/1024, used/1024/1024);
    if (total == 0) { fail("SD size", "totalBytes() is 0"); SD_MMC.end(); return; }

    // write then read back a test file
    File f = SD_MMC.open("/diag_test.tmp", FILE_WRITE);
    if (!f) { fail("SD write", "cannot open file for write"); SD_MMC.end(); return; }
    const char *msg = "xiao_diag_ok";
    f.print(msg); f.close();

    f = SD_MMC.open("/diag_test.tmp", FILE_READ);
    if (!f) { fail("SD read", "cannot open file for read"); SD_MMC.end(); return; }
    String s = f.readString(); f.close();
    SD_MMC.remove("/diag_test.tmp");
    if (!s.equals(msg)) { fail("SD data verify", ("got: " + s).c_str()); SD_MMC.end(); return; }
    pass("SD r/w verify");
    SD_MMC.end();
}

// ── PDM microphone ─────────────────────────────────────────────────────────────
static void testMic() {
    Serial.println("\n=== PDM Mic ===");
    i2s_chan_handle_t rx = nullptr;
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan.dma_desc_num = 4; chan.dma_frame_num = 64;
    if (i2s_new_channel(&chan, NULL, &rx) != ESP_OK) { fail("Mic channel", "i2s_new_channel failed"); return; }
    i2s_pdm_rx_config_t pdm = {
        .clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = { .clk=(gpio_num_t)MIC_CLK_PIN, .din=(gpio_num_t)MIC_DATA_PIN, .invert_flags={.clk_inv=false} },
    };
    if (i2s_channel_init_pdm_rx_mode(rx, &pdm) != ESP_OK) { fail("Mic init", "pdm_rx_mode init failed"); i2s_del_channel(rx); return; }
    if (i2s_channel_enable(rx) != ESP_OK) { fail("Mic enable", "i2s_channel_enable failed"); i2s_del_channel(rx); return; }
    pass("Mic init");

    // read ~100ms of audio, check for non-silence
    int16_t buf[512];
    size_t got = 0;
    i2s_channel_read(rx, buf, sizeof(buf), &got, pdMS_TO_TICKS(200));
    i2s_channel_disable(rx); i2s_del_channel(rx);
    uint32_t samples = got / 2;
    if (samples == 0) { fail("Mic read", "got 0 bytes"); return; }
    int32_t peak = 0;
    for (uint32_t i = 0; i < samples; i++) { int32_t v = abs((int32_t)buf[i]); if (v > peak) peak = v; }
    Serial.printf("  %u samples read, peak amplitude=%d\n", samples, peak);
    if (peak == 0) { fail("Mic signal", "all samples are zero — mic may be dead"); return; }
    pass("Mic signal");
}

// ── LEDs ───────────────────────────────────────────────────────────────────────
static void testLeds() {
    Serial.println("\n=== LEDs (visual check) ===");
    Serial.println("  GREEN on for 1s..."); digitalWrite(LED_GREEN, HIGH); digitalWrite(LED_RED, LOW);  delay(1000);
    Serial.println("  RED on for 1s...");   digitalWrite(LED_GREEN, LOW);  digitalWrite(LED_RED, HIGH); delay(1000);
    Serial.println("  BOTH on for 1s...");  digitalWrite(LED_GREEN, HIGH); digitalWrite(LED_RED, HIGH); delay(1000);
    digitalWrite(LED_GREEN, LOW); digitalWrite(LED_RED, LOW);
    Serial.println("  LEDs off — did you see green / red / both? Check serial to confirm pattern.");
    pass("LED sequence sent");
}

// ── Button ─────────────────────────────────────────────────────────────────────
static volatile bool g_btnPressed = false;
static void IRAM_ATTR btnIsr() { g_btnPressed = true; }

static void testButton() {
    Serial.println("\n=== Button (GPIO1) ===");
    attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), btnIsr, FALLING);
    Serial.println("  Press the button within 5 seconds...");
    uint32_t deadline = millis() + 5000;
    while (millis() < deadline) {
        if (g_btnPressed) {
            delay(50);  // debounce
            bool held = (digitalRead(BUTTON_PIN) == LOW);
            detachInterrupt(digitalPinToInterrupt(BUTTON_PIN));
            if (held) { pass("Button press detected (pin confirmed LOW)"); }
            else      { pass("Button ISR fired (pin already released — contact OK)"); }
            return;
        }
        delay(10);
    }
    detachInterrupt(digitalPinToInterrupt(BUTTON_PIN));
    fail("Button", "no press detected in 5 seconds");
}

// ── Summary ────────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("WAITING — send any key to start diagnostics...");
    while (!Serial.available()) delay(50);
    while (Serial.available()) Serial.read();
    Serial.println("\n========================================");
    Serial.println(" XIAO ESP32-S3 Sense — Board Diagnostic");
    Serial.println("========================================");

    pinMode(LED_GREEN, OUTPUT); pinMode(LED_RED, OUTPUT);
    pinMode(BUTTON_PIN, INPUT_PULLUP);
    digitalWrite(LED_GREEN, LOW); digitalWrite(LED_RED, LOW);

    testPsram();
    testCamera();
    testSD();
    testMic();
    testLeds();
    testButton();

    Serial.println("\n=== Done ===");
    // blink pattern: green=pass rhythm so you can tell it finished
    for (int i = 0; i < 6; i++) {
        digitalWrite(LED_GREEN, HIGH); delay(150);
        digitalWrite(LED_GREEN, LOW);  delay(150);
    }
    digitalWrite(LED_GREEN, HIGH);  // leave green on — ready
}

void loop() {}
