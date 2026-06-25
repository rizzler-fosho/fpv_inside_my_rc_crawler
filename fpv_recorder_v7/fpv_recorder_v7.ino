// XIAO ESP32-S3 Sense v7 — dual-core PSRAM ring-buffer recorder
//
// Core 1 (Arduino loop): audio + camera capture → PSRAM ring buffer
// Core 0 (sdWriteTask) : ring buffer → SD card
//
// v7 changes from v6:
//   - Removed 45 s time-based clip rollover. At actual bitrates (300–800 KB/s)
//     a flight is nowhere near FAT32's 4 GB cap. One file per button press,
//     which is the natural unit for FPV review.
//   - Added 3.5 GB file-size safety stop as the only remaining rollover guard,
//     protecting against FAT32 overflow on unexpectedly long runs.
//   - MAX_FRAMES raised to cover 20 fps × 20 min = 24 000 frames (~384 KB of
//     PSRAM index, well within the 8 MB available).
//   - Boot scan: on startup the SD root is scanned and g_clipNum is initialised
//     to one past the highest existing fpv_NNNN.avi. Prevents overwriting files
//     across reboots and is card-agnostic (works if you swap cards too).
//
// Wiring:
//   D0 (GPIO 1) — button: one leg to GND, other leg to GPIO + 10 kΩ to 3.3 V
//                 Recommended: 100 nF ceramic cap pin→GND (HW RC filter)
//   D1 (GPIO 2) — green LED (cathode → 220 Ω → GND)
//   D2 (GPIO 3) — red LED   (cathode → 220 Ω → GND)

#include "esp_camera.h"
#include "SD_MMC.h"
#include "FS.h"
#include "driver/i2s_pdm.h"

// Forward declarations — prevents the Arduino preprocessor from generating
// broken stubs for functions that take user-defined enum types.
enum LogEvent : uint8_t;
static const char *logEventName(LogEvent e);
static void IRAM_ATTR logEvent(LogEvent ev, uint32_t val = 0);

// ── Camera pins (XIAO ESP32-S3 Sense) ────────────────────────────────────────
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

// ── PDM microphone ────────────────────────────────────────────────────────────
#define MIC_CLK_PIN     42
#define MIC_DATA_PIN    41

// ── User config ───────────────────────────────────────────────────────────────
#define BUTTON_PIN      1
#define LED_GREEN_PIN   2
#define LED_RED_PIN     3

static constexpr uint32_t TARGET_FPS         = 20;
static constexpr uint32_t IMG_W              = 800;
static constexpr uint32_t IMG_H              = 600;
static constexpr uint32_t DEBOUNCE_MS        = 20;

// Index arrays cover 20 min at 20 fps — raise if you fly longer.
static constexpr uint32_t MAX_RECORD_MINUTES = 20;
static constexpr uint32_t MAX_FRAMES         = TARGET_FPS * MAX_RECORD_MINUTES * 60;

// Stop and seal the file before FAT32's 4 GB hard limit.
static constexpr uint32_t MAX_FILE_BYTES     = 3500000000UL;  // 3.5 GB

static constexpr uint32_t AUDIO_SAMPLE_RATE   = 8000;
static constexpr uint32_t MAX_AUDIO_PER_FRAME = 600;
static constexpr uint32_t AUDIO_BYTES_FRAME   = MAX_AUDIO_PER_FRAME * 2;

// ── AVI fixup offsets ─────────────────────────────────────────────────────────
static constexpr uint32_t OFF_RIFF_SIZE    =   4;
static constexpr uint32_t OFF_USEC_FRAME   =  32;
static constexpr uint32_t OFF_AVIH_FRAMES  =  48;
static constexpr uint32_t OFF_VID_SCALE    = 128;
static constexpr uint32_t OFF_VID_RATE     = 132;
static constexpr uint32_t OFF_VID_LEN      = 140;
static constexpr uint32_t OFF_AUD_RATE     = 256;
static constexpr uint32_t OFF_AUD_LEN      = 264;
static constexpr uint32_t OFF_AUD_HZ       = 300;
static constexpr uint32_t OFF_AUD_AVGBYTES = 304;
static constexpr uint32_t OFF_MOVI_SIZE    = 318;
static constexpr uint32_t MOVI_TAG_POS     = 322;

// ── PSRAM ring buffer ─────────────────────────────────────────────────────────
static constexpr uint32_t RING_SLOTS = 24;
static constexpr uint32_t MAX_JPEG   = 100000;

struct RingSlot {
    uint8_t  *vid;
    uint32_t  vidLen;
    int16_t   aud[MAX_AUDIO_PER_FRAME];
    uint32_t  audSamples;
};

static RingSlot          g_ring[RING_SLOTS];
static volatile uint32_t g_capHead = 0;
static volatile uint32_t g_wrHead  = 0;
static TaskHandle_t      g_wrTask  = nullptr;

// ── Frame index ───────────────────────────────────────────────────────────────
struct FrameIdx { uint32_t offset, size; };
static FrameIdx  *g_vidIdx  = nullptr;
static FrameIdx  *g_audIdx  = nullptr;
static uint32_t   g_nframes = 0;
static uint32_t   g_naudio  = 0;
static uint32_t   g_clipNum = 0;

// ── State ─────────────────────────────────────────────────────────────────────
static volatile bool    g_recording   = false;
static volatile bool    g_stopReq     = false;
static File             g_file;
static volatile bool    g_btnFlag     = false;
static volatile int64_t g_lastBtnUs   = 0;
static volatile int64_t g_clipStartUs = 0;

// ── I2S ───────────────────────────────────────────────────────────────────────
static i2s_chan_handle_t g_i2s_rx = nullptr;

// ── LED helpers ───────────────────────────────────────────────────────────────
static void ledReady()     { digitalWrite(LED_GREEN_PIN, HIGH); digitalWrite(LED_RED_PIN, LOW);  }
static void ledRecording() { digitalWrite(LED_GREEN_PIN, LOW);  digitalWrite(LED_RED_PIN, HIGH); }
static void ledOff()       { digitalWrite(LED_GREEN_PIN, LOW);  digitalWrite(LED_RED_PIN, LOW);  }

// ═════════════════════════════════════════════════════════════════════════════
// Event log  (same design as v6 — ~100 ns per call, no SD I/O in capture path)
// ═════════════════════════════════════════════════════════════════════════════
enum LogEvent : uint8_t {
    EVT_BOOT = 0,
    EVT_BTN_PRESS,
    EVT_RECORD_START,   // value = clip number
    EVT_RECORD_STOP,    // value = frames written
    EVT_SIZE_ROLLOVER,  // value = clip number, triggered by 3.5 GB guard
    EVT_SD_ERROR,
    EVT_FRAME_DROP,     // value = stall duration ms
};

static const char *logEventName(LogEvent e) {
    switch (e) {
        case EVT_BOOT:          return "BOOT";
        case EVT_BTN_PRESS:     return "BTN_PRESS";
        case EVT_RECORD_START:  return "RECORD_START";
        case EVT_RECORD_STOP:   return "RECORD_STOP";
        case EVT_SIZE_ROLLOVER: return "SIZE_ROLLOVER";
        case EVT_SD_ERROR:      return "SD_ERROR";
        case EVT_FRAME_DROP:    return "FRAME_DROP";
        default:                return "UNKNOWN";
    }
}

struct LogEntry { int64_t us; LogEvent event; uint32_t value; };

static constexpr uint32_t LOG_SLOTS = 256;
static LogEntry  g_log[LOG_SLOTS];
static uint32_t  g_logHead    = 0;
static uint32_t  g_logFlushed = 0;

static void IRAM_ATTR logEvent(LogEvent ev, uint32_t val) {
    uint32_t idx   = g_logHead % LOG_SLOTS;
    g_log[idx].us    = esp_timer_get_time();
    g_log[idx].event = ev;
    g_log[idx].value = val;
    g_logHead++;
}

static void flushLog() {
    bool newFile = !SD_MMC.exists("/fpv_log.csv");
    File lf = SD_MMC.open("/fpv_log.csv", FILE_APPEND);
    if (!lf) { Serial.println("Log open failed"); return; }
    if (newFile) lf.println("time_us,event,value");
    uint32_t head = g_logHead;
    for (uint32_t i = g_logFlushed; i < head; i++) {
        LogEntry &e = g_log[i % LOG_SLOTS];
        char line[64];
        snprintf(line, sizeof(line), "%lld,%s,%lu", e.us, logEventName(e.event), e.value);
        lf.println(line);
    }
    g_logFlushed = head;
    lf.close();
}

// ── RIFF helpers ──────────────────────────────────────────────────────────────
static void wLE32(File &f, uint32_t v)   { f.write((uint8_t *)&v, 4); }
static void wLE16(File &f, uint16_t v)   { f.write((uint8_t *)&v, 2); }
static void wFCC(File &f, const char *s) { f.write((const uint8_t *)s, 4); }

// ── AVI header (326 bytes) ────────────────────────────────────────────────────
static void writeAviHeader(File &f) {
    wFCC(f, "RIFF"); wLE32(f, 0); wFCC(f, "AVI ");
    wFCC(f, "LIST"); wLE32(f, 294); wFCC(f, "hdrl");
    wFCC(f, "avih"); wLE32(f, 56);
    wLE32(f, 1000000 / TARGET_FPS);
    wLE32(f, IMG_W * IMG_H * 3);
    wLE32(f, 0); wLE32(f, 0x10);
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 2);
    wLE32(f, IMG_W * IMG_H * 3);
    wLE32(f, IMG_W); wLE32(f, IMG_H);
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);

    wFCC(f, "LIST"); wLE32(f, 116); wFCC(f, "strl");
    wFCC(f, "strh"); wLE32(f, 56);
    wFCC(f, "vids"); wFCC(f, "MJPG");
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);
    wLE32(f, 1); wLE32(f, TARGET_FPS);
    wLE32(f, 0); wLE32(f, 0);
    wLE32(f, IMG_W * IMG_H * 3);
    wLE32(f, 0xFFFFFFFF); wLE32(f, 0);
    wLE16(f, 0); wLE16(f, 0); wLE16(f, IMG_W); wLE16(f, IMG_H);

    wFCC(f, "strf"); wLE32(f, 40);
    wLE32(f, 40); wLE32(f, IMG_W); wLE32(f, IMG_H);
    wLE16(f, 1); wLE16(f, 24);
    wFCC(f, "MJPG");
    wLE32(f, IMG_W * IMG_H * 3);
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);

    wFCC(f, "LIST"); wLE32(f, 94); wFCC(f, "strl");
    wFCC(f, "strh"); wLE32(f, 56);
    wFCC(f, "auds"); wLE32(f, 0);
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);
    wLE32(f, 1); wLE32(f, AUDIO_SAMPLE_RATE);
    wLE32(f, 0); wLE32(f, 0);
    wLE32(f, AUDIO_BYTES_FRAME * 2);
    wLE32(f, 0xFFFFFFFF); wLE32(f, 2);
    wLE16(f, 0); wLE16(f, 0); wLE16(f, 0); wLE16(f, 0);

    wFCC(f, "strf"); wLE32(f, 18);
    wLE16(f, 1); wLE16(f, 1);
    wLE32(f, AUDIO_SAMPLE_RATE);
    wLE32(f, AUDIO_SAMPLE_RATE * 2);
    wLE16(f, 2); wLE16(f, 16); wLE16(f, 0);

    wFCC(f, "LIST"); wLE32(f, 0); wFCC(f, "movi");
}

// ── AVI chunk writers (Core 0 only) ──────────────────────────────────────────
static bool writeVideoFrame(File &f, const uint8_t *data, size_t len) {
    g_vidIdx[g_nframes] = { (uint32_t)(f.position() - MOVI_TAG_POS), (uint32_t)len };
    wFCC(f, "00dc"); wLE32(f, (uint32_t)len);
    if (f.write(data, len) != len) return false;
    if (len & 1) f.write((uint8_t)0);
    return true;
}

static bool writeAudioChunk(File &f, const int16_t *samples, uint32_t nSamples) {
    uint32_t len = nSamples * 2;
    g_audIdx[g_nframes] = { (uint32_t)(f.position() - MOVI_TAG_POS), len };
    wFCC(f, "01wb"); wLE32(f, len);
    if (f.write((const uint8_t *)samples, len) != len) return false;
    if (len & 1) f.write((uint8_t)0);
    return true;
}

// ── AVI finalize (Core 0 only) ────────────────────────────────────────────────
static void finalizeAvi(File &f) {
    uint32_t moviEnd = f.position();
    wFCC(f, "idx1"); wLE32(f, g_nframes * 2 * 16);
    for (uint32_t i = 0; i < g_nframes; i++) {
        wFCC(f, "00dc"); wLE32(f, 0x10); wLE32(f, g_vidIdx[i].offset); wLE32(f, g_vidIdx[i].size);
        wFCC(f, "01wb"); wLE32(f, 0x10); wLE32(f, g_audIdx[i].offset); wLE32(f, g_audIdx[i].size);
    }
    uint32_t fileEnd = f.position();

    int64_t  elapsedUs     = esp_timer_get_time() - g_clipStartUs;
    uint32_t usPerFrame    = (g_nframes > 0 && elapsedUs > 0)
                             ? (uint32_t)(elapsedUs / g_nframes)
                             : (1000000 / TARGET_FPS);
    uint32_t actualRate    = (elapsedUs > 0)
                             ? (uint32_t)(1000000ULL * g_nframes / (uint64_t)elapsedUs)
                             : TARGET_FPS;
    uint32_t actualAudioHz = (elapsedUs > 0)
                             ? (uint32_t)(1000000ULL * g_naudio / (uint64_t)elapsedUs)
                             : AUDIO_SAMPLE_RATE;

    Serial.printf("Actual fps: %u  (%u frames / %.2f s)  audio: %u Hz\n",
                  actualRate, g_nframes, elapsedUs / 1e6f, actualAudioHz);

    f.seek(OFF_RIFF_SIZE);    wLE32(f, fileEnd - 8);
    f.seek(OFF_USEC_FRAME);   wLE32(f, usPerFrame);
    f.seek(OFF_AVIH_FRAMES);  wLE32(f, g_nframes);
    f.seek(OFF_VID_SCALE);    wLE32(f, 1);
    f.seek(OFF_VID_RATE);     wLE32(f, actualRate);
    f.seek(OFF_VID_LEN);      wLE32(f, g_nframes);
    f.seek(OFF_AUD_RATE);     wLE32(f, actualAudioHz);
    f.seek(OFF_AUD_LEN);      wLE32(f, g_naudio);
    f.seek(OFF_AUD_HZ);       wLE32(f, actualAudioHz);
    f.seek(OFF_AUD_AVGBYTES); wLE32(f, actualAudioHz * 2);
    f.seek(OFF_MOVI_SIZE);    wLE32(f, moviEnd - MOVI_TAG_POS);
}

// ── Clip open / close ─────────────────────────────────────────────────────────
static bool startClip() {
    char path[32];
    snprintf(path, sizeof(path), "/fpv_%04u.avi", g_clipNum);
    g_file = SD_MMC.open(path, FILE_WRITE);
    if (!g_file) { Serial.printf("Cannot open %s\n", path); return false; }
    g_nframes = 0; g_naudio = 0;
    g_clipStartUs = esp_timer_get_time();
    writeAviHeader(g_file);
    logEvent(EVT_RECORD_START, g_clipNum);
    Serial.printf("Recording → %s\n", path);
    g_clipNum++;
    return true;
}

static void stopClip() {
    finalizeAvi(g_file);
    logEvent(EVT_RECORD_STOP, g_nframes);
    g_file.close();
    Serial.printf("Saved %u frames / %u audio samples\n", g_nframes, g_naudio);
    flushLog();
}

// ── Boot scan: find next safe clip number ─────────────────────────────────────
// Walks the SD root once at startup (~100 ms). Finds the highest fpv_NNNN.avi
// and starts numbering from N+1. Safe across reboots and card swaps.
static uint32_t findNextClipNum() {
    uint32_t highest = 0;
    bool     found   = false;
    File root = SD_MMC.open("/");
    if (!root) return 0;
    File entry = root.openNextFile();
    while (entry) {
        if (!entry.isDirectory()) {
            const char *name = entry.name();
            uint32_t n = 0;
            // entry.name() returns the bare filename without leading slash
            if (sscanf(name, "fpv_%u.avi", &n) == 1) {
                if (!found || n > highest) { highest = n; found = true; }
            }
        }
        entry.close();
        entry = root.openNextFile();
    }
    root.close();
    uint32_t next = found ? highest + 1 : 0;
    Serial.printf("Boot scan: next clip = fpv_%04u.avi\n", next);
    return next;
}

// ── Camera init ───────────────────────────────────────────────────────────────
static bool initCamera() {
    camera_config_t c{};
    c.ledc_channel = LEDC_CHANNEL_0;
    c.ledc_timer   = LEDC_TIMER_0;
    c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM;
    c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
    c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM;
    c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
    c.pin_xclk     = XCLK_GPIO_NUM;
    c.pin_pclk     = PCLK_GPIO_NUM;
    c.pin_vsync    = VSYNC_GPIO_NUM;
    c.pin_href     = HREF_GPIO_NUM;
    c.pin_sccb_sda = SIOD_GPIO_NUM;
    c.pin_sccb_scl = SIOC_GPIO_NUM;
    c.pin_pwdn     = PWDN_GPIO_NUM;
    c.pin_reset    = RESET_GPIO_NUM;
    c.xclk_freq_hz = 24000000;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size   = FRAMESIZE_SVGA;
    c.jpeg_quality = 10;
    c.fb_count     = psramFound() ? 2 : 1;
    c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
    c.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    return esp_camera_init(&c) == ESP_OK;
}

// ── PDM mic init ──────────────────────────────────────────────────────────────
static bool initMic() {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = 8;
    chan_cfg.dma_frame_num = 64;
    if (i2s_new_channel(&chan_cfg, NULL, &g_i2s_rx) != ESP_OK) return false;
    i2s_pdm_rx_config_t pdm_cfg = {
        .clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .clk = (gpio_num_t)MIC_CLK_PIN,
            .din = (gpio_num_t)MIC_DATA_PIN,
            .invert_flags = { .clk_inv = false },
        },
    };
    if (i2s_channel_init_pdm_rx_mode(g_i2s_rx, &pdm_cfg) != ESP_OK) {
        i2s_del_channel(g_i2s_rx); return false;
    }
    return i2s_channel_enable(g_i2s_rx) == ESP_OK;
}

// ── SD writer task — Core 0 ───────────────────────────────────────────────────
static void sdWriteTask(void *) {
    for (;;) {
        if (g_wrHead < g_capHead) {
            RingSlot &s  = g_ring[g_wrHead % RING_SLOTS];
            bool      ok = true;

            if (s.vidLen > 0) ok = writeVideoFrame(g_file, s.vid, s.vidLen);
            if (ok)           ok = writeAudioChunk(g_file, s.aud, s.audSamples);

            if (!ok) {
                logEvent(EVT_SD_ERROR);
                Serial.println("SD write error — stopping");
                stopClip();
                g_recording = false; g_stopReq = false;
                g_wrHead = g_capHead;
                ledReady();
                continue;
            }

            g_naudio += s.audSamples;
            g_nframes++;
            g_wrHead++;

            // Safety rollover: seal the file before FAT32's 4 GB hard limit.
            // Under normal FPV use this will never trigger.
            if (g_file.size() >= MAX_FILE_BYTES || g_nframes >= MAX_FRAMES) {
                Serial.println("Size/frame limit — rolling to next file");
                logEvent(EVT_SIZE_ROLLOVER, g_clipNum);
                stopClip();
                if (g_recording && !g_stopReq) {
                    if (!startClip()) { g_recording = false; ledReady(); }
                } else {
                    g_recording = false; g_stopReq = false; ledReady();
                }
            }
        } else if (g_stopReq) {
            stopClip();
            g_recording = false; g_stopReq = false;
            ledReady();
        } else {
            vTaskDelay(1);
        }
    }
}

// ── Button ISR ────────────────────────────────────────────────────────────────
static void IRAM_ATTR onButton() {
    int64_t now = esp_timer_get_time();
    if ((now - g_lastBtnUs) >= (int64_t)DEBOUNCE_MS * 1000) {
        g_lastBtnUs = now;
        g_btnFlag   = true;
        logEvent(EVT_BTN_PRESS);
    }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    pinMode(LED_GREEN_PIN, OUTPUT);
    pinMode(LED_RED_PIN,   OUTPUT);
    pinMode(BUTTON_PIN, INPUT_PULLUP);
    ledOff();

    for (int i = 0; i < 4; i++) {
        digitalWrite(LED_GREEN_PIN, HIGH); digitalWrite(LED_RED_PIN, HIGH);
        delay(250); ledOff(); delay(250);
    }

    if (!initCamera()) { Serial.println("Camera init failed"); while (true) delay(1000); }
    Serial.println("Camera OK");

    SD_MMC.setPins(7, 9, 8);
    if (!SD_MMC.begin("/sdcard", true, false, 20000)) { Serial.println("SD mount failed"); while (true) delay(1000); }
    Serial.println("SD OK");

    if (!initMic()) { Serial.println("Mic init failed"); while (true) delay(1000); }
    Serial.println("Mic OK");

    g_clipNum = findNextClipNum();

    for (uint32_t i = 0; i < RING_SLOTS; i++) {
        g_ring[i].vid = (uint8_t *)ps_malloc(MAX_JPEG);
        if (!g_ring[i].vid) { Serial.println("Ring alloc failed"); while (true); }
    }

    size_t idxBytes = MAX_FRAMES * sizeof(FrameIdx);
    g_vidIdx = (FrameIdx *)ps_malloc(idxBytes);
    g_audIdx = (FrameIdx *)ps_malloc(idxBytes);
    if (!g_vidIdx || !g_audIdx) { Serial.println("Index alloc failed"); while (true); }

    xTaskCreatePinnedToCore(sdWriteTask, "sdwr", 8192, nullptr, 5, &g_wrTask, 0);

    logEvent(EVT_BOOT);
    attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButton, FALLING);
    ledReady();
    Serial.println("Ready — press button to start recording");
}

// ── Loop (Core 1) ─────────────────────────────────────────────────────────────
void loop() {
    if (g_btnFlag) {
        g_btnFlag = false;
        if (digitalRead(BUTTON_PIN) == LOW) {
            if (!g_recording && !g_stopReq) {
                g_capHead = 0; g_wrHead = 0;
                if (startClip()) { g_recording = true; ledRecording(); }
            } else if (g_recording && !g_stopReq) {
                g_stopReq = true;
            }
        }
    }

    if (!g_recording || g_stopReq) return;

    if ((g_capHead - g_wrHead) >= RING_SLOTS) {
        int64_t stallStart = esp_timer_get_time();
        while ((g_capHead - g_wrHead) >= RING_SLOTS) vTaskDelay(1);
        uint32_t stallMs = (uint32_t)((esp_timer_get_time() - stallStart) / 1000);
        logEvent(EVT_FRAME_DROP, stallMs);
        Serial.printf("Frame drop — stalled %u ms\n", stallMs);
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return;

    RingSlot &s = g_ring[g_capHead % RING_SLOTS];
    s.vidLen    = (fb->len <= MAX_JPEG) ? fb->len : 0;
    if (s.vidLen) memcpy(s.vid, fb->buf, fb->len);
    esp_camera_fb_return(fb);

    size_t bytesRead = 0;
    i2s_channel_read(g_i2s_rx, s.aud, AUDIO_BYTES_FRAME, &bytesRead, pdMS_TO_TICKS(10));
    s.audSamples = bytesRead / 2;
    if (s.audSamples == 0) { s.aud[0] = 0; s.audSamples = 1; }

    g_capHead++;
}
