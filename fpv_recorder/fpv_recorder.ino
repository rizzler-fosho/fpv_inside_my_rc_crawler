// XIAO ESP32-S3 Sense — button-controlled video + audio recorder
//
// Wiring:
//   D0 (GPIO 1) — button, other leg to GND
//   D1 (GPIO 2) — green LED anode  (cathode → 220 Ω → GND)
//   D2 (GPIO 3) — red LED anode    (cathode → 220 Ω → GND)
//
// Behaviour:
//   Boot         → blink both LEDs during init, then green (ready)
//   Button press → start recording (LED red)
//   Button press → stop, finalize AVI, LED green
//   60 s elapsed → clip auto-rolls; new file starts seamlessly
//
// AVI layout (video stream 0 + PCM audio stream 1):
//   [  0] RIFF ????AVI   (12)
//   [ 12] LIST  294 hdrl (12)
//   [ 24]   avih  56     (64)
//   [ 88]   LIST  116 strl — video (12+112=124)
//   [100]     strh  56   (64)
//   [164]     strf  40   (48)
//   [212]   LIST   94 strl — audio (12+90=102)
//   [224]     strh  56   (64)
//   [288]     strf  18   (26)
//   [314] LIST ???? movi (12)
//   [326] <first chunk>

#include "esp_camera.h"
#include "SD_MMC.h"
#include "FS.h"
#include "driver/i2s_pdm.h"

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

// ── PDM microphone (XIAO ESP32-S3 Sense built-in) ────────────────────────────
#define MIC_CLK_PIN     42
#define MIC_DATA_PIN    41

// ── User config ───────────────────────────────────────────────────────────────
#define BUTTON_PIN      1   // D0 — active LOW, internal pullup
#define LED_GREEN_PIN   2   // D1
#define LED_RED_PIN     3   // D2

static constexpr uint32_t TARGET_FPS        = 30;
static constexpr uint32_t FRAME_MS          = 1000 / TARGET_FPS;
static constexpr uint32_t IMG_W             = 800;
static constexpr uint32_t IMG_H             = 600;
static constexpr uint32_t DEBOUNCE_MS       = 60;
static constexpr uint32_t CLIP_SECONDS      = 60;
static constexpr uint32_t MAX_FRAMES        = TARGET_FPS * CLIP_SECONDS;  // 1800

static constexpr uint32_t AUDIO_SAMPLE_RATE = 16000;
static constexpr uint32_t SAMPLES_PER_FRAME = AUDIO_SAMPLE_RATE / TARGET_FPS;  // 533
static constexpr uint32_t AUDIO_BYTES_FRAME = SAMPLES_PER_FRAME * 2;           // 1066

// ── AVI fixup offsets ─────────────────────────────────────────────────────────
static constexpr uint32_t OFF_RIFF_SIZE    =   4;
static constexpr uint32_t OFF_AVIH_FRAMES  =  48;
static constexpr uint32_t OFF_VID_LEN      = 140;
static constexpr uint32_t OFF_AUD_LEN      = 264;
static constexpr uint32_t OFF_MOVI_SIZE    = 318;
static constexpr uint32_t MOVI_TAG_POS     = 322;

// ── Chunk index (one entry per frame, separate arrays for video/audio) ────────
struct FrameIdx { uint32_t offset, size; };
static FrameIdx  *g_vidIdx  = nullptr;
static FrameIdx  *g_audIdx  = nullptr;
static uint32_t   g_nframes = 0;   // frames written this clip (video == audio)
static uint32_t   g_naudio  = 0;   // total audio samples written this clip
static uint32_t   g_clipNum = 0;

// ── State ─────────────────────────────────────────────────────────────────────
static bool           g_recording = false;
static File           g_file;
static volatile bool  g_btnFlag   = false;

// ── I2S / audio ───────────────────────────────────────────────────────────────
static i2s_chan_handle_t g_i2s_rx = nullptr;
static int16_t           g_audioBuf[SAMPLES_PER_FRAME + 8];

// ── LED helpers ───────────────────────────────────────────────────────────────
static void ledReady()     { digitalWrite(LED_GREEN_PIN, HIGH); digitalWrite(LED_RED_PIN, LOW);  }
static void ledRecording() { digitalWrite(LED_GREEN_PIN, LOW);  digitalWrite(LED_RED_PIN, HIGH); }
static void ledOff()       { digitalWrite(LED_GREEN_PIN, LOW);  digitalWrite(LED_RED_PIN, LOW);  }

// ── RIFF write helpers ────────────────────────────────────────────────────────
static void wLE32(File &f, uint32_t v)     { f.write((uint8_t *)&v, 4); }
static void wLE16(File &f, uint16_t v)     { f.write((uint8_t *)&v, 2); }
static void wFCC(File &f, const char *s)   { f.write((const uint8_t *)s, 4); }

// ── AVI header (326 bytes) ────────────────────────────────────────────────────
static void writeAviHeader(File &f) {
    wFCC(f, "RIFF"); wLE32(f, 0); wFCC(f, "AVI ");

    // hdrl: avih(64) + video_strl(124) + audio_strl(102) = 290; size field = 294
    wFCC(f, "LIST"); wLE32(f, 294); wFCC(f, "hdrl");

    // avih
    wFCC(f, "avih"); wLE32(f, 56);
    wLE32(f, 1000000 / TARGET_FPS);            // dwMicroSecPerFrame
    wLE32(f, IMG_W * IMG_H * 3);               // dwMaxBytesPerSec
    wLE32(f, 0);                               // dwPaddingGranularity
    wLE32(f, 0x10);                            // dwFlags: AVIF_HASINDEX
    wLE32(f, 0);                               // [48]  dwTotalFrames — fixup
    wLE32(f, 0);                               // dwInitialFrames
    wLE32(f, 2);                               // dwStreams
    wLE32(f, IMG_W * IMG_H * 3);               // dwSuggestedBufferSize
    wLE32(f, IMG_W); wLE32(f, IMG_H);
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);

    // video strl: strh(64)+strf(48)=112; size field=116
    wFCC(f, "LIST"); wLE32(f, 116); wFCC(f, "strl");
    wFCC(f, "strh"); wLE32(f, 56);
    wFCC(f, "vids"); wFCC(f, "MJPG");
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);    // dwFlags, priority+lang, initialFrames
    wLE32(f, 1); wLE32(f, TARGET_FPS);         // dwScale, dwRate
    wLE32(f, 0);                               // dwStart
    wLE32(f, 0);                               // [140] dwLength — fixup
    wLE32(f, IMG_W * IMG_H * 3);               // dwSuggestedBufferSize
    wLE32(f, 0xFFFFFFFF); wLE32(f, 0);        // dwQuality, dwSampleSize
    wLE16(f, 0); wLE16(f, 0); wLE16(f, IMG_W); wLE16(f, IMG_H);

    wFCC(f, "strf"); wLE32(f, 40);             // BITMAPINFOHEADER
    wLE32(f, 40); wLE32(f, IMG_W); wLE32(f, IMG_H);
    wLE16(f, 1); wLE16(f, 24);                // biPlanes, biBitCount
    wFCC(f, "MJPG");
    wLE32(f, IMG_W * IMG_H * 3);
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);

    // audio strl: strh(64)+strf(26)=90; size field=94
    wFCC(f, "LIST"); wLE32(f, 94); wFCC(f, "strl");
    wFCC(f, "strh"); wLE32(f, 56);
    wFCC(f, "auds"); wLE32(f, 0);              // fccType, fccHandler=0 (PCM)
    wLE32(f, 0); wLE32(f, 0); wLE32(f, 0);    // dwFlags, priority+lang, initialFrames
    wLE32(f, 1); wLE32(f, AUDIO_SAMPLE_RATE);  // dwScale, dwRate
    wLE32(f, 0);                               // dwStart
    wLE32(f, 0);                               // [264] dwLength (samples) — fixup
    wLE32(f, AUDIO_BYTES_FRAME * 2);           // dwSuggestedBufferSize
    wLE32(f, 0xFFFFFFFF);                      // dwQuality
    wLE32(f, 2);                               // dwSampleSize (bytes/sample)
    wLE16(f, 0); wLE16(f, 0); wLE16(f, 0); wLE16(f, 0);  // rcFrame

    wFCC(f, "strf"); wLE32(f, 18);             // WAVEFORMATEX
    wLE16(f, 1);                               // wFormatTag = PCM
    wLE16(f, 1);                               // nChannels = 1 (mono)
    wLE32(f, AUDIO_SAMPLE_RATE);               // nSamplesPerSec
    wLE32(f, AUDIO_SAMPLE_RATE * 2);           // nAvgBytesPerSec
    wLE16(f, 2);                               // nBlockAlign
    wLE16(f, 16);                              // wBitsPerSample
    wLE16(f, 0);                               // cbSize

    wFCC(f, "LIST"); wLE32(f, 0); wFCC(f, "movi"); // [318] size fixup; [322] 'movi'
    // file position is now 326
}

// ── Write video chunk — returns false on SD error ─────────────────────────────
static bool writeVideoFrame(File &f, const uint8_t *data, size_t len) {
    g_vidIdx[g_nframes] = { (uint32_t)(f.position() - MOVI_TAG_POS), (uint32_t)len };
    wFCC(f, "00dc");
    wLE32(f, (uint32_t)len);
    if (f.write(data, len) != len) { Serial.println("SD video write error"); return false; }
    if (len & 1) f.write((uint8_t)0);
    return true;
}

// ── Write audio chunk — returns false on SD error ─────────────────────────────
static bool writeAudioChunk(File &f, const int16_t *samples, uint32_t nSamples) {
    uint32_t len = nSamples * 2;
    g_audIdx[g_nframes] = { (uint32_t)(f.position() - MOVI_TAG_POS), len };
    wFCC(f, "01wb");
    wLE32(f, len);
    if (f.write((const uint8_t *)samples, len) != len) { Serial.println("SD audio write error"); return false; }
    if (len & 1) f.write((uint8_t)0);
    return true;
}

// ── Finalize: fix up sizes and write idx1 ────────────────────────────────────
static void finalizeAvi(File &f) {
    uint32_t moviEnd = f.position();

    wFCC(f, "idx1");
    wLE32(f, g_nframes * 2 * 16);              // video + audio entries
    for (uint32_t i = 0; i < g_nframes; i++) {
        wFCC(f, "00dc"); wLE32(f, 0x10); wLE32(f, g_vidIdx[i].offset); wLE32(f, g_vidIdx[i].size);
        wFCC(f, "01wb"); wLE32(f, 0x10); wLE32(f, g_audIdx[i].offset); wLE32(f, g_audIdx[i].size);
    }

    uint32_t fileEnd = f.position();
    f.seek(OFF_RIFF_SIZE);   wLE32(f, fileEnd - 8);
    f.seek(OFF_AVIH_FRAMES); wLE32(f, g_nframes);
    f.seek(OFF_VID_LEN);     wLE32(f, g_nframes);
    f.seek(OFF_AUD_LEN);     wLE32(f, g_naudio);
    f.seek(OFF_MOVI_SIZE);   wLE32(f, moviEnd - MOVI_TAG_POS);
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
    c.xclk_freq_hz = 20000000;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size   = FRAMESIZE_SVGA;
    c.jpeg_quality = 12;
    c.fb_count     = psramFound() ? 2 : 1;
    c.grab_mode    = psramFound() ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
    c.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    return esp_camera_init(&c) == ESP_OK;
}

// ── PDM microphone init ───────────────────────────────────────────────────────
static bool initMic() {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = 8;
    chan_cfg.dma_frame_num = SAMPLES_PER_FRAME;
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
        i2s_del_channel(g_i2s_rx);
        return false;
    }
    return i2s_channel_enable(g_i2s_rx) == ESP_OK;
}

// ── Open a new clip and write its header ──────────────────────────────────────
static bool startClip() {
    char path[32];
    snprintf(path, sizeof(path), "/fpv_%04u.avi", g_clipNum++);
    g_file = SD_MMC.open(path, FILE_WRITE);
    if (!g_file) { Serial.printf("Cannot open %s\n", path); return false; }
    g_nframes = 0;
    g_naudio  = 0;
    writeAviHeader(g_file);
    Serial.printf("Recording → %s\n", path);
    return true;
}

// ── Finalize and close the current clip ───────────────────────────────────────
static void stopClip() {
    finalizeAvi(g_file);
    g_file.close();
    Serial.printf("Saved %u frames / %u audio samples\n", g_nframes, g_naudio);
}

// ── Button ISR ────────────────────────────────────────────────────────────────
static void IRAM_ATTR onButton() { g_btnFlag = true; }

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

    if (!initCamera()) {
        Serial.println("Camera init failed");
        while (true) delay(1000);
    }
    Serial.println("Camera OK");

    SD_MMC.setPins(7, 9, 8);
    if (!SD_MMC.begin("/sdcard", true, true, 0, 5)) {
        Serial.println("SD mount failed");
        while (true) delay(1000);
    }
    Serial.println("SD OK");

    if (!initMic()) {
        Serial.println("Mic init failed");
        while (true) delay(1000);
    }
    Serial.println("Mic OK");

    size_t idxBytes = MAX_FRAMES * sizeof(FrameIdx);
    g_vidIdx = (FrameIdx *)(psramFound() ? ps_malloc(idxBytes) : malloc(idxBytes));
    g_audIdx = (FrameIdx *)(psramFound() ? ps_malloc(idxBytes) : malloc(idxBytes));
    if (!g_vidIdx || !g_audIdx) {
        Serial.println("Index alloc failed");
        while (true) delay(1000);
    }

    attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButton, FALLING);
    ledReady();
    Serial.println("Ready — press button to start recording");
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
    if (g_btnFlag) {
        delay(DEBOUNCE_MS);
        g_btnFlag = false;
        if (digitalRead(BUTTON_PIN) == LOW) {
            if (!g_recording) {
                if (startClip()) { g_recording = true; ledRecording(); }
            } else {
                stopClip(); g_recording = false; ledReady();
            }
        }
    }

    if (!g_recording) return;

    // I2S read paces the loop to ~TARGET_FPS; silence-fill on timeout
    size_t bytesRead = 0;
    i2s_channel_read(g_i2s_rx, g_audioBuf, AUDIO_BYTES_FRAME, &bytesRead, pdMS_TO_TICKS(FRAME_MS * 2));
    uint32_t nSamples = bytesRead / 2;
    if (nSamples == 0) {
        memset(g_audioBuf, 0, AUDIO_BYTES_FRAME);
        nSamples = SAMPLES_PER_FRAME;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return;

    if (!writeVideoFrame(g_file, fb->buf, fb->len)) {
        esp_camera_fb_return(fb);
        stopClip(); g_recording = false; ledReady();
        return;
    }
    esp_camera_fb_return(fb);

    if (!writeAudioChunk(g_file, g_audioBuf, nSamples)) {
        stopClip(); g_recording = false; ledReady();
        return;
    }

    g_naudio += nSamples;
    g_nframes++;

    if (g_nframes >= MAX_FRAMES) {
        stopClip();
        if (!startClip()) { g_recording = false; ledReady(); }
    }
}
