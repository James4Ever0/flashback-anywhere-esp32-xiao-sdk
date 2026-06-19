// ================================================================
// Combined USB MSC + Camera Capture + IMA ADPCM Audio Recorder
//
// Exposes the SD card as a USB Mass Storage device to the host PC.
// Runs two concurrent FreeRTOS tasks:
//   Task 1: camera_task — take a JPEG photo every PHOTO_INTERVAL s
//   Task 2: audio_task — record IMA ADPCM WAV for AUDIO_DURATION s
//
// SD card access is arbitrated via a mutex. USB MSC callbacks use a
// non-blocking mutex attempt; if the SD card is busy they return -1
// and the USB host retries.
// ================================================================

// ================================================================
// >>> USER-SETTABLE CONFIGURATION <<<
// ================================================================
#define PHOTO_INTERVAL       5       // seconds between photos
#define AUDIO_DURATION       20      // seconds per audio file
#define SAMPLE_RATE          16000   // IMA ADPCM sample rate
#define SD_CS_PIN            21      // SD card chip-select
#define SD_SPI_FREQ          16000000 // SPI clock for SD card (16 MHz)
#define PDM_DIN_PIN          42      // PDM mic data in
#define PDM_CLK_PIN          41      // PDM mic clock
#define DEBUG_MODE           1       // 1 = verbose debug, 0 = quiet
// ================================================================

#define CAMERA_MODEL_XIAO_ESP32S3

// ================================================================
// Includes
// ================================================================
#include "esp_camera.h"
#include "camera_pins.h"
#include "ESP_I2S.h"
#include "FS.h"
#include "SD.h"
#include "SPI.h"
#include "USB.h"
#include "USBMSC.h"

// ================================================================
// IMA ADPCM constants
// ================================================================
#define SAMPLES_PER_BLOCK  256
#define NIBBLE_BYTES       ((SAMPLES_PER_BLOCK - 1 + 1) / 2)  // 128
#define BLOCK_BYTES        (4 + NIBBLE_BYTES)                 // 132

// ================================================================
// IMA ADPCM tables
// ================================================================
static const uint16_t step_table[89] = {
    7,    8,    9,    10,   11,   12,   13,   14,   16,   17,
    19,   21,   23,   25,   28,   31,   34,   37,   41,   45,
    50,   55,   60,   66,   73,   80,   88,   97,   107,  118,
    130,  143,  157,  173,  190,  209,  230,  253,  279,  307,
    337,  371,  408,  449,  494,  544,  598,  658,  724,  796,
    876,  963,  1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358,
    5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635,
    13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086,
    29794, 32767
};

static const int8_t index_adjust[8] = {
    -1, -1, -1, -1, 2, 4, 6, 8
};

// ================================================================
// IMA ADPCM encoder — single sample
// ================================================================
static uint8_t ima_adpcm_encode(int16_t sample,
                                int16_t *prev,
                                int16_t *idx)
{
    int16_t diff = sample - *prev;
    uint8_t code = (diff < 0) ? 8 : 0;
    int16_t abs_diff = (diff < 0) ? -diff : diff;
    uint16_t step = step_table[*idx];
    int16_t quant = step >> 3;

    if (abs_diff >= step) {
        code |= 4;
        abs_diff -= step;
        quant  += step;
    }
    if (abs_diff >= (step >> 1)) {
        code |= 2;
        abs_diff -= (step >> 1);
        quant  += (step >> 1);
    }
    if (abs_diff >= (step >> 2)) {
        code |= 1;
        quant += (step >> 2);
    }

    if (code & 8)
        *prev -= quant;
    else
        *prev += quant;

    if (*prev > 32767)  *prev = 32767;
    if (*prev < -32768) *prev = -32768;

    *idx += index_adjust[code & 7];
    if (*idx < 0)  *idx = 0;
    if (*idx > 88) *idx = 88;

    return code & 0x0f;
}

// ================================================================
// WAV header writer (IMA ADPCM format 0x11)
// ================================================================
static void write_wav_header_ima(File &f, uint32_t sr, uint32_t data_bytes)
{
    uint16_t block_align = BLOCK_BYTES;
    uint32_t byte_rate = (sr * block_align) / SAMPLES_PER_BLOCK;

    uint8_t h[48] = {
        'R','I','F','F',
        0,0,0,0,
        'W','A','V','E',
        'f','m','t',' ',
        20,0,0,0,
        0x11,0,
        1,0,
        (uint8_t)(sr),(uint8_t)(sr>>8),
        (uint8_t)(sr>>16),(uint8_t)(sr>>24),
        (uint8_t)(byte_rate),(uint8_t)(byte_rate>>8),
        (uint8_t)(byte_rate>>16),(uint8_t)(byte_rate>>24),
        (uint8_t)(block_align),(uint8_t)(block_align>>8),
        4,0,
        2,0,
        (uint8_t)(SAMPLES_PER_BLOCK & 0xff),
        (uint8_t)((SAMPLES_PER_BLOCK >> 8) & 0xff),
        'd','a','t','a',
        0,0,0,0
    };

    uint32_t riff_size = 36 + data_bytes;
    h[4]  = riff_size & 0xff;
    h[5]  = (riff_size >> 8) & 0xff;
    h[6]  = (riff_size >> 16) & 0xff;
    h[7]  = (riff_size >> 24) & 0xff;
    h[44] = data_bytes & 0xff;
    h[45] = (data_bytes >> 8) & 0xff;
    h[46] = (data_bytes >> 16) & 0xff;
    h[47] = (data_bytes >> 24) & 0xff;

    f.write(h, 48);
}

// ================================================================
// USB MSC — FatFs multi-block I/O function declarations
// ================================================================
extern "C" {
    int ff_disk_read(uint8_t pdrv, uint8_t* buff, uint32_t sector, unsigned int count);
    int ff_disk_write(uint8_t pdrv, const uint8_t* buff, uint32_t sector, unsigned int count);
}

#define SD_PDRV 0

// ================================================================
// Shared mutex for SD card arbitration
//
// Camera/audio tasks take the mutex normally (blocking).
// USB MSC callbacks attempt with timeout=0 (non-blocking) so they
// never stall the USB stack. If the SD is busy the callback returns
// -1 and the USB host retries the transfer.
// ================================================================
static SemaphoreHandle_t sd_mutex = NULL;

// Sector buffer for partial-sector read/write in MSC callbacks
static uint8_t sector_buf[512];

// ================================================================
// USB MSC callbacks
// ================================================================
static int32_t onWrite(uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize)
{
    // Non-blocking attempt — if SD is busy, fail fast and USB will retry
    if (sd_mutex && xSemaphoreTake(sd_mutex, 0) != pdTRUE) {
        return -1;
    }

    uint32_t sector = lba + offset / 512;
    uint32_t sector_off = offset % 512;
    uint32_t remaining = bufsize;
    uint8_t* src = (uint8_t*)buffer;
    int32_t result = bufsize;

    while (remaining > 0) {
        if (sector_off == 0 && remaining >= 512) {
            uint32_t n_sectors = remaining / 512;
            if (n_sectors > 64) n_sectors = 64;

            if (ff_disk_write(SD_PDRV, src, sector, n_sectors) != 0) {
                result = -1;
                break;
            }
            src += n_sectors * 512;
            remaining -= n_sectors * 512;
            sector += n_sectors;
        } else {
            uint32_t chunk = 512 - sector_off;
            if (chunk > remaining) chunk = remaining;
            if (!SD.readRAW(sector_buf, sector)) {
                result = -1;
                break;
            }
            memcpy(sector_buf + sector_off, src, chunk);
            if (!SD.writeRAW(sector_buf, sector)) {
                result = -1;
                break;
            }
            src += chunk;
            remaining -= chunk;
            sector++;
            sector_off = 0;
        }
    }

    if (sd_mutex) xSemaphoreGive(sd_mutex);
    return result;
}

static int32_t onRead(uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize)
{
    if (sd_mutex && xSemaphoreTake(sd_mutex, 0) != pdTRUE) {
        return -1;
    }

    uint32_t sector = lba + offset / 512;
    uint32_t sector_off = offset % 512;
    uint32_t remaining = bufsize;
    uint8_t* dst = (uint8_t*)buffer;
    int32_t result = bufsize;

    while (remaining > 0) {
        if (sector_off == 0 && remaining >= 512) {
            uint32_t n_sectors = remaining / 512;
            if (n_sectors > 64) n_sectors = 64;

            if (ff_disk_read(SD_PDRV, dst, sector, n_sectors) != 0) {
                result = -1;
                break;
            }
            dst += n_sectors * 512;
            remaining -= n_sectors * 512;
            sector += n_sectors;
        } else {
            uint32_t chunk = 512 - sector_off;
            if (chunk > remaining) chunk = remaining;
            if (!SD.readRAW(sector_buf, sector)) {
                result = -1;
                break;
            }
            memcpy(dst, sector_buf + sector_off, chunk);
            dst += chunk;
            remaining -= chunk;
            sector++;
            sector_off = 0;
        }
    }

    if (sd_mutex) xSemaphoreGive(sd_mutex);
    return result;
}

static bool onStartStop(uint8_t power_condition, bool start, bool load_eject)
{
    return true;
}

// ================================================================
// SD card index helpers (protected by sd_mutex)
// ================================================================
static int read_index(const char *path)
{
    if (sd_mutex) xSemaphoreTake(sd_mutex, portMAX_DELAY);

    int idx = 1;
    File f = SD.open(path, FILE_READ);
    if (f) {
        String s = f.readStringUntil('\n');
        s.trim();
        if (s.length() > 0) {
            int v = s.toInt();
            if (v > 0) idx = v;
        }
        f.close();
    }

    if (sd_mutex) xSemaphoreGive(sd_mutex);

    if (DEBUG_MODE) Serial.printf("read_index(%s) -> %d\n", path, idx);
    return idx;
}

static void write_index(const char *path, int value)
{
    if (sd_mutex) xSemaphoreTake(sd_mutex, portMAX_DELAY);

    File f = SD.open(path, FILE_WRITE);
    if (f) {
        f.print(value);
        f.println();
        f.close();
    } else {
        Serial.printf("ERROR: failed to write index %s\n", path);
    }

    if (sd_mutex) xSemaphoreGive(sd_mutex);

    if (DEBUG_MODE) Serial.printf("write_index(%s, %d)\n", path, value);
}

// ================================================================
// Camera helpers
// ================================================================
static void writeFile(fs::FS &fs, const char * path, uint8_t * data, size_t len)
{
    if (sd_mutex) xSemaphoreTake(sd_mutex, portMAX_DELAY);

    File file = fs.open(path, FILE_WRITE);
    if (!file) {
        Serial.printf("Failed to open file for writing: %s\n", path);
        if (sd_mutex) xSemaphoreGive(sd_mutex);
        return;
    }
    if (file.write(data, len) == len) {
        if (DEBUG_MODE) Serial.printf("File written: %s (%u bytes)\n", path, len);
    } else {
        Serial.printf("Write failed: %s\n", path);
    }
    file.close();

    if (sd_mutex) xSemaphoreGive(sd_mutex);
}

static void photo_save(const char * fileName)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("Failed to get camera frame buffer");
        return;
    }
    writeFile(SD, fileName, fb->buf, fb->len);
    esp_camera_fb_return(fb);
}

// ================================================================
// Shared I2S object (audio task only)
// ================================================================
I2SClass i2s;

// ================================================================
// Camera task
// ================================================================
void camera_task(void *pvParameters)
{
    if (DEBUG_MODE) Serial.println("[CAMERA] Initializing...");

    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.frame_size = FRAMESIZE_UXGA;
    config.pixel_format = PIXFORMAT_JPEG;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.jpeg_quality = 12;
    config.fb_count = 1;

    esp_err_t err = esp_camera_init(&config);
    bool camera_ok = (err == ESP_OK);
    if (!camera_ok) {
        Serial.printf("[CAMERA] Init failed with error 0x%x, will retry each cycle\n", err);
    } else {
        if (DEBUG_MODE) Serial.println("[CAMERA] Init OK");
        sensor_t *s = esp_camera_sensor_get();
        if (s) {
            s->set_hmirror(s, 1);  // mirror left-right
            if (DEBUG_MODE) Serial.println("[CAMERA] Horizontal mirror enabled");
        }
    }

    while (1) {
        if (camera_ok) {
            int idx = read_index("/photo_idx.txt");
            char filename[32];
            sprintf(filename, "/photo_%d.jpg", idx);

            if (DEBUG_MODE) Serial.printf("[CAMERA] Capturing %s\n", filename);

            photo_save(filename);

            idx++;
            write_index("/photo_idx.txt", idx);
        } else {
            Serial.println("[CAMERA] Re-trying camera init...");
            esp_err_t e = esp_camera_init(&config);
            if (e == ESP_OK) {
                camera_ok = true;
                Serial.println("[CAMERA] Re-init OK");
                sensor_t *s = esp_camera_sensor_get();
                if (s) {
                    s->set_hmirror(s, 1);
                    if (DEBUG_MODE) Serial.println("[CAMERA] Horizontal mirror enabled");
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(PHOTO_INTERVAL * 1000));
    }
}

// ================================================================
// Audio task
// ================================================================
void audio_task(void *pvParameters)
{
    if (DEBUG_MODE) Serial.println("[AUDIO] Initializing I2S PDM...");
    i2s.setPinsPdmRx(PDM_DIN_PIN, PDM_CLK_PIN);
    if (!i2s.begin(I2S_MODE_PDM_RX, SAMPLE_RATE,
                    I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
        Serial.println("[AUDIO] I2S init failed, will retry each cycle");
    }

    while (1) {
        int idx = read_index("/audio_idx.txt");

        char filename[32];
        sprintf(filename, "/audio_%d.wav", idx);

        if (DEBUG_MODE) Serial.printf("[AUDIO] Recording %s (%d s)\n", filename, AUDIO_DURATION);

        uint32_t total_samples = (uint32_t)SAMPLE_RATE * AUDIO_DURATION;
        uint32_t num_blocks    = (total_samples + SAMPLES_PER_BLOCK - 1) / SAMPLES_PER_BLOCK;
        uint32_t max_data_bytes = num_blocks * BLOCK_BYTES;

        // Open file for writing (mutex protected)
        if (sd_mutex) xSemaphoreTake(sd_mutex, portMAX_DELAY);
        File f = SD.open(filename, FILE_WRITE);
        if (sd_mutex) xSemaphoreGive(sd_mutex);

        if (!f) {
            Serial.printf("[AUDIO] Failed to open %s for writing, retrying next cycle\n", filename);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        write_wav_header_ima(f, SAMPLE_RATE, max_data_bytes);

        uint32_t samples_processed = 0;
        const size_t CHUNK_SAMPLES = 512;
        int16_t  buf[CHUNK_SAMPLES];
        int16_t  predictor = 0;
        int16_t  index_val = 0;
        uint8_t  nibble_buf[NIBBLE_BYTES];

        while (samples_processed < total_samples) {
            size_t want = CHUNK_SAMPLES;
            if (samples_processed + want > total_samples)
                want = total_samples - samples_processed;

            size_t got = i2s.readBytes((char *)buf, want * sizeof(int16_t)) / sizeof(int16_t);
            if (got == 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }

            size_t i = 0;
            while (i < got) {
                int16_t block_predictor = buf[i];
                int16_t block_index     = index_val;
                i++;
                samples_processed++;

                uint8_t header[4];
                header[0] = (uint8_t)(block_predictor & 0xff);
                header[1] = (uint8_t)((block_predictor >> 8) & 0xff);
                header[2] = (uint8_t)block_index;
                header[3] = 0;
                f.write(header, 4);

                predictor = block_predictor;
                memset(nibble_buf, 0, NIBBLE_BYTES);

                int nibble_count = 0;
                uint8_t current_byte = 0;
                bool low_nibble_done = false;

                int samples_in_block = 1;
                while (samples_in_block < SAMPLES_PER_BLOCK && i < got) {
                    uint8_t nibble = ima_adpcm_encode(buf[i], &predictor, &index_val);
                    i++;
                    samples_processed++;
                    samples_in_block++;

                    if (!low_nibble_done) {
                        current_byte = nibble;
                        low_nibble_done = true;
                    } else {
                        nibble_buf[nibble_count] = current_byte | (nibble << 4);
                        nibble_count++;
                        low_nibble_done = false;
                    }
                }

                if (low_nibble_done) {
                    nibble_buf[nibble_count] = current_byte;
                    nibble_count++;
                }

                f.write(nibble_buf, NIBBLE_BYTES);
            }

            if (samples_processed % (SAMPLE_RATE / 4) == 0) {
                taskYIELD();
            }
        }

        // Patch WAV header with actual data size
        uint32_t actual_samples = samples_processed;
        uint32_t actual_blocks  = (actual_samples + SAMPLES_PER_BLOCK - 1) / SAMPLES_PER_BLOCK;
        uint32_t actual_data    = actual_blocks * BLOCK_BYTES;

        uint32_t riff_size = 36 + actual_data;
        f.seek(4);
        uint8_t patch[4];
        patch[0] = riff_size & 0xff;
        patch[1] = (riff_size >> 8) & 0xff;
        patch[2] = (riff_size >> 16) & 0xff;
        patch[3] = (riff_size >> 24) & 0xff;
        f.write(patch, 4);

        f.seek(44);
        patch[0] = actual_data & 0xff;
        patch[1] = (actual_data >> 8) & 0xff;
        patch[2] = (actual_data >> 16) & 0xff;
        patch[3] = (actual_data >> 24) & 0xff;
        f.write(patch, 4);

        f.close();

        uint32_t pcm_bytes = actual_samples * sizeof(int16_t);
        if (DEBUG_MODE) {
            Serial.printf("[AUDIO] Done — %lu PCM samples -> %lu bytes ADPCM (%.1f:1)\n",
                          actual_samples, actual_data,
                          (float)pcm_bytes / (float)actual_data);
        }

        idx++;
        write_index("/audio_idx.txt", idx);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ================================================================
// setup()
// ================================================================
USBMSC msc;

void setup()
{
    Serial.begin(115200);
    while (!Serial) delay(10);

    if (DEBUG_MODE) Serial.println("=== USB MSC + Camera + Audio Recorder ===");

    // Create SD mutex
    sd_mutex = xSemaphoreCreateMutex();
    if (sd_mutex == NULL) {
        Serial.println("FATAL: failed to create SD mutex");
        while (1) delay(1000);
    }

    // Init SD card with high SPI speed (shared, done once)
    if (DEBUG_MODE) Serial.println("SD init...");
    if (!SD.begin(SD_CS_PIN, SPI, SD_SPI_FREQ)) {
        Serial.println("SD card init failed — storage unavailable");
    } else {
        uint8_t cardType = SD.cardType();
        if (cardType == CARD_NONE) {
            Serial.println("No SD card attached");
        } else {
            if (DEBUG_MODE) {
                Serial.print("SD Card Type: ");
                switch (cardType) {
                    case CARD_MMC:  Serial.println("MMC"); break;
                    case CARD_SD:   Serial.println("SDSC"); break;
                    case CARD_SDHC: Serial.println("SDHC"); break;
                    default:        Serial.println("UNKNOWN"); break;
                }
            }

            uint32_t block_count = SD.numSectors();
            Serial.printf("SD card: %u sectors (%llu MB)\n",
              block_count, (uint64_t)block_count * 512 / (1024 * 1024));
        }
    }

    // Configure and start USB MSC
    msc.vendorID("ESP32");
    msc.productID("USB_MSC");
    msc.productRevision("1.0");
    msc.onStartStop(onStartStop);
    msc.onRead(onRead);
    msc.onWrite(onWrite);
    msc.mediaPresent(true);
    msc.begin(SD.numSectors(), 512);
    USB.begin();

    if (DEBUG_MODE) Serial.println("USB MSC started — SD card accessible from PC");

    // Create camera task (pinned to core 0)
    BaseType_t ret1 = xTaskCreatePinnedToCore(
        camera_task,
        "camera_task",
        8192,   // stack size
        NULL,   // params
        1,      // priority
        NULL,   // handle
        0       // core 0
    );
    if (ret1 != pdPASS) {
        Serial.println("FATAL: failed to create camera_task");
    }

    // Create audio task (pinned to core 1)
    BaseType_t ret2 = xTaskCreatePinnedToCore(
        audio_task,
        "audio_task",
        16384,  // stack size (larger — lots of local buffers)
        NULL,
        1,
        NULL,
        1       // core 1
    );
    if (ret2 != pdPASS) {
        Serial.println("FATAL: failed to create audio_task");
    }

    if (DEBUG_MODE) {
        Serial.println("Both tasks created. System running.");
        Serial.printf("  Photo interval: %d s\n", PHOTO_INTERVAL);
        Serial.printf("  Audio duration: %d s @ %d Hz\n", AUDIO_DURATION, SAMPLE_RATE);
    }
}

// ================================================================
// loop() — idle
// ================================================================
void loop()
{
    delay(1000);
}
