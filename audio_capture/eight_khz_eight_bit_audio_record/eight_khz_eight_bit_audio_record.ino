// ================================================================
// 8 kHz / 8-bit Audio Recorder for ESP32-S3 XIAO
//
// Records audio from a PDM mic to a WAV file on SD card with
// reduced quality for smaller file sizes.
//
// ================================================================
// >>> USER-SETTABLE QUALITY PARAMETERS <<<
// ================================================================
// SAMPLE_RATE : 8000  = telephone quality,  half the size of 16k
//               16000 = good voice quality  (original default)
// BIT_DEPTH   : 8     = 8-bit output,  ~48 dB SNR,  half the size
//               16    = 16-bit output, ~96 dB SNR (original quality)
// RECORD_SECONDS : recording duration in seconds
// ================================================================
#define SAMPLE_RATE     8000
#define BIT_DEPTH       8
#define RECORD_SECONDS  20
// ================================================================
// I2S reads 16-bit from the PDM mic regardless of BIT_DEPTH.
// When BIT_DEPTH=8, each 16-bit sample is truncated to 8-bit
// in software by dropping the lower 8 bits (+ DC offset conversion).
#define I2S_BIT_WIDTH   I2S_DATA_BIT_WIDTH_16BIT

#include "ESP_I2S.h"
#include "FS.h"
#include "SD.h"

I2SClass i2s;

// ----------------------------------------------------------------
// Write a 44-byte RIFF/WAV header for PCM audio.
// 'data_bytes' may be 0 (placeholder); patch it in later.
// ----------------------------------------------------------------
static void write_wav_header(File &f, uint32_t sr,
                             uint16_t bps, uint32_t data_bytes)
{
  uint16_t bytes_per_samp = bps / 8;
  uint32_t byte_rate = sr * bytes_per_samp;
  uint32_t riff_size = 36 + data_bytes;

  uint8_t h[44] = {
    'R','I','F','F',
    riff_size & 0xff, (riff_size >> 8) & 0xff,
    (riff_size >> 16) & 0xff, (riff_size >> 24) & 0xff,
    'W','A','V','E',
    'f','m','t',' ',
    16,0,0,0,           // subchunk1 size (PCM = 16)
    1,0,                // audio format 1 = PCM
    1,0,                // channels = mono
    sr & 0xff, (sr >> 8) & 0xff,
    (sr >> 16) & 0xff, (sr >> 24) & 0xff,
    byte_rate & 0xff, (byte_rate >> 8) & 0xff,
    (byte_rate >> 16) & 0xff, (byte_rate >> 24) & 0xff,
    bytes_per_samp, 0,  // block align
    bps & 0xff, 0,      // bits per sample
    'd','a','t','a',
    data_bytes & 0xff, (data_bytes >> 8) & 0xff,
    (data_bytes >> 16) & 0xff, (data_bytes >> 24) & 0xff
  };
  f.write(h, 44);
}

// ----------------------------------------------------------------
// Patch the RIFF size and data chunk size at known offsets.
// ----------------------------------------------------------------
static void patch_wav_header(File &f, uint32_t data_bytes)
{
  uint32_t riff_size = 36 + data_bytes;
  uint8_t buf[4];

  // RIFF chunk size at offset 4
  buf[0] = riff_size & 0xff;
  buf[1] = (riff_size >> 8) & 0xff;
  buf[2] = (riff_size >> 16) & 0xff;
  buf[3] = (riff_size >> 24) & 0xff;
  f.seek(4);
  f.write(buf, 4);

  // data subchunk size at offset 40
  buf[0] = data_bytes & 0xff;
  buf[1] = (data_bytes >> 8) & 0xff;
  buf[2] = (data_bytes >> 16) & 0xff;
  buf[3] = (data_bytes >> 24) & 0xff;
  f.seek(40);
  f.write(buf, 4);
}

void setup()
{
  Serial.begin(115200);
  while (!Serial) delay(10);

  // --- I2S ---
  Serial.println("I2S init...");
  i2s.setPinsPdmRx(42, 41);
  if (!i2s.begin(I2S_MODE_PDM_RX, SAMPLE_RATE, I2S_BIT_WIDTH, I2S_SLOT_MODE_MONO)) {
    Serial.println("I2S failed");
    while (1);
  }

  // --- SD card ---
  Serial.println("SD init...");
  if (!SD.begin(21)) {
    Serial.println("SD failed");
    while (1);
  }

  // --- Open output file ---
  File f = SD.open("/record_8khz_8bit.wav", FILE_WRITE);
  if (!f) {
    Serial.println("file open failed");
    return;
  }

  // Write placeholder header (data size = 0, patched after record)
  write_wav_header(f, SAMPLE_RATE, BIT_DEPTH, 0);

  // --- Record ---
  uint32_t total_samples = (uint32_t)SAMPLE_RATE * RECORD_SECONDS;
  uint32_t samples_written = 0;
  const size_t CHUNK_SAMPLES = 512;
  int16_t  in_buf[CHUNK_SAMPLES];
  uint8_t out_buf[CHUNK_SAMPLES];

  Serial.printf("Recording %d s @ %d Hz, %d-bit\n",
                RECORD_SECONDS, SAMPLE_RATE, BIT_DEPTH);

  while (samples_written < total_samples) {
    size_t want = CHUNK_SAMPLES;
    if (samples_written + want > total_samples)
      want = total_samples - samples_written;

    // Read 16-bit samples from I2S
    size_t got = i2s.readBytes((char *)in_buf, want * sizeof(int16_t)) / sizeof(int16_t);
    if (got == 0) continue;

#if BIT_DEPTH == 8
    // Convert signed 16-bit to unsigned 8-bit:
    //   - shift right 8 (lose the LSBs — the noisy part)
    //   - add 128 to shift from signed to unsigned offset
    for (size_t i = 0; i < got; i++)
      out_buf[i] = (in_buf[i] >> 8) + 128;
    f.write(out_buf, got);
#else
    f.write((uint8_t *)in_buf, got * sizeof(int16_t));
#endif

    samples_written += got;
  }

  // --- Patch WAV header with real sizes ---
  uint32_t data_bytes = (BIT_DEPTH == 8)
    ? samples_written
    : samples_written * sizeof(int16_t);
  patch_wav_header(f, data_bytes);
  f.close();

  Serial.printf("Done — %lu bytes audio data written\n", data_bytes);
}

void loop()
{
  delay(1000);
}
