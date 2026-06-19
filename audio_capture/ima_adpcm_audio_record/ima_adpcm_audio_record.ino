// ================================================================
// IMA ADPCM Audio Recorder for ESP32-S3 XIAO
//
// Records audio from a PDM mic and compresses it in real time
// using IMA ADPCM (4-bit per sample, 4:1 compression ratio).
//
// Output: WAV file with IMA ADPCM format code 0x11.
//         Decode on PC:  ffmpeg -i record_ima.wav output.wav
//         or:            ffmpeg -i record_ima.wav output.mp3
//
// ================================================================
// >>> USER-SETTABLE QUALITY PARAMETERS <<<
// ================================================================
// IMA ADPCM has NO built-in quality slider — the codec always
// produces 4 bits per sample (fixed 4:1 ratio). The only way to
// trade quality for file size is to change the INPUT SAMPLE RATE:
//
// SAMPLE_RATE : 16000 = good voice quality,  ~160 KB for 20 s
//               8000  = telephone quality,   ~80 KB for 20 s
//               11025 = halfway,             ~110 KB for 20 s
//
// RECORD_SECONDS : recording duration in seconds
// ================================================================
#define SAMPLE_RATE     16000
#define RECORD_SECONDS  20
// ================================================================
// I2S always reads 16-bit samples (the IMA ADPCM encoder expects
// 16-bit input). Do not change I2S_BIT_WIDTH.
#define I2S_BIT_WIDTH   I2S_DATA_BIT_WIDTH_16BIT

#include "ESP_I2S.h"
#include "FS.h"
#include "SD.h"

I2SClass i2s;

// IMA ADPCM block size — each block is independently decodable.
// 256 samples per block is a standard choice.
#define SAMPLES_PER_BLOCK  256
// Block header: predictor(int16) + index(uint8) + pad(uint8) = 4 bytes
// Nibbles for (SAMPLES_PER_BLOCK - 1) samples packed into bytes
#define NIBBLE_BYTES       ((SAMPLES_PER_BLOCK - 1 + 1) / 2)  // 128
#define BLOCK_BYTES        (4 + NIBBLE_BYTES)                 // 132

// ================================================================
// IMA ADPCM tables (from the IMA specification)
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
// Encode a single 16-bit PCM sample to a 4-bit IMA ADPCM nibble.
//
// Parameters:
//   sample  — signed 16-bit PCM input
//   *prev   — previous reconstructed sample (state, read/write)
//   *idx    — step table index 0..88  (state, read/write)
//
// Returns:  4-bit code in the range 0..15
// ================================================================
static uint8_t ima_adpcm_encode(int16_t sample,
                                int16_t *prev,
                                int16_t *idx)
{
    int16_t diff = sample - *prev;
    uint8_t code = (diff < 0) ? 8 : 0;
    int16_t abs_diff = (diff < 0) ? -diff : diff;
    uint16_t step = step_table[*idx];
    int16_t quant = step >> 3;  // always added

    // Quantize — compare remaining diff against step, step/2, step/4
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

    // Reconstruct predicted sample (encoder feedback)
    if (code & 8)
        *prev -= quant;
    else
        *prev += quant;

    // Clamp to 16-bit signed range
    if (*prev > 32767)  *prev = 32767;
    if (*prev < -32768) *prev = -32768;

    // Adapt step index
    *idx += index_adjust[code & 7];
    if (*idx < 0)  *idx = 0;
    if (*idx > 88) *idx = 88;

    return code & 0x0f;
}

// ================================================================
// WAV header with IMA ADPCM format code 0x11
// Total header size: 48 bytes (standard 44 + 2 extra format bytes
// for samples_per_block, + 2 for extra format size field itself)
// ================================================================
static void write_wav_header_ima(File &f, uint32_t sr, uint32_t data_bytes)
{
    uint16_t block_align = BLOCK_BYTES;
    uint32_t byte_rate = (sr * block_align) / SAMPLES_PER_BLOCK;

    // RIFF/WAV header for IMA ADPCM (format 0x11)
    uint8_t h[48] = {
        'R','I','F','F',
        0,0,0,0,                       // RIFF size (patched below)
        'W','A','V','E',
        'f','m','t',' ',
        20,0,0,0,                      // fmt chunk size (16+2 extra)
        0x11,0,                        // audio format = IMA ADPCM
        1,0,                           // channels = mono
        (uint8_t)(sr),(uint8_t)(sr>>8),
        (uint8_t)(sr>>16),(uint8_t)(sr>>24),
        (uint8_t)(byte_rate),(uint8_t)(byte_rate>>8),
        (uint8_t)(byte_rate>>16),(uint8_t)(byte_rate>>24),
        (uint8_t)(block_align),(uint8_t)(block_align>>8),
        4,0,                           // bits per sample = 4
        2,0,                           // extra format size
        (uint8_t)(SAMPLES_PER_BLOCK & 0xff),
        (uint8_t)((SAMPLES_PER_BLOCK >> 8) & 0xff),  // samples per block
        'd','a','t','a',
        0,0,0,0                        // data size (patched below)
    };

    // Patch RIFF size = 36 + data_bytes
    uint32_t riff_size = 36 + data_bytes;
    h[4]  = riff_size & 0xff;
    h[5]  = (riff_size >> 8) & 0xff;
    h[6]  = (riff_size >> 16) & 0xff;
    h[7]  = (riff_size >> 24) & 0xff;
    // Patch data chunk size at offset 44
    h[44] = data_bytes & 0xff;
    h[45] = (data_bytes >> 8) & 0xff;
    h[46] = (data_bytes >> 16) & 0xff;
    h[47] = (data_bytes >> 24) & 0xff;

    f.write(h, 48);
}

void setup()
{
    Serial.begin(115200);
    while (!Serial) delay(10);

    // --- I2S ---
    Serial.println("I2S init...");
    i2s.setPinsPdmRx(42, 41);
    if (!i2s.begin(I2S_MODE_PDM_RX, SAMPLE_RATE,
                    I2S_BIT_WIDTH, I2S_SLOT_MODE_MONO)) {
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
    File f = SD.open("/record_ima.wav", FILE_WRITE);
    if (!f) {
        Serial.println("file open failed");
        return;
    }

    // Estimate final data size (may be slightly less if recording stops early)
    uint32_t total_samples = (uint32_t)SAMPLE_RATE * RECORD_SECONDS;
    uint32_t num_blocks    = (total_samples + SAMPLES_PER_BLOCK - 1) / SAMPLES_PER_BLOCK;
    uint32_t data_bytes    = num_blocks * BLOCK_BYTES;

    // Write placeholder WAV header (patched at the end with real data_bytes)
    write_wav_header_ima(f, SAMPLE_RATE, data_bytes);

    // ============================================================
    // Recording + encoding loop (block-oriented)
    // ============================================================
    uint32_t samples_processed = 0;
    const size_t CHUNK_SAMPLES = 512;

    int16_t  buf[CHUNK_SAMPLES];   // raw 16-bit from I2S
    int16_t  predictor = 0;         // encoder state: previous reconstructed sample
    int16_t  index     = 0;         // encoder state: step table index
    uint8_t  nibble_buf[NIBBLE_BYTES];  // packed nibbles for current block

    Serial.printf("Recording %d s @ %d Hz, IMA ADPCM -> record_ima.wav\n",
                  RECORD_SECONDS, SAMPLE_RATE);

    while (samples_processed < total_samples) {
        size_t want = CHUNK_SAMPLES;
        if (samples_processed + want > total_samples)
            want = total_samples - samples_processed;

        size_t got = i2s.readBytes((char *)buf, want * sizeof(int16_t)) / sizeof(int16_t);
        if (got == 0) continue;

        // Process incoming samples one block at a time
        size_t i = 0;
        while (i < got) {
            // --- Block header ---
            // First sample of the block is written directly as the predictor.
            // The index at this point is saved so the decoder can start here.
            int16_t block_predictor = buf[i];
            int16_t block_index     = index;
            i++;
            samples_processed++;

            // Write block header (predictor + index + padding)
            uint8_t header[4];
            header[0] = (uint8_t)(block_predictor & 0xff);
            header[1] = (uint8_t)((block_predictor >> 8) & 0xff);
            header[2] = (uint8_t)block_index;
            header[3] = 0;
            f.write(header, 4);

            // Reset predictor to actual first sample value
            predictor = block_predictor;

            // Zero the nibble buffer (last block may be incomplete)
            memset(nibble_buf, 0, NIBBLE_BYTES);

            // --- Encode remaining samples in this block ---
            int nibble_count = 0;
            uint8_t current_byte = 0;
            bool low_nibble_done = false;  // false = waiting for low nibble

            int samples_in_block = 1;
            while (samples_in_block < SAMPLES_PER_BLOCK && i < got) {
                uint8_t nibble = ima_adpcm_encode(buf[i], &predictor, &index);
                i++;
                samples_processed++;
                samples_in_block++;

                if (!low_nibble_done) {
                    current_byte = nibble;          // low nibble
                    low_nibble_done = true;
                } else {
                    nibble_buf[nibble_count] = current_byte | (nibble << 4);  // high nibble
                    nibble_count++;
                    low_nibble_done = false;
                }
            }

            // Flush any leftover nibble
            if (low_nibble_done) {
                nibble_buf[nibble_count] = current_byte;
                nibble_count++;
            }

            // Write packed nibbles (pad with zeros if incomplete)
            f.write(nibble_buf, NIBBLE_BYTES);
        }
    }

    // --- Patch WAV header with actual data size ---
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

    f.seek(44);  // data chunk size offset (48-byte header)
    patch[0] = actual_data & 0xff;
    patch[1] = (actual_data >> 8) & 0xff;
    patch[2] = (actual_data >> 16) & 0xff;
    patch[3] = (actual_data >> 24) & 0xff;
    f.write(patch, 4);

    f.close();

    // --- Summary ---
    uint32_t pcm_bytes = actual_samples * sizeof(int16_t);
    Serial.printf("Done — %lu PCM samples -> %lu bytes ADPCM (%.1f:1)\n",
                  actual_samples, actual_data,
                  (float)pcm_bytes / (float)actual_data);
    Serial.println();
    Serial.println("Decode on PC:");
    Serial.printf("  ffmpeg -i record_ima.wav decoded_pcm.wav\n");
    Serial.printf("  ffmpeg -i record_ima.wav decoded.mp3\n");
    Serial.println();
    Serial.println("Python decoder also available: python3 decode_ima_adpcm.py record_ima.ima out.wav");
}

void loop()
{
    delay(1000);
}
