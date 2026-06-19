#!/usr/bin/env python3
"""
Decode raw IMA ADPCM (.ima) file to PCM WAV.

Usage:
  python3 decode_ima_adpcm.py record_ima.ima output.wav --rate 16000

If --rate is omitted, defaults to 16000. Adjust to match your SAMPLE_RATE define.
"""

import struct
import sys
import argparse

# Standard IMA ADPCM tables
STEP_TABLE = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31,
    34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130,
    143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449,
    494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411,
    1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026,
    4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442,
    11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623,
    27086, 29794, 32767
]

INDEX_ADJUST = [-1, -1, -1, -1, 2, 4, 6, 8]


def decode_ima_adpcm(data: bytes, num_samples: int):
    """Decode raw IMA ADPCM nibble-packed bytes to 16-bit PCM samples."""
    samples = []
    prev = 0
    index = 0
    for byte in data:
        # Low nibble first, then high nibble
        for nibble in [byte & 0x0f, (byte >> 4) & 0x0f]:
            if len(samples) >= num_samples:
                break
            step = STEP_TABLE[index]
            # Decode the nibble back to a diff
            diff = step >> 3
            if nibble & 1:
                diff += step >> 2
            if nibble & 2:
                diff += step >> 1
            if nibble & 4:
                diff += step
            if nibble & 8:
                diff = -diff
            prev += diff
            # Clamp
            if prev > 32767:
                prev = 32767
            if prev < -32768:
                prev = -32768
            samples.append(prev)
            # Adapt index
            index += INDEX_ADJUST[nibble & 7]
            if index < 0:
                index = 0
            if index > 88:
                index = 88
    return samples


def write_wav(samples, sample_rate, out_path):
    """Write 16-bit mono PCM WAV from sample list."""
    num_channels = 1
    bits_per_sample = 16
    byte_rate = sample_rate * num_channels * bits_per_sample // 8
    block_align = num_channels * bits_per_sample // 8
    data_size = len(samples) * block_align
    file_size = 36 + data_size

    with open(out_path, 'wb') as f:
        # RIFF header
        f.write(b'RIFF')
        f.write(struct.pack('<I', file_size))
        f.write(b'WAVE')
        # fmt chunk
        f.write(b'fmt ')
        f.write(struct.pack('<I', 16))                # chunk size
        f.write(struct.pack('<H', 1))                 # PCM format
        f.write(struct.pack('<H', num_channels))
        f.write(struct.pack('<I', sample_rate))
        f.write(struct.pack('<I', byte_rate))
        f.write(struct.pack('<H', block_align))
        f.write(struct.pack('<H', bits_per_sample))
        # data chunk
        f.write(b'data')
        f.write(struct.pack('<I', data_size))
        for s in samples:
            f.write(struct.pack('<h', s))

    print(f"Wrote {len(samples)} samples -> {out_path}")
    print(f"Duration: {len(samples) / sample_rate:.1f} seconds")


def main():
    parser = argparse.ArgumentParser(description='Decode raw IMA ADPCM to WAV')
    parser.add_argument('input', help='Input .ima file')
    parser.add_argument('output', help='Output .wav file')
    parser.add_argument('--rate', '-r', type=int, default=16000,
                        help='Sample rate in Hz (default: 16000)')
    args = parser.parse_args()

    with open(args.input, 'rb') as f:
        data = f.read()

    # Each byte = 2 nibbles = 2 samples
    num_samples = len(data) * 2
    print(f"Read {len(data)} bytes -> {num_samples} encoded samples")

    samples = decode_ima_adpcm(data, num_samples)
    write_wav(samples, args.rate, args.output)


if __name__ == '__main__':
    main()
