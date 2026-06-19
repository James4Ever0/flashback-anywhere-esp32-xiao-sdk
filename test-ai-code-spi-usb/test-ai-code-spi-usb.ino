#include "USB.h"
#include "USBMSC.h"
#include "FS.h"
#include "SD.h"
#include "SPI.h"

// Pin definitions for the XIAO ESP32-S3 Sense
#define SD_CS_PIN 21

// // XIAO ESP32S3 Sense built-in LED
// #define LED_PIN 21

// Create an instance of the USB Mass Storage Class driver
USBMSC msc;

// Sector buffer for partial-sector read/write operations
static uint8_t sector_buf[512];

// These callback functions handle the low-level read/write commands from the PC
static int32_t onWrite(uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize) {
  // `lba` is the starting logical block address, `offset` is the byte offset
  // within that block, `buffer` holds the data, `bufsize` is the total bytes.
  // The SD library's writeRAW only supports full 512-byte sector writes, so
  // we must loop over each sector and handle partial sectors with read-modify-write.
  uint32_t sector = lba + offset / 512;
  uint32_t sector_off = offset % 512;
  uint32_t remaining = bufsize;
  uint8_t* src = (uint8_t*)buffer;

  while (remaining > 0) {
    if (sector_off == 0 && remaining >= 512) {
      // Full sector write — write directly from the buffer
      if (!SD.writeRAW(src, sector)) return -1;
      src += 512;
      remaining -= 512;
    } else {
      // Partial sector: read-modify-write
      uint32_t chunk = 512 - sector_off;
      if (chunk > remaining) chunk = remaining;
      if (!SD.readRAW(sector_buf, sector)) return -1;
      memcpy(sector_buf + sector_off, src, chunk);
      if (!SD.writeRAW(sector_buf, sector)) return -1;
      src += chunk;
      remaining -= chunk;
    }
    sector++;
    sector_off = 0;
  }
  return bufsize;
}

static int32_t onRead(uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize) {
  // The SD library's readRAW only supports full 512-byte sector reads.
  // Loop over each sector involved and handle partial starts/ends.
  uint32_t sector = lba + offset / 512;
  uint32_t sector_off = offset % 512;
  uint32_t remaining = bufsize;
  uint8_t* dst = (uint8_t*)buffer;

  while (remaining > 0) {
    if (sector_off == 0 && remaining >= 512) {
      // Full sector read — read directly into the destination buffer
      if (!SD.readRAW(dst, sector)) return -1;
      dst += 512;
      remaining -= 512;
    } else {
      // Partial sector: read full sector, copy requested portion
      uint32_t chunk = 512 - sector_off;
      if (chunk > remaining) chunk = remaining;
      if (!SD.readRAW(sector_buf, sector)) return -1;
      memcpy(dst, sector_buf + sector_off, chunk);
      dst += chunk;
      remaining -= chunk;
    }
    sector++;
    sector_off = 0;
  }
  return bufsize;
}

static bool onStartStop(uint8_t power_condition, bool start, bool load_eject) {
  // This function is called when the PC tells the drive to power on/off or load/eject.
  // For most basic implementations, we can simply return true.
  return true;
}

void setup() {
  Serial.begin(115200);
  
  // Initialize the SD card using SPI
  if (!SD.begin(SD_CS_PIN, SPI, 16000000)) { // Speed from https://github.com/atomic14/esp32-sdcard-msc/blob/5e7c5a7e0446e739a72e367dad89bf6d46a78468/src/SDCardArduino.cpp#L12
  // if (!SD.begin(SD_CS_PIN, SPI, 4000000)) { // 4 MHz SPI speed is a good start
    Serial.println("SD Card Mount Failed");
    return;
  }
  
  // Get SD card information to report to the PC
  uint32_t block_size = 512; // Standard SD card block size
  uint32_t block_count = SD.numSectors(); // Total number of 512-byte blocks
  
  // Configure and attach the MSC callbacks
  msc.vendorID("ESP32"); // Max 8 characters
  msc.productID("USB_MSC"); // Max 16 characters
  msc.productRevision("1.0");
  msc.onStartStop(onStartStop);
  msc.onRead(onRead);
  msc.onWrite(onWrite);
  msc.mediaPresent(true);
  msc.begin(block_count, block_size);
  
  // Start the USB stack
  USB.begin();
  
  Serial.println("USB MSC mode started. SD card should appear as a drive on your computer.");
}

void loop() {
  // This loop is empty, as the USB stack runs in the background.
  // You can add other code here if needed.
}