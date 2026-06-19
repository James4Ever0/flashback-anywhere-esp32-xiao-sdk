#include "USB.h"
#include "USBMSC.h"
#include "FS.h"
#include "SD.h"
#include "SPI.h"

// Pin definitions for the XIAO ESP32-S3 Sense
#define SD_CS_PIN 21

// -----------------------------------------------------------------------
// LEVER 1: SPI clock speed (default is 4 MHz, we use 16 MHz)
// SD spec max for SPI mode is 25 MHz. Start at 16 MHz for a good balance.
// If unstable, drop to 8 MHz. If rock solid, try 20 MHz.
// -----------------------------------------------------------------------
// #define SD_SPI_FREQ 80000000
#define SD_SPI_FREQ 16000000

// -----------------------------------------------------------------------
// LEVER 2: Multi-block transfers (BIGGEST gain)
//
// The Arduino SD library's readRAW()/writeRAW() only call single-block
// SD commands (CMD17/CMD24), wasting SPI bandwidth on per-sector overhead.
//
// The underlying FatFs driver supports multi-block CMD18/CMD25 via
// ff_sd_read/ff_sd_write (sd_diskio.cpp), but the Arduino wrapper always
// passes count=1.
//
// We bypass this by calling ff_disk_read/ff_disk_write from libfatfs.a
// directly with the full sector count. For a 16 KB transfer this replaces
// 32 separate SPI transactions with 1.
//
// These are the actual symbols exported by libfatfs.a (the standard
// disk_read/disk_write names are macros that map to these).
// -----------------------------------------------------------------------

// FatFs return codes
enum {
  DISK_OK = 0,
  DISK_ERROR,
  DISK_WRPRT,
  DISK_NOTRDY,
  DISK_PARERR
};

// Forward-declare the FatFs multi-block I/O functions.
// These are the actual symbols in libfatfs.a (disk_read/disk_write are
// macros defined in ffconf.h that map to these ff_-prefixed names).
// We use the underlying names directly to avoid include-path issues.
extern "C" {
  int ff_disk_read(uint8_t pdrv, uint8_t* buff, uint32_t sector, unsigned int count);
  int ff_disk_write(uint8_t pdrv, const uint8_t* buff, uint32_t sector, unsigned int count);
}

// The first SD card always gets physical drive 0
#define SD_PDRV 0

// Create an instance of the USB Mass Storage Class driver
USBMSC msc;

// Sector buffer for partial-sector read/write operations
static uint8_t sector_buf[512];

// These callback functions handle the low-level read/write commands from the PC
static int32_t onWrite(uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize) {
  uint32_t sector = lba + offset / 512;
  uint32_t sector_off = offset % 512;
  uint32_t remaining = bufsize;
  uint8_t* src = (uint8_t*)buffer;

  while (remaining > 0) {
    if (sector_off == 0 && remaining >= 512) {
      // Count how many consecutive full sectors we can write in one multi-block call
      uint32_t n_sectors = remaining / 512;

      // Limit to a reasonable chunk to avoid starving the USB task
      if (n_sectors > 64) n_sectors = 64;

      if (ff_disk_write(SD_PDRV, src, sector, n_sectors) != DISK_OK) return -1;
      src += n_sectors * 512;
      remaining -= n_sectors * 512;
      sector += n_sectors;
    } else {
      // Partial sector: read-modify-write
      uint32_t chunk = 512 - sector_off;
      if (chunk > remaining) chunk = remaining;
      if (!SD.readRAW(sector_buf, sector)) return -1;
      memcpy(sector_buf + sector_off, src, chunk);
      if (!SD.writeRAW(sector_buf, sector)) return -1;
      src += chunk;
      remaining -= chunk;
      sector++;
      sector_off = 0;
    }
  }
  return bufsize;
}

static int32_t onRead(uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize) {
  uint32_t sector = lba + offset / 512;
  uint32_t sector_off = offset % 512;
  uint32_t remaining = bufsize;
  uint8_t* dst = (uint8_t*)buffer;

  while (remaining > 0) {
    if (sector_off == 0 && remaining >= 512) {
      // Count how many consecutive full sectors we can read in one multi-block call
      uint32_t n_sectors = remaining / 512;

      // Limit to a reasonable chunk to avoid starving the USB task
      if (n_sectors > 64) n_sectors = 64;

      if (ff_disk_read(SD_PDRV, dst, sector, n_sectors) != DISK_OK) return -1;
      dst += n_sectors * 512;
      remaining -= n_sectors * 512;
      sector += n_sectors;
    } else {
      // Partial sector: read full sector, copy requested portion
      uint32_t chunk = 512 - sector_off;
      if (chunk > remaining) chunk = remaining;
      if (!SD.readRAW(sector_buf, sector)) return -1;
      memcpy(dst, sector_buf + sector_off, chunk);
      dst += chunk;
      remaining -= chunk;
      sector++;
      sector_off = 0;
    }
  }
  return bufsize;
}

static bool onStartStop(uint8_t power_condition, bool start, bool load_eject) {
  return true;
}

void setup() {
  Serial.begin(115200);

  // Initialize the SD card using SPI at the higher clock speed
  if (!SD.begin(SD_CS_PIN, SPI, SD_SPI_FREQ)) {
    Serial.println("SD Card Mount Failed");
    return;
  }

  // Get SD card information to report to the PC
  uint32_t block_size = 512;
  uint32_t block_count = SD.numSectors();

  Serial.printf("SD card mounted: %u sectors (%llu MB)\n",
    block_count, (uint64_t)block_count * 512 / (1024 * 1024));

  // Configure and attach the MSC callbacks
  msc.vendorID("ESP32");
  msc.productID("USB_MSC");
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
}
