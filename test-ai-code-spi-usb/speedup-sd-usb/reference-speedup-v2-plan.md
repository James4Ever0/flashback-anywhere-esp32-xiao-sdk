REFERENCE CODE ANALYSIS & SPEEDUP V2 PLAN
===========================================
Reference: esp32-sdcard-msc-main (PlatformIO, YouTube companion project)

----------------------------------------------------------------------
1. REFERENCE ARCHITECTURE OVERVIEW
----------------------------------------------------------------------

The reference project uses an abstract SDCard interface with 3 implementations:

  SDCard (abstract base)
    ├── SDCardArduino   — Arduino SD.readRAW/writeRAW loop (slow, single-sector)
    ├── SDCardIdf       — ESP-IDF esp_vfs_fat_sdspi_mount + sdmmc_card_t
    │   ├── SDCardMultiSector  — sdmmc_read_sectors/write_sectors (fast, multi-sector)
    │   └── SDCardLazyWrite    — writes via FreeRTOS queue to background task (async)
    └── (SDMMC variants use SDMMC_HOST_DEFAULT for 4-bit SDIO mode)

Key difference from our approach:
  - We use Arduino SD.begin() + SD.readRAW/writeRAW  (or ff_disk_read/write)
  - They use esp_vfs_fat_sdspi_mount() + sdmmc_read_sectors/write_sectors

----------------------------------------------------------------------
2. PERFORMANCE DATA (from their README, 20MHz SPI)
----------------------------------------------------------------------

  Implementation          Write MB/s    Read MB/s    Notes
  ──────────────────────  ──────────    ─────────    ─────────────────────
  Direct to PC reader     26.03         90.02        SD card native speed
  SDCardArduino (single)   0.278         0.507       Our CURRENT approach
  SDCardMultiSector        0.481         0.671       ≈1.7x write, 1.3x read
  SDCardLazyWrite          0.915         0.672       Async write = big gain
  4-bit SDIO 40MHz         0.92          1.00        HW-dependent

  Key insight: LazyWrite nearly doubles write speed by decoupling USB from
  SD card. USB1.1 FS limit (12Mbps ≈ 1MB/s) is the ultimate ceiling.

----------------------------------------------------------------------
3. WHAT OUR CURRENT SPEEDUP CODE DOES
----------------------------------------------------------------------

  In speedup-sd-usb.ino we:
  - Bump SPI clock to 16 MHz
  - Call ff_disk_read/ff_disk_write (from libfatfs.a) for multi-block transfers
  - Keep Arduino SD.begin() for initialization and partial-sector RMW

  Problem: ff_disk_read/ff_disk_write is the FatFs generic dispatch layer.
  It works, but it goes through: caller → FatFs disk_read → registered
  impl → ff_sd_read → AcquireSPI → sdReadSectors → SPI transactions.
  This is 2 extra function call layers vs the IDF direct path.

  Also: FatFs uses its own mutex/locking which may conflict with the
  Arduino SD library's SPI bus locking.

----------------------------------------------------------------------
4. SPEEDUP V2 — RECOMMENDED APPROACHES
----------------------------------------------------------------------

  ┌──────────────────────────────────────────────────────────────────┐
  │ OPTION A: "Minimal change" — Keep Arduino SD.begin()            │
  │         Replace readRAW/writeRAW loop with ff_disk_read/write   │
  │         using bulk sector count. (ALREADY IMPLEMENTED)          │
  │                                                                  │
  │  Pros: Works with existing Arduino SD.begin() code              │
  │  Cons: Still goes through FatFs dispatch layer, no DMA config   │
  │  Expected: ~0.5 MB/s read, ~0.4 MB/s write                      │
  └──────────────────────────────────────────────────────────────────┘

  ┌──────────────────────────────────────────────────────────────────┐
  │ OPTION B: "Full IDF path" — Use esp_vfs_fat_sdspi_mount        │
  │         directly, bypass Arduino SD entirely.                   │
  │         Call sdmmc_read_sectors/write_sectors directly.         │
  │                                                                  │
  │  Changes needed:                                                 │
  │   1. Include IDF headers instead of SD.h                         │
  │   2. sdspi_device_config_t + spi_bus_config_t setup              │
  │   3. esp_vfs_fat_sdspi_mount() instead of SD.begin()             │
  │   4. sdmmc_read_sectors/write_sectors in callbacks               │
  │   5. Mutex for thread safety                                     │
  │                                                                  │
  │  Pros: Direct path, no FatFs overhead, DMA enabled              │
  │  Cons: More code, replaces SD.begin() usage                     │
  │  Expected: ~0.67 MB/s read, ~0.48 MB/s write (per ref data)     │
  └──────────────────────────────────────────────────────────────────┘

  ┌──────────────────────────────────────────────────────────────────┐
  │ OPTION C: "Lazy Write" — Same as B but writes go through        │
  │         a FreeRTOS queue to a background task.                  │
  │         onWrite() enqueues data and returns immediately.        │
  │         Background task drains queue and writes to SD card.     │
  │                                                                  │
  │  Pros: Hides SD card write latency from USB host                │
  │  Cons: No error reporting on writes (always returns success)    │
  │        Risk of data loss on power failure                       │
  │        More complex, needs queue + task management              │
  │  Expected: ~0.92 MB/s write, ~0.67 MB/s read                    │
  └──────────────────────────────────────────────────────────────────┘

----------------------------------------------------------------------
5. KEY IMPLEMENTATION DETAILS FROM REFERENCE CODE
----------------------------------------------------------------------

  5a. SPI Bus Configuration (SDCardIdf.cpp line 86-95):

      spi_bus_config_t bus_cfg = {
        .mosi_io_num = mosi,
        .miso_io_num = miso,
        .sclk_io_num = clk,
        .max_transfer_sz = 16384,     // ← IMPORTANT: 16KB max SPI transfer
        .flags = 0,
        .intr_flags = 0
      };
      ret = spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
      //                                              ^^^^^^^^^^^^^^^^
      // DMA is critical for non-blocking SPI data movement

  5b. SDSPI Mount (SDCardIdf.cpp line 105-109):

      sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
      slot_config.gpio_cs = cs;
      slot_config.host_id = SPI2_HOST;    // HSPI on ESP32-S3

      ret = esp_vfs_fat_sdspi_mount("/sd", &m_host, &slot_config,
                                     &mount_config, &m_card);

  5c. Mount config — allocation_unit_size (SDCardIdf.cpp line 79-82):

      esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024   // ← 16KB cluster for FatFs
      };

      Note: allocation_unit_size = 16KB means FatFs reads/writes in 16KB
      chunks, matching the SPI max_transfer_sz. No wasted alignment.

  5d. Mutex for thread safety (SDCardMultiSector.cpp):

      xSemaphoreTake(m_mutex, portMAX_DELAY);
      esp_err_t res = sdmmc_write_sectors(m_card, src, start_sector, sector_count);
      xSemaphoreGive(m_mutex);

      Required because USB MSC callbacks run in USB service task context,
      and SD card operations are not inherently thread-safe.

  5e. Host configuration (SDCardIdf.h line 16-17):

      sdmmc_host_t m_host = SDSPI_HOST_DEFAULT();
      // SDSPI_HOST_DEFAULT sets: slot=SPI2_HOST, max_freq_khz=20000 (20MHz)
      // To change speed: m_host.max_freq_khz = 16000;  // 16 MHz
      //
      // For SDIO: sdmmc_host_t m_host = SDMMC_HOST_DEFAULT();
      // Which uses 4-bit SDMMC at up to 40-52 MHz.

  5f. Sector count from csd (SDCardIdf.cpp line 62):

      m_sector_count = m_card->csd.capacity;
      m_sector_size = m_card->csd.sector_size;

      NOT from SD.numSectors() or other FatFs wrappers.

  5g. Lazy Write queue (SDCardLazyWrite.cpp):

      // Request queue (hold writes and reads)
      m_request_queue = xQueueCreate(10, sizeof(Request*));
      // Read results queue
      m_read_queue = xQueueCreate(10, sizeof(Request*));
      // Background task
      xTaskCreate(drainQueue_task, "SDCardWriter", 4096, this, 1, NULL);

      Writes copy data into heap, push to queue, return true immediately.
      Background task pops from queue, calls sdmmc_write_sectors, frees buffer.
      Reads: if queue is empty, read directly; if queue has pending writes,
      push read request to queue and wait on read_queue for completion.

----------------------------------------------------------------------
6. MIGRATION PATH: CURRENT → OPTION B (RECOMMENDED)
----------------------------------------------------------------------

  Step 1: Replace the includes:
    Remove: #include "FS.h", #include "SD.h", #include "SPI.h"
    Add:    #include "esp_vfs_fat.h"
            #include "driver/sdspi_host.h"
            #include "sdmmc_cmd.h"

  Step 2: Add globals:
    sdmmc_card_t *m_card = NULL;
    SemaphoreHandle_t m_mutex = NULL;

  Step 3: In setup(), replace SD.begin() with:
    spi_bus_config_t bus_cfg = {
      .mosi_io_num = GPIO_NUM_11,    // XIAO pin mappings
      .miso_io_num = GPIO_NUM_9,     // need to verify against XIAO
      .sclk_io_num = GPIO_NUM_10,    // expansion board pins
      .max_transfer_sz = 16384,
    };
    spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO);

    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = GPIO_NUM_21;
    slot.host_id = SPI2_HOST;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
      .format_if_mount_failed = false,
      .max_files = 5,
      .allocation_unit_size = 16 * 1024,
    };

    esp_vfs_fat_sdspi_mount("/sd", &SDSPI_HOST_DEFAULT(),
                            &slot, &mount_config, &m_card);

  Step 4: In callbacks:
    m_sector_count = m_card->csd.capacity;
    m_sector_size = m_card->csd.sector_size;

    onRead: sdmmc_read_sectors(m_card, buffer, lba, bufsize/512)
    onWrite: sdmmc_write_sectors(m_card, buffer, lba, bufsize/512)

  Step 5: Add mutex protection around SD card calls.

  IMPORTANT: The XIAO ESP32-S3 Sense expansion board uses specific pins
  for the built-in microSD slot. These MUST be verified against the
  hardware schematic before using esp_vfs_fat_sdspi_mount().

----------------------------------------------------------------------
7. XIAO ESP32-S3 PIN VERIFICATION NEEDED
----------------------------------------------------------------------

  Current (SD.begin): GPIO 21 = CS, SPI uses default MOSI/MISO/SCK pins
    - Default ESP32-S3 SPI2 pins: MOSI=11, MISO=9, SCK=10, CS=21
    - These are the XIAO expansion board SD slot pins

  Verify with: `ls /dev/ttyACM*` and test blink sketch first.
  If the expansion board uses different pins for the SD slot, you'll
  need to specify them in the spi_bus_config_t.

----------------------------------------------------------------------
8. RECOMMENDATION
----------------------------------------------------------------------

  START WITH OPTION A (already partially done in speedup-sd-usb.ino):
  - Fix the ff_disk_read/ff_disk_write calls → compile and test
  - Measure speed with the corrupted listing test
  - If ~0.5 MB/s is acceptable for your use case, stop here

  UPGRADE TO OPTION B if more speed needed:
  - Full IDF path for direct sdmmc_read_sectors/write_sectors
  - Enables DMA and larger transfer sizes
  - Gives ~0.67 MB/s read

  ADD LAZY WRITE (OPTION C) for last-mile write speed:
  - Nearly doubles write speed (~0.92 MB/s)
  - But: no error feedback on writes, risk of data loss on power fail
