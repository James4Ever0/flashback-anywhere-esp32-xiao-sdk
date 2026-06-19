#include "esp_camera.h"
#include "FS.h"
#include "SD.h"
#include "SPI.h"

#define CAMERA_MODEL_XIAO_ESP32S3 

// file source: https://github.com/limengdu/SeeedStudio-XIAO-ESP32S3-Sense-camera/tree/main/take_photos
#include "camera_pins.h"


// issue: your image index is not monotonic, since it is kept in memory.
// you do not know the system time. better store some flag in the file system? like last synced time or something.
unsigned long lastCaptureTime = 0; 
int imageCount = 1;                
bool camera_sign = false;        
bool sd_sign = false;             

// bool debug_sign = false;
bool debug_sign = true;
bool startup_grace_period = 100000;

void photo_save(const char * fileName) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Failed to get camera frame buffer");
    return;
  }
  writeFile(SD, fileName, fb->buf, fb->len);
  
  esp_camera_fb_return(fb);

  Serial.println("Photo saved to file");
}

void writeFile(fs::FS &fs, const char * path, uint8_t * data, size_t len){
    Serial.printf("Writing file: %s\r\n", path);

    File file = fs.open(path, FILE_WRITE);
    if (!file) {
        Serial.println("Failed to open file for writing");
        return;
    }
    if (file.write(data, len) == len) {
        Serial.println("File written");
    } else {
        Serial.println("Write failed");
    }
    file.close();
}

void setup() {
  Serial.begin(115200);
  while (!Serial);

  if (debug_sign){
    Serial.println("Entering debug mode.");
  } else {
    Serial.println("Production mode, will delay for 10 seconds before startup.");
    delay(startup_grace_period);
  }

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

  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    if (debug_sign == false){
      return;
    }
  } else {
    camera_sign = true;
  }


  if (!SD.begin(21)) {
    Serial.println("Card Mount Failed");
    if (debug_sign == false){
      return;
    }
  }
  
  uint8_t cardType = SD.cardType();
  
  if (cardType == CARD_NONE) {
    Serial.println("No SD card attached");
    if (debug_sign == false){
      return;
    }
  } else {
    Serial.print("SD Card Type: ");
    if (cardType == CARD_MMC) {
      Serial.println("MMC");
    } else if (cardType == CARD_SD) {
      Serial.println("SDSC");
    } else if (cardType == CARD_SDHC) {
      Serial.println("SDHC");
    } else {
      Serial.println("UNKNOWN");
    }

    sd_sign = true; 
  }

  Serial.println("Photos will begin shortly, please be ready.");
}

void loop() {
  unsigned long take_photo_interval = 5000; // 5000 ms = 5 s
  Serial.printf("Take photo interval: %d (unit: ms)\r\n", take_photo_interval);

  if (camera_sign && sd_sign) {
    unsigned long now = millis();
    unsigned long elapsed_time = now - lastCaptureTime;

    Serial.printf("Elapsed time: %d\r\n", elapsed_time);
  
    if (elapsed_time >= take_photo_interval) {
      char filename[32];
      sprintf(filename, "/image%d.jpg", imageCount);

      imageCount++;
      lastCaptureTime = now;

      photo_save(filename);
      Serial.printf("Saved picture: %s\r\n", filename);
          
    } 
  } else {
    if (camera_sign == false){
      Serial.println("Camera not ready.");
    }

    if (sd_sign == false){
      Serial.println("SD not ready.");
    }
    
  }

  Serial.println("Entering deep sleep for 10 seconds...");

  // very fucking hard to debug with deep sleep. let us just use normal sleep.
  // add failsafe, if sd is missing (detect in beginning or in every loop?), then just abort or use normal sleep in loop.
  if (debug_sign){
    Serial.println("Using fake deep sleep in debug mode.");
    delay(10000);
  } else {
    esp_sleep_enable_timer_wakeup(10000000);  // 10000000 us = 10 s
    esp_deep_sleep_start(); 
  }


}