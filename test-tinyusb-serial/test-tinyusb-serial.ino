/*
 * Minimal TinyUSB Serial Test for XIAO ESP32S3 Sense
 *
 * This sketch tests ONLY USB CDC serial output — no SD card, no MSC.
 * If this works, the USB stack + serial config is correct.
 *
 * LED (GPIO 2) blinks to confirm the board is running even if serial is not visible.
 * If you see the LED blinking but no serial output, the USB mode config is wrong.
 */

#include <Arduino.h>
#include "USB.h"

// XIAO ESP32S3 Sense built-in LED
#define LED_PIN 21

// Button pin (Boot button = GPIO 0, active LOW)
#define BOOT_PIN -1

uint32_t counter = 0;

void setup()
{
  pinMode(LED_PIN, OUTPUT);
  pinMode(BOOT_PIN, INPUT_PULLUP);

  // Blink rapidly at start so we know the board is alive
  for (int i = 0; i < 5; i++)
  {
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
  }

  // Initialize USB stack (REQUIRED for TinyUSB mode on ESP32-S3)
  USB.begin();

  // Initialize USB CDC serial
  Serial.begin(115200);

  // Give USB host time to enumerate
  delay(2000);

  Serial.println("");
  Serial.println("========================================");
  Serial.println("Hello World! from test-tinyusb-serial");
  Serial.println("========================================");
  Serial.printf("Chip Model: %s\n", ESP.getChipModel());
  Serial.printf("Chip Cores: %d\n", ESP.getChipCores());
  Serial.printf("Chip Freq: %d MHz\n", ESP.getCpuFreqMHz());
  Serial.printf("Flash Size: %d MB\n", ESP.getFlashChipSize() / (1024 * 1024));
  Serial.printf("PSRAM Size: %d MB\n", ESP.getPsramSize() / (1024 * 1024));
  Serial.printf("Firmware Size: %d KB\n", ESP.getSketchSize() / 1024);
  Serial.println("");
  Serial.println("Serial is working! Press the BOOT button to toggle LED.");
  Serial.println("----------------------------------------");
}

void loop()
{
  // Blink LED slowly to show the board is running
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));

  // Print a heartbeat every 2 seconds
  Serial.printf("[%lu] Heartbeat - LED is %s\n", counter,
                digitalRead(LED_PIN) ? "ON" : "OFF");
  counter++;

  // Check boot button
  if (digitalRead(BOOT_PIN) == LOW)
  {
    Serial.println("BOOT button pressed!");
    delay(200); // debounce
  }

  delay(2000);
}
