#include <Arduino.h>
#include "I2C_Driver.h"
#include "BMP280_Library.h"

// ---------- Pins ----------
constexpr uint SDA_PIN = 4;
constexpr uint SCL_PIN = 5;
constexpr uint I2C_SPEED = 100000;

// ---------- Objects ----------
I2C_Driver   bus(i2c0, SDA_PIN, SCL_PIN, I2C_SPEED);
BMP280_lib   bmp(0x76);   // use 0x77 if SDO pin is tied high

void setup() {
  Serial.begin(115200);
  delay(8000);
  Serial.println("BMP280 I2C_Driver test start");

  bus.begin();                      // init I2C0 peripheral
  if (!bmp.begin(bus)) {
    Serial.println("BMP280 init failed (check wiring or address)");
    while (1) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(200);
    }
  }

  Serial.println("BMP280 initialized successfully.");

  // --- print configuration debug ---
  uint8_t id=0, ctrl=0, cfg=0, st=0;
  bmp.readN(0xD0, &id, 1);
  bmp.readN(0xF4, &ctrl, 1);
  bmp.readN(0xF5, &cfg, 1);
  bmp.readN(0xF3, &st, 1);
  Serial.printf("ID=0x%02X CTRL=0x%02X CONFIG=0x%02X STATUS=0x%02X\n",
                id, ctrl, cfg, st);

  int32_t tRaw, pRaw;
  bmp.readRaw(tRaw, pRaw);
  Serial.printf("rawT=%ld rawP=%ld\n\n", (long)tRaw, (long)pRaw);
}

void loop() {
  float T = bmp.getTemperature('C');
  float P = bmp.getPressurePA('h');   // hPa
  float A = bmp.getAltitudeM();

  Serial.printf("T=%.2f °C  P=%.2f hPa  Alt=%.2f m\n", T, P, A);
  delay(1500);
}
