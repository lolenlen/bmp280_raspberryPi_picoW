/*
 Author: Laurent Plassart
  Date:   18/09/2025
  Assignment: Week 3 
  Educational purpose only.

  This is a basic library for BMP280 sensor.
  This library only supports I2C communication.
  It is based on the datasheet of the BMP280 and Wired for I2C interface.
  This Library only have basic functions to get the following data:
  - Temperature
  - Pressure
  - Altitude (from pressure and a settable sea level pressure)
?*/
#pragma once

#include <Arduino.h>
#include "I2C_Driver.h" 

class BMP280_lib {
  public:
  // default I2C address is 0x76, SDO must be to GND 5.2
  explicit BMP280_lib(uint8_t addr = 0x76) : addr_(addr) {}
  bool readN(uint8_t reg, uint8_t* buf, uint8_t len); // read N bytes from reg
  bool  readRaw(int32_t& adc_T, int32_t& adc_P);   // read 6 bytes, unpack


  // init the sensor and I2C bus, returning false if it fails
  bool begin(I2C_Driver& driver);

  float getTemperature(char unit); // C, F, K
  float getPressurePA(char unit);   //Pa, kPa, hPa 
  float getAltitudeM(float seaLevelPa = 101325.0f);    //M

  private:
    // device + bus state
    I2C_Driver* i2c_ = nullptr;  // pointer to generic I2C driver
    uint8_t  addr_;            // 7-bit I2C address
    bool     inited_ = false;  // guard so system don’t read before begin()

    // this is the trimming parameter readout into the devices's NVM
    // calibration constants from the datasheet 3.11.2
    uint16_t T1;
    int16_t T2, T3; //for temp calib
    uint16_t P1;
    int16_t P2, P3, P4, P5, P6, P7, P8, P9; // pressure calibb

    // in the datasheet, temp and pressure values are expected to be received in
    // 20 bit format and stored in a 32 bit signed integer
    // they are packed like so
    // MSB (8 bits), LSB (8 bits), XLSB’s upper 4 bits.
    // compensation scratch 3.11.3
    int32_t t_fine = 0;

    // I2C helpers
   bool write8(uint8_t reg, uint8_t val);           // write 1 byte to a reg
//   bool readN(uint8_t reg, uint8_t* buf, uint8_t len); // read N bytes from reg

    // internal steps
    bool takeForcedOnce();  // trigger one-shot conversion and wait for completion
    bool  loadCalibration();                         // read the 24-byte block
    //bool  readRaw(int32_t& adc_T, int32_t& adc_P);   // read 6 bytes, unpack
    float compTemp(int32_t adc_T);                   // compute/converts to °C; sets t_fine
    float compPress(int32_t adc_P) const;            // compute/converts ti Pa using t_fine

    // Register map the system touch (from datasheet) 4.2
    // see 4.3 for more details
    static constexpr uint8_t ID      = 0xD0;     // expect 0x58 for bmp280 
    static constexpr uint8_t RESET   = 0xE0;     // write 0xB6 
    static constexpr uint8_t STATUS  = 0xF3;     // bit0: NVM copying, bit3: measuring
    static constexpr uint8_t CTRL_MEAS = 0xF4;     // osrs_t, osrs_p, mode
    static constexpr uint8_t CONFIG  = 0xF5;     // t_sb, filter
    static constexpr uint8_t P_MSB   = 0xF7;     // start of raw pressure
    static constexpr uint8_t CALIB0  = 0x88;     // start of calib block

    static constexpr uint8_t CHIP_ID     = 0x58;
    static constexpr uint8_t RESET_CMD   = 0xB6;
};