/*
 Author: Laurent Plassart
  Date:   01/10/2025
  Assignment: Week 4 
  Educational purpose only.

  This is a basic driver for I2C communication on Raspberry Pi Pico W.
  It provides functions to initialize the I2C bus, read and write data.
  Intended for use with sensors like BMP280.

  Based on Raspberry Pi Pico SDK documentation:
  https://www.raspberrypi.com/documentation/pico-sdk/hardware.html#group_hardware_i2c

  functions:
   I2C_Driver
   begin
   write8/N
   read8/N
*/

#pragma once // include header once

#include "hardware/i2c.h" // I2C API
#include "pico/stdlib.h" // Pico SDK

class I2C_Driver {
  public:
    I2C_Driver(i2c_inst_t *i2c_hw, uint sda, uint scl, uint baudrate);
    /*
    i2c0_hw: pointer to I2C hardware instance (i2c0 or i2c1)
    sda and scl: GPIO pins for SDA and SCL
    baudrate: I2C clock speed in Hz, use 100000 for standard mode, 400000 for fast mode
    */
    void begin();
    bool write8(uint8_t addr, uint8_t reg, uint8_t data);
    bool writeN(uint8_t addr, uint8_t reg, const uint8_t *data, size_t len);
    bool read8(uint8_t addr, uint8_t reg, uint8_t *data);
    bool readN(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len);

  private:
    i2c_inst_t *i2c_; // I2C hardware instance 0 or 1
    uint sda_;    
    uint scl_;    
    uint baudrate_;   // I2C clock speed
};