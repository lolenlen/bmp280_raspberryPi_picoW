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
   write8
   writeN
   read8
   readN
*/

#include "I2C_Driver.h"
#include <string.h>   // for memcpy

// Constructor
I2C_Driver::I2C_Driver(i2c_inst_t *i2c_hw, uint sda, uint scl, uint baudrate)
  : i2c_(i2c_hw), // stores the I2C hardware instance 0 or 1
    sda_(sda), 
    scl_(scl), 
    baudrate_(baudrate) // 100k or 400k depending on chosen mode
    {} 

// Begin()
// Initializes the selected I2C hardware peripheral with the provided pins and baudrate.
// Also configures SDA and SCL as I2C pins and enables internal pull-ups.
void I2C_Driver::begin() {
  i2c_init(i2c_, baudrate_);        // initialize I2C peripheral
  gpio_set_function(sda_, GPIO_FUNC_I2C);  // assign pin function to I2C
  gpio_set_function(scl_, GPIO_FUNC_I2C);
  gpio_pull_up(sda_);               // enable weak internal pull-ups (external 4.7k still recommended)
  gpio_pull_up(scl_);
  sleep_ms(10);                     // give some time for devices to boot properly
}

// write8(addr, reg, data)
// Writes a single byte to a device register.
// Transaction sequence: START + [addr|W] + reg + data + STOP
// Returns true if both bytes were transmitted successfully.
bool I2C_Driver::write8(uint8_t addr, uint8_t reg, uint8_t data) {
  uint8_t buf[2] = { reg, data };                           // build a 2-byte frame
  int res = i2c_write_blocking(i2c_, addr, buf, 2, false);  // send both bytes in one go 
  sleep_us(500);                                            // short delay for target to process
  return (res == 2);
}

// writeN(addr, reg, data, len)
// Writes multiple bytes starting from a given register address.
// Transaction sequence: START + [addr|W] + reg + data[0..len-1] + STOP
// Returns true if all bytes were successfully acknowledged by the slave.
bool I2C_Driver::writeN(uint8_t addr, uint8_t reg, const uint8_t *data, size_t len) {
  uint8_t tmp[1 + len];             // create a temporary buffer for reg + payload
  tmp[0] = reg;                     // first byte = target register address
  memcpy(&tmp[1], data, len);       // copy data bytes after register
  int res = i2c_write_blocking(i2c_, addr, tmp, sizeof(tmp), false);
  sleep_us(500);
  return (res == (int)sizeof(tmp));
}

// readN(addr, reg, buf, len)
// Reads multiple bytes from a device starting at a specific register.
// Sequence: 
//   START + [addr|W] + reg (no STOP)
//   REPEATED START + [addr|R] + N bytes + STOP
// Returns true if exactly N bytes were received successfully.
bool I2C_Driver::readN(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  // Write the register pointer first but keep the bus (no STOP)
  int ok = i2c_write_blocking(i2c_, addr, &reg, 1, true);
  if (ok != 1) { 
    sleep_us(500);
    return false; // failed to write register
  }
  sleep_us(200); // small delay before reading
  // Now read 'len' bytes from the device (STOP at the end)
  ok = i2c_read_blocking(i2c_, addr, buf, len, false);
  sleep_us(200);
  return (ok == (int)len);
}

// read8(addr, reg, data)
// Reads a single byte from a device register using readN() helper.
// Sequence:
//   START + [addr|W] + reg (no STOP)
//   REPEATED START + [addr|R] + 1 byte + STOP
// Returns true if one byte was received successfully.
bool I2C_Driver::read8(uint8_t addr, uint8_t reg, uint8_t *data) {
  return readN(addr, reg, data, 1);
}
