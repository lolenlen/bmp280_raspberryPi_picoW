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

#include "BMP280_Library.h"

// I2C interfacing
bool BMP280_lib::write8(uint8_t reg, uint8_t val) {
  // START + [addr|W] + reg + val + STOP
  if (!i2c_ || !i2c_->write8(addr_, reg, val)) return false;

  // read back to verify
  uint8_t check = 0xFF;
  i2c_->readN(addr_, reg, &check, 1);
  if (check != val) {
    return false;
  }
  return true;
}

bool BMP280_lib::readN(uint8_t reg, uint8_t* buf, uint8_t len) {
  // START + [addr|W] + reg (no STOP) + REPEATED START + [addr|R] + len + STOP
  return i2c_ && i2c_->readN(addr_, reg, buf, len);
}

// init I2C_Driver
// read wire datasheet for better understanding
// cuz it is not very dummy friendly like me lol
bool BMP280_lib::begin(I2C_Driver& driver) {
  i2c_ = &driver;           // store the I2C pointer

  //verify ID
  uint8_t id = 0;
  if (!readN(ID, &id, 1) || id != CHIP_ID) return false;

  // reset wire
  write8(RESET, RESET_CMD);
  delay(10);

  // wait for NVM copy, clears (STATUS bit0 == 0) when complete
  for (uint8_t i=0; i<50; ++i) {
    uint8_t st=0; if (!readN(STATUS, &st, 1)) return false;
    if ((st & 0x01) == 0) break;
    delay(2);
  }

  if (!loadCalibration()) return false;

  // config: filter off, t_sb=0 (stanby)
  write8(CONFIG, 0x00);
  // osrs_t=1x, osrs_p=1x, mode=Normal 11, should be like that
  write8(CTRL_MEAS, (1<<5) | (1<<2) | 0x03);

  inited_ = true; // sys guard
  return true;
}

// calibration block
// in little endian
bool BMP280_lib::loadCalibration() {
  uint8_t b[24]; // 24 bytes stack buffer
  if (!readN(CALIB0, b, sizeof b)) return false;
  // here starting at 0x88, then read 24 bytes like stated in datasheet
  // if it fails here,return false dont read parseing garbage

  // lambdas to decode LE values from the buffer
  // read uint16_t from b[i], b[i+1]
  // then combined them into a single uint16_t
  auto U16 = [&](uint8_t i)->uint16_t { 
    return (uint16_t)b[i] | ((uint16_t)b[i+1] << 8); 
  };
  auto S16 = [&](uint8_t i)->int16_t  { 
    return (int16_t)U16(i); 
  };

  // see datasheet 3.11.2
  T1=U16(0);  T2=S16(2);  T3=S16(4);
  P1=U16(6);  P2=S16(8);  P3=S16(10); P4=S16(12);
  P5=S16(14); P6=S16(16); P7=S16(18); P8=S16(20); P9=S16(22);
  return true;
}

bool BMP280_lib::takeForcedOnce() {
  // osrs_t=1x, osrs_p=1x, mode = Forced(1)
  if (!write8(CTRL_MEAS, (1<<5) | (1<<2) | 0x01)) return false;
  delay(5);
  write8(CTRL_MEAS, (1<<5) | (1<<2) | 0x01); 

  // Wait while measuring (STATUS bit3 == 1)
  for (uint8_t i = 0; i < 100; ++i) {
    uint8_t st = 0;
    if (!readN(STATUS, &st, 1)) return false;
    if ((st & 0x08) == 0) return true;  // done
    delay(2);
  }
  return false; // timeout
}

// read raw 20-bit values
// by reading 6 bytes from 0xF7
bool BMP280_lib
::readRaw(int32_t& adc_T, int32_t& adc_P) {
  uint8_t d[6];
  if (!readN(P_MSB, d, sizeof d)) return false;
  /*
  d[0]=0xF7(press_msb), d[1]=0xF8(press_lsb), d[2]=0xF9(press_xlsb),
  d[3]=0xFA(temp_msb),  d[4]=0xFB(temp_lsb),  d[5]=0xFC(temp_xlsb)  
   */
  adc_P = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
  adc_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
  return true;
}

// compensation (datasheet integer formulas 3.11.3) 
float BMP280_lib
::compTemp(int32_t adc_T) {
  int32_t var1 = ((((adc_T>>3) - ((int32_t)T1<<1))) * ((int32_t)T2)) >> 11;
  int32_t var2 = (((((adc_T>>4) - ((int32_t)T1)) * ((adc_T>>4) - ((int32_t)T1))) >> 12) * ((int32_t)T3)) >> 14;
  t_fine = var1 + var2;
  float T = (t_fine * 5 + 128) >> 8;  // 0.01°C
  return T * 0.01f;
}

float BMP280_lib::compPress(int32_t adc_P) const {
  // Use 64-bit integer math (Bosch datasheet) to avoid float overflow on AVR
  int64_t var1 = ((int64_t)t_fine) - 128000;
  int64_t var2 = var1 * var1 * (int64_t)P6;
  var2 = var2 + ((var1 * (int64_t)P5) << 17);
  var2 = var2 + (((int64_t)P4) << 35);
  var1 = ((var1 * var1 * (int64_t)P3) >> 8) + ((var1 * (int64_t)P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1) * (int64_t)P1) >> 33;

  if (var1 == 0) return 0.0f;  // prevent division by zero

  int64_t p = 1048576 - (int64_t)adc_P;
  p = (((p << 31) - var2) * 3125) / var1;

  var1 = ((int64_t)P9 * (p >> 13) * (p >> 13)) >> 25;
  var2 = ((int64_t)P8 * p) >> 19;

  p = ((p + var1 + var2) >> 8) + (((int64_t)P7) << 4);
  return (float)p / 256.0f;  // Pascals
}


// API

float BMP280_lib
::getTemperature(char unit) {
  int32_t t, p;
  takeForcedOnce();
  if (!readRaw(t, p)) return NAN;
  float tempC = compTemp(t);
  if (unit == 'C' || unit == 'c') return tempC;
  else if (unit == 'F' || unit == 'f') return (tempC * 9.0f / 5.0f) + 32.0f;
  else if (unit == 'K' || unit == 'k') return tempC + 273.15f;
  else return NAN; // invalid unit
}

float BMP280_lib
::getPressurePA(char unit) {
  int32_t t, p;
  takeForcedOnce(); 
  if (!readRaw(t, p)) return NAN;
  compTemp(t); // sets t_fine
  float pressPA = compPress(p);             
  if (unit == 'P' || unit == 'p') return pressPA;
  else if (unit == 'k' || unit == 'K') return pressPA / 1000.0f;
  else if (unit == 'h' || unit == 'H') return pressPA / 100.0f;
  else return NAN;
} 

float BMP280_lib
::getAltitudeM(float seaLevelPa) {
  float P = getPressurePA('p');
  if (isnan(P) || P <= 0) return NAN;
  return 44330.0f * (1.0f - powf(P / seaLevelPa, 0.1903f));
}