#pragma once
#include <Wire.h>
#include <Adafruit_LSM6DS3.h>
#include <Adafruit_LSM6DSOX.h>
#include "ImuRead.h"
class ImuDriver {
    // The library has no plain LSM6DSO class; LSM6DSOX has the same WHO_AM_I and control registers
    // and its init also turns I3C off.
    Adafruit_LSM6DS3 ds3_;Adafruit_LSM6DSOX dso_;uint8_t address_=0x6b;bite::ImuModel model_=bite::ImuModel::None;
public:
    bool read(uint8_t reg,uint8_t* output,size_t length){
        Wire.beginTransmission(address_);Wire.write(reg);
        if(Wire.endTransmission(false)!=0)return false;
        if(Wire.requestFrom(address_,uint8_t(length))!=length){while(Wire.available())Wire.read();return false;}
        for(size_t i=0;i<length;++i){if(!Wire.available())return false;output[i]=uint8_t(Wire.read());}
        return true;
    }
    bool write(uint8_t reg,uint8_t value){Wire.beginTransmission(address_);Wire.write(reg);Wire.write(value);return Wire.endTransmission()==0;}
    bool begin(){
        uint8_t who=0;model_=bite::ImuModel::None;
        for(uint8_t addr:{uint8_t(0x6b),uint8_t(0x6a)}){address_=addr;if(read(0x0f,&who,1)&&(model_=bite::imuModel(who))!=bite::ImuModel::None)break;}
        if(model_==bite::ImuModel::None)return false;
        Adafruit_LSM6DS& imu=model_==bite::ImuModel::Lsm6dso?static_cast<Adafruit_LSM6DS&>(dso_):ds3_;
        if(!imu.begin_I2C(address_))return false;
        imu.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);imu.setAccelDataRate(LSM6DS_RATE_104_HZ);
        imu.setGyroDataRate(LSM6DS_RATE_SHUTDOWN);
        // BDU prevents torn axis words; auto-increment enables one XYZ burst.
        uint8_t ctrl=0;if(!read(0x12,&ctrl,1)||!write(0x12,ctrl|0x44))return false;
        uint8_t accel=0,gyro=0;
        return read(0x10,&accel,1)&&read(0x11,&gyro,1)&&(accel&0xfc)==0x40&&(gyro&0xf0)==0;
    }
    bite::ReadStatus sample(bite::Vec3& a){return bite::readAccel(*this,a);}
    // Before deep sleep: accelerometer ODR to power-down (gyro is already off). begin() restores it.
    bool powerDown(){return write(0x10,0x00);}
    uint8_t address()const{return address_;}
    bite::ImuModel model()const{return model_;}
};
