#pragma once
#include "SensorCore.h"
namespace bite {
// WHO_AM_I (0x0F): LSM6DS3 = 0x69 (bench module), LSM6DSO = 0x6C (PCB v4.2).
// Both use the same address pair, status/data registers and 0.061 mg/LSB at +-2 g.
enum class ImuModel:uint8_t {None,Lsm6ds3,Lsm6dso};
constexpr ImuModel imuModel(uint8_t whoAmI){return whoAmI==0x69?ImuModel::Lsm6ds3:whoAmI==0x6c?ImuModel::Lsm6dso:ImuModel::None;}
constexpr const char* imuName(ImuModel m){return m==ImuModel::Lsm6ds3?"LSM6DS3":m==ImuModel::Lsm6dso?"LSM6DSO":"none";}
enum class ReadStatus:uint8_t {Fresh,NoNewData,TransportError};
// Transport::read must check actual I2C status and byte count, not an address probe.
template<class Transport> ReadStatus readAccel(Transport& io,Vec3& output){
    uint8_t status=0,raw[6];
    if(!io.read(0x1e,&status,1))return ReadStatus::TransportError;
    if(!(status&1))return ReadStatus::NoNewData;
    if(!io.read(0x28,raw,6))return ReadStatus::TransportError;
    auto axis=[&](int i){return float(int16_t(uint16_t(raw[i])|(uint16_t(raw[i+1])<<8)))*.000061f;};
    Vec3 candidate{axis(0),axis(2),axis(4)};
    if(!valid(candidate))return ReadStatus::TransportError;
    output=candidate;return ReadStatus::Fresh;
}
}
