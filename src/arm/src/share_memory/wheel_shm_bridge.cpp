#include "share_memory/data_center.h"

#include <cstddef>
#include <stdexcept>

namespace
{

enum CompatSegment
{
    kArmIn = 0,
    kArmOut = 1,
    kWaistIn = 2,
    kWaistOut = 3,
    kGripperIn = 4,
    kGripperOut = 5,
};

WheelData::dataCenterClass &wheel_dc()
{
    return WheelData::dataCenterClass::instance();
}

} // namespace

extern "C" void rokae_wheel_shm_set(int segment, const void *data, std::size_t size)
{
    auto &dc = wheel_dc();
    switch (segment)
    {
    case kArmIn:
        if (size != sizeof(WheelData::armStruct))
            throw std::runtime_error("size mismatch for shmArmIn");
        dc.shmArmIn.set(const_cast<void *>(data));
        return;
    case kArmOut:
        if (size != sizeof(WheelData::armStruct))
            throw std::runtime_error("size mismatch for shmArmOut");
        dc.shmArmOut.set(const_cast<void *>(data));
        return;
    case kWaistIn:
        if (size != sizeof(WheelData::waistStruct))
            throw std::runtime_error("size mismatch for shmWaistIn");
        dc.shmWaistIn.set(const_cast<void *>(data));
        return;
    case kWaistOut:
        if (size != sizeof(WheelData::waistStruct))
            throw std::runtime_error("size mismatch for shmWaistOut");
        dc.shmWaistOut.set(const_cast<void *>(data));
        return;
    case kGripperIn:
        if (size != sizeof(WheelData::gripperStruct))
            throw std::runtime_error("size mismatch for shmGripperIn");
        dc.shmGripperIn.set(const_cast<void *>(data));
        return;
    case kGripperOut:
        if (size != sizeof(WheelData::gripperStruct))
            throw std::runtime_error("size mismatch for shmGripperOut");
        dc.shmGripperOut.set(const_cast<void *>(data));
        return;
    default:
        throw std::runtime_error("invalid wheel shm set segment");
    }
}

extern "C" int rokae_wheel_shm_get(int segment, void *data, std::size_t size, int enforce)
{
    auto &dc = wheel_dc();
    const bool do_enforce = (enforce != 0);
    switch (segment)
    {
    case kArmIn:
        if (size != sizeof(WheelData::armStruct))
            throw std::runtime_error("size mismatch for shmArmIn");
        return dc.shmArmIn.get(data, do_enforce);
    case kArmOut:
        if (size != sizeof(WheelData::armStruct))
            throw std::runtime_error("size mismatch for shmArmOut");
        return dc.shmArmOut.get(data, do_enforce);
    case kWaistIn:
        if (size != sizeof(WheelData::waistStruct))
            throw std::runtime_error("size mismatch for shmWaistIn");
        return dc.shmWaistIn.get(data, do_enforce);
    case kWaistOut:
        if (size != sizeof(WheelData::waistStruct))
            throw std::runtime_error("size mismatch for shmWaistOut");
        return dc.shmWaistOut.get(data, do_enforce);
    case kGripperIn:
        if (size != sizeof(WheelData::gripperStruct))
            throw std::runtime_error("size mismatch for shmGripperIn");
        return dc.shmGripperIn.get(data, do_enforce);
    case kGripperOut:
        if (size != sizeof(WheelData::gripperStruct))
            throw std::runtime_error("size mismatch for shmGripperOut");
        return dc.shmGripperOut.get(data, do_enforce);
    default:
        throw std::runtime_error("invalid wheel shm get segment");
    }
}
