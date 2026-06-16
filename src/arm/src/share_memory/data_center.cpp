#include "share_memory/data_center.h"

#include <cstddef>
#include <stdexcept>

extern "C" void rokae_wheel_shm_set(int segment, const void *data, std::size_t size);
extern "C" int rokae_wheel_shm_get(int segment, void *data, std::size_t size, int enforce);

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

std::size_t segment_size(int segment)
{
    switch (segment)
    {
    case kArmIn:
    case kArmOut:
        return sizeof(Data::armStruct);
    case kWaistIn:
    case kWaistOut:
        return sizeof(Data::waistStruct);
    case kGripperIn:
    case kGripperOut:
        return sizeof(Data::gripperStruct);
    default:
        throw std::runtime_error("invalid shared-memory segment id");
    }
}

} // namespace

namespace Data
{

shareMemCompat::shareMemCompat(int segment)
    : segment_(segment)
{
}

void shareMemCompat::set(void *data) const
{
    rokae_wheel_shm_set(segment_, data, segment_size(segment_));
}

int shareMemCompat::get(void *data, bool enforce) const
{
    return rokae_wheel_shm_get(segment_, data, segment_size(segment_), enforce ? 1 : 0);
}

dataCenterClass::dataCenterClass()
    : shmArmIn(kArmIn),
      shmArmOut(kArmOut),
      shmWaistIn(kWaistIn),
      shmWaistOut(kWaistOut),
      shmGripperIn(kGripperIn),
      shmGripperOut(kGripperOut)
{
}

dataCenterClass &dataCenterClass::instance()
{
    static dataCenterClass singleton;
    return singleton;
}

} // namespace Data
