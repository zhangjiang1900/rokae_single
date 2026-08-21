#pragma once

namespace Data
{

struct armStruct
{
    double left_arm_joints[7], right_arm_joints[7];
    double left_arm_cart[6], right_arm_cart[6];
    double elbow_left, elbow_right;
    bool elbow_left_enabled, elbow_right_enabled;
};

struct waistStruct
{
    double velocity[2];
    double position[2];
};

struct gripperStruct
{
    double gripper[2];
};

class shareMemCompat
{
public:
    explicit shareMemCompat(int segment = -1);

    void set(void *data) const;
    int get(void *data, bool enforce = false) const;

private:
    int segment_;
};

class dataCenterClass
{
public:
    static dataCenterClass &instance();

    shareMemCompat shmArmIn;
    shareMemCompat shmArmOut;
    shareMemCompat shmWaistIn;
    shareMemCompat shmWaistOut;
    shareMemCompat shmGripperIn;
    shareMemCompat shmGripperOut;

    armStruct armIn{}, armOut{};
    waistStruct waistIn{}, waistOut{};
    gripperStruct gripperIn{}, gripperOut{};

private:
    dataCenterClass();
    dataCenterClass(const dataCenterClass &) = delete;
    dataCenterClass &operator=(const dataCenterClass &) = delete;
};

} // namespace Data
