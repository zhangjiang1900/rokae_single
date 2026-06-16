#include "share_memory/data_base.h"
#include "share_memory/data_center.h"
#include "share_memory/share_mem.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>

#include <cstring>
#include <string>
#include <vector>

#include "loong_utility/ini.h"

namespace {

struct SimpleTestData : public Data::baseDataStruct {
    // 是给“非连续数据”或者“有浅拷贝风险的数据”准备的
    // 它的工作方式不是把整个结构体当成一整块内存去 memcpy，而是让你手动把每一段真实连续的小块地址放进
    // 分别维护在vector<void *> datas和vector<int> sizes中
    // 通过buf2data将buffer序列化到数据结构中datas和sizes中
    // 通过data2buf将数据结构中的数据序列化到buffer中
	int a;
	double b;
	char c[10];

	SimpleTestData() : a(0), b(0.0), c{0} {
		datas.push_back(&a);
		sizes.push_back(sizeof(a));

		datas.push_back(&b);
		sizes.push_back(sizeof(b));

		datas.push_back(c);
		sizes.push_back(sizeof(c));

		calSize(1);
	}
};

int NextTestMark() {
	static int counter = 0;
	counter += 17;
	return 60 + counter;
}

std::string GetDriverIniPath() {
	return ament_index_cpp::get_package_share_directory("wheel_utils") + "/config/driver.ini";
}

void FillFloatVector(vecXf& vector, float start, float step) {
	for (Eigen::Index index = 0; index < vector.size(); ++index) {
		vector[index] = start + static_cast<float>(index) * step;
	}
}

[[maybe_unused]] void FillShortVector(vecXs& vector, short start) {
	for (Eigen::Index index = 0; index < vector.size(); ++index) {
		vector[index] = static_cast<short>(start + index);
	}
}

void ExpectFloatVectorEq(const vecXf& actual, const vecXf& expected) {
	ASSERT_EQ(actual.size(), expected.size());
	for (Eigen::Index index = 0; index < actual.size(); ++index) {
		EXPECT_FLOAT_EQ(actual[index], expected[index]);
	}
}

void FillChassisInfo(Data::chassisInfoStruct& data) {
	data.fbGear = 6;
	data.fbXLinear = 1.1F;
	data.fbYLinear = 2.2F;
	data.fbZAngular = 3.3F;
	data.fbChargeState = true;
	data.fbRemainingCapacity = 87.5F;
	data.fbEStop = false;
}

void FillChassisCtrl(Data::chassisCtrlStruct& data) {
	data.cmdGear = 8;
	data.cmdXLinear = -0.5F;
	data.cmdYLinear = 0.25F;
	data.cmdZAngular = 0.75F;
}

void ExpectChassisInfoEq(
	const Data::chassisInfoStruct& actual,
	const Data::chassisInfoStruct& expected) {
	EXPECT_EQ(actual.fbGear, expected.fbGear);
	EXPECT_FLOAT_EQ(actual.fbXLinear, expected.fbXLinear);
	EXPECT_FLOAT_EQ(actual.fbYLinear, expected.fbYLinear);
	EXPECT_FLOAT_EQ(actual.fbZAngular, expected.fbZAngular);
	EXPECT_EQ(actual.fbChargeState, expected.fbChargeState);
	EXPECT_FLOAT_EQ(actual.fbRemainingCapacity, expected.fbRemainingCapacity);
	EXPECT_EQ(actual.fbEStop, expected.fbEStop);
}

void ExpectChassisCtrlEq(
	const Data::chassisCtrlStruct& actual,
	const Data::chassisCtrlStruct& expected) {
	EXPECT_EQ(actual.cmdGear, expected.cmdGear);
	EXPECT_FLOAT_EQ(actual.cmdXLinear, expected.cmdXLinear);
	EXPECT_FLOAT_EQ(actual.cmdYLinear, expected.cmdYLinear);
	EXPECT_FLOAT_EQ(actual.cmdZAngular, expected.cmdZAngular);
}

void FillIoCtrl(Data::IoCtrlStruct& data) {
	data.do_enable = true;
	data.do_index = 0b11'1111'1111;
	data.do_value = 1;
	data.go_enable = false;
	data.go_index = 0;
	data.go_value = 2;
}

void FillIoSense(Data::IoSenseStruct& data) {
	for (int index = 0; index < 10; ++index) {
		data.di_values[index] = index % 2 == 0;
		data.do_values[index] = index % 2 != 0;
	}
	for (int index = 0; index < 5; ++index) {
		data.gi[index] = static_cast<uint8_t>(index % 2);
		data.go[index] = static_cast<uint8_t>(index);
	}
	for (int index = 0; index < 7; ++index) {
		data.ai[index] = 3100.0F + static_cast<float>(index) * 0.1F;
		data.ao[index] = 3200.0F + static_cast<float>(index) * 0.1F;
	}
}

void ExpectIoSenseEq(const Data::IoSenseStruct& actual, const Data::IoSenseStruct& expected) {
	for (int index = 0; index < 10; ++index) {
		EXPECT_EQ(actual.di_values[index], expected.di_values[index]);
		EXPECT_EQ(actual.do_values[index], expected.do_values[index]);
	}
	for (int index = 0; index < 5; ++index) {
		EXPECT_EQ(actual.gi[index], expected.gi[index]);
		EXPECT_EQ(actual.go[index], expected.go[index]);
	}
	for (int index = 0; index < 7; ++index) {
		EXPECT_FLOAT_EQ(actual.ai[index], expected.ai[index]);
		EXPECT_FLOAT_EQ(actual.ao[index], expected.ao[index]);
	}
}

[[maybe_unused]] void ExpectShortVectorEq(const vecXs& actual, const vecXs& expected) {
	ASSERT_EQ(actual.size(), expected.size());
	for (Eigen::Index index = 0; index < actual.size(); ++index) {
		EXPECT_EQ(actual[index], expected[index]);
	}
}

}  // namespace

TEST(TestBaseDataStruct, SerializeAndDeserialize) {
    SimpleTestData src;
    src.a = 42;
    src.b = 3.14159;
    strcpy(src.c, "Hello");
    int size = src.getDataSize();
    EXPECT_EQ(size, sizeof(int) + sizeof(double) + 10 * sizeof(char));
    std::cout << "size(src) = " << size << std::endl;

    SimpleTestData dst;
    dst.a = 0;
    dst.b = 0.0;
    memset(dst.c, 0, sizeof(dst.c));

    char *buffer = new char[size];

    // Serialize
    src.data2buf(buffer);

    // Deserialize
    dst.buf2data(buffer);

    // Verify
    EXPECT_EQ(dst.a, src.a);
    EXPECT_DOUBLE_EQ(dst.b, src.b);
    EXPECT_STREQ(dst.c, src.c);

    delete[] buffer;
}

TEST(TestShareMem, BasicCreateSetGet) {
    // 会创建共享内存（一个实例只能创建一次）
    // 并且可以 可以处理连续数据，也可以处理非连续数据的“分段拷贝”
    // 但它不会自动处理复杂非连续对象
    // 对于非连续结构，必须由上层先拆成多个连续片段
    Mem::shareMemClass shm;
    int mark = NextTestMark();
	const int initial_mark = mark;
    int data = 100;
    int size = sizeof(int);

    // Test creat
    int next_mark = shm.creat(mark, size);
	EXPECT_EQ(next_mark, initial_mark + 1);
	EXPECT_EQ(mark, initial_mark + 1);

    // Test set
    shm.set(&data);

    // Test get
    int received_data = 0;
    int ret = shm.get(&received_data);

    // Expect data to be received
    EXPECT_EQ(received_data, 100);
    // On first fresh read, getCnt becomes 1, then decremented to 0.
    EXPECT_EQ(ret, 0);

    // Test get again (no new data)
    ret = shm.get(&received_data);
    // Should decrement counter: 0 -> -1
    EXPECT_EQ(ret, -1);
    EXPECT_EQ(received_data, 100); // Data should remain unchanged
}

TEST(TestShareMem, VectorDataSetGet) {
    Mem::shareMemClass shm;
    int mark = NextTestMark();

    int src_a = 123;
    double src_b = 456.789;
    char src_c[20] = "VectorTest";

    std::vector<void *> src_datas = {&src_a, &src_b, src_c};
    std::vector<int> sizes = {sizeof(src_a), sizeof(src_b), sizeof(src_c)};

    int total_size = 0;
    for (int s : sizes)
        total_size += s;

    shm.creat(mark, total_size);

    shm.set(src_datas, sizes);

    int dst_a = 0;
    double dst_b = 0.0;
    char dst_c[20] = {0};

    std::vector<void *> dst_datas = {&dst_a, &dst_b, dst_c};

    int ret = shm.get(dst_datas, sizes);

    EXPECT_EQ(ret, 0); // Fresh data
    EXPECT_EQ(dst_a, src_a);
    EXPECT_DOUBLE_EQ(dst_b, src_b);
    EXPECT_STREQ(dst_c, src_c);

    // Test repeated get (should find no new data)
    ret = shm.get(dst_datas, sizes);
    EXPECT_EQ(ret, -1);
}

TEST(TestShareMem, StructData)
{
    Mem::shareMemClass shm;
    int mark = NextTestMark();
    struct MyData
    {
        int x;
        double y;
    } src, dst;

    src.x = 42;
    src.y = 3.14;

    shm.creat(mark, sizeof(MyData));
    shm.set(&src);

    int ret = shm.get(&dst);
    EXPECT_EQ(ret, 0);
    EXPECT_EQ(dst.x, src.x);
    EXPECT_DOUBLE_EQ(dst.y, src.y);
}

TEST(TestShareMem, EnforceReadsLatestSnapshot) {
	Mem::shareMemClass shm;
	int mark = NextTestMark();

	shm.creat(mark, sizeof(int));

	int first_value = 11;
	shm.set(&first_value);

	int read_value = 0;
	EXPECT_EQ(shm.get(&read_value), 0);
	EXPECT_EQ(read_value, first_value);

	read_value = 0;
	EXPECT_EQ(shm.get(&read_value, true), -1);
	EXPECT_EQ(read_value, first_value);
}

TEST(TestShmBaseDataStruct, JntCtrlSharesAcrossInstances) {
	const int jnt_num = 4;
	int writer_mark = NextTestMark();
	int reader_mark = writer_mark;

    // baseDataStruct 继承自 shareMemClass -> (baseDataStruct)
    // 提供了把数据结构分段放入共享内存的接口
	Data::jntCtrlStruct writer;
	Data::jntCtrlStruct reader;

    writer.init(writer_mark, jnt_num);
	ASSERT_EQ(reader.init(reader_mark, jnt_num), writer.getDataSize());

	FillFloatVector(writer.j, 1.0F, 0.1F);
	FillFloatVector(writer.w, 2.0F, 0.2F);
	FillFloatVector(writer.t, 3.0F, 0.3F);
	FillFloatVector(writer.kp, 4.0F, 0.4F);
	FillFloatVector(writer.kd, 5.0F, 0.5F);
	FillFloatVector(writer.maxTorFwd, 6.0F, 0.6F);

	writer.setToShm();
    reader.getFromShm();

	ExpectFloatVectorEq(reader.j, writer.j);
	ExpectFloatVectorEq(reader.w, writer.w);
	ExpectFloatVectorEq(reader.t, writer.t);
	ExpectFloatVectorEq(reader.kp, writer.kp);
	ExpectFloatVectorEq(reader.kd, writer.kd);
	ExpectFloatVectorEq(reader.maxTorFwd, writer.maxTorFwd);
}

TEST(TestDataCenter, SingletonInstance) {
	Data::dataCenterClass& dc1 = Data::dataCenterClass::instance();
	Data::dataCenterClass& dc2 = Data::dataCenterClass::instance();
	EXPECT_EQ(&dc1, &dc2);
}

TEST(TestDataCenter, LoadsConfigAndInitializesDimensions) {
	Ini::iniClass ini(GetDriverIniPath());
	Data::dataCenterClass& dc = Data::dataCenterClass::instance();

	EXPECT_EQ(dc.neckDof, static_cast<int>(ini["neckDof"]));
	EXPECT_EQ(dc.lumbarDof, static_cast<int>(ini["lumbarDof"]));
	EXPECT_EQ(dc.armDof, static_cast<int>(ini["armDof"]));
	EXPECT_EQ(dc.effectorDof, static_cast<int>(ini["effectorDof"]));

	EXPECT_EQ(dc.jntSens.j.size(), dc.neckDof + dc.lumbarDof);
	EXPECT_EQ(dc.armSens.j[0].size(), dc.armDof);
	EXPECT_EQ(dc.effectorSens.j[0].size(), dc.effectorDof);
}

TEST(TestDataCenter, ContinuousStructRoundTrip) {
	Data::dataCenterClass& dc = Data::dataCenterClass::instance();

    // 连续数据结构，用的是set,get
	dc.imu.rpy << 1.0F, 2.0F, 3.0F;
	dc.imu.gyr << 4.0F, 5.0F, 6.0F;
	dc.imu.acc << 7.0F, 8.0F, 9.0F;
	dc.shmImu.set(&dc.imu);

	Data::imuStruct imu_recv;
    dc.shmImu.get(&imu_recv);
	for (int index = 0; index < 3; ++index) {
		EXPECT_FLOAT_EQ(imu_recv.rpy[index], dc.imu.rpy[index]);
		EXPECT_FLOAT_EQ(imu_recv.gyr[index], dc.imu.gyr[index]);
		EXPECT_FLOAT_EQ(imu_recv.acc[index], dc.imu.acc[index]);
	}

	FillChassisInfo(dc.chassisInfo);
	dc.shmChassisInfo.set(&dc.chassisInfo);
	Data::chassisInfoStruct chassis_recv{};
    dc.shmChassisInfo.get(&chassis_recv);
	ExpectChassisInfoEq(chassis_recv, dc.chassisInfo);

	FillChassisCtrl(dc.chassisCtrl);
	dc.shmChassisCtrl.set(&dc.chassisCtrl);
	Data::chassisCtrlStruct chassis_ctrl_recv{};
	dc.shmChassisCtrl.get(&chassis_ctrl_recv);
	ExpectChassisCtrlEq(chassis_ctrl_recv, dc.chassisCtrl);

	FillIoCtrl(dc.ioCtrl);
	dc.shmIoCtrl.set(&dc.ioCtrl);
	Data::IoCtrlStruct io_ctrl_recv{};
	dc.shmIoCtrl.get(&io_ctrl_recv);
	EXPECT_EQ(io_ctrl_recv.do_enable, dc.ioCtrl.do_enable);
	EXPECT_EQ(io_ctrl_recv.do_index, dc.ioCtrl.do_index);
	EXPECT_EQ(io_ctrl_recv.do_value, dc.ioCtrl.do_value);
	EXPECT_EQ(io_ctrl_recv.go_enable, dc.ioCtrl.go_enable);
	EXPECT_EQ(io_ctrl_recv.go_index, dc.ioCtrl.go_index);
	EXPECT_EQ(io_ctrl_recv.go_value, dc.ioCtrl.go_value);

	FillIoSense(dc.ioSense);
	dc.shmIoSense.set(&dc.ioSense);
	Data::IoSenseStruct io_sense_recv{};
	dc.shmIoSense.get(&io_sense_recv);
	ExpectIoSenseEq(io_sense_recv, dc.ioSense);
}

TEST(TestDataCenter, SegmentedStructRoundTrip) {
	Data::dataCenterClass& dc = Data::dataCenterClass::instance();

    // 非连续数据结构，用的是setToShm, getFromShm

	FillFloatVector(dc.jntCtrl.j, 0.5F, 0.1F);
	FillFloatVector(dc.jntCtrl.w, 1.5F, 0.1F);
	FillFloatVector(dc.jntCtrl.t, 2.5F, 0.1F);
	FillFloatVector(dc.jntCtrl.kp, 3.5F, 0.1F);
	FillFloatVector(dc.jntCtrl.kd, 4.5F, 0.1F);
	FillFloatVector(dc.jntCtrl.maxTorFwd, 5.5F, 0.1F);
	dc.jntCtrl.setToShm();

	dc.jntCtrl.j.setZero();
	dc.jntCtrl.w.setZero();
	dc.jntCtrl.t.setZero();
	dc.jntCtrl.kp.setZero();
	dc.jntCtrl.kd.setZero();
	dc.jntCtrl.maxTorFwd.setZero();

	dc.jntCtrl.getFromShm();

	for (Eigen::Index index = 0; index < dc.jntCtrl.j.size(); ++index) {
		EXPECT_FLOAT_EQ(dc.jntCtrl.j[index], 0.5F + static_cast<float>(index) * 0.1F);
		EXPECT_FLOAT_EQ(dc.jntCtrl.w[index], 1.5F + static_cast<float>(index) * 0.1F);
		EXPECT_FLOAT_EQ(dc.jntCtrl.t[index], 2.5F + static_cast<float>(index) * 0.1F);
		EXPECT_FLOAT_EQ(dc.jntCtrl.kp[index], 3.5F + static_cast<float>(index) * 0.1F);
		EXPECT_FLOAT_EQ(dc.jntCtrl.kd[index], 4.5F + static_cast<float>(index) * 0.1F);
		EXPECT_FLOAT_EQ(dc.jntCtrl.maxTorFwd[index], 5.5F + static_cast<float>(index) * 0.1F);
	}
}

int main(int argc, char** argv) {
    // 共享内存数据结构如果变动，可能需要重启测试重新映射
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
