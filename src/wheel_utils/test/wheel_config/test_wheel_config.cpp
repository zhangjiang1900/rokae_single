#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "wheel_config/config.hpp"

namespace
{

using wheel_utils::wheel_config::ConfigPathError;
using wheel_utils::wheel_config::ConfigTypeError;
using wheel_utils::wheel_config::ConfigValue;
using wheel_utils::wheel_config::WheelConfig;

std::filesystem::path ResourceDir()
{
  return std::filesystem::path(__FILE__).parent_path().parent_path() / "resource";
}

std::filesystem::path MakeTempDir()
{
  std::string pattern =
    (std::filesystem::temp_directory_path() / "wheel_config_test_XXXXXX").string();
  std::vector<char> buffer(pattern.begin(), pattern.end());
  buffer.push_back('\0');

  char * created = ::mkdtemp(buffer.data());
  if (created == nullptr) {
    throw std::runtime_error(std::string("mkdtemp failed: ") + std::strerror(errno));
  }
  return std::filesystem::path(created);
}

class TempConfigFile
{
public:
  explicit TempConfigFile(const std::string & file_name)
  : temp_dir_(MakeTempDir()), file_path_(temp_dir_ / file_name)
  {
    const std::filesystem::path source = ResourceDir() / file_name;
    std::filesystem::copy_file(
      source, file_path_, std::filesystem::copy_options::overwrite_existing);
  }

  ~TempConfigFile()
  {
    std::error_code error;
    std::filesystem::remove_all(temp_dir_, error);
  }

  TempConfigFile(const TempConfigFile &) = delete;
  TempConfigFile & operator=(const TempConfigFile &) = delete;
  TempConfigFile(TempConfigFile &&) = delete;
  TempConfigFile & operator=(TempConfigFile &&) = delete;

  [[nodiscard]] const std::filesystem::path & path() const noexcept {return file_path_;}

private:
  std::filesystem::path temp_dir_;
  std::filesystem::path file_path_;
};

void ExpectMatrixNear(
  const std::vector<std::vector<double>> & actual,
  const std::vector<std::vector<double>> & expected, const double tolerance = 1e-6)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t row = 0; row < actual.size(); ++row) {
    ASSERT_EQ(actual[row].size(), expected[row].size());
    for (std::size_t col = 0; col < actual[row].size(); ++col) {
      EXPECT_NEAR(actual[row][col], expected[row][col], tolerance)
        << "row=" << row << ", col=" << col;
    }
  }
}

}  // namespace

TEST(WheelConfigTest, RelativePathUsesConfigRootEnv)
{
  const auto temp_dir = MakeTempDir();
  const auto config_dir = temp_dir / "test_config";
  std::filesystem::create_directories(config_dir);
  std::filesystem::copy_file(
    ResourceDir() / "arm_config.yaml",
    config_dir / "test_config.yaml",
    std::filesystem::copy_options::overwrite_existing);

  setenv("WHEELLOONG_CONFIG_ROOT", temp_dir.c_str(), 1);
  WheelConfig cfg("test_config/test_config.yaml");

  EXPECT_EQ(cfg.filePath(), config_dir / "test_config.yaml");
  EXPECT_EQ(cfg.require<std::string>("model"), "jaka_k1");

  unsetenv("WHEELLOONG_CONFIG_ROOT");
  std::error_code error;
  std::filesystem::remove_all(temp_dir, error);
}

TEST(WheelConfigTest, ArmConfigReadWrite)
{
  const TempConfigFile temp_config("arm_config.yaml");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.format(), "yaml");
  EXPECT_TRUE(cfg.getRoot().isObject());

  EXPECT_EQ(cfg.get<std::string>("model", ""), "jaka_k1");
  EXPECT_EQ(cfg.get<std::string>("ip_1", ""), "192.168.2.98");
  EXPECT_EQ(cfg.get<std::string>("ip_2", ""), "192.168.2.99");
  EXPECT_EQ(cfg.get<int>("dof", 0), 7);
  EXPECT_EQ(cfg.get<int>("mounting_pose", 0), 1);
  EXPECT_EQ(cfg.get<std::string>("dh_convention", ""), "standard");
  EXPECT_DOUBLE_EQ(cfg.get<double>("traj_vel_max", 0.0), 2000.0);
  EXPECT_DOUBLE_EQ(cfg.get<double>("traj_acc_max", 0.0), 2000.0);
  EXPECT_EQ(cfg.get<int>("none_exist_path", 2), 2);
  EXPECT_EQ(cfg.get<std::string>("none_exist_path", ""), "");

  const auto joint_parameters = cfg.get<std::map<std::string, ConfigValue>>("joint_parameters", {});
  EXPECT_NE(joint_parameters.find("joint_1"), joint_parameters.end());
  const auto joint_1 = cfg.get<std::map<std::string, ConfigValue>>("joint_parameters.joint_1", {});
  EXPECT_FALSE(joint_1.empty());

  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.joint_pos_min"), -180.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.joint_pos_max"), 180.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.joint_vel_max"), 90.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.joint_acc_max"), 400.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.theta_offset"), 0.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.d"), 210.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.a"), 0.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_1.alpha"), -90.0);

  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.joint_pos_min"), -180.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.joint_pos_max"), 180.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.joint_vel_max"), 150.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.joint_acc_max"), 400.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.theta_offset"), 0.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.d"), 203.2);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.a"), 0.0);
  EXPECT_DOUBLE_EQ(cfg.require<double>("joint_parameters.joint_7.alpha"), 0.0);

  cfg.set("joint_parameters.joint_1.joint_pos_min", 1.2);
  cfg.set("joint_parameters.joint_1.joint_pos_max", 3.4);
  cfg.set("joint_parameters.joint_1.joint_vel_max", -1.2);
  cfg.set("joint_parameters.joint_1.joint_acc_max", -3.4);
  cfg.set("joint_parameters.joint_1.theta_offset", 5.6);
  cfg.set("joint_parameters.joint_1.d", 123.456);
  cfg.set("joint_parameters.joint_1.a", -123.456);
  cfg.set("joint_parameters.joint_1.alpha", 78.09);
  cfg.set("ip_1", std::string("192.168.112.121"));

  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.joint_pos_min"), 1.2, 1e-9);
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.joint_pos_max"), 3.4, 1e-9);
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.joint_vel_max"), -1.2, 1e-9);
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.joint_acc_max"), -3.4, 1e-9);
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.theta_offset"), 5.6, 1e-9);
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.d"), 123.456, 1e-9);
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.a"), -123.456, 1e-9);
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.alpha"), 78.09, 1e-9);
  EXPECT_EQ(cfg.require<std::string>("ip_1"), "192.168.112.121");

  EXPECT_TRUE(cfg.exists("joint_parameters.joint_1.alpha"));
  EXPECT_FALSE(cfg.exists("joint_parameters.joint_1.none"));
  EXPECT_EQ(cfg.require<std::string>("ip_1"), "192.168.112.121");
  EXPECT_NEAR(cfg.require<double>("joint_parameters.joint_1.alpha"), 78.09, 1e-9);

  // NOTE: 可以改变已有key的value类型，一般情况不建议这么做
  cfg.set("ip_2", 123);
  EXPECT_EQ(cfg.get<int>("ip_2", 0), 123);
  cfg.set("joint_parameters.joint_1.alpha", std::string("hello_world"));
  EXPECT_EQ(cfg.get<std::string>("joint_parameters.joint_1.alpha", ""), "hello_world");

  EXPECT_THROW(
    static_cast<void>(cfg.require<double>("joint_parameters.joint_1.none")), ConfigPathError);
  EXPECT_THROW(cfg.set("joint_parameters.joint_1.none", 1.0), ConfigPathError);
  EXPECT_THROW(cfg.set("none_exist", 1.0), ConfigPathError);

  cfg.save();
  EXPECT_TRUE(cfg.getRoot().isObject());
  WheelConfig reloaded(cfg_path.string());
  EXPECT_EQ(reloaded.require<std::string>("ip_1"), "192.168.112.121");
  EXPECT_EQ(reloaded.require<int>("ip_2"), 123);
  EXPECT_EQ(reloaded.require<std::string>("joint_parameters.joint_1.alpha"), "hello_world");
}

TEST(WheelConfigTest, CalibrateConfigMatrices)
{
  const TempConfigFile temp_config("calibrate.yaml");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.format(), "yaml");

  const std::vector<std::vector<double>> expected_left = {
    {0.016704, -0.999699, 0.017956, 0.121916},
    {0.999475, 0.016197, -0.028061, -0.001066},
    {0.027762, 0.018415, 0.999445, 0.062262},
    {0.0, 0.0, 0.0, 1.0},
  };
  const std::vector<std::vector<double>> expected_right = {
    {-0.998739, 0.049286, -0.009507, 0.026459},
    {-0.049185, -0.998733, -0.0106, 0.120016},
    {-0.010018, -0.010119, 0.999899, 0.05738},
    {0.0, 0.0, 0.0, 1.0},
  };
  const std::vector<std::vector<double>> expected_head = {
    {-0.002843, -0.312851, 0.949798, 0.067073},
    {-0.999372, -0.032654, -0.013747, 0.031832},
    {0.035315, -0.949241, -0.312561, 0.22218},
    {0.0, 0.0, 0.0, 1.0},
  };

  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[0][0]", 0.0), 0.016704, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[0][1]", 0.0), -0.999699, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[0][2]", 0.0), 0.017956, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[0][3]", 0.0), 0.121916, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[1][0]", 0.0), 0.999475, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[1][1]", 0.0), 0.016197, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[1][2]", 0.0), -0.028061, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[1][3]", 0.0), -0.001066, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[2][0]", 0.0), 0.027762, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[2][1]", 0.0), 0.018415, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[2][2]", 0.0), 0.999445, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[2][3]", 0.0), 0.062262, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[3][0]", 0.0), 0.0, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[3][1]", 0.0), 0.0, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[3][2]", 0.0), 0.0, 1e-9);
  EXPECT_NEAR(cfg.get<double>("tf_cameraLeft_flangeLeft[3][3]", 0.0), 1.0, 1e-9);

  ExpectMatrixNear(
    cfg.get<std::vector<std::vector<double>>>("tf_cameraLeft_flangeLeft", {}), expected_left);

  ExpectMatrixNear(
    cfg.require<std::vector<std::vector<double>>>("tf_cameraLeft_flangeLeft"), expected_left);
  ExpectMatrixNear(
    cfg.require<std::vector<std::vector<double>>>("tf_cameraRight_flangeRight"), expected_right);
  ExpectMatrixNear(cfg.require<std::vector<std::vector<double>>>("tf_body_head"), expected_head);

  cfg.set("tf_cameraLeft_flangeLeft[0]", expected_right[0]);
  cfg.set("tf_cameraLeft_flangeLeft[1]", expected_right[1]);
  cfg.set("tf_cameraLeft_flangeLeft[2]", expected_right[2]);
  cfg.set("tf_cameraLeft_flangeLeft[3]", expected_right[3]);
  ExpectMatrixNear(
    cfg.require<std::vector<std::vector<double>>>("tf_cameraLeft_flangeLeft"), expected_right);

  const auto matrix_left =
    cfg.require<std::vector<std::vector<double>>>("tf_cameraLeft_flangeLeft");
  const auto matrix_right =
    cfg.require<std::vector<std::vector<double>>>("tf_cameraRight_flangeRight");
  const auto matrix_head = cfg.require<std::vector<std::vector<double>>>("tf_body_head");
  ExpectMatrixNear(matrix_left, expected_right);
  ExpectMatrixNear(matrix_right, expected_right);
  ExpectMatrixNear(matrix_head, expected_head);

  cfg.save();
  WheelConfig saved_once(cfg_path.string());
  ExpectMatrixNear(
    saved_once.require<std::vector<std::vector<double>>>("tf_cameraLeft_flangeLeft"),
    expected_right);
  ExpectMatrixNear(
    saved_once.require<std::vector<std::vector<double>>>("tf_cameraRight_flangeRight"),
    expected_right);
  ExpectMatrixNear(
    saved_once.require<std::vector<std::vector<double>>>("tf_body_head"), expected_head);
  cfg.set("tf_cameraLeft_flangeLeft[0][1]", 0.1);
  cfg.set("tf_cameraLeft_flangeLeft[0][2]", 0.2);

  EXPECT_NEAR(cfg.require<double>("tf_cameraLeft_flangeLeft[0][1]"), 0.1, 1e-9);
  EXPECT_NEAR(cfg.require<double>("tf_cameraLeft_flangeLeft[0][2]"), 0.2, 1e-9);

  cfg.save();
  WheelConfig reloaded(cfg_path.string());
  EXPECT_NEAR(reloaded.require<double>("tf_cameraLeft_flangeLeft[0][1]"), 0.1, 1e-9);
  EXPECT_NEAR(reloaded.require<double>("tf_cameraLeft_flangeLeft[0][2]"), 0.2, 1e-9);
}

TEST(WheelConfigTest, CameraConfigReadWrite)
{
  const TempConfigFile temp_config("camera.yaml");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  // NOTE: 当前 C++ 解析器会把 YAML 中看起来像数字的字符串推断成数值，
  // 所以这里先不对初始的 camera_*_serial 做 require<std::string>() 断言。
  EXPECT_EQ(cfg.require<std::string>("camera_parameters.camera_head_type"), "D435");
  EXPECT_EQ(cfg.require<std::string>("camera_parameters.camera_left_type"), "D405");
  EXPECT_EQ(cfg.require<std::string>("camera_parameters.camera_right_type"), "D405");

  // 以下用法是错误的，因为初始的 camera_*_serial 在 YAML 中被解析成了数字，
  // 所以 require<std::string>() 会抛出 ConfigTypeError。
  EXPECT_THROW(cfg.require<std::string>("camera_parameters.camera_head_serial"), ConfigTypeError);
  EXPECT_THROW(cfg.require<std::string>("camera_parameters.camera_left_serial"), ConfigTypeError);
  EXPECT_THROW(cfg.require<std::string>("camera_parameters.camera_right_serial"), ConfigTypeError);

  // 但可以用 require<int>() 或 require<int64_t>() 正确读取这些值。
  // NOTE: 推荐直接用 int64_t 来读取这些序列号，因为它们可能超过 int 的范围。
  EXPECT_EQ(cfg.require<int64_t>("camera_parameters.camera_head_serial"), 243322070725);
  EXPECT_EQ(cfg.require<int64_t>("camera_parameters.camera_left_serial"), 230322273425);
  EXPECT_EQ(cfg.require<int64_t>("camera_parameters.camera_right_serial"), 230322273511);
  // 这里使用int会溢出！
  EXPECT_NE(cfg.require<int>("camera_parameters.camera_head_serial"), 243322070725);
  EXPECT_NE(cfg.require<int>("camera_parameters.camera_left_serial"), 230322273425);
  EXPECT_NE(cfg.require<int>("camera_parameters.camera_right_serial"), 230322273511);

  cfg.set("camera_parameters.camera_head_serial", std::string("cam_13456789"));
  cfg.set("camera_parameters.camera_head_type", std::string("D475"));

  EXPECT_EQ(cfg.require<std::string>("camera_parameters.camera_head_serial"), "cam_13456789");
  EXPECT_EQ(cfg.require<std::string>("camera_parameters.camera_head_type"), "D475");

  cfg.save();
  WheelConfig reloaded(cfg_path.string());
  EXPECT_EQ(reloaded.require<std::string>("camera_parameters.camera_head_serial"), "cam_13456789");
  EXPECT_EQ(reloaded.require<std::string>("camera_parameters.camera_head_type"), "D475");
}

TEST(WheelConfigTest, IoConfigRootList)
{
  const TempConfigFile temp_config("io.yaml");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.format(), "yaml");
  EXPECT_TRUE(cfg.getRoot().isArray());
  EXPECT_TRUE(cfg.require<wheel_utils::wheel_config::ConfigValue>("[0]").isObject());
  EXPECT_EQ(cfg.get<int>("[0].digital_output", -1), 0);
  EXPECT_FALSE(cfg.get<bool>("[0].value", true));
  EXPECT_TRUE(cfg.require<wheel_utils::wheel_config::ConfigValue>("[2]").isObject());
  EXPECT_EQ(cfg.get<int>("[2].group_output", -1), 0);
  EXPECT_EQ(cfg.require<std::vector<int>>("[2].value").size(), 2u);
  EXPECT_EQ(cfg.require<std::vector<int>>("[2].value")[0], 0);
  EXPECT_EQ(cfg.require<std::vector<int>>("[2].value")[1], 1);

  // NOTE: 以下2种都可以
  // cfg.set<std::vector<int>>("[3].value", {1,3,5,6});
  cfg.set("[3].value", std::vector<int>{1, 3, 5, 6});
  EXPECT_EQ(cfg.require<std::vector<int>>("[3].value").size(), 4u);
  EXPECT_EQ(cfg.require<std::vector<int>>("[3].value")[0], 1);
  EXPECT_EQ(cfg.require<std::vector<int>>("[3].value")[1], 3);
  EXPECT_EQ(cfg.require<std::vector<int>>("[3].value")[2], 5);
  EXPECT_EQ(cfg.require<std::vector<int>>("[3].value")[3], 6);

  cfg.set<bool>("[0].value", true);
  EXPECT_TRUE(cfg.require<bool>("[0].value"));

  cfg.save();
  WheelConfig reloaded(cfg_path.string());
  EXPECT_TRUE(reloaded.require<bool>("[0].value"));
}

TEST(WheelConfigTest, WaistZeroConfigReadWrite)
{
  const TempConfigFile temp_config("waist_zero.yaml");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.get<int64_t>("kinco.resolution", 0), 65536);
  EXPECT_EQ(cfg.get<int64_t>("kinco.zero", -1), 0);
  EXPECT_EQ(cfg.get<int64_t>("kinco.distance", 0), 400);
  EXPECT_EQ(cfg.get<int64_t>("zeroerr.resolution", 0), 524288);
  EXPECT_EQ(cfg.get<int64_t>("zeroerr.zero", 0), 262144);
  EXPECT_EQ(cfg.get<int64_t>("zeroerr.degree", 0), 60);

  cfg.set("zeroerr.degree", 55);
  EXPECT_EQ(cfg.require<int64_t>("zeroerr.degree"), 55);

  cfg.save();
  WheelConfig reloaded(cfg_path.string());
  EXPECT_EQ(reloaded.require<int64_t>("zeroerr.degree"), 55);
}

TEST(WheelConfigTest, TaskJsonReadWrite)
{
  const TempConfigFile temp_config("task.json");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.format(), "json");
  EXPECT_TRUE(cfg.getRoot().isObject());
  EXPECT_EQ(cfg.require<std::string>("current_task_info.task_name"), "test_task");
  EXPECT_EQ(
    cfg.require<std::string>("current_task_info.loaded_time"), "2025-12-15T18:12:54.589080");

  cfg.set("current_task_info.task_name", std::string("demo_task"));
  EXPECT_EQ(cfg.require<std::string>("current_task_info.task_name"), "demo_task");

  cfg.save();
  WheelConfig reloaded(cfg_path.string());
  EXPECT_EQ(reloaded.require<std::string>("current_task_info.task_name"), "demo_task");
}

TEST(WheelConfigTest, VrUdpJsonReadWrite)
{
  const TempConfigFile temp_config("vr_udp.json");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.require<std::string>("Network_config.VR_broadcast.IP"), "192.168.2.108");
  EXPECT_EQ(cfg.require<int64_t>("Network_config.VR_broadcast.Port"), 4032);
  EXPECT_EQ(cfg.require<std::string>("Network_config.VR_rev.IP"), "0.0.0.0");
  EXPECT_EQ(cfg.require<int64_t>("Network_config.VR_rev.Port"), 5015);
  EXPECT_EQ(cfg.require<int64_t>("Network_config.connect_fail_cnt"), 1);

  cfg.set("Network_config.connect_fail_cnt", 100);
  EXPECT_EQ(cfg.require<int64_t>("Network_config.connect_fail_cnt"), 100);
  EXPECT_THROW(cfg.set("Network_config.none_exist", 123), ConfigPathError);

  cfg.save();
  WheelConfig reloaded(cfg_path.string());
  EXPECT_EQ(reloaded.require<int64_t>("Network_config.connect_fail_cnt"), 100);
}

TEST(WheelConfigTest, ToolReadWrite)
{
  std::cout << "ToolReadWrite" << std::endl;
  const TempConfigFile temp_config("tools.yaml");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.format(), "yaml");
  EXPECT_TRUE(cfg.getRoot().isObject());

  // map under "tool"
  EXPECT_TRUE(cfg.require<wheel_utils::wheel_config::ConfigValue>("tool").isObject());
  EXPECT_EQ(cfg.require<std::string>("arm_name"), "jaka_vfa");

  auto tool = cfg.require<wheel_utils::wheel_config::ConfigValue>("tool");
  EXPECT_TRUE(tool.isObject());
  auto tool_obj = tool.asObject();
  auto size = tool_obj.size();
  EXPECT_EQ(size, 3u);

  auto tool_0 = cfg.require<std::vector<std::vector<double>>>("tool.t0");
  auto tool_0_new = cfg.require<ConfigValue>("tool.t0");
  EXPECT_FALSE(tool_0_new.isObject());
  EXPECT_TRUE(tool_0_new.isArray());

  const std::vector<std::vector<double>> expected_value = {
    {0,1,2,3,4,5,6},
    {0.1,0.2,0.3,0.4,0.5,0.6,0.7}
  };
  for (const auto & [key, value] : tool_obj) {
    // key must be string
    // std::cout << "key: " << key << std::endl;
    EXPECT_TRUE(value.isArray());
    const auto array = value.asArray();
    EXPECT_EQ(array.size(), 2u);
    EXPECT_TRUE(array[0].isArray());
    EXPECT_TRUE(array[1].isArray());

    std::string tool_key = "tool." + key;
    auto tool_value = cfg.require<std::vector<std::vector<double>>>(tool_key);
    std::vector<double> row_1 = tool_value[0];
    std::vector<double> row_2 = tool_value[1];
    EXPECT_EQ(row_1.size(), 7u);
    EXPECT_EQ(row_2.size(), 7u);
    ExpectMatrixNear(tool_value, expected_value);

    // const auto inner_array_0 = array[0].asArray();
    // EXPECT_EQ(inner_array_0.size(), 7u);
    // for (const auto & elem : inner_array_0) {
    //   std::cout << elem.as<double>() << " ";
    // }
  }

  const std::vector<std::vector<double>> set_values = {
    {6,5,4,3,2,1,0},
    {0.7,0.6,0.3,0.4,0.3,0.2,0.1}
  };

  ConfigValue::Object tool_obj_new;
  for (int i = 0; i < 5; ++i) {
    std::string tool_key = "t" + std::to_string(i);

    ConfigValue::Array set_tool;
    ConfigValue::Array tool_0_v0;
    ConfigValue::Array tool_0_v1;
    for (int i = 0; i < 7; ++i) {
      tool_0_v0.push_back(ConfigValue(static_cast<double>(set_values[0][i])));
      tool_0_v1.push_back(ConfigValue(static_cast<double>(set_values[1][i])));
    }
    set_tool.push_back(ConfigValue(tool_0_v0));
    set_tool.push_back(ConfigValue(tool_0_v1));
    tool_obj_new[tool_key] = ConfigValue(set_tool);
  }
  cfg.set("tool", ConfigValue(tool_obj_new));
  cfg.save();
  WheelConfig reloaded(cfg_path.string());

  auto reloated_tool = reloaded.require<wheel_utils::wheel_config::ConfigValue>("tool");
  EXPECT_TRUE(reloated_tool.isObject());
  EXPECT_EQ(reloated_tool.asObject().size(), 5u);
  ExpectMatrixNear(
    reloaded.require<std::vector<std::vector<double>>>("tool.t0"), set_values);
  EXPECT_TRUE(reloaded.require<std::string>("arm_name") == "jaka_vfa");
}

TEST(WheelConfigTest, EffectorConfig)
{
  std::cout << "EffectorConfig" << std::endl;
  const TempConfigFile temp_config("effector_config.yaml");
  const std::filesystem::path cfg_path = temp_config.path();
  WheelConfig cfg(cfg_path.string());

  EXPECT_EQ(cfg.format(), "yaml");
  EXPECT_TRUE(cfg.getRoot().isObject());

  auto effector_setup = cfg.require<wheel_utils::wheel_config::ConfigValue>("effector_setup");
  EXPECT_TRUE(effector_setup.isArray());
  const auto & effectors = effector_setup.asArray();
  ASSERT_EQ(effectors.size(), 2u);

  for (std::size_t i = 0; i < effectors.size(); ++i) {
    const auto effector_key = "effector_setup[" + std::to_string(i) + "]";
    ASSERT_TRUE(cfg.require<ConfigValue>(effector_key).isObject());

    const auto type = cfg.require<std::string>(effector_key + ".type");
    const auto driver = cfg.require<std::string>(effector_key + ".driver");
    const auto enable = cfg.require<bool>(effector_key + ".enable");

    std::cout << "  - type: \"" << type << "\"" << std::endl
              << "    driver: \"" << driver << "\"" << std::endl
              << "    enable: \"" << std::boolalpha << enable << "\"" << std::endl;
  }

  auto zhixing_limits = cfg.require<std::vector<int64_t>>("effector_setup[0].limits");
  EXPECT_EQ(zhixing_limits.size(), 2u);
  EXPECT_EQ(zhixing_limits[0], 0);
  EXPECT_EQ(zhixing_limits[1], 90);
}


int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
