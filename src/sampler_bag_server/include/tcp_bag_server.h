#ifndef TCP_BAG_SERVER_H
#define TCP_BAG_SERVER_H



#include <atomic>
#include <boost/asio.hpp>
#include <chrono>
#include <filesystem>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using boost::asio::ip::tcp;
using json = nlohmann::json;

// Session 结构体，封装一次录制会话的所有资源
struct RecordingSession {
  std::shared_ptr<rosbag2_cpp::Writer> writer;
  std::mutex writer_mutex;
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subscriptions;
  std::atomic<bool> got_first_frame{false};
  std::shared_ptr<std::promise<void>> first_frame_promise;
  std::string storage_path;

  RecordingSession();
  ~RecordingSession();
};

class RecorderManager : public rclcpp::Node {
 public:
  RecorderManager();
  ~RecorderManager();

 private:
  std::pair<bool, std::string> startStorage(
      const std::string& storage_root,
      const std::vector<std::string>& requested_topics = {});

  std::pair<bool, std::string> stopStorage();

  void stopStorageInternal();

  static void topicCallback(std::shared_ptr<rclcpp::SerializedMessage> msg,
                            const std::string& topic_name,
                            std::shared_ptr<RecordingSession> session,
                            int64_t timestamp_ns);

  void runTcpServer(int port);

  void handleSession(tcp::socket socket);

  // 成员变量
  std::mutex action_mutex_;
  std::shared_ptr<RecordingSession> current_session_;
  std::thread tcp_thread_;
};

#endif  // TCP_BAG_SERVER_H
