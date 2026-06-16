#include "tcp_bag_server.h"

#include <rcutils/allocator.h>
#include <rcutils/types/uint8_array.h>

#include <cstring>
#include <iostream>

namespace fs = std::filesystem;
using boost::asio::ip::tcp;
using json = nlohmann::json;

static auto g_logger = rclcpp::get_logger("tcp_bag_server");

// RecordingSession 实现
RecordingSession::RecordingSession()
    : first_frame_promise(std::make_shared<std::promise<void>>()) {}

RecordingSession::~RecordingSession() {
  RCLCPP_INFO(g_logger, "RecordingSession destroyed for: %s",
              storage_path.c_str());
}

// RecorderManager 实现
RecorderManager::RecorderManager() : Node("recorder_manager") {
  tcp_thread_ = std::thread(&RecorderManager::runTcpServer, this, 19789);
  RCLCPP_INFO(this->get_logger(), "Recorder TCP Service started on port 19789");
}

RecorderManager::~RecorderManager() {
  stopStorage();
  if (tcp_thread_.joinable()) tcp_thread_.detach();
}

std::pair<bool, std::string> RecorderManager::startStorage(
    const std::string& storage_root,
    const std::vector<std::string>& requested_topics) {
  std::lock_guard<std::mutex> lock(action_mutex_);

  if (current_session_) {
    RCLCPP_WARN(this->get_logger(),
                "Already recording, stopping previous session first");
    stopStorageInternal();
  }

  if (fs::exists(storage_root)) {
    RCLCPP_WARN(this->get_logger(),
                "Storage directory already exists: '%s'", storage_root.c_str());
    return {false, "Directory " + storage_root + " already exists"};
  }

  auto all_topics_map = this->get_topic_names_and_types();
  if (all_topics_map.empty()) {
    RCLCPP_WARN(this->get_logger(), "No topics available in the system");
    return {false, "No topics available"};
  }

  std::map<std::string, std::vector<std::string>> topics_map;
  if (!requested_topics.empty()) {
    RCLCPP_INFO(this->get_logger(),
                "Recording requested topics (%zu topics specified)",
                requested_topics.size());
    for (const auto& topic_name : requested_topics) {
      if (all_topics_map.find(topic_name) != all_topics_map.end()) {
        topics_map[topic_name] = all_topics_map[topic_name];
      } else {
        RCLCPP_WARN(this->get_logger(),
                    "Requested topic '%s' not found, skipping",
                    topic_name.c_str());
      }
    }
  }
  if (topics_map.empty()) {
    RCLCPP_ERROR(this->get_logger(),
                 "No valid topics to record after filtering");
    return {false, "None of the requested topics are available"};
  }

  RCLCPP_INFO(this->get_logger(), "Will record %zu topics to: %s",
              topics_map.size(), storage_root.c_str());
  for (const auto& [name, types] : topics_map) {
    RCLCPP_INFO(this->get_logger(), "  - %s (type: %s)", name.c_str(),
                types[0].c_str());
  }

  try {
    current_session_ = std::make_shared<RecordingSession>();
    current_session_->storage_path = storage_root;

    fs::create_directories(fs::path(storage_root).parent_path());

    current_session_->writer = std::make_shared<rosbag2_cpp::Writer>();
    rosbag2_storage::StorageOptions storage_opts;
    storage_opts.uri = storage_root;
    storage_opts.storage_id = "sqlite3";

    current_session_->writer->open(storage_opts);

    rclcpp::QoS qos_override(10);
    qos_override.reliability(rclcpp::ReliabilityPolicy::BestEffort);
    qos_override.durability(rclcpp::DurabilityPolicy::Volatile);
    qos_override.history(rclcpp::HistoryPolicy::KeepLast);

    auto session = current_session_;
    auto clock = std::make_shared<rclcpp::Clock>();

    for (const auto& [name, types] : topics_map) {
      rosbag2_storage::TopicMetadata tm;
      tm.name = name;
      tm.type = types[0];
      tm.serialization_format = "cdr";
      current_session_->writer->create_topic(tm);

      auto sub = this->create_generic_subscription(
          name, types[0], qos_override,
          [name, session,
           clock](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            RecorderManager::topicCallback(msg, name, session,
                                           clock->now().nanoseconds());
          });
      current_session_->subscriptions.push_back(sub);
    }

    auto future = current_session_->first_frame_promise->get_future();

    if (future.wait_for(std::chrono::seconds(3)) == std::future_status::ready) {
      RCLCPP_INFO(this->get_logger(),
                  "First frame received, recording is active");
      return {true, "Recording started in " + storage_root +
                        " (First frame received)"};
    } else {
      RCLCPP_WARN(this->get_logger(),
                  "Timeout waiting for first frame, but recording is active");
      return {true, "Recording started in " + storage_root +
                        " (Timeout waiting for first frame, but active)"};
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to start recording: %s",
                 e.what());
    stopStorageInternal();
    return {false, std::string("Error: ") + e.what()};
  }
}

std::pair<bool, std::string> RecorderManager::stopStorage() {
  std::lock_guard<std::mutex> lock(action_mutex_);
  if (!current_session_) {
    RCLCPP_WARN(g_logger, "Not currently recording, nothing to stop");
    return {true, "Not currently recording"};
  }
  stopStorageInternal();
  return {true, "Stopped recording"};
}

void RecorderManager::stopStorageInternal() {
  if (!current_session_) return;

  RCLCPP_INFO(g_logger, "Stopping recording, cleaning up %zu subscriptions",
              current_session_->subscriptions.size());

  current_session_->subscriptions.clear();
  current_session_.reset();
}

void RecorderManager::topicCallback(
    std::shared_ptr<rclcpp::SerializedMessage> msg,
    const std::string& topic_name, std::shared_ptr<RecordingSession> session,
    int64_t timestamp_ns) {
  if (!session || !session->writer) {
    return;
  }

  if (!session->got_first_frame) {
    bool expected = false;
    if (session->got_first_frame.compare_exchange_strong(expected, true)) {
      if (session->first_frame_promise) {
        try {
          session->first_frame_promise->set_value();
          RCLCPP_INFO(g_logger, "First frame received on topic: %s",
                      topic_name.c_str());
        } catch (const std::future_error&) {
        }
      }
    }
  }

  try {
    auto bag_message =
        std::make_shared<rosbag2_storage::SerializedBagMessage>();
    bag_message->topic_name = topic_name;
    bag_message->time_stamp = timestamp_ns;

    const auto& rcl_msg = msg->get_rcl_serialized_message();

    auto payload = std::shared_ptr<rcutils_uint8_array_t>(
        new rcutils_uint8_array_t, [](rcutils_uint8_array_t* ptr) {
          if (ptr) {
            auto _ = rcutils_uint8_array_fini(ptr);
            delete ptr;
          }
        });

    *payload = rcutils_get_zero_initialized_uint8_array();

    rcutils_allocator_t allocator = rcutils_get_default_allocator();

    if (rcutils_uint8_array_init(payload.get(), rcl_msg.buffer_length,
                                 &allocator) == RCUTILS_RET_OK) {
      std::memcpy(payload->buffer, rcl_msg.buffer, rcl_msg.buffer_length);
      payload->buffer_length = rcl_msg.buffer_length;

      bag_message->serialized_data = payload;

      {
        std::lock_guard<std::mutex> lock(session->writer_mutex);
        session->writer->write(bag_message);
      }
    } else {
      RCLCPP_ERROR(g_logger,
                   "Failed to allocate memory for bag message serialization");
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(g_logger, "Error writing message for topic %s: %s",
                 topic_name.c_str(), e.what());
  }
}

void RecorderManager::runTcpServer(int port) {
  boost::asio::io_context io_context;
  tcp::acceptor acceptor(io_context, tcp::endpoint(tcp::v4(), port));
  RCLCPP_INFO(g_logger, "TCP server listening on port %d", port);
  while (rclcpp::ok()) {
    try {
      tcp::socket socket(io_context);
      acceptor.accept(socket);
      std::thread(&RecorderManager::handleSession, this, std::move(socket))
          .detach();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(g_logger, "Accept error: %s", e.what());
    }
  }
}

void RecorderManager::handleSession(tcp::socket socket) {
  try {
    char data[4096] = {0};
    boost::system::error_code error;
    size_t length = socket.read_some(boost::asio::buffer(data), error);
    if (error) {
      RCLCPP_WARN(g_logger, "Failed to read from TCP socket: %s",
                  error.message().c_str());
      return;
    }

    json req = json::parse(std::string(data, length));
    std::string cmd = req.value("command", "");

    json resp;
    auto dispatch = [&](const char* label, std::pair<bool, std::string> result) {
      resp["success"] = result.first;
      resp["message"] = result.second;
      RCLCPP_INFO(g_logger, "%s: success=%d, msg='%s'",
                  label, result.first, result.second.c_str());
    };

    if (cmd == "startStorage") {
      std::string path = req.value("storage_root", "");
      std::vector<std::string> topics;
      if (req.contains("topics") && req["topics"].is_array()) {
        for (const auto& topic : req["topics"]) {
          if (topic.is_string()) topics.push_back(topic.get<std::string>());
        }
      }
      dispatch("startStorage", startStorage(path, topics));
    } else if (cmd == "stopStorage") {
      dispatch("stopStorage", stopStorage());
    } else {
      RCLCPP_WARN(g_logger, "Unknown command received: '%s'", cmd.c_str());
      resp["success"] = false;
      resp["message"] = "Unknown command";
    }

    std::string resp_str = resp.dump();
    boost::asio::write(socket, boost::asio::buffer(resp_str));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(g_logger, "TCP session error: %s", e.what());
  }
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  RCLCPP_INFO(g_logger, "Starting ROS2 Bag TCP Server");

  auto node = std::make_shared<RecorderManager>();
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
