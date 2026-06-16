#include <atomic>
#include <chrono>
#include <filesystem>
#include <future>
#include <map>
#include <mutex>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/subscription_options.hpp>  // 引入订阅选项
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <vector>

#include "sampler_bag_server/srv/start_storage.hpp"
#include "sampler_bag_server/srv/stop_storage.hpp"

namespace fs = std::filesystem;

class RecorderManager : public rclcpp::Node {
 public:
  RecorderManager() : Node("recorder_manager"), is_recording_(false) {
    recording_callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    start_storage_service_ =
        this->create_service<sampler_bag_server::srv::StartStorage>(
            "start_storage",
            std::bind(&RecorderManager::handleStartStorage, this,
                      std::placeholders::_1, std::placeholders::_2));

    stop_storage_service_ =
        this->create_service<sampler_bag_server::srv::StopStorage>(
            "stop_storage",
            std::bind(&RecorderManager::handleStopStorage, this,
                      std::placeholders::_1, std::placeholders::_2));
  }

  ~RecorderManager() {
    if (is_recording_) stopStorage();
  }

 private:
  std::pair<bool, std::string> startStorage(
      const std::string& storage_root,
      const std::vector<std::string>& requested_topics = {}) {
    std::lock_guard<std::mutex> lock(action_mutex_);

    if (fs::exists(storage_root)) {
      RCLCPP_WARN(this->get_logger(), "Storage directory already exists: '%s'",
                  storage_root.c_str());
      return {false, "Directory " + storage_root + " already exists"};
    }

    auto all_topics_map = this->get_topic_names_and_types();
    if (all_topics_map.empty()) {
      RCLCPP_WARN(this->get_logger(), "No topics available");
      return {false, "No topics available"};
    }

    std::map<std::string, std::vector<std::string>> topics_map;
    if (!requested_topics.empty()) {
      for (const auto& topic_name : requested_topics) {
        if (all_topics_map.find(topic_name) != all_topics_map.end()) {
          topics_map[topic_name] = all_topics_map[topic_name];
        } else {
          RCLCPP_WARN(this->get_logger(), "Topic '%s' not found, skipping",
                      topic_name.c_str());
        }
      }
    }
    if (topics_map.empty()) {
      RCLCPP_ERROR(this->get_logger(), "No valid topics to record");
      return {false, "None of the requested topics are available"};
    }

    RCLCPP_INFO(this->get_logger(), "Recording %zu topics:", topics_map.size());
    for (const auto& [name, types] : topics_map) {
      RCLCPP_INFO(this->get_logger(), "  - %s", name.c_str());
    }

    try {
      fs::create_directories(fs::path(storage_root).parent_path());

      writer_ = std::make_unique<rosbag2_cpp::Writer>();
      rosbag2_storage::StorageOptions storage_opts;
      storage_opts.uri = storage_root;
      storage_opts.storage_id = "sqlite3";
      writer_->open(storage_opts);

      first_frame_promise_ = std::make_shared<std::promise<void>>();
      got_first_frame_ = false;

      rclcpp::QoS qos_override(10);
      qos_override.reliability(rclcpp::ReliabilityPolicy::BestEffort);
      qos_override.durability(rclcpp::DurabilityPolicy::Volatile);
      qos_override.history(rclcpp::HistoryPolicy::KeepLast);

      subscriptions_.clear();

      rclcpp::SubscriptionOptions sub_options;
      sub_options.callback_group = recording_callback_group_;

      for (const auto& [name, types] : topics_map) {
        rosbag2_storage::TopicMetadata tm;
        tm.name = name;
        tm.type = types[0];
        tm.serialization_format = "cdr";
        writer_->create_topic(tm);

        auto sub = this->create_generic_subscription(
            name, types[0], qos_override,
            [this, name](std::shared_ptr<rclcpp::SerializedMessage> msg) {
              this->topicCallback(msg, name);
            },
            sub_options);  // <--- 关键修改
        subscriptions_.push_back(sub);
      }

      is_recording_ = true;

      auto future = first_frame_promise_->get_future();
      if (future.wait_for(std::chrono::seconds(3)) ==
          std::future_status::ready) {
        return {true, "Recording started in " + storage_root};
      } else {
        RCLCPP_WARN(this->get_logger(), "Timeout waiting for first frame");
        return {true, "Recording started in " + storage_root +
                          " (timeout waiting for first frame)"};
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to start recording: %s",
                   e.what());
      stopStorageInternal();
      return {false, std::string("Error: ") + e.what()};
    }
  }

  std::pair<bool, std::string> stopStorage() {
    std::lock_guard<std::mutex> lock(action_mutex_);
    if (!is_recording_) {
      return {true, "Not currently recording"};
    }
    stopStorageInternal();
    return {true, "Stopped recording"};
  }

  void stopStorageInternal() {
    subscriptions_.clear();
    writer_.reset();  // 销毁 writer，关闭文件
    is_recording_ = false;
    got_first_frame_ = false;
  }

  void topicCallback(std::shared_ptr<rclcpp::SerializedMessage> msg,
                     const std::string& topic_name) {
    // std::lock_guard<std::mutex> lock(action_mutex_);

    if (!is_recording_ || !writer_) {
      return;
    }

    if (!got_first_frame_) {
      bool expected = false;
      if (got_first_frame_.compare_exchange_strong(expected, true)) {
        if (first_frame_promise_) first_frame_promise_->set_value();
      }
    }

    if (writer_) {
      auto bag_message =
          std::make_shared<rosbag2_storage::SerializedBagMessage>();
      bag_message->topic_name = topic_name;
      bag_message->time_stamp = this->now().nanoseconds();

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

        try {
          writer_->write(bag_message);
        } catch (const std::exception& e) {
          RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                "Failed to write message: %s", e.what());
        }
      } else {
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to allocate memory for bag message");
      }
    }
  }

  void handleStartStorage(
      const std::shared_ptr<sampler_bag_server::srv::StartStorage::Request>
          request,
      std::shared_ptr<sampler_bag_server::srv::StartStorage::Response>
          response) {
    auto [ok, msg] = startStorage(request->storage_root, request->topics);
    response->success = ok;
    response->message = msg;
  }

  void handleStopStorage(
      const std::shared_ptr<sampler_bag_server::srv::StopStorage::Request>
          request,
      std::shared_ptr<sampler_bag_server::srv::StopStorage::Response>
          response) {
    (void)request;
    auto [ok, msg] = stopStorage();
    response->success = ok;
    response->message = msg;
  }

  std::mutex action_mutex_;
  bool is_recording_;
  std::atomic<bool> got_first_frame_;
  std::shared_ptr<std::promise<void>> first_frame_promise_;

  std::unique_ptr<rosbag2_cpp::Writer> writer_;
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subscriptions_;

  rclcpp::CallbackGroup::SharedPtr recording_callback_group_;

  rclcpp::Service<sampler_bag_server::srv::StartStorage>::SharedPtr
      start_storage_service_;
  rclcpp::Service<sampler_bag_server::srv::StopStorage>::SharedPtr
      stop_storage_service_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RecorderManager>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}