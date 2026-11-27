#include "space_panda_link/space_panda_link.hpp"
#include <condition_variable>

namespace space_panda_link
{
  // --- Set Reference
  bool SpacePandaLink::set_reference() {
    RCLCPP_INFO(this->get_logger(), "Setting reference...");
    while (rclcpp::ok() && !shutting_down_) {
      // Try to get current tf of ft_frame for both follower and leader
      auto leader_tf_opt = get_current_tf("world", leader_tf_prefix_+"ft_frame");
      auto follower_tf_opt = get_current_tf("world", follower_tf_prefix_+"tool0");
      if (leader_tf_opt.has_value() && follower_tf_opt.has_value()) {
        leader_reference_ = leader_tf_opt.value();
        follower_reference_ = follower_tf_opt.value();
        publish_static_tf("world", "leader_reference", leader_reference_);
        publish_static_tf("world", "follower_reference", follower_reference_);
        RCLCPP_INFO(this->get_logger(), "Successfully set reference.");
        return true;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
  }

  bool SpacePandaLink::start_follower_admittance() {
    while (rclcpp::ok() && !shutting_down_ &&
        !follower_admittance_start_client_->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_INFO(this->get_logger(), "Waiting for follower start_admittance_pose_servo...");
    }
    if (!rclcpp::ok() || shutting_down_) {return false;}

    // Keep a late successful response from leaving an abandoned controller running.
    struct StartResult {
      std::mutex mutex;
      std::condition_variable received;
      StartAdmittancePoseServo::Response::SharedPtr response;
      bool abandoned = false;
    };
    auto result = std::make_shared<StartResult>();
    auto completion = std::make_shared<std::promise<void>>();
    admittance_start_completion_ = completion->get_future().share();
    auto stop_client = follower_admittance_stop_client_;
    auto logger = this->get_logger();
    follower_admittance_start_client_->async_send_request(
        std::make_shared<StartAdmittancePoseServo::Request>(admittance_config_),
        [result, completion, stop_client, logger](rclcpp::Client<StartAdmittancePoseServo>::SharedFuture future) {
          std::lock_guard<std::mutex> lock(result->mutex);
          result->response = future.get();
          if (result->abandoned && result->response->success) {
            RCLCPP_WARN(logger, "Stopping follower admittance after a late start response.");
            stop_client->async_send_request(std::make_shared<Trigger::Request>(),
                [completion, logger](rclcpp::Client<Trigger>::SharedFuture stopped) {
                  const auto response = stopped.get();
                  if (!response->success) {
                    RCLCPP_ERROR(logger, "Late admittance stop failed: %s", response->message.c_str());
                  }
                  completion->set_value();
                });
          } else {
            completion->set_value();
          }
          result->received.notify_one();
        });
    std::unique_lock<std::mutex> lock(result->mutex);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    // Once sent, settle this request before shutdown can tear down communication.
    while (!result->response && rclcpp::ok() &&
        std::chrono::steady_clock::now() < deadline) {
      result->received.wait_for(lock, std::chrono::milliseconds(100));
    }
    if (!result->response) {
      result->abandoned = true;
      RCLCPP_ERROR(this->get_logger(), "Follower admittance start interrupted or timed out.");
      return false;
    }
    if (!result->response->success) {
      RCLCPP_ERROR(this->get_logger(), "Follower admittance start rejected: %s",
          result->response->message.c_str());
      return false;
    }
    follower_admittance_active_ = true;
    RCLCPP_INFO(this->get_logger(), "Follower admittance pose servo started.");
    return true;
  }

  bool SpacePandaLink::stop_follower_admittance() {
    // Also drain an abandoned start and its cleanup before restarting or exiting.
    if (admittance_start_completion_.valid() &&
        admittance_start_completion_.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(this->get_logger(), "Follower admittance start is unresolved; controller state is unknown.");
      return false;
    }
    if (!follower_admittance_active_) {return true;}
    if (!follower_admittance_stop_client_->wait_for_service(std::chrono::seconds(2))) {
      RCLCPP_ERROR(this->get_logger(), "Follower admittance stop service unavailable; controller may still be active.");
      return false;
    }
    auto future = follower_admittance_stop_client_->async_send_request(
        std::make_shared<Trigger::Request>());
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      follower_admittance_stop_client_->remove_pending_request(future);
      RCLCPP_ERROR(this->get_logger(), "Follower admittance stop timed out; controller may still be active.");
      return false;
    }
    const auto response = future.get();
    if (!response->success) {
      RCLCPP_ERROR(this->get_logger(), "Follower admittance stop rejected: %s", response->message.c_str());
      return false;
    }
    follower_admittance_active_ = false;
    RCLCPP_INFO(this->get_logger(), "Follower admittance pose servo stopped.");
    return true;
  }

}  // namespace space_panda_link
