#include <algorithm>
#include <atomic>
#include <cstdio>
#include <functional>
#include <geometry_msgs/msg/detail/twist__struct.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mutex>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>

class SafeController : public rclcpp::Node {
public:
    SafeController() : Node("safe_controller") {
        cmd_pub_ =
            this->create_publisher<geometry_msgs::msg::Twist>("/diff_drive_controller/cmd_vel_unstamped", 10);

        std::lock_guard<std::mutex> lock(cmd_mutex_);
        target_cmd_ = std::make_shared<geometry_msgs::msg::Twist>();

        policy_cb_group_ = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        timer_cb_group_ = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        auto sub_opt = rclcpp::SubscriptionOptions();
        sub_opt.callback_group = policy_cb_group_;
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/rl_action", 10,
            std::bind(&SafeController::action_callback, this,
                      std::placeholders::_1),
            sub_opt);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&SafeController::timer_callback, this), timer_cb_group_);

        last_action_time_ = this->now();
    }

private:
    void action_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        target_cmd_->linear.x = msg->linear.x;
        target_cmd_->angular.z = msg->angular.z;
        last_action_time_ = this->now();
    }

    void timer_callback() {
        auto safe_cmd = geometry_msgs::msg::Twist();
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            auto now = this->now();
            double elapsed = (now - last_action_time_).seconds();
            // 0.5s 与底层 DiffDriveController 的 cmd_vel_timeout 对齐；
            // 训练心跳偶发 0.27s 间隔，0.2s 会误判失联导致误刹车。
            if (elapsed > 0.5) {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 1000,
                    "策略节点无响应(距离上次时间 %.2f 秒),强制刹车!", elapsed);
                safe_cmd.linear.x = 0.0;
                safe_cmd.angular.z = 0.0;
            } else {
                safe_cmd.linear.x =
                    std::clamp(target_cmd_->linear.x, -0.5, 0.5);
                safe_cmd.angular.z =
                    std::clamp(target_cmd_->angular.z, -1.0, 1.0);
            }
        }
        cmd_pub_->publish(safe_cmd);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<geometry_msgs::msg::Twist> target_cmd_;
    std::mutex cmd_mutex_;

    rclcpp::CallbackGroup::SharedPtr policy_cb_group_;
    rclcpp::CallbackGroup::SharedPtr timer_cb_group_;

    rclcpp::Time last_action_time_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SafeController>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
