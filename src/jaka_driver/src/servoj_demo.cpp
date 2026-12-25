#include <rclcpp/rclcpp.hpp>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <jaka_msgs/srv/servo_move_enable.hpp>
#include <jaka_msgs/srv/servo_move.hpp>

using namespace std;

int main(int argc, char *argv[])
{
    setlocale(LC_ALL, "");
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("client_test");
    auto servo_move_enable_client = node->create_client<jaka_msgs::srv::ServoMoveEnable>("/jaka_driver/servo_move_enable");
    auto servo_j_client = node->create_client<jaka_msgs::srv::ServoMove>("/jaka_driver/servo_j");

    // Waiting for service to be available
    while (!servo_move_enable_client->wait_for_service(chrono::seconds(1)) ||
           !servo_j_client->wait_for_service(chrono::seconds(1))) 
    {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("client_test"), "Interrupted while waiting for the service. Exiting.");
            return 1;
        }
        RCLCPP_INFO(rclcpp::get_logger("client_test"), "Waiting for service...");
    }
    RCLCPP_INFO(rclcpp::get_logger("client_test"), "Services found! Enabling servo mode..." );

    auto enable_state = make_shared<jaka_msgs::srv::ServoMoveEnable::Request>();
    enable_state->enable = true;
    auto future_enable = servo_move_enable_client->async_send_request(enable_state);

    if (rclcpp::spin_until_future_complete(node, future_enable) == rclcpp::FutureReturnCode::SUCCESS &&
        future_enable.get()->ret == 1)
    {
        RCLCPP_INFO(rclcpp::get_logger("client_test"), "Servo mode enabled!");
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("client_test"), "Failed to enable servo mode");
        return 1;
    }

    this_thread::sleep_for(chrono::seconds(1));

    auto servo_pose = make_shared<jaka_msgs::srv::ServoMove::Request>();
    float pose[6] = {0.001, 0, 0, 0, 0, 0.001};
    for (int i =0; i < 6; i++)
    {
        servo_pose->pose.push_back(pose[i]);
    } 

    bool ok = true;
    for (int i = 0; i < 200; i++)
    {
        auto future_servo_j = servo_j_client->async_send_request(servo_pose);
        if (rclcpp::spin_until_future_complete(node, future_servo_j) == rclcpp::FutureReturnCode::SUCCESS) {
            auto result = future_servo_j.get();
            if (result->ret != 1) {
                RCLCPP_ERROR(node->get_logger(), "%s", result->message.c_str());
                ok = false;
                break;
            }  // Wait for the result
            cout << "Servo move attempt: " << i + 1 << " - ret " << result->ret << ", " << result->message << endl;
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("client_test"), "Failed to execute servo move on attempt %d", (i+1));
            ok = false;
            break;
        }
    }

    enable_state->enable = false;
    auto disable = servo_move_enable_client->async_send_request(enable_state);
    if (rclcpp::spin_until_future_complete(node, disable) != rclcpp::FutureReturnCode::SUCCESS ||
        disable.get()->ret != 1) {
        RCLCPP_ERROR(node->get_logger(), "Servo exit unconfirmed");
        ok = false;
    }
    rclcpp::shutdown();
    return ok ? 0 : 1;
}
