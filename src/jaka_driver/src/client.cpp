#include <rclcpp/rclcpp.hpp>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <jaka_msgs/srv/move.hpp>

using namespace std;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    // Get two addends from terminal
    if (argc != 7)
    {
        RCLCPP_INFO(rclcpp::get_logger("linear_move_client"), "bbq0");
        return 1;
    }

    auto node = rclcpp::Node::make_shared("linear_move_client");
    auto client = node->create_client<jaka_msgs::srv::Move>("/jaka_driver/linear_move");
    auto request = make_shared<jaka_msgs::srv::Move::Request>();

    RCLCPP_INFO(rclcpp::get_logger("linear_move_client"), "bbq3");
    
    for (int i = 0; i <6; i++)
    {
        request->pose.push_back(atof(argv[i+1]));
    }
    // srv.request.pose[0] = -376.0;
    // ROS_INFO("bbq4");
    // srv.request.pose[1] = atof(argv[2]);
    // ROS_INFO("bbq5");
    // srv.request.pose[2] = atof(argv[3]);
    // srv.request.pose[3] = atof(argv[4]);
    // srv.request.pose[4] = atof(argv[5]);
    // srv.request.pose[5] = atof(argv[6]);
    request->mvvelo = 100;
    request->mvacc = 100;
	// srv.request.coord_mode=0;
	// srv.request.index=0;

    // Wait for the service to be available
    while (!client->wait_for_service(chrono::seconds(1)))
    {
        if (!rclcpp::ok())
        {
            RCLCPP_ERROR(rclcpp::get_logger("linear_move_client"), "Interrupted while waiting for the service. Exiting.");
            return 1;
        }
        RCLCPP_INFO(rclcpp::get_logger("linear_move_client"), "Waiting for service...");
    }

    // Send the service request asynchronously
    auto future = client->async_send_request(request);

    // Handle the response
    if (rclcpp::spin_until_future_complete(node, future) == rclcpp::FutureReturnCode::SUCCESS)
    {
        RCLCPP_INFO(rclcpp::get_logger("linear_move_client"), "SUCCESS!");
        RCLCPP_INFO(rclcpp::get_logger("linear_move_client"), "ret: %d", (int)future.get()->ret);
    }
    else
    {
        RCLCPP_INFO(rclcpp::get_logger("linear_move_client"), "bbq6");
        RCLCPP_ERROR(rclcpp::get_logger("linear_move_client"), "Failed to call service");
        return 1;
    }

    // Shutdown ROS 2
    rclcpp::shutdown();
    return 0;
}
