#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <iostream>
#include <functional>

#include "lane_following/lane_angle.hpp"


class lane_publisher : public rclcpp::Node
{
public:
    lane_publisher() : Node("lane_publisher")
    {
        frame = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/image_raw",
            10,
            std::bind(&lane_publisher::call_frame, this, std::placeholders::_1)
        );

        steering_angle = this->create_publisher<std_msgs::msg::Float32>(
            "/lane_angle",
            10
        );

        RCLCPP_INFO(this->get_logger(), "Aci publisher basladi");
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr frame;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steering_angle;

    serit lane_system; // acı verisi kodundaki o herseyi calıstıran nesne 

    void call_frame(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        cv::Mat frame;

        try {
            frame = cv_bridge::toCvCopy(msg, "bgr8")->image;
        } catch (cv_bridge::Exception &e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge hata: %s", e.what());
            return;
        }

        cv::Mat output, canny;
        float angle = lane_system.process(frame, output, canny);

        std_msgs::msg::Float32 angle_msg;
        angle_msg.data = angle;
        steering_angle->publish(angle_msg);

        RCLCPP_INFO(this->get_logger(), "Aci: %.2f", angle);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<lane_publisher>());
    rclcpp::shutdown();
    return 0;
}
