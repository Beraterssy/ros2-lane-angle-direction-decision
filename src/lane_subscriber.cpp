#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

class lane_subscriber : public rclcpp::Node
{
public:
    lane_subscriber() : Node("lane_subscriber")
    {
       
        //Gelen acı verisine göre daha hızlı yanıt vermek icin qos kullandım
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
                       .best_effort()
                       .durability_volatile();

        angle = this->create_subscription<std_msgs::msg::Float32>(
            "/lane_angle",
            qos,
            std::bind(&lane_subscriber::angleCallback, this, std::placeholders::_1)
        );

        RCLCPP_INFO(this->get_logger(), "Lane subscriber baslatildi");
    }

private:
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr angle;
    void angleCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
    float steering_angle = msg->data;  


	// Videodan gelen acı verisine göre aracın yönünü belirleyen kod blogu
    if (steering_angle > 85.0 && steering_angle < 95.0)
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 50,
            "DUZ | %.2f", steering_angle);
    }
    else if (steering_angle >= 95.0 && steering_angle < 120.0)
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 50,
            "HAFIF SAG | %.2f", steering_angle);
    }
    else if (steering_angle >= 120.0)
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 50,
            "SAG | %.2f", steering_angle);
    }
    else if (steering_angle <= 85.0 && steering_angle > 60.0)
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 50,
            "HAFIF SOL | %.2f", steering_angle);
    }
    else
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 50,
            "SOL | %.2f", steering_angle);
    }
}


};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<lane_subscriber>());
    rclcpp::shutdown();
    return 0;
}
