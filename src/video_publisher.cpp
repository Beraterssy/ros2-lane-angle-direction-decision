/* Bu kod, video üzerinden elde edilen açı verisinin hesaplanabilmesi için
 ROS2’ye gerekli yol videosunu publish eden bir ROS2 node’udur.*/


#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>


class VideoPublisher : public rclcpp::Node
{
public:
    VideoPublisher() : Node("video_publisher")
    {
        pub_ = this->create_publisher<sensor_msgs::msg::Image>(
            "/camera/image_raw", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(33),
            std::bind(&VideoPublisher::timerCallback, this));

        video_.open("videonun Bilgisayardaki pathı ");//videonun bilisayardaki konumu bu kısıma girilir

        if (!video_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "Video acilamadi!");
        } else {
            RCLCPP_INFO(this->get_logger(), "Video publisher baslatildi");
        }
    }

private:
    void timerCallback()
    {
        cv::Mat frame;
        if (!video_.read(frame)) {
            RCLCPP_WARN(this->get_logger(), "Video bitti");
            video_.set(cv::CAP_PROP_POS_FRAMES, 0);
            return;
        }

        auto msg = cv_bridge::CvImage(
            std_msgs::msg::Header(), "bgr8", frame).toImageMsg();

        pub_->publish(*msg);
    }

    cv::VideoCapture video_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VideoPublisher>());
    rclcpp::shutdown();
    return 0;
}
