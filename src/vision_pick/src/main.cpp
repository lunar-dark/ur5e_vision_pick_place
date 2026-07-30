#include "vision_pick/object_detector.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<vision_pick::ObjectDetector>());
    rclcpp::shutdown();
    return 0;
}
