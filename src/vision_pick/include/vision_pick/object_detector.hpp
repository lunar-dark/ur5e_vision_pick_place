#ifndef VISION_PICK__OBJECT_DETECTOR_HPP_
#define VISION_PICK__OBJECT_DETECTOR_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include <opencv2/core.hpp>

namespace vision_pick
{

struct ColorRange
{
    std::string name;
    cv::Scalar hsv_lower;
    cv::Scalar hsv_upper;
};

class ObjectDetector : public rclcpp::Node
{
public:
    ObjectDetector();

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;

    rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr det_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_img_pub_;

    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    sensor_msgs::msg::Image::SharedPtr latest_color_;
    sensor_msgs::msg::Image::SharedPtr latest_depth_;

    cv::Mat K_;
    cv::Mat K_inv_;
    bool K_valid_{false};

    std::string camera_frame_;
    std::string target_frame_;
    std::string depth_encoding_;
    std::vector<ColorRange> color_ranges_;
    int min_contour_area_{100};
    int morph_kernel_size_{3};
    bool publish_debug_{true};
    bool broadcast_tf_{true};
    std::string sort_axis_;
    double detect_rate_hz_{10.0};
    int max_depth_mm_{15000};
    double min_valid_depth_m_{0.1};

    rclcpp::TimerBase::SharedPtr detect_timer_;

    void color_callback(const sensor_msgs::msg::Image::SharedPtr msg);
    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg);
    void info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);

    void detect_loop();

    vision_msgs::msg::Detection2DArray detect(
        const cv::Mat & bgr,
        const cv::Mat & depth_img);

    cv::Point3d pixel_to_camera(int u, int v, double z_m);

    void load_color_ranges();
};

}  // namespace vision_pick

#endif  // VISION_PICK__OBJECT_DETECTOR_HPP_
