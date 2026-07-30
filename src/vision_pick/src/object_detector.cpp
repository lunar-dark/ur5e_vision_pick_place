#include "vision_pick/object_detector.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <sstream>

#include "cv_bridge/cv_bridge.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "vision_msgs/msg/object_hypothesis_with_pose.hpp"

#include <opencv2/imgproc.hpp> // OpenCV image processing: cvtColor, inRange, findContours

namespace vision_pick
{

static std::mutex g_data_mutex;

ObjectDetector::ObjectDetector() : rclcpp::Node("object_detector")
{
    this->declare_parameter("camera_frame", camera_frame_);
    this->declare_parameter("target_frame", target_frame_);
    this->declare_parameter("min_contour_area", min_contour_area_);
    this->declare_parameter("morph_kernel_size", morph_kernel_size_);
    this->declare_parameter("max_depth_mm", max_depth_mm_);
    this->declare_parameter("min_valid_depth_m", min_valid_depth_m_);
    this->declare_parameter("publish_debug", publish_debug_);
    this->declare_parameter("broadcast_tf", broadcast_tf_);
    this->declare_parameter("sort_axis", sort_axis_);
    this->declare_parameter("detect_rate_hz", detect_rate_hz_);

    this->get_parameter("camera_frame", camera_frame_);
    this->get_parameter("target_frame", target_frame_);
    this->get_parameter("min_contour_area", min_contour_area_);
    this->get_parameter("morph_kernel_size", morph_kernel_size_);
    this->get_parameter("max_depth_mm", max_depth_mm_);
    this->get_parameter("min_valid_depth_m", min_valid_depth_m_);
    this->get_parameter("publish_debug", publish_debug_);
    this->get_parameter("broadcast_tf", broadcast_tf_);
    this->get_parameter("sort_axis", sort_axis_);
    this->get_parameter("detect_rate_hz", detect_rate_hz_);

    load_color_ranges();

    // QoS=1 for camera subscriptions: keep only the latest frame, skip stale frames
    color_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/standalone_depth_camera/image", 1,
        std::bind(&ObjectDetector::color_callback, this, std::placeholders::_1));

    depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/standalone_depth_camera/depth_image", 1,
        std::bind(&ObjectDetector::depth_callback, this, std::placeholders::_1));

    info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/standalone_depth_camera/camera_info", 1,
        std::bind(&ObjectDetector::info_callback, this, std::placeholders::_1));

    // Publish Detection2DArray: each detected cube ID + 3D pose
    det_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>(
        "/detected_objects", 10);

    // Publish debug image with annotated bounding boxes and coordinates
    debug_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "/detected_objects/debug_image", 10);

    // TransformBroadcaster for publishing cube1/cube2/cube3 TF frames
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    // TF buffer caching all known coordinate transforms
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    // TF listener subscribing to /tf and /tf_static, populating tf_buffer_
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Timer loop at detect_rate_hz_ (default 10Hz)
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / detect_rate_hz_));
    detect_timer_ = this->create_wall_timer(period, std::bind(&ObjectDetector::detect_loop, this));

    RCLCPP_INFO(
        this->get_logger(),
        "object_detector started: %zu color ranges, camera=%s target=%s rate=%.1f Hz",
        color_ranges_.size(), camera_frame_.c_str(), target_frame_.c_str(), detect_rate_hz_);
}

void ObjectDetector::load_color_ranges()
{
    // HSV color space is used instead of RGB because RGB is highly sensitive to lighting.
    // HSV separates color into three independent dimensions:
    // - H (hue, 0-180) - determines the color: red ~ 0/180, green ~ 60, blue ~ 120
    // - S (saturation, 0-255) - color purity: high for pure colors, low for grays
    // - V (value, 0-255) - brightness: high in well-lit areas, low in shadows

    color_ranges_.clear();
    std::vector<std::string> names;
    std::vector<int64_t> lower, upper;

    this->declare_parameter("color_names", std::vector<std::string>{});
    this->declare_parameter("color_hsv_lower", std::vector<int64_t>{});
    this->declare_parameter("color_hsv_upper", std::vector<int64_t>{});
    this->get_parameter("color_names", names);
    this->get_parameter("color_hsv_lower", lower);
    this->get_parameter("color_hsv_upper", upper);

    const size_t n = names.size();
    if (n == 0 || lower.size() != n * 3 || upper.size() != n * 3)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "color config invalid: n=%zu lower=%zu upper=%zu; using defaults",
            n, lower.size(), upper.size());
        color_ranges_ = {
            {"blue",  cv::Scalar(100, 100, 50), cv::Scalar(130, 255, 255)},
            {"red",   cv::Scalar(0,   100, 50), cv::Scalar(10,  255, 255)},
            {"green", cv::Scalar(40,  100, 50), cv::Scalar(80,  255, 255)},
        };
    }

    for (size_t i = 0; i < n; ++i)
    {
        ColorRange cr;
        cr.name = names[i];
        cr.hsv_lower = cv::Scalar(lower[i * 3 + 0], lower[i * 3 + 1], lower[i * 3 + 2]);
        cr.hsv_upper = cv::Scalar(upper[i * 3 + 0], upper[i * 3 + 1], upper[i * 3 + 2]);
        color_ranges_.push_back(cr);
    }
}

void ObjectDetector::color_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(g_data_mutex);
    latest_color_ = msg;
}

void ObjectDetector::depth_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(g_data_mutex);
    latest_depth_ = msg;
}

void ObjectDetector::info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    const double fx = msg->k[0];
    const double fy = msg->k[4];
    const double cx = msg->k[2];
    const double cy = msg->k[5];

    if (fx <= 0.0 || fy <= 0.0)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "CameraInfo has non-positive focal length; K not updated");
        return;
    }

    K_ = (cv::Mat_<double>(3, 3) << fx, 0.0, cx,
                                    0.0, fy, cy,
                                    0.0, 0.0, 1.0);
    cv::invert(K_, K_inv_, cv::DECOMP_SVD);
    K_valid_ = true;
}

void ObjectDetector::detect_loop()
{
    sensor_msgs::msg::Image::SharedPtr color_msg;
    sensor_msgs::msg::Image::SharedPtr depth_msg;
    {
        std::lock_guard<std::mutex> lock(g_data_mutex);
        color_msg = latest_color_;
        depth_msg = latest_depth_;
    }
    if (!color_msg || !depth_msg || !K_valid_)
    {
        return;
    }

    cv::Mat bgr, depth_img;
    try
    {
        bgr = cv_bridge::toCvShare(color_msg, "bgr8")->image;
        auto depth_ptr = cv_bridge::toCvCopy(depth_msg);
        depth_encoding_ = depth_ptr->encoding;
        depth_img = depth_ptr->image;
        
        if (depth_encoding_.empty())
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 10000,
                "Depth image has empty encoding");
            return;
        }
        RCLCPP_INFO_ONCE(this->get_logger(), "Depth image encoding: %s", depth_encoding_.c_str());
    }
    catch (const std::exception & e)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "cv_bridge conversion failed: %s", e.what());
        return;
    }

    if (bgr.empty() || depth_img.empty())
    {
        return;
    }

    cv::Mat debug = bgr.clone();
    auto detections = detect(bgr, depth_img);

    if (sort_axis_ == "x")
    {
        std::sort(detections.detections.begin(), detections.detections.end(),
            [](const vision_msgs::msg::Detection2D & a,
               const vision_msgs::msg::Detection2D & b)
            {
                if (a.results.empty() || b.results.empty()) return false;
                return a.results[0].pose.pose.position.x < b.results[0].pose.pose.position.x;
            });
    }
    else if (sort_axis_ == "y")
    {
        std::sort(detections.detections.begin(), detections.detections.end(),
            [](const vision_msgs::msg::Detection2D & a,
               const vision_msgs::msg::Detection2D & b)
            {
                if (a.results.empty() || b.results.empty()) return false;
                return a.results[0].pose.pose.position.y < b.results[0].pose.pose.position.y;
            });
    }
    else if (sort_axis_ == "z")
    {
        std::sort(detections.detections.begin(), detections.detections.end(),
            [](const vision_msgs::msg::Detection2D & a,
               const vision_msgs::msg::Detection2D & b)
            {
                if (a.results.empty() || b.results.empty()) return false;
                return a.results[0].pose.pose.position.z < b.results[0].pose.pose.position.z;
            });
    }

    for (size_t i = 0; i < detections.detections.size(); ++i)
    {
        detections.detections[i].id = "cube" + std::to_string(i + 1);
    }

    // Set header (timestamp + frame=world) and publish /detected_objects
    detections.header = color_msg->header;
    detections.header.frame_id = target_frame_;
    det_pub_->publish(detections);

    if (publish_debug_)
    {
        // Draw green bounding box + top-left label (ID + 3D coords), publish to /detected_objects/debug_image
        for (size_t i = 0; i < detections.detections.size(); ++i)
        {
            const auto & d = detections.detections[i];
            const int u = static_cast<int>(d.bbox.center.position.x);
            const int v = static_cast<int>(d.bbox.center.position.y);
            const int w = static_cast<int>(d.bbox.size_x);
            const int h = static_cast<int>(d.bbox.size_y);

            const int x1 = std::max(0, u - w / 2);
            const int y1 = std::max(0, v - h / 2);
            const int x2 = std::min(debug.cols - 1, u + w / 2);
            const int y2 = std::min(debug.rows - 1, v + h / 2);

            cv::rectangle(debug, cv::Point(x1, y1), cv::Point(x2, y2),
                          cv::Scalar(0, 255, 0), 2);

            std::string label = d.id;
            if (!d.results.empty())
            {
                const auto & p = d.results[0].pose.pose.position;
                std::ostringstream oss;
                oss.precision(2);
                oss << " (" << std::fixed << p.x << "," << p.y << "," << p.z << ")";
                label += oss.str();
            }
            cv::putText(debug, label, cv::Point(x1, std::max(15, y1 - 5)),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
        }

        debug_img_pub_->publish(*cv_bridge::CvImage(
            color_msg->header, "bgr8", debug).toImageMsg());
    }

    if (broadcast_tf_)
    {
        // Publish static TransformStamped (cubeN -> world) for each detection
        for (const auto & d : detections.detections)
        {
            if (d.results.empty()) continue;
            const auto & p = d.results[0].pose.pose.position;

            geometry_msgs::msg::TransformStamped t;
            t.header = detections.header;
            t.child_frame_id = d.id;
            t.transform.translation.x = p.x;
            t.transform.translation.y = p.y;
            t.transform.translation.z = p.z;
            t.transform.rotation.x = 0.0;
            t.transform.rotation.y = 0.0;
            t.transform.rotation.z = 0.0;
            t.transform.rotation.w = 1.0;
            tf_broadcaster_->sendTransform(t);
        }
    }
}

vision_msgs::msg::Detection2DArray ObjectDetector::detect(
    const cv::Mat & bgr,
    const cv::Mat & depth_img)
{
    vision_msgs::msg::Detection2DArray result;

    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

    const int k = std::max(1, morph_kernel_size_);
    cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_RECT, cv::Size(2 * k + 1, 2 * k + 1));

    for (const auto & cr : color_ranges_)
    {
        cv::Mat mask;
        if (cr.name == "red")
        {
            cv::Mat m1, m2;
            cv::inRange(hsv, cv::Scalar(0,   cr.hsv_lower[1], cr.hsv_lower[2]),
                            cv::Scalar(cr.hsv_upper[0], cr.hsv_upper[1], cr.hsv_upper[2]), m1);
            cv::inRange(hsv, cv::Scalar(170, cr.hsv_lower[1], cr.hsv_lower[2]),
                            cv::Scalar(180, cr.hsv_upper[1], cr.hsv_upper[2]), m2);
            mask = m1 | m2;
        }
        else
        {
            cv::inRange(hsv, cr.hsv_lower, cr.hsv_upper, mask);
        }

        cv::erode(mask, mask, kernel);
        cv::dilate(mask, mask, kernel);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        for (const auto & c : contours)
        {
            const double area = cv::contourArea(c);
            if (area < min_contour_area_)
            {
                continue;
            }

            cv::Moments m = cv::moments(c);
            if (m.m00 <= 0.0)
            {
                continue;
            }
            const int cx = static_cast<int>(m.m10 / m.m00);
            const int cy = static_cast<int>(m.m01 / m.m00);

            if (cx < 0 || cx >= depth_img.cols || cy < 0 || cy >= depth_img.rows)
            {
                continue;
            }

            double z_m = 0.0;
            if (depth_encoding_ == "16UC1" || depth_encoding_ == "mono16")
            {
                const uint16_t v = depth_img.at<uint16_t>(cy, cx);
                if (v == 0) continue;
                z_m = static_cast<double>(v) * 0.001;
            }
            else if (depth_encoding_ == "32FC1")
            {
                z_m = static_cast<double>(depth_img.at<float>(cy, cx));
            }
            else
            {
                continue;
            }
            if (z_m <= 0.0 || z_m * 1000.0 > max_depth_mm_ || z_m < min_valid_depth_m_)
            {
                continue;
            }

            cv::Point3d p_cam = pixel_to_camera(cx, cy, z_m);

            // Transform from camera frame to target_frame (world)
            geometry_msgs::msg::PointStamped pt_cam;
            pt_cam.header.stamp = this->now();
            pt_cam.header.frame_id = camera_frame_;
            pt_cam.point.x = p_cam.x;
            pt_cam.point.y = p_cam.y;
            pt_cam.point.z = p_cam.z;

            geometry_msgs::msg::PointStamped pt_target;
            try
            {
                pt_target = tf_buffer_->transform(pt_cam, target_frame_);
            }
            catch (const tf2::TransformException & ex)
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 5000,
                    "TF transform failed: %s", ex.what());
                continue;
            }

            cv::Rect bbox = cv::boundingRect(c);

            vision_msgs::msg::Detection2D det;
            det.id = cr.name;
            det.bbox.center.position.x = static_cast<double>(cx);
            det.bbox.center.position.y = static_cast<double>(cy);
            det.bbox.size_x = static_cast<double>(bbox.width);
            det.bbox.size_y = static_cast<double>(bbox.height);

            vision_msgs::msg::ObjectHypothesisWithPose hyp;
            hyp.hypothesis.class_id = cr.name;
            hyp.hypothesis.score = 1.0;
            hyp.pose.pose.position.x = pt_target.point.x;
            hyp.pose.pose.position.y = pt_target.point.y;
            hyp.pose.pose.position.z = pt_target.point.z - 0.025;
            hyp.pose.pose.orientation.x = 0.0;
            hyp.pose.pose.orientation.y = 0.0;
            hyp.pose.pose.orientation.z = 0.0;
            hyp.pose.pose.orientation.w = 1.0;
            det.results.push_back(hyp);
            
            result.detections.push_back(det);
        }
    }
    return result;
}

cv::Point3d ObjectDetector::pixel_to_camera(int u, int v, double z_m)
{
    cv::Mat uv1 = (cv::Mat_<double>(3, 1) << static_cast<double>(u),
                                              static_cast<double>(v),
                                              1.0);
    cv::Mat xyz = K_inv_ * uv1 * z_m;
    return cv::Point3d(xyz.at<double>(0), xyz.at<double>(1), xyz.at<double>(2));
}

}  // namespace vision_pick
