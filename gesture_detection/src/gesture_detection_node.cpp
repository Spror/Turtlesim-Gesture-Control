#include "gesture_detection/gesture_detection_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cstdint>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include "gesture_detection/core/camera_control.hpp"
#include "gesture_detection/core/color_bounds.hpp"
#include "gesture_detection/core/convexity_defects_detector.hpp"
#include "gesture_detection/core/landmark_detector.hpp"
#include "gesture_detection/core/region_of_interest.hpp"

using namespace std::chrono_literals;

namespace gesture_detection {

using core::toColorBound;
using core::toRegionOfInterest;

namespace {

// How often to look for a new frame. Looking is cheap, and a short period adds little latency.
constexpr auto kPollPeriod = 5ms;
constexpr auto kNoFrameWarningDelay = 1s;

std::unique_ptr<core::GestureDetector> makeDetector(
    const std::string& name,
    const std::shared_ptr<const core::HandDetector>& hand_detector,
    const bool draw_debug_image) {
    if (name == "landmarks") {
        const auto share = ament_index_cpp::get_package_share_directory("gesture_detection");
        return std::make_unique<core::LandmarkDetector>(share + "/models", draw_debug_image);
    }
    if (name == "convexity_defects") {
        return std::make_unique<core::ConvexityDefectsDetector>(hand_detector, draw_debug_image);
    }
    throw std::invalid_argument(
        "Invalid 'detector' parameter: expected 'landmarks' or "
        "'convexity_defects', got '" +
        name + "'");
}

}  // namespace

GestureDetectionNode::GestureDetectionNode(const rclcpp::NodeOptions& options,
                                           std::shared_ptr<core::FrameSource> frame_source)
    : Node("gesture_detection", options) {
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    const auto detector_name = declare_parameter<std::string>("detector", "landmarks", read_only);
    declare_parameter<std::vector<int64_t>>("lower_bound", {0, 0, 0});
    declare_parameter<std::vector<int64_t>>("upper_bound", {255, 255, 255});
    declare_parameter<std::vector<double>>("region_of_interest", {0.0, 0.0, 1.0, 1.0});
    declare_parameter<int64_t>("camera_index", 0);
    declare_parameter<bool>("show_debug_windows", true);
    show_debug_windows_ = get_parameter("show_debug_windows").as_bool();

    const auto [lower, lower_error] = toColorBound(get_parameter("lower_bound").as_integer_array());
    if (!lower) {
        throw std::invalid_argument("Invalid 'lower_bound' parameter: " + lower_error);
    }
    const auto [upper, upper_error] = toColorBound(get_parameter("upper_bound").as_integer_array());
    if (!upper) {
        throw std::invalid_argument("Invalid 'upper_bound' parameter: " + upper_error);
    }

    const auto [region, region_error] =
        toRegionOfInterest(get_parameter("region_of_interest").as_double_array());
    if (!region) {
        throw std::invalid_argument("Invalid 'region_of_interest' parameter: " + region_error);
    }
    region_of_interest_ = *region;

    if (!frame_source) {
        frame_source = std::make_shared<core::CameraControl>(
            static_cast<int>(get_parameter("camera_index").as_int()));
    }
    if (!frame_source->isOpened()) {
        throw std::runtime_error("Camera opening failure");
    }

    hand_detector_ = std::make_shared<core::HandDetector>(*lower, *upper);
    detector_ = makeDetector(detector_name, hand_detector_, show_debug_windows_);
    publisher_ = create_publisher<gesture_interfaces::msg::Gesture>("gesture", 10);

    param_callback_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
            return parametersCallback(parameters);
        });

    RCLCPP_INFO(get_logger(), "Detector: %s", detector_name.c_str());
    RCLCPP_INFO(get_logger(), "Initial lower_bound: [%.0f, %.0f, %.0f]", (*lower)[0],
                (*lower)[1], (*lower)[2]);
    RCLCPP_INFO(get_logger(), "Initial upper_bound: [%.0f, %.0f, %.0f]", (*upper)[0],
                (*upper)[1], (*upper)[2]);

    frame_grabber_ = std::make_unique<core::FrameGrabber>(std::move(frame_source));
    last_frame_time_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(kPollPeriod, [this] { processLatestFrame(); });
}

void GestureDetectionNode::processLatestFrame() {
    const auto captured = frame_grabber_->takeLatest();
    const auto steady_now = std::chrono::steady_clock::now();
    if (!captured) {
        if (steady_now - last_frame_time_ > kNoFrameWarningDelay) {
            RCLCPP_WARN(get_logger(), "No frame from the camera for 1 s");
            last_frame_time_ = steady_now;  // repeat the warning once per delay
        }
        return;
    }
    last_frame_time_ = steady_now;
    // The camera thread uses the steady clock; convert to ROS time through the frame's age
    const rclcpp::Time stamp = now() - rclcpp::Duration(steady_now - captured->captured_at);
    const cv::Mat& frame = captured->image;

    const cv::Rect region = core::toPixels(region_of_interest_, frame.size());
    const auto result = detector_->detect(frame(region));

    gesture_interfaces::msg::Gesture message;
    message.header.stamp = stamp;
    message.hand_detected = result.hand_detected;
    message.fingers = static_cast<uint8_t>(result.gesture);
    RCLCPP_DEBUG(get_logger(), "Publishing: fingers=%u hand=%d",
                 static_cast<unsigned>(message.fingers), message.hand_detected);
    publisher_->publish(message);

    if (show_debug_windows_) {
        cv::Mat camera_view = frame.clone();
        cv::rectangle(camera_view, region, cv::Scalar(0, 255, 0), 2);
        cv::imshow("Camera view", camera_view);
        if (!result.debug_image.empty()) {
            cv::imshow("Processed view", result.debug_image);
        }
        cv::waitKey(1);
    }
}

rcl_interfaces::msg::SetParametersResult GestureDetectionNode::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    // Validate everything first so a rejected batch leaves the node unchanged.
    std::optional<cv::Scalar> new_lower;
    std::optional<cv::Scalar> new_upper;
    std::optional<cv::Rect2d> new_region;

    for (const auto& param : parameters) {
        const auto& name = param.get_name();
        if (name == "region_of_interest") {
            if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                result.successful = false;
                result.reason = "'region_of_interest' must be a double array";
                return result;
            }
            const auto [region, error] = toRegionOfInterest(param.as_double_array());
            if (!region) {
                result.successful = false;
                result.reason = "Invalid 'region_of_interest': " + error;
                return result;
            }
            new_region = region;
            continue;
        }
        if (name != "lower_bound" && name != "upper_bound") {
            continue;  // not ours (e.g. use_sim_time) - let rclcpp handle it
        }
        if (param.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
            result.successful = false;
            result.reason = "'" + name + "' must be an integer array";
            return result;
        }

        const auto [bound, error] = toColorBound(param.as_integer_array());
        if (!bound) {
            result.successful = false;
            result.reason = "Invalid '" + name + "': " + error;
            return result;
        }
        (name == "lower_bound" ? new_lower : new_upper) = bound;
    }

    if (new_lower) {
        hand_detector_->setLowerBound(*new_lower);
        RCLCPP_INFO(get_logger(), "Updated lower_bound [%.0f, %.0f, %.0f]", (*new_lower)[0],
                    (*new_lower)[1], (*new_lower)[2]);
    }
    if (new_upper) {
        hand_detector_->setUpperBound(*new_upper);
        RCLCPP_INFO(get_logger(), "Updated upper_bound [%.0f, %.0f, %.0f]", (*new_upper)[0],
                    (*new_upper)[1], (*new_upper)[2]);
    }
    if (new_region) {
        region_of_interest_ = *new_region;
        RCLCPP_INFO(get_logger(), "Updated region_of_interest [%.2f, %.2f, %.2f, %.2f]",
                    new_region->x, new_region->y, new_region->width, new_region->height);
    }

    return result;
}

}  // namespace gesture_detection
