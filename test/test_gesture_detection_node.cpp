#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "gesture_detection/GestureDetection.hpp"
#include "test_utils.hpp"

using namespace std::chrono_literals;
using namespace test_utils;
using std_msgs::msg::UInt8;

// ---------------------------------------------------------------- toColorBound

TEST(ToColorBound, AcceptsThreeValuesInRange) {
    std::string error;
    const auto bound = toColorBound({0, 128, 255}, error);
    ASSERT_TRUE(bound.has_value());
    EXPECT_EQ(*bound, cv::Scalar(0, 128, 255));
    EXPECT_TRUE(error.empty());
}

TEST(ToColorBound, RejectsWrongSize) {
    std::string error;
    EXPECT_FALSE(toColorBound({1, 2}, error).has_value());
    EXPECT_EQ(error, "expected exactly 3 values, got 2");
    EXPECT_FALSE(toColorBound({1, 2, 3, 4}, error).has_value());
    EXPECT_EQ(error, "expected exactly 3 values, got 4");
    EXPECT_FALSE(toColorBound({}, error).has_value());
}

TEST(ToColorBound, RejectsOutOfRangeValues) {
    std::string error;
    EXPECT_FALSE(toColorBound({0, 0, 256}, error).has_value());
    EXPECT_EQ(error, "values must be in range [0, 255]");
    EXPECT_FALSE(toColorBound({-1, 0, 0}, error).has_value());
}

// ---------------------------------------------------------------- node fixture

namespace {

std::vector<int64_t> toVec(const cv::Scalar& s) {
    return {static_cast<int64_t>(s[0]), static_cast<int64_t>(s[1]), static_cast<int64_t>(s[2])};
}

rclcpp::NodeOptions headlessOptions(std::vector<rclcpp::Parameter> extra = {}) {
    std::vector<rclcpp::Parameter> params{
        {"show_debug_windows", false},
        {"lower_bound", toVec(kSkinLower)},
        {"upper_bound", toVec(kSkinUpper)},
    };
    params.insert(params.end(), extra.begin(), extra.end());
    return rclcpp::NodeOptions().parameter_overrides(params);
}

class GestureDetectionNodeTest : public ::testing::Test {
protected:
    // A node fed with `frames`, plus a subscriber collecting everything it publishes.
    void start(const std::vector<cv::Mat>& frames) {
        camera_ = std::make_shared<CameraControl>(writeImageSequence(dir_, frames));
        node_ = std::make_shared<GestureDetection>(headlessOptions(), camera_);
        listener_ = std::make_shared<rclcpp::Node>("test_listener");
        sub_ = listener_->create_subscription<UInt8>(
            "gesture_topic", 10, [this](const UInt8& msg) { received_.push_back(msg.data); });
        executor_.add_node(node_);
        executor_.add_node(listener_);
    }

    // Spins until `count` messages arrived or the timeout expired.
    void spinUntilReceived(size_t count, std::chrono::milliseconds timeout = 5s) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (received_.size() < count && std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some(10ms);
        }
    }

    void spinFor(std::chrono::milliseconds duration) {
        const auto deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some(10ms);
        }
    }

    void TearDown() override {
        if (node_) executor_.remove_node(node_);
        if (listener_) executor_.remove_node(listener_);
    }

    TempDir dir_;
    std::shared_ptr<CameraControl> camera_;
    std::shared_ptr<GestureDetection> node_;
    rclcpp::Node::SharedPtr listener_;
    rclcpp::Subscription<UInt8>::SharedPtr sub_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::vector<uint8_t> received_;
};

}  // namespace

// ---------------------------------------------------------------- construction

TEST(GestureDetectionNode, DeclaresParametersWithValues) {
    TempDir dir;
    auto camera = std::make_shared<CameraControl>(writeImageSequence(dir, {makeHand(1)}));
    auto node = std::make_shared<GestureDetection>(headlessOptions(), camera);

    EXPECT_EQ(node->get_parameter("lower_bound").as_integer_array(), toVec(kSkinLower));
    EXPECT_EQ(node->get_parameter("upper_bound").as_integer_array(), toVec(kSkinUpper));
    EXPECT_EQ(node->get_parameter("camera_index").as_int(), 0);
    EXPECT_FALSE(node->get_parameter("show_debug_windows").as_bool());
}

TEST(GestureDetectionNode, DefaultParameterValues) {
    TempDir dir;
    auto camera = std::make_shared<CameraControl>(writeImageSequence(dir, {makeHand(1)}));
    auto node = std::make_shared<GestureDetection>(rclcpp::NodeOptions(), camera);

    EXPECT_EQ(node->get_parameter("lower_bound").as_integer_array(),
              (std::vector<int64_t>{0, 0, 0}));
    EXPECT_EQ(node->get_parameter("upper_bound").as_integer_array(),
              (std::vector<int64_t>{255, 255, 255}));
    EXPECT_TRUE(node->get_parameter("show_debug_windows").as_bool());
}

TEST(GestureDetectionNode, InvalidLowerBoundAtStartupThrows) {
    TempDir dir;
    auto camera = std::make_shared<CameraControl>(writeImageSequence(dir, {makeHand(1)}));
    const auto options = headlessOptions({{"lower_bound", std::vector<int64_t>{0, 0}}});
    try {
        GestureDetection node(options, camera);
        FAIL() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& e) {
        EXPECT_STREQ(e.what(),
                     "Invalid 'lower_bound' parameter: expected exactly 3 values, got 2");
    }
}

TEST(GestureDetectionNode, InvalidUpperBoundAtStartupThrows) {
    TempDir dir;
    auto camera = std::make_shared<CameraControl>(writeImageSequence(dir, {makeHand(1)}));
    const auto options = headlessOptions({{"upper_bound", std::vector<int64_t>{0, 0, 300}}});
    try {
        GestureDetection node(options, camera);
        FAIL() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& e) {
        EXPECT_STREQ(e.what(), "Invalid 'upper_bound' parameter: values must be in range [0, 255]");
    }
}

TEST(GestureDetectionNode, UnopenedCameraThrows) {
    auto camera = std::make_shared<CameraControl>(std::string("/nonexistent/%03d.png"));
    EXPECT_THROW(GestureDetection(headlessOptions(), camera), std::runtime_error);
}

TEST(GestureDetectionNode, MissingCameraIndexThrows) {
    // No camera injected: the node opens `camera_index`, which does not exist
    const auto options = headlessOptions({{"camera_index", int64_t{99}}});
    try {
        GestureDetection node(options);
        FAIL() << "expected std::runtime_error";
    } catch (const std::runtime_error& e) {
        EXPECT_STREQ(e.what(), "Camera opening failure");
    }
}

// ---------------------------------------------------------------- publishing

TEST_F(GestureDetectionNodeTest, PublishesFingerCountForEachFrame) {
    start({makeHand(1), makeHand(3), makeHand(5), makeHand(0), makeHand(2)});
    spinUntilReceived(5);
    EXPECT_EQ(received_, (std::vector<uint8_t>{1, 3, 5, 0, 2}));
}

TEST_F(GestureDetectionNodeTest, StopsPublishingWhenFramesRunOut) {
    // Regression: an empty frame used to reach cv::imshow and crash the node
    start({makeHand(4)});
    spinUntilReceived(1);
    spinFor(200ms);  // ~10 timer ticks, all with empty frames
    EXPECT_EQ(received_, (std::vector<uint8_t>{4}));
}

// ---------------------------------------------------------------- runtime parameters

TEST_F(GestureDetectionNodeTest, ValidBoundUpdateIsApplied) {
    start({makeHand(2), makeHand(2)});
    spinUntilReceived(1);
    ASSERT_EQ(received_.back(), 2);

    // Cr lower bound above the skin tone (162): the hand is no longer detected
    const auto result = node_->set_parameter({"lower_bound", std::vector<int64_t>{0, 200, 0}});
    EXPECT_TRUE(result.successful) << result.reason;
    EXPECT_EQ(node_->get_parameter("lower_bound").as_integer_array(),
              (std::vector<int64_t>{0, 200, 0}));

    spinUntilReceived(2);
    ASSERT_EQ(received_.size(), 2u);
    EXPECT_EQ(received_.back(), 0);
}

TEST_F(GestureDetectionNodeTest, ValidUpperBoundUpdateIsApplied) {
    start({makeHand(2), makeHand(2)});
    spinUntilReceived(1);
    ASSERT_EQ(received_.back(), 2);

    // Y upper bound below the skin tone (173): the hand is no longer detected
    const auto result = node_->set_parameter({"upper_bound", std::vector<int64_t>{100, 255, 255}});
    EXPECT_TRUE(result.successful) << result.reason;

    spinUntilReceived(2);
    ASSERT_EQ(received_.size(), 2u);
    EXPECT_EQ(received_.back(), 0);
}

TEST_F(GestureDetectionNodeTest, InvalidBoundUpdateIsRejected) {
    start({makeHand(1)});

    auto result = node_->set_parameter({"lower_bound", std::vector<int64_t>{1, 2}});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(result.reason, "Invalid 'lower_bound': expected exactly 3 values, got 2");

    result = node_->set_parameter({"upper_bound", std::vector<int64_t>{0, 0, 999}});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(result.reason, "Invalid 'upper_bound': values must be in range [0, 255]");

    // Values are unchanged
    EXPECT_EQ(node_->get_parameter("lower_bound").as_integer_array(), toVec(kSkinLower));
    EXPECT_EQ(node_->get_parameter("upper_bound").as_integer_array(), toVec(kSkinUpper));
}

TEST_F(GestureDetectionNodeTest, WrongParameterTypeIsRejected) {
    start({makeHand(1)});
    const auto result = node_->set_parameter({"lower_bound", std::string("0,0,0")});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(node_->get_parameter("lower_bound").as_integer_array(), toVec(kSkinLower));
}

TEST_F(GestureDetectionNodeTest, BatchWithOneInvalidValueChangesNothing) {
    start({makeHand(1)});
    const auto result = node_->set_parameters_atomically({
        {"lower_bound", std::vector<int64_t>{10, 10, 10}},
        {"upper_bound", std::vector<int64_t>{0, 0, 999}},
    });
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(node_->get_parameter("lower_bound").as_integer_array(), toVec(kSkinLower));
}

TEST_F(GestureDetectionNodeTest, UnrelatedParametersAreAccepted) {
    // Regression: every parameter except the bounds used to be rejected
    start({makeHand(1)});
    const auto result = node_->set_parameter({"use_sim_time", false});
    EXPECT_TRUE(result.successful) << result.reason;
}

// ---------------------------------------------------------------- main

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
