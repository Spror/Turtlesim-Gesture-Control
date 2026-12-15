#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "gesture_detection/gesture_detection_node.hpp"
#include "test_utils.hpp"

using namespace std::chrono_literals;
using namespace test_utils;
using gesture_detection::GestureDetectionNode;
using GestureMsg = gesture_interfaces::msg::Gesture;

// ---------------------------------------------------------------- node fixture

namespace {

std::vector<int64_t> toVec(const cv::Scalar& s) {
    return {static_cast<int64_t>(s[0]), static_cast<int64_t>(s[1]), static_cast<int64_t>(s[2])};
}

rclcpp::NodeOptions headlessOptions(std::vector<rclcpp::Parameter> extra = {}) {
    std::vector<rclcpp::Parameter> params{
        {"show_debug_windows", false},
        {"detector", "convexity_defects"},  // the drawn hands only work with this one
        {"lower_bound", toVec(kSkinLower)},
        {"upper_bound", toVec(kSkinUpper)},
    };
    params.insert(params.end(), extra.begin(), extra.end());
    return rclcpp::NodeOptions().parameter_overrides(params);
}

class GestureDetectionNodeTest : public ::testing::Test {
protected:
    // A node whose camera shows `frame`, plus a subscriber collecting everything it publishes.
    void start(const cv::Mat& frame) {
        camera_ = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{frame});
        node_ = std::make_shared<GestureDetectionNode>(headlessOptions(), camera_);
        listener_ = std::make_shared<rclcpp::Node>("test_listener");
        sub_ = listener_->create_subscription<GestureMsg>(
            "gesture", 10, [this](const GestureMsg& msg) {
                received_.push_back(msg.fingers);
                hand_detected_.push_back(msg.hand_detected);
                stamps_.emplace_back(msg.header.stamp);
            });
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

    // Shows the next frame and waits for its result. One at a time, because the node
    // skips frames that it has no time for.
    void showFrame(const cv::Mat& frame) {
        const size_t count = received_.size() + 1;
        camera_->addFrame(frame);
        spinUntilReceived(count);
    }

    void spinFor(std::chrono::milliseconds duration) {
        const auto deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some(10ms);
        }
    }

    void TearDown() override {
        if (node_)
            executor_.remove_node(node_);
        if (listener_)
            executor_.remove_node(listener_);
    }

    std::shared_ptr<FakeFrameSource> camera_;
    std::shared_ptr<GestureDetectionNode> node_;
    rclcpp::Node::SharedPtr listener_;
    rclcpp::Subscription<GestureMsg>::SharedPtr sub_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::vector<uint8_t> received_;  // fingers
    std::vector<bool> hand_detected_;
    std::vector<rclcpp::Time> stamps_;
};

}  // namespace

// ---------------------------------------------------------------- construction

TEST(GestureDetectionNode, DeclaresParametersWithValues) {
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{makeHand(1)});
    auto node = std::make_shared<GestureDetectionNode>(headlessOptions(), camera);

    EXPECT_EQ(node->get_parameter("lower_bound").as_integer_array(), toVec(kSkinLower));
    EXPECT_EQ(node->get_parameter("upper_bound").as_integer_array(), toVec(kSkinUpper));
    EXPECT_EQ(node->get_parameter("camera_index").as_int(), 0);
    EXPECT_FALSE(node->get_parameter("show_debug_windows").as_bool());
}

TEST(GestureDetectionNode, DefaultParameterValues) {
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{makeHand(1)});
    auto node = std::make_shared<GestureDetectionNode>(rclcpp::NodeOptions(), camera);

    EXPECT_EQ(node->get_parameter("lower_bound").as_integer_array(),
              (std::vector<int64_t>{0, 0, 0}));
    EXPECT_EQ(node->get_parameter("upper_bound").as_integer_array(),
              (std::vector<int64_t>{255, 255, 255}));
    EXPECT_TRUE(node->get_parameter("show_debug_windows").as_bool());
}

TEST(GestureDetectionNode, InvalidLowerBoundAtStartupThrows) {
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{makeHand(1)});
    const auto options = headlessOptions({{"lower_bound", std::vector<int64_t>{0, 0}}});
    try {
        GestureDetectionNode node(options, camera);
        FAIL() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& e) {
        EXPECT_STREQ(e.what(), "Invalid 'lower_bound' parameter: expected exactly 3 values, got 2");
    }
}

TEST(GestureDetectionNode, InvalidUpperBoundAtStartupThrows) {
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{makeHand(1)});
    const auto options = headlessOptions({{"upper_bound", std::vector<int64_t>{0, 0, 300}}});
    try {
        GestureDetectionNode node(options, camera);
        FAIL() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& e) {
        EXPECT_STREQ(e.what(), "Invalid 'upper_bound' parameter: values must be in range [0, 255]");
    }
}

TEST(GestureDetectionNode, InvalidRegionOfInterestAtStartupThrows) {
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{makeHand(1)});
    const auto options =
        headlessOptions({{"region_of_interest", std::vector<double>{0.0, 0.0, 0.0, 1.0}}});
    EXPECT_THROW(GestureDetectionNode(options, camera), std::invalid_argument);
}

TEST(GestureDetectionNode, UnopenedCameraThrows) {
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{}, /*opened=*/false);
    EXPECT_THROW(GestureDetectionNode(headlessOptions(), camera), std::runtime_error);
}

TEST(GestureDetectionNode, MissingCameraIndexThrows) {
    // No camera injected: the node opens `camera_index`, which does not exist
    const auto options = headlessOptions({{"camera_index", int64_t{99}}});
    try {
        GestureDetectionNode node(options);
        FAIL() << "expected std::runtime_error";
    } catch (const std::runtime_error& e) {
        EXPECT_STREQ(e.what(), "Camera opening failure");
    }
}

TEST(GestureDetectionNode, UsesLandmarksByDefault) {
    // Also checks that the installed models are found and load
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{blankFrame()});
    const auto options =
        rclcpp::NodeOptions().append_parameter_override("show_debug_windows", false);
    GestureDetectionNode node(options, camera);
    EXPECT_EQ(node.get_parameter("detector").as_string(), "landmarks");
    EXPECT_FALSE(node.set_parameter({"detector", "convexity_defects"}).successful);
}

TEST(GestureDetectionNode, UnknownDetectorThrows) {
    auto camera = std::make_shared<FakeFrameSource>(std::vector<cv::Mat>{blankFrame()});
    EXPECT_THROW(GestureDetectionNode(headlessOptions({{"detector", "magic"}}), camera),
                 std::invalid_argument);
}

// ---------------------------------------------------------------- publishing

TEST_F(GestureDetectionNodeTest, PublishesFingerCountForEachFrame) {
    start(makeHand(1));
    spinUntilReceived(1);
    for (const int fingers : {3, 5, 0, 2}) {
        showFrame(makeHand(fingers));
    }
    EXPECT_EQ(received_, (std::vector<uint8_t>{1, 3, 5, 0, 2}));
    // The fist (0 fingers) is still a detected hand
    EXPECT_EQ(hand_detected_, (std::vector<bool>{true, true, true, true, true}));
}

TEST_F(GestureDetectionNodeTest, EmptySceneIsNotAHand) {
    start(blankFrame());
    spinUntilReceived(1);
    ASSERT_EQ(received_.size(), 1u);
    EXPECT_EQ(received_[0], 0);
    EXPECT_FALSE(hand_detected_[0]);
}

TEST_F(GestureDetectionNodeTest, StopsPublishingWhenFramesRunOut) {
    // Regression: an empty frame used to reach cv::imshow and crash the node
    start(makeHand(4));
    spinUntilReceived(1);
    spinFor(200ms);  // many timer ticks without a new frame
    EXPECT_EQ(received_, (std::vector<uint8_t>{4}));
}

TEST_F(GestureDetectionNodeTest, StampIsTheCaptureTime) {
    start(makeHand(1));
    const auto before = node_->now();
    std::this_thread::sleep_for(300ms);  // captured meanwhile, but processed only afterwards
    const auto after = node_->now();
    spinUntilReceived(1);
    ASSERT_EQ(stamps_.size(), 1u);
    EXPECT_LT(stamps_[0].nanoseconds(), after.nanoseconds());
    EXPECT_LT(stamps_[0] - before, rclcpp::Duration(200ms));
}

// ---------------------------------------------------------------- runtime parameters

TEST_F(GestureDetectionNodeTest, ValidBoundUpdateIsApplied) {
    start(makeHand(2));
    spinUntilReceived(1);
    ASSERT_EQ(received_.back(), 2);

    // Cr lower bound above the skin tone (162): the hand is no longer detected
    const auto result = node_->set_parameter({"lower_bound", std::vector<int64_t>{0, 200, 0}});
    EXPECT_TRUE(result.successful) << result.reason;
    EXPECT_EQ(node_->get_parameter("lower_bound").as_integer_array(),
              (std::vector<int64_t>{0, 200, 0}));

    showFrame(makeHand(2));
    ASSERT_EQ(received_.size(), 2u);
    EXPECT_EQ(received_.back(), 0);
}

TEST_F(GestureDetectionNodeTest, ValidUpperBoundUpdateIsApplied) {
    start(makeHand(2));
    spinUntilReceived(1);
    ASSERT_EQ(received_.back(), 2);

    // Y upper bound below the skin tone (173): the hand is no longer detected
    const auto result = node_->set_parameter({"upper_bound", std::vector<int64_t>{100, 255, 255}});
    EXPECT_TRUE(result.successful) << result.reason;

    showFrame(makeHand(2));
    ASSERT_EQ(received_.size(), 2u);
    EXPECT_EQ(received_.back(), 0);
}

TEST_F(GestureDetectionNodeTest, InvalidBoundUpdateIsRejected) {
    start(makeHand(1));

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
    start(makeHand(1));
    const auto result = node_->set_parameter({"lower_bound", std::string("0,0,0")});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(node_->get_parameter("lower_bound").as_integer_array(), toVec(kSkinLower));
}

TEST_F(GestureDetectionNodeTest, BatchWithOneInvalidValueChangesNothing) {
    start(makeHand(1));
    const auto result = node_->set_parameters_atomically({
        {"lower_bound", std::vector<int64_t>{10, 10, 10}},
        {"upper_bound", std::vector<int64_t>{0, 0, 999}},
    });
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(node_->get_parameter("lower_bound").as_integer_array(), toVec(kSkinLower));
}

TEST_F(GestureDetectionNodeTest, RegionOfInterestKeepsTheFaceOut) {
    // A face larger than the hand wins over it unless the region leaves it out
    cv::Mat frame = makeHand(3, 22, 60, 70.0, {480, 330});
    cv::ellipse(frame, {140, 200}, {120, 160}, 0, 0, 360, kSkinBgr, cv::FILLED);
    start(frame);
    spinUntilReceived(1);
    ASSERT_EQ(received_.back(), 0);

    const auto result =
        node_->set_parameter({"region_of_interest", std::vector<double>{0.5, 0.0, 0.5, 1.0}});
    EXPECT_TRUE(result.successful) << result.reason;

    showFrame(frame);
    ASSERT_EQ(received_.size(), 2u);
    EXPECT_EQ(received_.back(), 3);
}

TEST_F(GestureDetectionNodeTest, InvalidRegionOfInterestUpdateIsRejected) {
    start(makeHand(1));
    auto result =
        node_->set_parameter({"region_of_interest", std::vector<double>{0.6, 0.0, 0.5, 1.0}});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(result.reason, "Invalid 'region_of_interest': region must lie inside the frame");

    result = node_->set_parameter({"region_of_interest", std::string("left")});
    EXPECT_FALSE(result.successful);
}

TEST_F(GestureDetectionNodeTest, UnrelatedParametersAreAccepted) {
    // Regression: every parameter except the bounds used to be rejected
    start(makeHand(1));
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
