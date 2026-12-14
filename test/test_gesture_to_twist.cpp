#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <vector>
#include "gesture_detection/GestureToTwist.hpp"

using namespace std::chrono_literals;
using geometry_msgs::msg::Twist;
using gesture_to_twist::fromFingerCount;
using gesture_to_twist::toTwist;
using std_msgs::msg::UInt8;

namespace {

bool isStop(const Twist& t) {
    return t.linear.x == 0.0 && t.linear.y == 0.0 && t.linear.z == 0.0 && t.angular.x == 0.0 &&
           t.angular.y == 0.0 && t.angular.z == 0.0;
}

}  // namespace

// ---------------------------------------------------------------- mapping

TEST(ToTwist, StopGestures) {
    EXPECT_TRUE(isStop(toTwist(Gesture::No_gesture, 2.0, 1.5)));
    EXPECT_TRUE(isStop(toTwist(Gesture::Five, 2.0, 1.5)));
}

TEST(ToTwist, ForwardAndBackward) {
    const auto forward = toTwist(Gesture::One, 2.0, 1.5);
    EXPECT_DOUBLE_EQ(forward.linear.x, 2.0);
    EXPECT_DOUBLE_EQ(forward.angular.z, 0.0);

    const auto backward = toTwist(Gesture::Four, 2.0, 1.5);
    EXPECT_DOUBLE_EQ(backward.linear.x, -2.0);
    EXPECT_DOUBLE_EQ(backward.angular.z, 0.0);
}

TEST(ToTwist, RotateLeftAndRight) {
    const auto left = toTwist(Gesture::Two, 2.0, 1.5);
    EXPECT_DOUBLE_EQ(left.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(left.angular.z, 1.5);

    const auto right = toTwist(Gesture::Three, 2.0, 1.5);
    EXPECT_DOUBLE_EQ(right.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(right.angular.z, -1.5);
}

TEST(FromFingerCount, ValidAndInvalidValues) {
    EXPECT_EQ(fromFingerCount(0), Gesture::No_gesture);
    EXPECT_EQ(fromFingerCount(3), Gesture::Three);
    EXPECT_EQ(fromFingerCount(5), Gesture::Five);
    EXPECT_EQ(fromFingerCount(6), Gesture::No_gesture);
    EXPECT_EQ(fromFingerCount(255), Gesture::No_gesture);
}

// ---------------------------------------------------------------- node

class GestureToTwistNodeTest : public ::testing::Test {
protected:
    void start(std::vector<rclcpp::Parameter> params = {}) {
        node_ = std::make_shared<GestureToTwist>(
            rclcpp::NodeOptions().parameter_overrides(std::move(params)));
        helper_ = std::make_shared<rclcpp::Node>("test_helper");
        pub_ = helper_->create_publisher<UInt8>("gesture_topic", 10);
        sub_ = helper_->create_subscription<Twist>(
            "cmd_vel", 10, [this](const Twist& msg) { received_.push_back(msg); });
        executor_.add_node(node_);
        executor_.add_node(helper_);
        // Let discovery connect the publisher and the subscriptions
        spinUntil([this] { return pub_->get_subscription_count() > 0 &&
                                  sub_->get_publisher_count() > 0; });
    }

    template <typename Pred>
    void spinUntil(Pred pred, std::chrono::milliseconds timeout = 5s) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!pred() && std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some(10ms);
        }
    }

    void spinFor(std::chrono::milliseconds duration) {
        spinUntil([] { return false; }, duration);
    }

    void sendGesture(uint8_t fingers) {
        UInt8 msg;
        msg.data = fingers;
        pub_->publish(msg);
    }

    void TearDown() override {
        if (node_) executor_.remove_node(node_);
        if (helper_) executor_.remove_node(helper_);
    }

    std::shared_ptr<GestureToTwist> node_;
    rclcpp::Node::SharedPtr helper_;
    rclcpp::Publisher<UInt8>::SharedPtr pub_;
    rclcpp::Subscription<Twist>::SharedPtr sub_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::vector<Twist> received_;
};

TEST_F(GestureToTwistNodeTest, DefaultParameters) {
    start();
    EXPECT_DOUBLE_EQ(node_->get_parameter("linear_speed").as_double(), 2.0);
    EXPECT_DOUBLE_EQ(node_->get_parameter("angular_speed").as_double(), 1.5);
    EXPECT_DOUBLE_EQ(node_->get_parameter("gesture_timeout").as_double(), 0.5);
    EXPECT_DOUBLE_EQ(node_->get_parameter("publish_rate").as_double(), 10.0);
}

TEST_F(GestureToTwistNodeTest, SilentUntilFirstGesture) {
    start();
    spinFor(300ms);
    EXPECT_TRUE(received_.empty());
}

TEST_F(GestureToTwistNodeTest, PublishesCommandForGesture) {
    start({{"linear_speed", 3.0}, {"gesture_timeout", 2.0}});
    sendGesture(1);
    spinUntil([this] { return !received_.empty(); });
    ASSERT_FALSE(received_.empty());
    EXPECT_DOUBLE_EQ(received_.back().linear.x, 3.0);
}

TEST_F(GestureToTwistNodeTest, StopsOnceAfterTimeout) {
    start({{"gesture_timeout", 0.2}, {"publish_rate", 50.0}});
    sendGesture(1);
    spinUntil([this] { return !received_.empty(); });
    ASSERT_FALSE(received_.empty());

    spinFor(600ms);  // well past the timeout
    ASSERT_FALSE(received_.empty());
    EXPECT_TRUE(isStop(received_.back()));

    // After the stop command the node goes quiet
    const auto count = received_.size();
    spinFor(300ms);
    EXPECT_EQ(received_.size(), count);
}

TEST_F(GestureToTwistNodeTest, ResumesAfterTimeout) {
    start({{"gesture_timeout", 0.2}, {"publish_rate", 50.0}});
    sendGesture(1);
    spinFor(600ms);
    ASSERT_FALSE(received_.empty());
    ASSERT_TRUE(isStop(received_.back()));

    sendGesture(2);
    spinUntil([this] { return received_.back().angular.z != 0.0; });
    EXPECT_DOUBLE_EQ(received_.back().angular.z, 1.5);
}

TEST_F(GestureToTwistNodeTest, RuntimeSpeedUpdate) {
    start({{"gesture_timeout", 2.0}});
    ASSERT_TRUE(node_->set_parameter({"linear_speed", 4.0}).successful);

    sendGesture(4);
    spinUntil([this] { return !received_.empty(); });
    ASSERT_FALSE(received_.empty());
    EXPECT_DOUBLE_EQ(received_.back().linear.x, -4.0);
}

TEST_F(GestureToTwistNodeTest, RejectsOutOfRangeAndReadOnlyUpdates) {
    start();
    EXPECT_FALSE(node_->set_parameter({"linear_speed", -1.0}).successful);
    EXPECT_FALSE(node_->set_parameter({"angular_speed", 100.0}).successful);
    EXPECT_FALSE(node_->set_parameter({"publish_rate", 20.0}).successful);
    EXPECT_DOUBLE_EQ(node_->get_parameter("linear_speed").as_double(), 2.0);
}

TEST(GestureToTwistNode, OutOfRangeOverrideThrows) {
    const auto options = rclcpp::NodeOptions().parameter_overrides({{"linear_speed", -1.0}});
    EXPECT_THROW(GestureToTwist node(options),
                 rclcpp::exceptions::InvalidParameterValueException);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
