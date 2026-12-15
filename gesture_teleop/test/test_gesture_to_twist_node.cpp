#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <vector>
#include "gesture_teleop/gesture_to_twist_node.hpp"

using namespace std::chrono_literals;
using geometry_msgs::msg::Twist;
using gesture_teleop::GestureToTwistNode;
using GestureMsg = gesture_interfaces::msg::Gesture;

namespace {

bool isStop(const Twist& t) {
    return t.linear.x == 0.0 && t.linear.y == 0.0 && t.linear.z == 0.0 && t.angular.x == 0.0 &&
           t.angular.y == 0.0 && t.angular.z == 0.0;
}

class GestureToTwistNodeTest : public ::testing::Test {
protected:
    // Filtering is off by default so that a single gesture is enough to move.
    void start(std::vector<rclcpp::Parameter> params = {}, int confirmation_frames = 1) {
        params.emplace_back("confirmation_frames", confirmation_frames);
        node_ = std::make_shared<GestureToTwistNode>(
            rclcpp::NodeOptions().parameter_overrides(std::move(params)));
        helper_ = std::make_shared<rclcpp::Node>("test_helper");
        pub_ = helper_->create_publisher<GestureMsg>("gesture", 10);
        sub_ = helper_->create_subscription<Twist>(
            "cmd_vel", 10, [this](const Twist& msg) { received_.push_back(msg); });
        executor_.add_node(node_);
        executor_.add_node(helper_);
        // Let discovery connect the publisher and the subscriptions
        spinUntil([this] {
            return pub_->get_subscription_count() > 0 && sub_->get_publisher_count() > 0;
        });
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

    void sendGesture(uint8_t fingers, bool hand_detected = true) {
        GestureMsg msg;
        msg.hand_detected = hand_detected;
        msg.fingers = fingers;
        pub_->publish(msg);
    }

    void TearDown() override {
        if (node_) executor_.remove_node(node_);
        if (helper_) executor_.remove_node(helper_);
    }

    std::shared_ptr<GestureToTwistNode> node_;
    rclcpp::Node::SharedPtr helper_;
    rclcpp::Publisher<GestureMsg>::SharedPtr pub_;
    rclcpp::Subscription<Twist>::SharedPtr sub_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::vector<Twist> received_;
};

}  // namespace

TEST_F(GestureToTwistNodeTest, DefaultParameters) {
    start();
    EXPECT_DOUBLE_EQ(node_->get_parameter("linear_speed").as_double(), 2.0);
    EXPECT_DOUBLE_EQ(node_->get_parameter("angular_speed").as_double(), 1.5);
    EXPECT_DOUBLE_EQ(node_->get_parameter("gesture_timeout").as_double(), 0.5);
    EXPECT_DOUBLE_EQ(node_->get_parameter("publish_rate").as_double(), 10.0);
    EXPECT_EQ(GestureToTwistNode().get_parameter("confirmation_frames").as_int(), 3);
}

TEST_F(GestureToTwistNodeTest, MisreadFrameDoesNotMoveTheRobot) {
    start({{"gesture_timeout", 2.0}, {"publish_rate", 50.0}}, /*confirmation_frames=*/3);
    sendGesture(1);
    spinFor(200ms);
    ASSERT_FALSE(received_.empty());
    EXPECT_TRUE(isStop(received_.back()));  // not confirmed yet

    sendGesture(1);
    sendGesture(1);
    spinUntil([this] { return !isStop(received_.back()); });
    EXPECT_DOUBLE_EQ(received_.back().linear.x, 2.0);

    sendGesture(2);  // misread
    spinFor(200ms);
    EXPECT_DOUBLE_EQ(received_.back().linear.x, 2.0);
    EXPECT_DOUBLE_EQ(received_.back().angular.z, 0.0);

    sendGesture(0);  // stopping needs no confirmation
    spinUntil([this] { return isStop(received_.back()); }, 1s);
    EXPECT_TRUE(isStop(received_.back()));
}

TEST_F(GestureToTwistNodeTest, RuntimeConfirmationFramesUpdate) {
    start({{"gesture_timeout", 2.0}}, /*confirmation_frames=*/30);
    ASSERT_TRUE(node_->set_parameter({"confirmation_frames", 1}).successful);
    EXPECT_FALSE(node_->set_parameter({"confirmation_frames", 0}).successful);

    sendGesture(1);
    spinUntil([this] { return !received_.empty(); });
    ASSERT_FALSE(received_.empty());
    EXPECT_DOUBLE_EQ(received_.back().linear.x, 2.0);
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

TEST_F(GestureToTwistNodeTest, NoHandMeansStop) {
    start({{"gesture_timeout", 2.0}});
    sendGesture(1, /*hand_detected=*/false);
    spinUntil([this] { return !received_.empty(); });
    ASSERT_FALSE(received_.empty());
    EXPECT_TRUE(isStop(received_.back()));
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

TEST_F(GestureToTwistNodeTest, StopsAfterTimeoutWhenSimTimeIsFrozen) {
    // Regression: the watchdog used ROS time, so without /clock it never fired
    start({{"use_sim_time", true}, {"gesture_timeout", 0.2}, {"publish_rate", 50.0}});
    sendGesture(1);
    spinUntil([this] { return !received_.empty(); });
    ASSERT_FALSE(received_.empty());
    EXPECT_DOUBLE_EQ(received_.front().linear.x, 2.0);

    spinUntil([this] { return isStop(received_.back()); }, 2s);
    EXPECT_TRUE(isStop(received_.back()));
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
    EXPECT_THROW(GestureToTwistNode node(options),
                 rclcpp::exceptions::InvalidParameterValueException);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
