#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "geometry_msgs/msg/wrench.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sura_controllers/command_link.hpp"

using geometry_msgs::msg::Wrench;
using namespace std::chrono_literals;

class CommandLinkTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    const auto * test = ::testing::UnitTest::GetInstance()->current_test_info();
    topic = std::string("/") + test->name() + "/command";
    upstream = std::make_shared<rclcpp_lifecycle::LifecycleNode>("upstream");
    downstream = std::make_shared<rclcpp_lifecycle::LifecycleNode>("downstream");
    external = std::make_shared<rclcpp::Node>("external");
    output.configure(*upstream, topic);
    input.configure(*downstream, topic);
    publisher = external->create_publisher<Wrench>(topic, 10);
    executor.add_node(upstream->get_node_base_interface());
    executor.add_node(downstream->get_node_base_interface());
    executor.add_node(external);
    upstream->configure();
    upstream->activate();
    waitFor([this] {return publisher->get_subscription_count() == 1;});
    input.activate();
  }

  template<typename Condition>
  bool waitFor(Condition condition)
  {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < end) {
      if (condition()) {
        return true;
      }
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  void spinFor(std::chrono::milliseconds time)
  {
    const auto end = std::chrono::steady_clock::now() + time;
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  static Wrench force(double x)
  {
    Wrench message;
    message.force.x = x;
    return message;
  }

  double value()
  {
    const auto * command = input.read();
    return command ? command->force.x : -1.0;
  }

  std::string topic;
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> upstream;
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> downstream;
  rclcpp::Node::SharedPtr external;
  rclcpp::Publisher<Wrench>::SharedPtr publisher;
  sura_controllers::CommandOutput<Wrench> output;
  sura_controllers::CommandInput<Wrench> input;
  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(CommandLinkTest, NoCommandAtTheBeginning)
{
  EXPECT_EQ(input.read(), nullptr);
}

TEST_F(CommandLinkTest, UpstreamCommandArrivesInTheSameCycle)
{
  output.send(force(3.0));
  EXPECT_DOUBLE_EQ(value(), 3.0);  // without spinning
}

TEST_F(CommandLinkTest, ExternalCommandArrivesWithoutUpstream)
{
  publisher->publish(force(5.0));
  EXPECT_TRUE(waitFor([this] {return value() == 5.0;}));
}

TEST_F(CommandLinkTest, ExternalCommandIsAppliedWhileUpstreamKeepsWriting)
{
  publisher->publish(force(5.0));
  bool applied = false;
  EXPECT_TRUE(waitFor([&] {
      output.send(force(1.0));
      applied = applied || value() == 5.0;
      return applied;
    }));
  output.send(force(2.0));
  EXPECT_DOUBLE_EQ(value(), 2.0);
}

TEST_F(CommandLinkTest, OwnMessagesAreNotReadAgainFromTheTopic)
{
  output.send(force(1.0));
  EXPECT_DOUBLE_EQ(value(), 1.0);
  publisher->publish(force(9.0));
  ASSERT_TRUE(waitFor([this] {return value() == 9.0;}));
  spinFor(100ms);
  EXPECT_DOUBLE_EQ(value(), 9.0);
}

TEST_F(CommandLinkTest, ClearForgetsThePreviousCommands)
{
  output.send(force(3.0));
  input.clear();
  EXPECT_EQ(input.read(), nullptr);
  output.send(force(4.0));
  EXPECT_DOUBLE_EQ(value(), 4.0);
}
