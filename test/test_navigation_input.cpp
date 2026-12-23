#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sura_controllers/navigation_input.hpp"

using namespace std::chrono_literals;

TEST(NavigationInput, IsLostAfterTheTimeoutAndComesBack)
{
  rclcpp::init(0, nullptr);
  auto controller = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller");
  auto navigator = std::make_shared<rclcpp::Node>("navigator");
  sura_controllers::NavigationInput navigation;
  navigation.configure(*controller, "/navigation_test");
  auto publisher =
    navigator->create_publisher<sura_msgs::msg::Navigator>("/navigation_test", 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller->get_node_base_interface());

  EXPECT_EQ(navigation.read(), nullptr);

  const auto receive = [&](double x) {
      sura_msgs::msg::Navigator message;
      message.position.position.x = x;
      const auto end = std::chrono::steady_clock::now() + 3s;
      while (std::chrono::steady_clock::now() < end) {
        publisher->publish(message);
        executor.spin_some();
        const auto * received = navigation.read();
        if (received && received->position.position.x == x) {
          return true;
        }
        std::this_thread::sleep_for(5ms);
      }
      return false;
    };

  ASSERT_TRUE(receive(1.0));
  EXPECT_FALSE(navigation.lost());

  std::this_thread::sleep_for(300ms);
  EXPECT_FALSE(navigation.lost());
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(navigation.lost());

  ASSERT_TRUE(receive(2.0));
  EXPECT_FALSE(navigation.lost());
  rclcpp::shutdown();
}
