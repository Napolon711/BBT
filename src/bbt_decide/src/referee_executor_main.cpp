#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "bbt_decide/referee_executor.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try
  {
    rclcpp::spin(std::make_shared<bbt_decide::RefereeExecutor>());
  }
  catch (const std::exception& error)
  {
    RCLCPP_FATAL(rclcpp::get_logger("bbt_referee_executor"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
