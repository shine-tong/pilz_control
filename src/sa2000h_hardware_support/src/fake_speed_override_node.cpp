#include <atomic>

#include <ros/ros.h>

#include <dynamic_reconfigure/server.h>
#include <pilz_msgs/GetSpeedOverride.h>
#include <sa2000h_hardware_support/FakeSpeedOverrideConfig.h>

std::atomic<double> SPEED_OVERRIDE{ 1.0 };

void dynamic_set_speed_override(sa2000h_hardware_support::FakeSpeedOverrideConfig& config, uint32_t level)
{
  ROS_INFO("Reconfigure Request: %f", config.speed_override);
  SPEED_OVERRIDE = config.speed_override;
}

bool getSpeedOverride(pilz_msgs::GetSpeedOverride::Request& /*req*/, pilz_msgs::GetSpeedOverride::Response& res)
{
  res.speed_override = SPEED_OVERRIDE;
  return true;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "fake_speed_override");
  ros::NodeHandle n;

  ros::ServiceServer service = n.advertiseService("/prbt/get_speed_override", getSpeedOverride);

  dynamic_reconfigure::Server<sa2000h_hardware_support::FakeSpeedOverrideConfig> server;
  dynamic_reconfigure::Server<sa2000h_hardware_support::FakeSpeedOverrideConfig>::CallbackType f;

  f = boost::bind(&dynamic_set_speed_override, _1, _2);
  server.setCallback(f);

  ros::spin();
  return 0;
}