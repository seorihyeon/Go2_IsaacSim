#pragma once
#include <array>
#include <cmath>
#include <cstdlib>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "contract_generated.hpp"
#include "proposal_score.hpp"

namespace go2_sync {
struct Observation {
  uint64_t id=0;double t=0,map_stamp=0;
  geometry_msgs::msg::PoseStamped pose;
  geometry_msgs::msg::Twist speed;
  std::array<double,3> applied{};
  std::array<std::array<double,9>,6> history{};
};
inline thread_local Observation current;
inline thread_local int output_status=0;
inline uint64_t noise_generation=0;
inline int raw_method(){const char* p=std::getenv("GO2_SELECT_MODE");return p?std::atoi(p):0;}
inline int method(){return go2_score::body_method(raw_method());}
class Gate {
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::thread thread_;
  std::mutex mutex_;std::condition_variable cv_;
  Observation latest_;uint64_t consumed_=0;bool open_=false;
public:
  void configure(){
    node_=std::make_shared<rclcpp::Node>("go2_mppi_step_gate",rclcpp::NodeOptions().use_global_arguments(false));
    pub_=node_->create_publisher<std_msgs::msg::Float64MultiArray>("/go2_mppi/step_result",10);
    sub_=node_->create_subscription<std_msgs::msg::Float64MultiArray>("/go2_mppi/observation",10,[this](const std_msgs::msg::Float64MultiArray::SharedPtr msg){
      if(msg->data.size()!=66)return;
      const auto& d=msg->data;std::lock_guard<std::mutex> lock(mutex_);
      if(static_cast<uint64_t>(d[0])<=latest_.id)return;
      latest_.id=static_cast<uint64_t>(d[0]);latest_.t=d[1];latest_.map_stamp=d[11];
      latest_.pose.header.stamp.sec=static_cast<int32_t>(d[1]);
      latest_.pose.header.stamp.nanosec=static_cast<uint32_t>(std::llround((d[1]-std::floor(d[1]))*1e9));
      if(latest_.pose.header.stamp.nanosec==1000000000){++latest_.pose.header.stamp.sec;latest_.pose.header.stamp.nanosec=0;}
      latest_.pose.pose.position.x=d[2];latest_.pose.pose.position.y=d[3];
      latest_.pose.pose.orientation.z=std::sin(d[4]/2);latest_.pose.pose.orientation.w=std::cos(d[4]/2);
      // Same .001 velocity threshold as the unchanged ControllerServer config.
      latest_.speed.linear.x=std::abs(d[5])<=go2_contract::velocity_thresholds[0]?0:d[5];
      latest_.speed.linear.y=std::abs(d[6])<=go2_contract::velocity_thresholds[1]?0:d[6];
      latest_.speed.angular.z=std::abs(d[7])<=go2_contract::velocity_thresholds[2]?0:d[7];
      latest_.applied={d[8],d[9],d[10]};
      for(int j=0;j<6;++j)for(int k=0;k<9;++k)latest_.history[j][k]=d[12+j*9+k];
      cv_.notify_all();
    });
    exec_.add_node(node_);thread_=std::thread([this](){exec_.spin();});
    std::lock_guard<std::mutex> lock(mutex_);open_=true;
  }
  void activate(){std::lock_guard<std::mutex> lock(mutex_);open_=true;cv_.notify_all();}
  void deactivate(){std::lock_guard<std::mutex> lock(mutex_);open_=false;cv_.notify_all();}
  bool wait(Observation& result){
    std::unique_lock<std::mutex> lock(mutex_);
    if(!cv_.wait_for(lock,std::chrono::seconds(2),[&](){return !open_ || latest_.id>consumed_;}))return false;
    if(!open_ || latest_.id<=consumed_)return false;
    result=latest_;consumed_=result.id;return true;
  }
  void reply(const Observation& obs,const geometry_msgs::msg::Twist& command,int status){
    std_msgs::msg::Float64MultiArray message;
    const auto& p=obs.pose.pose;const double yaw=2*std::atan2(p.orientation.z,p.orientation.w);
    message.data={static_cast<double>(obs.id),obs.t,command.linear.x,command.linear.y,command.angular.z,
      static_cast<double>(status),p.position.x,p.position.y,yaw,obs.speed.linear.x,obs.speed.linear.y,obs.speed.angular.z,
      obs.applied[0],obs.applied[1],obs.applied[2],obs.map_stamp};pub_->publish(message);
  }
  void shutdown(){if(!node_)return;deactivate();exec_.cancel();if(thread_.joinable())thread_.join();sub_.reset();pub_.reset();node_.reset();}
  ~Gate(){shutdown();}
};
inline Gate gate;
}
