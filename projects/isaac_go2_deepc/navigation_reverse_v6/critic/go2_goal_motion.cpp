#include "goal_motion_core.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace mppi::critics {
class Go2GoalMotionCritic : public CriticFunction {
public:
  void initialize() override {
    auto get=parameters_handler_->getParamGetter(name_);
    get(policy_.settings.prefer_reverse,"prefer_reverse",true);
    get(policy_.settings.response_target,"response_target",true);
    get(policy_.settings.back_speed,"back_speed",.15);
    get(policy_.settings.forward_speed,"forward_speed",.06);
    get(policy_.settings.left_speed,"left_speed",.15);
    get(policy_.settings.right_speed,"right_speed",.15);
    get(policy_.settings.reverse_weight,"reverse_weight",8.);
    get(policy_.settings.response_weight,"response_weight",4.);
    get(policy_.settings.max_cost,"max_cost",20.);
    publisher_=parent_.lock()->create_publisher<std_msgs::msg::Float64MultiArray>("/go2_mppi/goal_motion",10);
    RCLCPP_INFO(logger_,"Go2GoalMotionCritic loaded; prefer=%d response=%d reverse_command=%.3f cap=%.1f",
      policy_.settings.prefer_reverse,policy_.settings.response_target,policy_.settings.back_speed,policy_.settings.max_cost);
  }
  void score(CriticData& data) override {
    if(!enabled_)return;
    const auto& pose=data.state.pose.pose;
    const auto& q=pose.orientation;
    const double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
    const double time=data.state.pose.header.stamp.sec+data.state.pose.header.stamp.nanosec*1e-9;
    double px=pose.position.x,py=pose.position.y;
    const bool has_path=data.path.x.size()>0;
    if(has_path){
      for(size_t j=0;j<data.path.x.size();++j){
        px=data.path.x(j);py=data.path.y(j);
        if(std::hypot(px-pose.position.x,py-pose.position.y)>=.35)break;
      }
    }
    auto mode=policy_.update(data.goal.position.x,data.goal.position.y,
       pose.position.x,pose.position.y,yaw,time,px,py,has_path);
    const size_t steps=std::min<size_t>(6,data.state.cvx.shape(1));
    double average=0,min_cost=20,max_cost=0;
    for(size_t i=0;i<data.costs.shape(0);++i){
      const double extra=go2_goal::trajectoryCost(policy_,mode,{pose.position.x,pose.position.y,yaw},steps,
        [&](size_t j){return go2_goal::Pose{data.trajectories.x(i,j),data.trajectories.y(i,j),data.trajectories.yaws(i,j)};},
        [&](size_t j){return go2_goal::Command{data.state.cvx(i,j),data.state.cvy(i,j),data.state.cwz(i,j)};});
      data.costs(i)+=static_cast<float>(extra);
      average+=extra;min_cost=std::min(min_cost,extra);max_cost=std::max(max_cost,extra);
    }
    std_msgs::msg::Float64MultiArray msg;
    msg.data={time,double(mode.active),double(mode.rear),double(mode.blocked),mode.goal_distance,
      px,py,average/data.costs.shape(0),min_cost,max_cost};
    publisher_->publish(msg);
  }
private:
  go2_goal::GoalPolicy policy_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
};
}
PLUGINLIB_EXPORT_CLASS(mppi::critics::Go2GoalMotionCritic,mppi::critics::CriticFunction)
