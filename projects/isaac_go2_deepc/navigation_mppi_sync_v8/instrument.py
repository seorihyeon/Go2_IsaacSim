"""Nav2 1.3.14 synchronous observation gate and three same-bank decisions."""
from pathlib import Path
import instrument_trace
HERE=Path(__file__).resolve().parent
def main():
    instrument_trace.main()
    dest=HERE/'instrumented'
    def edit(name,old,new):
        p=dest/name;s=p.read_text();assert s.count(old)==1,(name,old)
        p.write_text(s.replace(old,new),encoding='utf-8',newline='\n')
    edit('controller.cpp','#include <stdint.h>','#include "sync_gate.hpp"\n#include <stdint.h>')
    edit('controller.cpp','  parent_ = parent;','  parent_ = parent;\n  go2_sync::gate.configure();')
    edit('controller.cpp','  optimizer_.shutdown();','  go2_sync::gate.shutdown();\n  optimizer_.shutdown();')
    edit('controller.cpp','  trajectory_visualizer_.on_activate();','  go2_sync::gate.activate();\n  trajectory_visualizer_.on_activate();')
    edit('controller.cpp','  trajectory_visualizer_.on_deactivate();','  go2_sync::gate.deactivate();\n  trajectory_visualizer_.on_deactivate();')
    path=dest/'controller.cpp';s=path.read_text();start=s.index('geometry_msgs::msg::TwistStamped MPPIController::computeVelocityCommands(');end=s.index('void MPPIController::visualize(',start)
    body='''geometry_msgs::msg::TwistStamped MPPIController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const geometry_msgs::msg::Twist & robot_speed,
  nav2_core::GoalChecker * goal_checker)
{
  (void)robot_pose;(void)robot_speed;
  go2_sync::Observation observation;
  // Block before either parameter or costmap mutex. A repeated WallRate call
  // cannot update optimizer, SG history or warm-start without a new token.
  if(!go2_sync::gate.wait(observation)){
    geometry_msgs::msg::TwistStamped zero;zero.header.frame_id=costmap_ros_->getBaseFrameID();return zero;
  }
  observation.pose.header.frame_id=costmap_ros_->getGlobalFrameID();
  go2_sync::current=observation;go2_sync::output_status=0;
  try{
    std::lock_guard<std::mutex> param_lock(*parameters_handler_->getLock());
    auto goal=path_handler_.getTransformedGoal(observation.pose.header.stamp).pose;
    if(goal_checker && goal_checker->isGoalReached(observation.pose.pose,goal,observation.speed)){
      geometry_msgs::msg::TwistStamped zero;zero.header=observation.pose.header;zero.header.frame_id=costmap_ros_->getBaseFrameID();
      go2_sync::gate.reply(observation,zero.twist,1);return zero;
    }
    auto transformed_plan=path_handler_.transformPath(observation.pose);
    auto costmap=costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
    auto cmd=optimizer_.evalControl(observation.pose,observation.speed,transformed_plan,goal,goal_checker);
    go2_sync::gate.reply(observation,cmd.twist,go2_sync::output_status);
    if(visualize_)visualize(std::move(transformed_plan),cmd.header.stamp);
    return cmd;
  }catch(...){geometry_msgs::msg::Twist zero;go2_sync::gate.reply(observation,zero,3);throw;}
}

'''
    path.write_text(s[:start]+body+s[end:],encoding='utf-8',newline='\n')
    edit('optimizer.cpp','#include "trace_sink.hpp"','#include "trace_sink.hpp"\n#include "selection_runtime.hpp"')
    path=dest/'optimizer.cpp';s=path.read_text();start=s.index('  prepare(robot_pose, robot_speed, plan, goal, goal_checker);');end=s.index('\nvoid Optimizer::optimize()',start)
    body='''  prepare(robot_pose, robot_speed, plan, goal, goal_checker);
  const auto& applied=go2_sync::current.applied;
  control_history_[3]={static_cast<float>(applied[0]),static_cast<float>(applied[1]),static_cast<float>(applied[2])};
  // Equal one-bank budget: no hidden retries, noise reset, SG update or shift.
  optimize();
  const unsigned int offset=settings_.shift_control_sequence?1:0;
  auto control=getControlFromSequenceAsTwist(plan.header.stamp);
  control_history_[0]=control_history_[1];control_history_[1]=control_history_[2];control_history_[2]=control_history_[3];
  control_history_[3]={static_cast<float>(control.twist.linear.x),static_cast<float>(control.twist.linear.y),static_cast<float>(control.twist.angular.z)};
  (void)offset;
  go2_trace::sink.history("history_after",control_history_);
  go2_trace::sink.sequence("final",control_sequence_);
  go2_trace::sink.values("returned_command",{static_cast<float>(control.twist.linear.x),static_cast<float>(control.twist.linear.y),static_cast<float>(control.twist.angular.z)});
  last_command_vel_=control.twist;
  if(settings_.shift_control_sequence)shiftControlSequence();
  go2_trace::sink.sequence("next_warmstart",control_sequence_);
  go2_trace::sink.finish();
  return control;
}
'''
    path.write_text(s[:start]+body+s[end:],encoding='utf-8',newline='\n')
    edit('optimizer.cpp','    go2_trace::sink.sequence("nominal",control_sequence_);','''    go2_trace::sink.sequence("nominal",control_sequence_);
    go2_trace::sink.history("history_before",control_history_);
    const auto& observation=go2_sync::current;
    go2_trace::sink.values("sync",{static_cast<float>(observation.id),static_cast<float>(observation.t),static_cast<float>(go2_sync::method()),static_cast<float>(go2_sync::noise_generation),static_cast<float>(observation.applied[0]),static_cast<float>(observation.applied[1]),static_cast<float>(observation.applied[2]),static_cast<float>(observation.map_stamp)});''')
    edit('optimizer.cpp','  go2_trace::sink.sequence("constrained",control_sequence_);','''  go2_trace::sink.sequence("constrained",control_sequence_);
  go2_select::select(state_,costs_,control_sequence_,control_history_,settings_,costmap_,critics_data_.fail_flag);''')
    edit('noise_generator.cpp','#include <memory>','#include "sync_gate.hpp"\n#include <memory>')
    edit('noise_generator.cpp','  active_ = true;','''  active_ = true;
  if(const char* value=std::getenv("GO2_NOISE_SEED"))xt::random::seed(static_cast<unsigned int>(std::strtoul(value,nullptr,10)));''')
    edit('noise_generator.cpp','void NoiseGenerator::generateNoisedControls()\n{','void NoiseGenerator::generateNoisedControls()\n{\n  ++go2_sync::noise_generation;')
    edit('noise_generator.cpp','#include "sync_gate.hpp"','#include "sync_gate.hpp"\n#include "trace_sink.hpp"')
    edit('noise_generator.cpp','  xt::noalias(state.cvx) = control_sequence.vx + noises_vx_;','''  uint64_t hash=14695981039346656037ULL;
  auto hash_noise=[&](const auto& tensor){
    const auto* bytes=reinterpret_cast<const unsigned char*>(tensor.data());
    for(std::size_t i=0;i<tensor.size()*sizeof(float);++i){hash^=bytes[i];hash*=1099511628211ULL;}
  };
  hash_noise(noises_vx_);hash_noise(noises_vy_);hash_noise(noises_wz_);
  go2_trace::sink.values("noise_hash",{static_cast<float>(hash&65535),static_cast<float>((hash>>16)&65535),static_cast<float>((hash>>32)&65535),static_cast<float>((hash>>48)&65535)});
  xt::noalias(state.cvx) = control_sequence.vx + noises_vx_;''')
    for name in ['sync_gate.hpp','selection_core.hpp','selection_runtime.hpp','contract_generated.hpp']:
        (dest/name).write_bytes((HERE/name).read_bytes())
    print('SYNC_AND_SAME_BANK_SELECTION_READY')
if __name__=='__main__':main()
