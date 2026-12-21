// Modified for Go2 Isaac Sim navigation experiments. See ../upstream for the original.
// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "nav2_mppi_controller/optimizer.hpp"

#include "trace_sink.hpp"
#include "selection_runtime.hpp"
#include "command_core.hpp"
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <cmath>
#include <xtensor/xmath.hpp>
#include <xtensor/xrandom.hpp>
#include <xtensor/xnoalias.hpp>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"

namespace mppi
{

using namespace xt::placeholders;  // NOLINT
using xt::evaluation_strategy::immediate;

void Optimizer::initialize(
  rclcpp_lifecycle::LifecycleNode::WeakPtr parent, const std::string & name,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros,
  ParametersHandler * param_handler)
{
  parent_ = parent;
  name_ = name;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  parameters_handler_ = param_handler;

  auto node = parent_.lock();
  logger_ = node->get_logger();

  getParams();

  critic_manager_.on_configure(parent_, name_, costmap_ros_, parameters_handler_);
  noise_generator_.initialize(settings_, isHolonomic(), name_, parameters_handler_);

  reset();
}

void Optimizer::shutdown()
{
  noise_generator_.shutdown();
}

void Optimizer::getParams()
{
  std::string motion_model_name;

  auto & s = settings_;
  auto getParam = parameters_handler_->getParamGetter(name_);
  auto getParentParam = parameters_handler_->getParamGetter("");
  getParam(s.model_dt, "model_dt", 0.05f);
  getParam(s.time_steps, "time_steps", 56);
  getParam(s.batch_size, "batch_size", 1000);
  getParam(s.iteration_count, "iteration_count", 1);
  getParam(s.temperature, "temperature", 0.3f);
  getParam(s.gamma, "gamma", 0.015f);
  getParam(s.base_constraints.vx_max, "vx_max", 0.5f);
  getParam(s.base_constraints.vx_min, "vx_min", -0.35f);
  getParam(s.base_constraints.vy, "vy_max", 0.5f);
  getParam(s.base_constraints.wz, "wz_max", 1.9f);
  getParam(s.base_constraints.ax_max, "ax_max", 3.0f);
  getParam(s.base_constraints.ax_min, "ax_min", -3.0f);
  getParam(s.base_constraints.ay_max, "ay_max", 3.0f);
  getParam(s.base_constraints.ay_min, "ay_min", -3.0f);
  getParam(s.base_constraints.az_max, "az_max", 3.5f);
  getParam(s.sampling_std.vx, "vx_std", 0.2f);
  getParam(s.sampling_std.vy, "vy_std", 0.2f);
  getParam(s.sampling_std.wz, "wz_std", 0.4f);
  getParam(s.retry_attempt_limit, "retry_attempt_limit", 1);
  getParam(s.open_loop, "open_loop", false);

  s.base_constraints.ax_max = std::abs(s.base_constraints.ax_max);
  if (s.base_constraints.ax_min > 0.0) {
    s.base_constraints.ax_min = -1.0 * s.base_constraints.ax_min;
    RCLCPP_WARN(
      logger_,
      "Sign of the parameter ax_min is incorrect, consider setting it negative.");
  }

  if (s.base_constraints.ay_min > 0.0) {
    s.base_constraints.ay_min = -1.0 * s.base_constraints.ay_min;
    RCLCPP_WARN(
      logger_,
      "Sign of the parameter ay_min is incorrect, consider setting it negative.");
  }

  getParam(motion_model_name, "motion_model", std::string("DiffDrive"));

  s.constraints = s.base_constraints;
  setMotionModel(motion_model_name);
  parameters_handler_->addPostCallback([this]() {reset();});

  double controller_frequency;
  getParentParam(controller_frequency, "controller_frequency", 0.0, ParameterType::Static);
  setOffset(controller_frequency);
}

void Optimizer::setOffset(double controller_frequency)
{
  const double controller_period = 1.0 / controller_frequency;
  constexpr double eps = 1e-6;

  if ((controller_period + eps) < settings_.model_dt) {
    RCLCPP_WARN(
      logger_,
      "Controller period is less then model dt, consider setting it equal");
  } else if (abs(controller_period - settings_.model_dt) < eps) {
    RCLCPP_INFO(
      logger_,
      "Controller period is equal to model dt. Control sequence "
      "shifting is ON");
    settings_.shift_control_sequence = true;
  } else {
    throw nav2_core::ControllerException(
            "Controller period more then model dt, set it equal to model dt");
  }
}

void Optimizer::reset(bool reset_dynamic_speed_limits)
{
  state_.reset(settings_.batch_size, settings_.time_steps);
  control_sequence_.reset(settings_.time_steps);
  control_history_[0] = {0.0f, 0.0f, 0.0f};
  control_history_[1] = {0.0f, 0.0f, 0.0f};
  control_history_[2] = {0.0f, 0.0f, 0.0f};
  control_history_[3] = {0.0f, 0.0f, 0.0f};

  if (settings_.open_loop) {
    last_command_vel_ = geometry_msgs::msg::Twist();
  }

  if (reset_dynamic_speed_limits) {
    settings_.constraints = settings_.base_constraints;
  }

  costs_ = xt::zeros<float>({settings_.batch_size});
  generated_trajectories_.reset(settings_.batch_size, settings_.time_steps);

  noise_generator_.reset(settings_, isHolonomic());
  motion_model_->initialize(settings_.constraints, settings_.model_dt);

  RCLCPP_INFO(logger_, "Optimizer reset");
}

bool Optimizer::isHolonomic() const
{
  return motion_model_->isHolonomic();
}

geometry_msgs::msg::TwistStamped Optimizer::evalControl(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const geometry_msgs::msg::Twist & robot_speed,
  const nav_msgs::msg::Path & plan,
  const geometry_msgs::msg::Pose & goal,
  nav2_core::GoalChecker * goal_checker)
{
  prepare(robot_pose, robot_speed, plan, goal, goal_checker);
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

void Optimizer::optimize()
{
  for (size_t i = 0; i < settings_.iteration_count; ++i) {
    go2_trace::sink.begin(static_cast<uint64_t>(state_.pose.header.stamp.sec)*1000000000ULL+state_.pose.header.stamp.nanosec);
    if(go2_sync::method()>0){control_sequence_.vx(0)=go2_sync::current.applied[0];control_sequence_.vy(0)=go2_sync::current.applied[1];control_sequence_.wz(0)=go2_sync::current.applied[2];}
    go2_trace::sink.sequence("nominal",control_sequence_);
    xt::xtensor<float,1> physical_history=xt::zeros<float>({std::size_t(54)});int hi=0;for(const auto& row:go2_sync::current.history)for(double v:row)physical_history(hi++)=v;
    go2_trace::sink.one("physical_history",physical_history);
    go2_trace::sink.history("history_before",control_history_);
    const auto& observation=go2_sync::current;
    go2_trace::sink.values("sync",{static_cast<float>(observation.id),static_cast<float>(observation.t),static_cast<float>(go2_sync::method()),static_cast<float>(go2_sync::noise_generation),static_cast<float>(observation.applied[0]),static_cast<float>(observation.applied[1]),static_cast<float>(observation.applied[2]),static_cast<float>(observation.map_stamp)});
    go2_trace::sink.values("metadata",{static_cast<float>(state_.pose.pose.position.x),static_cast<float>(state_.pose.pose.position.y),static_cast<float>(tf2::getYaw(state_.pose.pose.orientation)),static_cast<float>(goal_.position.x),static_cast<float>(goal_.position.y),static_cast<float>(state_.speed.linear.x),static_cast<float>(state_.speed.linear.y),static_cast<float>(state_.speed.angular.z),settings_.temperature,settings_.gamma,static_cast<float>(settings_.shift_control_sequence),settings_.model_dt,settings_.constraints.ax_max,settings_.constraints.ax_min,settings_.constraints.ay_max,settings_.constraints.ay_min,settings_.constraints.az_max,settings_.constraints.vx_min,settings_.constraints.vx_max,settings_.constraints.vy,settings_.constraints.wz,settings_.sampling_std.vx,settings_.sampling_std.vy,settings_.sampling_std.wz});
    const auto primary_start=go2_trace::monotonic_ns();generateNoisedTrajectories();
    go2_trace::sink.values("primary_generate_ms",{static_cast<float>((go2_trace::monotonic_ns()-primary_start)/1e6)});
    go2_trace::sink.one("scored_path_x",path_.x);go2_trace::sink.one("scored_path_y",path_.y);go2_trace::sink.one("scored_path_yaw",path_.yaws);
    xt::xtensor<float,1> audit_before;
    if(std::getenv("GO2_CRITIC_AUDIT")){
      const bool tracing=go2_trace::sink.active;go2_trace::sink.active=false;
      critic_manager_.evalTrajectoriesScores(critics_data_);audit_before=costs_;go2_trace::sink.active=tracing;
      costs_.fill(0.f);critics_data_.fail_flag=false;critics_data_.furthest_reached_path_point.reset();critics_data_.path_pts_valid.reset();
    }
    if(go2_sync::method()>0 && (!std::getenv("GO2_CRITIC_SHADOW") || std::string(std::getenv("GO2_CRITIC_SHADOW"))!="0")){
      const auto primary_state=state_;const auto primary_tr=generated_trajectories_;
      const auto& s=settings_;
      go2_select::Limits l{{s.constraints.vx_min,-s.constraints.vy,-s.constraints.wz},{s.constraints.vx_max,s.constraints.vy,s.constraints.wz},{s.model_dt*s.constraints.ax_max,s.model_dt*s.constraints.ay_max,s.model_dt*s.constraints.az_max},go2_contract::planar_norm};
      go2_command::predict(state_,generated_trajectories_,go2_sync::current.history,go2_sync::method()==2?1:2,l,{state_.pose.pose.position.x,state_.pose.pose.position.y,tf2::getYaw(state_.pose.pose.orientation)});
      xt::xtensor<float,2> endpoints=xt::zeros<float>({static_cast<std::size_t>(s.batch_size),std::size_t(3)});
      for(std::size_t k=0;k<s.batch_size;++k){endpoints(k,0)=generated_trajectories_.x(k,s.time_steps-1);endpoints(k,1)=generated_trajectories_.y(k,s.time_steps-1);endpoints(k,2)=generated_trajectories_.yaws(k,s.time_steps-1);}
      go2_trace::sink.two("same_bank_other_endpoint",endpoints);
      const bool tracing=go2_trace::sink.active;go2_trace::sink.active=false;
      critic_manager_.evalTrajectoriesScores(critics_data_);
      go2_trace::sink.active=tracing;
      go2_trace::sink.one("same_bank_other_critic",costs_);
      go2_trace::sink.values("same_bank_other_failed",{critics_data_.fail_flag?1.0f:0.0f});
      state_=primary_state;generated_trajectories_=primary_tr;costs_.fill(0.f);
      critics_data_.fail_flag=false;critics_data_.furthest_reached_path_point.reset();critics_data_.path_pts_valid.reset();
    }
    if(arx14::index()!=5){
      critic_manager_.evalTrajectoriesScores(critics_data_);
    }else{
      // Run the identical Nav2 critic stack on each track with independent
      // scratch state, then combine horizon costs BEFORE the MPPI softmax.
      const auto& tracks=go2_command::tracks;
      const std::size_t n=state_.cvx.shape(0),h=state_.cvx.shape(1);
      if(n!=tracks.weight.size() || h*n!=tracks.step[0].size())throw std::logic_error("mode bank shape");
      const auto primary_state=state_;const auto primary_tr=generated_trajectories_;
      std::vector<double> expectation(n,0.);
      bool failed=false;
      for(int b=0;b<3;b++){
        const std::string prefix="mode"+std::to_string(b)+"_";
        xt::xtensor<float,1> mass=xt::zeros<float>({n});
        xt::xtensor<float,2> end=xt::zeros<float>({n,std::size_t(3)});
        xt::xtensor<float,2> sample=xt::zeros<float>({std::size_t(103),h*6});
        for(std::size_t k=0;k<n;k++){
          mass(k)=tracks.weight[k][b];
          for(std::size_t j=0;j<h;j++){
            const auto& q=tracks.step[b][k*h+j];
            state_.vx(k,j)=q.vx;state_.vy(k,j)=q.vy;state_.wz(k,j)=q.wz;
            generated_trajectories_.x(k,j)=q.x;generated_trajectories_.y(k,j)=q.y;generated_trajectories_.yaws(k,j)=q.yaw;
            if(j==h-1){end(k,0)=q.x;end(k,1)=q.y;end(k,2)=q.yaw;}
            if(k<100 || k==999 || k==1000 || k==1999){
              const auto r=k<100?k:(k==999?100:(k==1000?101:102));
              sample(r,6*j)=q.vx;sample(r,6*j+1)=q.vy;sample(r,6*j+2)=q.wz;
              sample(r,6*j+3)=q.x;sample(r,6*j+4)=q.y;sample(r,6*j+5)=q.yaw;
            }
          }
        }
        costs_.fill(0.f);critics_data_.fail_flag=false;
        critics_data_.furthest_reached_path_point.reset();critics_data_.path_pts_valid.reset();
        auto& sink=go2_trace::sink;
        const auto offset=sink.arrays.size();
        critic_manager_.evalTrajectoriesScores(critics_data_);
        for(auto t=offset;t<sink.arrays.size();t++)sink.arrays[t].name=prefix+sink.arrays[t].name;
        sink.one(prefix+"weight",mass);sink.one(prefix+"cost",costs_);sink.two(prefix+"endpoint",end);sink.two(prefix+"sample",sample);
        if(critics_data_.fail_flag)failed=true;
        for(std::size_t k=0;k<n;k++)expectation[k]+=tracks.weight[k][b]*costs_(k);
      }
      state_=primary_state;generated_trajectories_=primary_tr;
      critics_data_.fail_flag=failed;
      for(std::size_t k=0;k<n;k++)costs_(k)=float(expectation[k]);
    }
    if(std::getenv("GO2_CRITIC_AUDIT"))go2_trace::sink.one("same_snapshot_before_shadow_critic",audit_before);
    updateControlSequence();
  }
}

bool Optimizer::fallback(bool fail)
{
  // Keep retry history scoped to this optimizer instance.
  if (!fail) {
    fallback_count_ = 0;
    return false;
  }

  go2_trace::sink.finish(true);
  reset(false /*Don't reset zone-based speed limits after fallback*/);

  if (++fallback_count_ > settings_.retry_attempt_limit) {
    fallback_count_ = 0;
    throw nav2_core::NoValidControl("Optimizer fail to compute path");
  }

  return true;
}

void Optimizer::prepare(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const geometry_msgs::msg::Twist & robot_speed,
  const nav_msgs::msg::Path & plan,
  const geometry_msgs::msg::Pose & goal,
  nav2_core::GoalChecker * goal_checker)
{
  state_.pose = robot_pose;
  state_.speed = settings_.open_loop ? last_command_vel_ : robot_speed;
  path_ = utils::toTensor(plan);
  costs_.fill(0.0f);
  goal_ = goal;

  critics_data_.fail_flag = false;
  critics_data_.goal_checker = goal_checker;
  critics_data_.motion_model = motion_model_;
  critics_data_.furthest_reached_path_point.reset();
  critics_data_.path_pts_valid.reset();
}

void Optimizer::shiftControlSequence()
{
  using namespace xt::placeholders;  // NOLINT
  control_sequence_.vx = xt::roll(control_sequence_.vx, -1);
  control_sequence_.wz = xt::roll(control_sequence_.wz, -1);


  xt::view(control_sequence_.vx, -1) =
    xt::view(control_sequence_.vx, -2);

  xt::view(control_sequence_.wz, -1) =
    xt::view(control_sequence_.wz, -2);


  if (isHolonomic()) {
    control_sequence_.vy = xt::roll(control_sequence_.vy, -1);
    xt::view(control_sequence_.vy, -1) =
      xt::view(control_sequence_.vy, -2);
  }
}

void Optimizer::generateNoisedTrajectories()
{
  noise_generator_.setNoisedControls(state_, control_sequence_);
  go2_trace::sink.two("sampled_vx",state_.cvx);go2_trace::sink.two("sampled_vy",state_.cvy);go2_trace::sink.two("sampled_wz",state_.cwz);
  noise_generator_.generateNextNoises();
  if(go2_sync::method()==0){updateStateVelocities(state_);integrateStateVelocities(generated_trajectories_,state_);}
  else{
    const auto& s=settings_;
    go2_select::Limits l{{s.constraints.vx_min,-s.constraints.vy,-s.constraints.wz},{s.constraints.vx_max,s.constraints.vy,s.constraints.wz},{s.model_dt*s.constraints.ax_max,s.model_dt*s.constraints.ay_max,s.model_dt*s.constraints.az_max},go2_contract::planar_norm};
    go2_command::propose(state_,control_sequence_,go2_sync::current.applied,l,go2_score::sampler_policy(go2_sync::raw_method()));
    go2_command::predict(state_,generated_trajectories_,go2_sync::current.history,go2_sync::method(),l,{state_.pose.pose.position.x,state_.pose.pose.position.y,tf2::getYaw(state_.pose.pose.orientation)},go2_score::model_policy(go2_sync::raw_method()));
  }
  go2_trace::sink.two("candidate_vx",state_.cvx);go2_trace::sink.two("candidate_vy",state_.cvy);go2_trace::sink.two("candidate_wz",state_.cwz);
  go2_trace::sink.two("predicted_vx",state_.vx);go2_trace::sink.two("predicted_vy",state_.vy);go2_trace::sink.two("predicted_wz",state_.wz);
  go2_trace::sink.two("trajectory_x",generated_trajectories_.x);go2_trace::sink.two("trajectory_y",generated_trajectories_.y);go2_trace::sink.two("trajectory_yaw",generated_trajectories_.yaws);
}

void Optimizer::applyControlSequenceConstraints()
{
  auto & s = settings_;

  if (isHolonomic()) {
    control_sequence_.vy = xt::clip(control_sequence_.vy, -s.constraints.vy, s.constraints.vy);
  }

  control_sequence_.vx = xt::clip(control_sequence_.vx, s.constraints.vx_min, s.constraints.vx_max);
  control_sequence_.wz = xt::clip(control_sequence_.wz, -s.constraints.wz, s.constraints.wz);

  float max_delta_vx = s.model_dt * s.constraints.ax_max;
  float min_delta_vx = s.model_dt * s.constraints.ax_min;
  float max_delta_vy = s.model_dt * s.constraints.ay_max;
  float min_delta_vy = s.model_dt * s.constraints.ay_min;
  float max_delta_wz = s.model_dt * s.constraints.az_max;
  float vx_last = control_sequence_.vx(0);
  float vy_last = control_sequence_.vy(0);
  float wz_last = control_sequence_.wz(0);
  for (unsigned int i = 1; i != control_sequence_.vx.shape(0); i++) {
    float & vx_curr = control_sequence_.vx(i);
    if (vx_last > 0) {
      vx_curr = std::clamp(vx_curr, vx_last + min_delta_vx, vx_last + max_delta_vx);
    } else {
      vx_curr = std::clamp(vx_curr, vx_last - max_delta_vx, vx_last - min_delta_vx);
    }
    vx_last = vx_curr;

    float & wz_curr = control_sequence_.wz(i);
    wz_curr = std::clamp(wz_curr, wz_last - max_delta_wz, wz_last + max_delta_wz);
    wz_last = wz_curr;

    if (isHolonomic()) {
      float & vy_curr = control_sequence_.vy(i);
      if (vy_last > 0) {
        vy_curr = std::clamp(vy_curr, vy_last + min_delta_vy, vy_last + max_delta_vy);
      } else {
        vy_curr = std::clamp(vy_curr, vy_last - max_delta_vy, vy_last - min_delta_vy);
      }
      vy_last = vy_curr;
    }
  }

  motion_model_->applyConstraints(control_sequence_);
}

void Optimizer::updateStateVelocities(
  models::State & state) const
{
  updateInitialStateVelocities(state);
  propagateStateVelocitiesFromInitials(state);
}

void Optimizer::updateInitialStateVelocities(
  models::State & state) const
{
  xt::noalias(xt::view(state.vx, xt::all(), 0)) = static_cast<float>(state.speed.linear.x);
  xt::noalias(xt::view(state.wz, xt::all(), 0)) = static_cast<float>(state.speed.angular.z);

  if (isHolonomic()) {
    xt::noalias(xt::view(state.vy, xt::all(), 0)) = static_cast<float>(state.speed.linear.y);
  }
}

void Optimizer::propagateStateVelocitiesFromInitials(
  models::State & state) const
{
  motion_model_->predict(state);
}

void Optimizer::integrateStateVelocities(
  xt::xtensor<float, 2> & trajectory,
  const xt::xtensor<float, 2> & sequence) const
{
  float initial_yaw = static_cast<float>(tf2::getYaw(state_.pose.pose.orientation));

  const auto vx = xt::view(sequence, xt::all(), 0);
  const auto wz = xt::view(sequence, xt::all(), 1);

  auto traj_x = xt::view(trajectory, xt::all(), 0);
  auto traj_y = xt::view(trajectory, xt::all(), 1);
  auto traj_yaws = xt::view(trajectory, xt::all(), 2);

  xt::noalias(traj_yaws) = xt::cumsum(wz * settings_.model_dt, 0) + initial_yaw;

  auto yaw_cos = xt::roll(xt::eval(xt::cos(traj_yaws)), 1);
  auto yaw_sin = xt::roll(xt::eval(xt::sin(traj_yaws)), 1);
  xt::view(yaw_cos, 0) = cosf(initial_yaw);
  xt::view(yaw_sin, 0) = sinf(initial_yaw);

  auto && dx = xt::eval(vx * yaw_cos);
  auto && dy = xt::eval(vx * yaw_sin);

  if (isHolonomic()) {
    const auto vy = xt::view(sequence, xt::all(), 2);
    dx = dx - vy * yaw_sin;
    dy = dy + vy * yaw_cos;
  }

  xt::noalias(traj_x) = state_.pose.pose.position.x + xt::cumsum(dx * settings_.model_dt, 0);
  xt::noalias(traj_y) = state_.pose.pose.position.y + xt::cumsum(dy * settings_.model_dt, 0);
}

void Optimizer::integrateStateVelocities(
  models::Trajectories & trajectories,
  const models::State & state) const
{
  const float initial_yaw = static_cast<float>(tf2::getYaw(state.pose.pose.orientation));

  xt::noalias(trajectories.yaws) =
    xt::cumsum(state.wz * settings_.model_dt, {1}) + initial_yaw;

  auto yaw_cos = xt::roll(xt::eval(xt::cos(trajectories.yaws)), 1, 1);
  auto yaw_sin = xt::roll(xt::eval(xt::sin(trajectories.yaws)), 1, 1);
  xt::view(yaw_cos, xt::all(), 0) = cosf(initial_yaw);
  xt::view(yaw_sin, xt::all(), 0) = sinf(initial_yaw);

  auto && dx = xt::eval(state.vx * yaw_cos);
  auto && dy = xt::eval(state.vx * yaw_sin);

  if (isHolonomic()) {
    dx = dx - state.vy * yaw_sin;
    dy = dy + state.vy * yaw_cos;
  }

  xt::noalias(trajectories.x) = state.pose.pose.position.x +
    xt::cumsum(dx * settings_.model_dt, {1});
  xt::noalias(trajectories.y) = state.pose.pose.position.y +
    xt::cumsum(dy * settings_.model_dt, {1});
}

xt::xtensor<float, 2> Optimizer::getOptimizedTrajectory()
{
  const bool is_holo = isHolonomic();
  auto && sequence =
    xt::xtensor<float, 2>::from_shape({settings_.time_steps, is_holo ? 3u : 2u});
  auto && trajectories = xt::xtensor<float, 2>::from_shape({settings_.time_steps, 3});

  xt::noalias(xt::view(sequence, xt::all(), 0)) = control_sequence_.vx;
  xt::noalias(xt::view(sequence, xt::all(), 1)) = control_sequence_.wz;

  if (is_holo) {
    xt::noalias(xt::view(sequence, xt::all(), 2)) = control_sequence_.vy;
  }

  integrateStateVelocities(trajectories, sequence);
  return std::move(trajectories);
}

void Optimizer::updateControlSequence()
{
  const bool is_holo = isHolonomic();
  go2_trace::sink.one("critic_total",costs_);
  auto & s = settings_;
  const xt::xtensor<float,1> critic_base=costs_; // deep copy, never an expression alias
  auto bounded_noises_vx = state_.cvx - control_sequence_.vx;
  auto bounded_noises_wz = state_.cwz - control_sequence_.wz;
  xt::noalias(costs_) +=
    s.gamma / powf(s.sampling_std.vx, 2) * xt::sum(
    xt::view(control_sequence_.vx, xt::newaxis(), xt::all()) * bounded_noises_vx, 1, immediate);
  xt::noalias(costs_) +=
    s.gamma / powf(s.sampling_std.wz, 2) * xt::sum(
    xt::view(control_sequence_.wz, xt::newaxis(), xt::all()) * bounded_noises_wz, 1, immediate);

  if (is_holo) {
    auto bounded_noises_vy = state_.cvy - control_sequence_.vy;
    xt::noalias(costs_) +=
      s.gamma / powf(s.sampling_std.vy, 2) * xt::sum(
      xt::view(control_sequence_.vy, xt::newaxis(), xt::all()) * bounded_noises_vy,
      1, immediate);
  }

  go2_trace::sink.one("legacy_total_cost",costs_);
  const xt::xtensor<float,1> legacy_cross=costs_-critic_base;
  go2_trace::sink.one("legacy_cross_score",legacy_cross);
  auto legacy_policy_cost=costs_;go2_score::apply(legacy_policy_cost,critic_base,2);
  auto prior_policy_cost=costs_;go2_score::apply(prior_policy_cost,critic_base,3);
  go2_trace::sink.one("same_bank_legacy_policy_cost",legacy_policy_cost);
  go2_trace::sink.one("same_bank_prior_policy_cost",prior_policy_cost);
  const int raw_mode=go2_sync::raw_method();
  go2_score::apply(costs_,critic_base,raw_mode);
  go2_trace::sink.values("score_policy",{static_cast<float>(raw_mode),static_cast<float>(go2_score::body_method(raw_mode)),static_cast<float>(go2_score::policy(raw_mode)),1.f/static_cast<float>(settings_.batch_size)});
  if(arx14::index()>=4){
    const imm16::Filter filtered(go2_sync::current.history);
    go2_trace::sink.values("imm_probs",{float(filtered.p[0]),float(filtered.p[1]),float(filtered.p[2])});
  }
  go2_trace::sink.values("arx_model_id",{static_cast<float>(arx14::index())});
  go2_trace::sink.values("model_contract",{static_cast<float>(go2_score::model_policy(raw_mode)),static_cast<float>(go2_score::sampler_policy(raw_mode)),static_cast<float>(go2_score::selection_policy(raw_mode))});
  go2_trace::sink.one("total_cost",costs_);
  auto && costs_normalized = costs_ - xt::amin(costs_, immediate);
  auto && exponents = xt::eval(xt::exp(-1 / settings_.temperature * costs_normalized));
  auto && softmaxes = xt::eval(exponents / xt::sum(exponents, immediate));
  go2_trace::sink.one("weights",softmaxes);
  auto && softmaxes_extened = xt::eval(xt::view(softmaxes, xt::all(), xt::newaxis()));

  xt::noalias(control_sequence_.vx) = xt::sum(state_.cvx * softmaxes_extened, 0, immediate);
  xt::noalias(control_sequence_.wz) = xt::sum(state_.cwz * softmaxes_extened, 0, immediate);
  if (is_holo) {
    xt::noalias(control_sequence_.vy) = xt::sum(state_.cvy * softmaxes_extened, 0, immediate);
  }

  go2_trace::sink.sequence("weighted",control_sequence_);
  applyControlSequenceConstraints();
  go2_trace::sink.sequence("constrained",control_sequence_);
  go2_select::select(state_,costs_,control_sequence_,control_history_,settings_,costmap_,critics_data_.fail_flag);
}

geometry_msgs::msg::TwistStamped Optimizer::getControlFromSequenceAsTwist(
  const builtin_interfaces::msg::Time & stamp)
{
  unsigned int offset = settings_.shift_control_sequence ? 1 : 0;

  auto vx = control_sequence_.vx(offset);
  auto wz = control_sequence_.wz(offset);

  if (isHolonomic()) {
    auto vy = control_sequence_.vy(offset);
    return utils::toTwistStamped(vx, vy, wz, stamp, costmap_ros_->getBaseFrameID());
  }

  return utils::toTwistStamped(vx, wz, stamp, costmap_ros_->getBaseFrameID());
}

void Optimizer::setMotionModel(const std::string & model)
{
  if (model == "DiffDrive") {
    motion_model_ = std::make_shared<DiffDriveMotionModel>();
  } else if (model == "Omni") {
    motion_model_ = std::make_shared<OmniMotionModel>();
  } else if (model == "Ackermann") {
    motion_model_ = std::make_shared<AckermannMotionModel>(parameters_handler_, name_);
  } else {
    throw nav2_core::ControllerException(
            std::string(
              "Model " + model + " is not valid! Valid options are DiffDrive, Omni, "
              "or Ackermann"));
  }
  motion_model_->initialize(settings_.constraints, settings_.model_dt);
}

void Optimizer::setSpeedLimit(double speed_limit, bool percentage)
{
  auto & s = settings_;
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    s.constraints.vx_max = s.base_constraints.vx_max;
    s.constraints.vx_min = s.base_constraints.vx_min;
    s.constraints.vy = s.base_constraints.vy;
    s.constraints.wz = s.base_constraints.wz;
  } else {
    if (percentage) {
      // Speed limit is expressed in % from maximum speed of robot
      double ratio = speed_limit / 100.0;
      s.constraints.vx_max = s.base_constraints.vx_max * ratio;
      s.constraints.vx_min = s.base_constraints.vx_min * ratio;
      s.constraints.vy = s.base_constraints.vy * ratio;
      s.constraints.wz = s.base_constraints.wz * ratio;
    } else {
      // Speed limit is expressed in absolute value
      double ratio = speed_limit / s.base_constraints.vx_max;
      s.constraints.vx_max = s.base_constraints.vx_max * ratio;
      s.constraints.vx_min = s.base_constraints.vx_min * ratio;
      s.constraints.vy = s.base_constraints.vy * ratio;
      s.constraints.wz = s.base_constraints.wz * ratio;
    }
  }
  motion_model_->initialize(settings_.constraints, settings_.model_dt);
}

models::Trajectories & Optimizer::getGeneratedTrajectories()
{
  return generated_trajectories_;
}

}  // namespace mppi
