"""Insert observation-only copies into exact Nav2 1.3.14 sources."""
from pathlib import Path
import hashlib,json
HERE=Path(__file__).resolve().parent
def main():
    src=HERE/'upstream';dest=HERE/'instrumented';dest.mkdir(exist_ok=True)
    for p in src.glob('*.cpp'):(dest/p.name).write_bytes(p.read_bytes())
    def edit(name,old,new):
        p=dest/name;text=p.read_text(encoding='utf-8');assert text.count(old)==1,(name,old)
        p.write_text(text.replace(old,new),encoding='utf-8',newline='\n')
    edit('optimizer.cpp','#include <limits>','#include "trace_sink.hpp"\n#include <limits>')
    edit('optimizer.cpp','    generateNoisedTrajectories();','''    go2_trace::sink.begin(static_cast<uint64_t>(state_.pose.header.stamp.sec)*1000000000ULL+state_.pose.header.stamp.nanosec);
    go2_trace::sink.sequence("nominal",control_sequence_);
    go2_trace::sink.values("metadata",{static_cast<float>(state_.pose.pose.position.x),static_cast<float>(state_.pose.pose.position.y),static_cast<float>(tf2::getYaw(state_.pose.pose.orientation)),static_cast<float>(goal_.position.x),static_cast<float>(goal_.position.y),static_cast<float>(state_.speed.linear.x),static_cast<float>(state_.speed.linear.y),static_cast<float>(state_.speed.angular.z),settings_.temperature,settings_.gamma,static_cast<float>(settings_.shift_control_sequence),settings_.model_dt,settings_.constraints.ax_max,settings_.constraints.ax_min,settings_.constraints.ay_max,settings_.constraints.ay_min,settings_.constraints.az_max,settings_.constraints.vx_min,settings_.constraints.vx_max,settings_.constraints.vy,settings_.constraints.wz,settings_.sampling_std.vx,settings_.sampling_std.vy,settings_.sampling_std.wz});
    generateNoisedTrajectories();''')
    edit('optimizer.cpp','  noise_generator_.generateNextNoises();','''  go2_trace::sink.two("sampled_vx",state_.cvx);go2_trace::sink.two("sampled_vy",state_.cvy);go2_trace::sink.two("sampled_wz",state_.cwz);
  noise_generator_.generateNextNoises();''')
    edit('optimizer.cpp','  integrateStateVelocities(generated_trajectories_, state_);','''  integrateStateVelocities(generated_trajectories_, state_);
  go2_trace::sink.two("candidate_vx",state_.cvx);go2_trace::sink.two("candidate_vy",state_.cvy);go2_trace::sink.two("candidate_wz",state_.cwz);
  go2_trace::sink.two("predicted_vx",state_.vx);go2_trace::sink.two("predicted_vy",state_.vy);go2_trace::sink.two("predicted_wz",state_.wz);
  go2_trace::sink.two("trajectory_x",generated_trajectories_.x);go2_trace::sink.two("trajectory_y",generated_trajectories_.y);go2_trace::sink.two("trajectory_yaw",generated_trajectories_.yaws);''')
    edit('optimizer.cpp','  const bool is_holo = isHolonomic();\n  auto & s = settings_;','''  const bool is_holo = isHolonomic();
  go2_trace::sink.one("critic_total",costs_);
  auto & s = settings_;''')
    edit('optimizer.cpp','  auto && costs_normalized = costs_ - xt::amin(costs_, immediate);','''  go2_trace::sink.one("total_cost",costs_);
  auto && costs_normalized = costs_ - xt::amin(costs_, immediate);''')
    edit('optimizer.cpp','  auto && softmaxes_extened =','  go2_trace::sink.one("weights",softmaxes);\n  auto && softmaxes_extened =')
    edit('optimizer.cpp','  applyControlSequenceConstraints();','''  go2_trace::sink.sequence("weighted",control_sequence_);
  applyControlSequenceConstraints();
  go2_trace::sink.sequence("constrained",control_sequence_);''')
    edit('optimizer.cpp','  utils::savitskyGolayFilter(control_sequence_, control_history_, settings_);','''  go2_trace::sink.history("history_before",control_history_);
  utils::savitskyGolayFilter(control_sequence_, control_history_, settings_);
  go2_trace::sink.history("history_after",control_history_);
  go2_trace::sink.sequence("filtered",control_sequence_);''')
    edit('optimizer.cpp','  last_command_vel_ = control.twist;','''  go2_trace::sink.values("returned_command",{static_cast<float>(control.twist.linear.x),static_cast<float>(control.twist.linear.y),static_cast<float>(control.twist.angular.z)});
  last_command_vel_ = control.twist;''')
    edit('optimizer.cpp','  return control;','''  go2_trace::sink.sequence("next_warmstart",control_sequence_);
  go2_trace::sink.finish();
  return control;''')
    edit('optimizer.cpp','  reset(false /*Don\'t reset zone-based speed limits after fallback*/);','''  go2_trace::sink.finish(true);
  reset(false /*Don't reset zone-based speed limits after fallback*/);''')
    edit('critic_manager.cpp','#include "nav2_mppi_controller/critic_manager.hpp"','#include "nav2_mppi_controller/critic_manager.hpp"\n#include "trace_sink.hpp"')
    edit('critic_manager.cpp','  for (const auto & critic : critics_) {','  std::size_t trace_index=0;\n  for (const auto & critic : critics_) {')
    edit('critic_manager.cpp','    critic->score(data);','''    xt::xtensor<float,1> before;
    if(go2_trace::sink.active)before=data.costs;
    critic->score(data);
    if(go2_trace::sink.active){xt::xtensor<float,1> delta=data.costs-before;go2_trace::sink.one("critic_"+critic_names_[trace_index],delta);}
    ++trace_index;''')
    (dest/'trace_sink.hpp').write_bytes((HERE/'trace_sink.hpp').read_bytes())
    manifest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in src.iterdir() if p.is_file()}
    (HERE/'upstream_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    print('OBSERVATION_INSERTIONS_READY')
if __name__=='__main__':main()
