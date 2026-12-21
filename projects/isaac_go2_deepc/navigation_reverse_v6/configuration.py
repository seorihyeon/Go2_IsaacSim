"""Keep geometry and all shared settings identical across controller bundles."""
from pathlib import Path
from footprint import nav_parameters

HERE = Path(__file__).resolve().parent

MPPI = '''      plugin: nav2_mppi_controller::MPPIController
      motion_model: Omni
      time_steps: 30
      model_dt: 0.10
      batch_size: 2000
      iteration_count: 1
      vx_std: 0.12
      vy_std: 0.10
      wz_std: 0.25
      vx_max: 0.30
      vx_min: -0.10
      vy_max: 0.20
      wz_max: 0.70
      ax_max: 0.6
      ax_min: -0.6
      ay_max: 0.4
      ay_min: -0.4
      az_max: 1.5
      temperature: 0.1
      gamma: 0.015
      prune_distance: 2.0
      transform_tolerance: 0.3
      visualize: false
      regenerate_noises: false
      retry_attempt_limit: 1
      open_loop: false
      critics: [ConstraintCritic, CostCritic, GoalCritic, PathAlignCritic, PathFollowCritic]
      ConstraintCritic:
        enabled: true
        cost_power: 1
        cost_weight: 4.0
      CostCritic:
        enabled: true
        cost_power: 1
        cost_weight: 3.81
        critical_cost: 300.0
        collision_cost: 1000000.0
        consider_footprint: true
        trajectory_point_step: 1
        near_goal_distance: 0.5
      GoalCritic:
        enabled: true
        cost_power: 1
        cost_weight: 5.0
        threshold_to_consider: 1.4
      PathAlignCritic:
        enabled: true
        cost_power: 1
        cost_weight: 3.0
        max_path_occupancy_ratio: 0.05
        trajectory_point_step: 2
        threshold_to_consider: 0.35
        offset_from_furthest: 8
        use_path_orientations: false
      PathFollowCritic:
        enabled: true
        cost_power: 1
        cost_weight: 20.0
        offset_from_furthest: 5
        threshold_to_consider: 0.5
'''

def original_parameters(mode):
    text = nav_parameters('measured')
    if mode == 'baseline': return text
    assert mode == 'mppi'
    start = text.index('      plugin: nav2_smac_planner::SmacPlannerHybrid')
    stop = text.index('controller_server:')
    text = text[:start] + '''      plugin: nav2_navfn_planner::NavfnPlanner
      tolerance: 0.25
      use_astar: false
      allow_unknown: false
      use_final_approach_orientation: true
''' + text[stop:]
    start = text.index('      plugin: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
    stop = text.index('global_costmap:')
    return text[:start] + MPPI + text[stop:]


def parameters(mode):
    import json
    from control import CONTRACT,MODES
    assert mode in MODES
    text=original_parameters('mppi')
    cap=CONTRACT['original_reverse'] if mode=='original' else CONTRACT['reverse']
    text=text.replace('vx_min: -0.10','vx_min: -'+str(cap))
    if mode not in ['preference','reverse']:return text
    text=text.replace('PathAlignCritic, PathFollowCritic]','PathAlignCritic, PathFollowCritic, Go2GoalMotionCritic]')
    extra=('      Go2GoalMotionCritic:\n'
           '        enabled: true\n'
           '        prefer_reverse: true\n'
           '        response_target: '+('true' if mode=='reverse' else 'false')+'\n'
           '        reverse_weight: 8.0\n        response_weight: 4.0\n        max_cost: 20.0\n')
    for name in ['reverse','forward','left','right']:
        extra+='        '+('back_speed' if name=='reverse' else name+'_speed')+': '+str(CONTRACT['target_'+name])+'\n'
    return text.replace('global_costmap:',extra+'global_costmap:',1)
