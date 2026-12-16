import re
P='src/d_hospital_navigation2/config/'; s=open(P+'nav2_params.yaml').read()
def r(a,b,n=1):
    global s; assert s.count(a)==n,(a,s.count(a)); s=s.replace(a,b)
r('    robot_base_frame: base_link\n    odom_topic: /odom    \n','''    robot_base_frame: base_footprint
    odom_topic: /odom
    # Replans at 1 Hz without recoveries: no automatic spins or back-ups near people.
    default_nav_to_pose_bt_xml: $(find-pkg-share nav2_bt_navigator)/behavior_trees/navigate_w_replanning_time.xml
''')
r('robot_base_frame: base_link','robot_base_frame: base_footprint',3)
r('required_movement_radius: 0.5','required_movement_radius: 0.2')
r('      stateful: True\n      plugin: "nav2_controller::SimpleGoalChecker"\n      xy_goal_tolerance: 0.75\n      yaw_goal_tolerance: 0.75','      stateful: True\n      plugin: "nav2_controller::SimpleGoalChecker"\n      xy_goal_tolerance: 0.12\n      yaw_goal_tolerance: 0.35')
r('      min_vel_x: 0.0\n','      # The physical front of the robot is -x: forward motion has negative linear.x.\n      min_vel_x: -0.12\n')
r('      max_vel_x: 0.26\n','      max_vel_x: 0.0\n'); r('      max_speed_xy: 0.26\n','      max_speed_xy: 0.12\n'); r('      max_vel_theta: 1.0\n','      max_vel_theta: 0.4\n')
r('      acc_lim_x: 2.5\n','      acc_lim_x: 0.5\n'); r('      decel_lim_x: -2.5\n','      decel_lim_x: -0.5\n'); r('      acc_lim_theta: 3.2\n','      acc_lim_theta: 1.0\n'); r('      decel_lim_theta: -3.2\n','      decel_lim_theta: -1.0\n')
r('      vtheta_samples: 10\n','      vtheta_samples: 20\n'); r('      xy_goal_tolerance: 0.75\n      trans_stopped_velocity: 0.75\n','      xy_goal_tolerance: 0.12\n      trans_stopped_velocity: 0.05\n')
r('"BaseObstacle", ','"ObstacleFootprint", '); r('BaseObstacle.scale','ObstacleFootprint.scale')
r('PathAlign.forward_point_distance: 0.1','PathAlign.forward_point_distance: -0.1'); r('GoalAlign.forward_point_distance: 0.1','GoalAlign.forward_point_distance: -0.1')
fp='# 29.5 x 20 cm, with margin because the chassis position around base_footprint is approximate\n      footprint: "[[-0.20, -0.11], [-0.20, 0.11], [0.25, 0.11], [0.25, -0.11]]"'
r('      robot_radius: 0.15\n','      '+fp+'\n',2); r('      resolution: 0.1\n','      resolution: 0.05\n',2); r('inflation_radius: 0.40','inflation_radius: 0.35',2)
r('      tolerance: 0.5\n','      tolerance: 0.1\n')
r('max_velocity: [0.26, 0.0, 1.0]','max_velocity: [0.12, 0.0, 0.4]'); r('min_velocity: [-0.26, 0.0, -1.0]','min_velocity: [-0.12, 0.0, -0.4]'); r('max_accel: [2.5, 0.0, 3.2]','max_accel: [0.5, 0.0, 1.0]'); r('max_decel: [-2.5, 0.0, -3.2]','max_decel: [-0.5, 0.0, -1.0]'); r('velocity_timeout: 1.0','velocity_timeout: 0.5')
open(P+'nav2_params_minihema.yaml','w').write('# Nav2 for the physical MiniHema: nav2_params.yaml with the limits measured on 2026-12-15.\n'+s)
