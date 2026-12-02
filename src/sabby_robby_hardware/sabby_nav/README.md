# sabby_nav

Nav2 setup for Sabby Robby: clean corridor map, RTAB-Map localisation, and a Twist (m/s, rad/s)
-> duty-fraction converter in front of `cmdv_mapper`.

## Run order (every time)
1. Your normal bringup (VESC drivers, cmdv_mapper, odometry, OAK-D, depthimage_to_laserscan -> /scan).
2. Map + localisation:

       ros2 launch sabby_nav localization.launch.py                # RTAB-Map on ~/maps/rtabmap_map2.db
       # no RTAB-Map: you say where the robot stood when the bringup was started (fresh bringup!)
       ros2 launch sabby_nav localization.launch.py mode:=static
       # defaults: corridor centre line, 2 m from the near end, along the corridor
       # (init_x:=11.2 init_y:=0.455 init_yaw:=0.118). The map origin (0,0) is ~9 m OUTSIDE the
       # clean corridor, so the robot is NOT at (0,0) any more.
       # With the wheels lifted the real place does not matter: the robot only "drives" in odometry.

   RTAB-Map publishes map -> odom as an IDENTITY transform from the first second, before it has
   found its place in the database, so `tf2_echo map odom` printing something proves nothing.
   Move the robot slightly (or just wait ~10 s), then check:

       ros2 topic echo /rtabmap/localization_pose --once --field pose.covariance

   First number 9999.0 = NOT localised yet. A small number (well below 1) = localised.
   Only then start navigation. Extra RTAB-Map flags from your mapping launch (but never
   --delete_db_on_start) go in `rtabmap_args:="--Reg/Force3DoF true"`; RTAB-Map splits that string
   at spaces itself. `--ros-args --params-file ...` does NOT work inside it (silently ignored).

3. Navigation (+ RViz):

       ros2 launch sabby_nav navigation.launch.py

4. In RViz click **2D Goal Pose** on a free spot in the corridor. ("2D Pose Estimate" is not used; RTAB-Map localises itself.)

The clean map is published on **/clean_map** (not /map), so RTAB-Map's own grid cannot overwrite it.

## Before the first drive
`twist_to_duty` is uncalibrated (speed_per_duty = 1.0: 0.2 m/s is sent as duty 0.2). Do the calibration
below first, or run the very first test with the drive wheels off the ground / robot on blocks.
Keep the e-stop in reach. Nav2 is limited to 0.1 m/s and 0.3 rad/s in config/nav2_params.yaml.

Nav2's robot_base_frame is `base_footprint` (the drive-wheel axle, the point the robot turns about);
`base_link` is 0.193 m behind it in the URDF.
Footprint (base_footprint frame): [[0.162, 0.30], [0.162, -0.30], [-0.498, -0.30], [-0.498, 0.30]]
(= [[0.355, 0.30], [0.355, -0.30], [-0.305, -0.30], [-0.305, 0.30]] in the base_link frame;
half-width = measured wheel centre-to-centre 0.515 / 2 + half a wheel width; re-measure the width over the wheels).
Only the RTAB-Map database copy ~/maps/rtabmap_map2.db is used; never start rtab_mapping.launch.py
(--delete_db_on_start) with that path.

## twist_to_duty

`cmdv_mapper` treats `/cmd_vel` as **duty fractions** (-1..1), not m/s and rad/s.
`twist_to_duty` sits in front of it and converts a normal Twist:

    Nav2 / teleop --/cmd_vel_phys--> twist_to_duty --/cmd_vel--> cmdv_mapper (unchanged)

Open loop. With the defaults (`speed_per_duty: 1.0`) straight driving passes through 1:1
(0.2 m/s -> linear.x 0.2), i.e. "duty = m/s" until you calibrate. Turning is NOT 1:1: rad/s is converted
with track/2 (0.5 rad/s -> angular.z 0.1335), because cmdv_mapper uses angular.z as a duty difference
between the sides, not as rad/s.

### Install
The package folder must be exactly `~/vesc_ws/src/sabby_robby_hardware/sabby_nav` (`colcon list` must show
`sabby_nav` once). Then

    cd ~/vesc_ws
    colcon build --packages-select sabby_nav
    source install/setup.bash

### Run
    ros2 launch sabby_nav twist_to_duty.launch.py

Keyboard teleop in real units (m/s, rad/s):

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_phys -p speed:=0.15 -p turn:=0.3

### Desk test without driving (do not run the VESC bringup)
    ros2 launch sabby_nav twist_to_duty.launch.py
    ros2 topic echo /cmd_vel                       # second terminal
    ros2 topic pub --once /cmd_vel_phys geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
    # expect linear.x 0.2, angular.z 0.0 (defaults)

### Calibrate speed_per_duty / deadband (robot on the floor, ~3 m free, e-stop in reach)
Bypass the converter and send raw duty straight to cmdv_mapper, read the real speed from /odom.
Start LOW (the duty at which you normally creep, e.g. 0.08) and only then go up; d1 and d2 can be
any two duties at which the robot really moves (example: d1 = 0.10, d2 = 0.20):

    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}}"
    ros2 topic echo /odom --field twist.twist.linear.x     # note v1 once it is steady, Ctrl+C the pub
    # repeat with x: 0.20  -> v2

    s = (v2 - v1) / (d2 - d1)            # m/s per unit duty
    b = d1 - v1 / s                      # dead band (duty where it starts to move)
    speed_per_duty = s * (1 - b)

Check the odometry scale once with a tape measure (the code uses wheel radius 0.1616 m, the URDF 0.1485 m):
read `ros2 topic echo /odom --field pose.pose.position.x --once` before and after a ~2 m straight drive and
compare the difference with the tape. Ratio = tape / odom; if it is not close to 1.00, WHEEL_RADIUS in
`ros2_odometry_estimation` is wrong by that factor.

Set live, no restart:

    ros2 param set /twist_to_duty speed_per_duty <value>
    ros2 param set /twist_to_duty deadband <b>

Then write the numbers into `config/twist_to_duty.yaml`.

### Safety built in
* zero duty is sent once if no command arrives for `cmd_timeout` (0.5 s)
* no wheel gets more than `max_wheel_duty` (0.5); the turning ratio is preserved when scaled
* NaN/inf commands stop the robot; invalid parameter values are rejected

### Tests (no ROS needed)
    python3 -m unittest discover -s test -v
