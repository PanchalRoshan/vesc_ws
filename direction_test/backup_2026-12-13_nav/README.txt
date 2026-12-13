Backup 2026-12-13 ~15:55 of the ORIGINAL navigation files, taken BEFORE the "W2" change
(forward escape + obstacle zones + 200 ms timeout). Originals = git commit 6ec7b0a.
Details and simulator results: ~/vesc_ws/RADAR_TRACTION_RECORD.md, entries N3 and N4.

Files:
  nav2_params.yaml                -> src/sabby_robby_hardware/sabby_nav/config/nav2_params.yaml
  navigate_to_pose_no_spin.xml    -> src/sabby_robby_hardware/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
  MD5SUMS                         checksums of these originals

Restore (on the laptop or the NUC):
  cd ~/vesc_ws
  cp direction_test/backup_2026-12-13_nav/nav2_params.yaml src/sabby_robby_hardware/sabby_nav/config/
  cp direction_test/backup_2026-12-13_nav/navigate_to_pose_no_spin.xml src/sabby_robby_hardware/sabby_nav/behavior_trees/
  colcon build --packages-select sabby_nav      (plain build, no --symlink-install)
  then restart the navigation launch.
Or with git:  git checkout 6ec7b0a -- src/sabby_robby_hardware/sabby_nav/config/nav2_params.yaml src/sabby_robby_hardware/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
