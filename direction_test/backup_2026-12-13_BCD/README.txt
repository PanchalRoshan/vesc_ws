2026-12-13 ~18:00  ORIGINALS (git 320cb52, = robot) before fixes B (goal keeper), C (heading hold), D (forward escape 0.15 m/s).
Paths are relative to ~/vesc_ws/src/sabby_robby_hardware/sabby_nav/.
Restore one file:   cp <file> ~/vesc_ws/src/sabby_robby_hardware/sabby_nav/<file>
Restore all:        cd ~/vesc_ws/direction_test/backup_2026-12-13_BCD && cp --parents $(find . -type f ! -name MD5SUMS ! -name README.txt) ~/vesc_ws/src/sabby_robby_hardware/sabby_nav/
   (or: git checkout 320cb52 -- src/sabby_robby_hardware/sabby_nav)   then plain colcon build --packages-select sabby_nav
New files added by B (delete to undo): sabby_nav/goal_core.py, sabby_nav/goal_keeper.py, test/test_goal_core.py
