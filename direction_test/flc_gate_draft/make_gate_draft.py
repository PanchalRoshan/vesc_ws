"""2026-12-13: build DRAFT copies of it2_flc_node.py / t1_flc_node.py with the low-speed / speed-up slip gate (AH) + slip_deadband 0.05.
Reads the ORIGINALS from src (= git HEAD, backed up in direction_test/backup_2026-12-13_flc), writes drafts + diffs here. src is NOT touched."""
import os, sys
SRC = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/ros2_vesc_drv/ros2_vesc_drv')
OUT = os.path.dirname(os.path.abspath(__file__))
DOC = """  * 2026-12-13 low-speed / speed-up slip gate (dry run 12-13, 4 Nav2 drives): on a normal
    floor the radar reads only ~0.75 of the wheel speed at 0.17-0.30 m/s and lags ~0.4 s when
    the robot speeds up -> fake slip 0.2-0.4 -> the controller would have cut up to 40 % of the
    duty. Now slip counts only after the wheels have stayed above gate_wheel_omega (2.3 rad/s
    = 0.33 m/s) for gate_hold_time (1.0 s); slip_deadband 0.02 -> 0.05 (radar noise at cruise).
    Offline replay of the dry-run data (real code, 50 Hz): cuts > 0.005 duty 8.0 s -> 0 s,
    biggest cut 40 % -> 11 % of the duty (T1: 43 % -> 11 %).
    gate_wheel_omega 0, gate_hold_time 0, slip_deadband 0.02 = the previous behaviour.
"""
def patch(name, deadband_old, deadband_new):
    s = open(os.path.join(SRC, name)).read()
    def sub1(old, new):
        nonlocal s
        assert s.count(old) == 1, (name, old[:60], s.count(old))
        s = s.replace(old, new)
    sub1("thesis pedal).\n", "thesis pedal).\n" + DOC)
    sub1(deadband_old, deadband_new +
         '        self.declare_parameter("gate_wheel_omega", 2.3)   # rad/s (= 0.33 m/s): below this slip counts as 0 (2026-12-13)\n'
         '        self.declare_parameter("gate_hold_time", 1.0)     # s the wheels must stay above gate_wheel_omega first (2026-12-13)\n')
    sub1('        self.deadband = float(g("slip_deadband").value)\n',
         '        self.deadband = float(g("slip_deadband").value)\n'
         '        self.gate_w = float(g("gate_wheel_omega").value)\n'
         '        self.gate_hold = float(g("gate_hold_time").value)\n')
    sub1('        self._load_params()\n',
         '        self._load_params()\n'
         '        self._t_above: Optional[float] = None    # when the wheels rose above gate_wheel_omega (2026-12-13 gate)\n')
    sub1('        s = max(0.0, min(1.0, self._s))\n',
         '        # 2026-12-13 low-speed / speed-up gate: the radar under-reads below ~0.33 m/s and lags\n'
         '        # ~0.4 s when the robot speeds up -> fake slip. Count slip only after the wheels have\n'
         '        # stayed above gate_wheel_omega for gate_hold_time.\n'
         '        if self._wheel_omega() < self.gate_w:\n'
         '            self._t_above = None\n'
         '            return 0.0\n'
         '        if self._t_above is None:\n'
         '            self._t_above = now\n'
         '        if now - self._t_above < self.gate_hold:\n'
         '            return 0.0\n\n'
         '        s = max(0.0, min(1.0, self._s))\n')
    open(os.path.join(OUT, name), 'w').write(s); print('wrote draft', name)
patch('it2_flc_node.py', '        self.declare_parameter("slip_deadband", 0.02)\n',
      '        self.declare_parameter("slip_deadband", 0.05)      # 2026-12-13 (was 0.02): radar noise at cruise gave 2-5 % fake slip\n')
patch('t1_flc_node.py', '        self.declare_parameter("slip_deadband", 0.02)  # ignore |s| below this\n',
      '        self.declare_parameter("slip_deadband", 0.05)  # ignore |s| below this. 2026-12-13 (was 0.02): radar noise at cruise gave 2-5 % fake slip\n')
