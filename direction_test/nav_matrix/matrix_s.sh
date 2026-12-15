#!/bin/bash
# 2026-12-14 COPY matrix_s.sh: STRAIGHTENED map (MAPSTRAIGHT=1 coordinates, run_sim_s.sh)
# 2026-12-13 SIM ONLY: run scenarios (scen.py) for one params variant, NPAR in parallel on separate ROS domains.
# usage: matrix.sh TAG PARAMS_YAML [BT_XML|-] [SCENARIOS...]   (env NPAR, default 3; DOMBASE default 90)
M=$(dirname "$(readlink -f "$0")"); cd $M; TAG=$1; PRM=$(readlink -f $2); BT=${3:--}; shift 3 2>/dev/null
SC=${@:-$(python3 scen.py list)}; NPAR=${NPAR:-3}; DB=${DOMBASE:-90}; mkdir -p out logs
lane() {   # lane K: runs every NPAR-th scenario on domain DB+K
  local k=$1; local i=0
  for s in $SC; do
    if [ $((i % NPAR)) -eq $k ]; then
      eval "$(MAPSTRAIGHT=1 python3 scen.py env $s)"
      ( export SX SY SYAW GX GY GYAW OBST DOM=$((DB + k)); [ "$BT" != "-" ] && export SIM_BT=$(readlink -f $BT); ./run_sim_s.sh ${s}__$TAG $PRM $TMO ) > logs/${s}__$TAG.log 2>&1
    fi
    i=$((i + 1))
  done
}
for k in $(seq 0 $((NPAR - 1))); do lane $k & sleep 3; done
wait; echo "MATRIX $TAG DONE"
