#!/bin/bash
# runs all scenarios, 6 in parallel (domains 87..92); results -> out/summary.txt
D=$(dirname "$(readlink -f "$0")"); cd $D; : > out/summary.txt
jobs_list=()
for cfg in "base nav2_params_base.yaml bt_base.xml" "G+G2 nav2_params_g2.yaml bt_g.xml"; do
 for goal in "A_ahead 15.75 1.08 0.1187" "B_arrow8deg 15.75 1.08 0.2587" "C_side0.3 14.81 0.57 0.1187"; do
  for noise in "normal 0.07 1.5" "harsh 0.12 3.0"; do
   for seed in 1 2 3; do jobs_list+=("$cfg|$goal|$noise|$seed"); done; done; done; done
run() { IFS='|' read -r cfg goal noise seed <<< "$1"; set -- $cfg; C=$1 P=$2 B=$3; set -- $goal; G=$1 GX=$2 GY=$3 GW=$4; set -- $noise; NZ=$1 S=$2 Y=$3
  NAME="${C}_${G}_${NZ}_s${seed}"; NOISE_SIG=$S NOISE_YAW=$Y timeout 330 ./run_one.sh $DOM $NAME $P $B $seed $GX $GY $GW 240 >> out/summary.txt 2>&1; }
i=0
for j in "${jobs_list[@]}"; do
  DOM=$((87 + i % 6)); ( DOM=$DOM; run "$j" ) & i=$((i+1))
  if (( i % 6 == 0 )); then wait; fi
done; wait; echo ALL DONE >> out/summary.txt
