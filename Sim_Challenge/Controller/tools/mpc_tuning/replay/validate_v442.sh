#!/bin/bash
# Validazione v4.4.2 su testbed: cambio predittivo e ILC iniziale (traj_filo2, set CMA con grip 0.795, cambio reale)
cd /home/mbb/sim_challenge/mpc_tuning
export TRAJ=/home/mbb/sim_challenge/traj_db/traj_filo2.csv REAL_GEARBOX=1
P="use_csv_speed=1 mpc_w_ey=5.17946 mpc_w_course=14.5756 mpc_w_yaw=20 mpc_w_du=60.9901 grip_scale=0.795 brake_grip_scale=0.927851 mpc_alpha_r_limit=0.0944567"
OLD="upshift_rpm=7850 shift_lookahead=0.06"
ILC=/home/mbb/sim_challenge/mpc_tuning/replay/rep_g0.795_ilc.csv
run(){ # nome Iz sf sr grip env extra
  local name=$1; shift; local iz=$1 sf=$2 sr=$3 gr=$4 ilc=$5; shift 5
  ( if [ "$ilc" = 1 ]; then export ILC_INIT=$ILC; fi
    ./testbed_tune $iz $sf $sr 1326.3 6 - 0 plant_rear_grip=$gr $P "$@" | grep RESULT | sed "s/^/$name /" ) > /tmp/v442_$name.txt &
}
for sc in "nom 780 0.58 0.10 1.0" "izb 700 0.50 0.05 1.0" "izh 900 0.70 0.20 1.0" "g97 780 0.58 0.10 0.97"; do
  set -- $sc
  run A_old_$1 $2 $3 $4 $5 0 $OLD
  run B_new_$1 $2 $3 $4 $5 0
  run C_new_ilc_$1 $2 $3 $4 $5 1
done
wait
cat /tmp/v442_*.txt
