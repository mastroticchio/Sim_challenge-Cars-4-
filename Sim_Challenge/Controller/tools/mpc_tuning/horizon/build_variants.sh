#!/bin/bash
# Compila varianti del testbed con orizzonte MPC diverso usando una COPIA dell'header (il pacchetto non viene toccato)
set -e
C=/home/mbb/sim_challenge/sim_challenge_base_software/control
cd "$(dirname "$0")"
for v in "25 0.04" "38 0.04" "50 0.04" "25 0.06" "38 0.06"; do
  set -- $v; N=$1; DT=$2; tag=N${N}_dt${DT/0./}
  mkdir -p inc_$tag/control
  sed -e "s/static constexpr int kN = 25;/static constexpr int kN = $N;/" \
      -e "s/double dt_mpc           = 0.04;/double dt_mpc           = $DT;/" $C/include/control/lateral_mpc.hpp > inc_$tag/control/lateral_mpc.hpp
  grep -q "kN = $N;" inc_$tag/control/lateral_mpc.hpp
  g++ -O2 -std=c++20 -DNDEBUG -Iinc_$tag -I$C/include -I/usr/include/eigen3 \
      $C/src/racing_controller.cpp $C/src/lateral_mpc.cpp ../testbed_tune.cpp -o tb_$tag -lpthread &
done
wait; ls tb_*
