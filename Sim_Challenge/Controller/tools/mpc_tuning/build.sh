#!/bin/bash
# Compila il testbed di tuning contro i sorgenti ATTUALI del controllore (eseguire dentro sim_challenge_container)
set -e
C=/home/mbb/sim_challenge/sim_challenge_base_software/control
cd "$(dirname "$0")"
g++ -O2 -std=c++20 -DNDEBUG -I$C/include -I/usr/include/eigen3 \
    $C/src/racing_controller.cpp $C/src/lateral_mpc.cpp testbed_tune.cpp -o testbed_tune -lpthread
echo "built testbed_tune"
