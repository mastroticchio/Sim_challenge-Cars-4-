#!/bin/bash
set -e
C=/home/mbb/sim_challenge/sim_challenge_base_software/control
cd "$(dirname "$0")"
g++ -O2 -std=c++20 -DNDEBUG -I$C/include -I/usr/include/eigen3 $C/src/racing_controller.cpp $C/src/lateral_mpc.cpp replay_ilc.cpp -o replay_ilc -lpthread
echo built replay_ilc
