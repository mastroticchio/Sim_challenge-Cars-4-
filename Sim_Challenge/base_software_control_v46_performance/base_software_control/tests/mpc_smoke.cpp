#include "control/lateral_mpc.hpp"
#include <cmath>
#include <iostream>
int main(){for(double v:{10.,20.,40.,60.,80.}) for(double k:{0.,0.002,-0.002}) {control::LateralMpc m; control::MpcInputState st; st.vx=v; st.yaw_rate=v*k; st.has_delta_meas=true; for(int i=0;i<30;i++){auto r=m.Step(st,.01,[&](double s,control::MpcHorizonPoint& h){h.s=s;h.vx_ref=v;h.kappa=k;}); if(r.fault || !std::isfinite(r.steer_cmd) || std::abs(r.steer_cmd)>.321001) return 1; st.delta_meas=r.steer_cmd;st.s+=v*.01;}} std::cout<<"450 MPC calls passed\n";}
