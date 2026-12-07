# Esporta un log sim_logger (500 Hz) in CSV a 100 Hz per il replay nel controllore (eseguire nel container)
import sys, pandas as pd, numpy as np
src, dst = sys.argv[1], sys.argv[2]
cols = ['t','out_x','out_y','out_heading','out_vx','out_vy','out_omegaz','out_ax','out_ay','out_steering_wheel_angle',
        'out_engine_rpm','out_gear_data','out_wheel_fl','out_wheel_fr','out_wheel_rl','out_wheel_rr',
        'out_brake_fl_pressure','out_brake_fr_pressure','out_brake_rl_pressure','out_brake_rr_pressure',
        'out_track_limit_fl','out_track_limit_fr','out_track_limit_rl','out_track_limit_rr','out_lap_count','out_lap_time',
        'in_steering_cmd','in_accelerator_pedal_cmd','in_gear_cmd','in_brake_fl_cmd']
df = pd.read_csv(src, usecols=cols)[cols].iloc[::5]
df.to_csv(dst, index=False, header=False, na_rep='nan', float_format='%.6g')
print(dst, len(df))
