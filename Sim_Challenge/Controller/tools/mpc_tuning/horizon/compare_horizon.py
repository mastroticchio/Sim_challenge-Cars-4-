# Confronta varianti di orizzonte MPC sulla pianta identificata (4 scenari, 5 giri, traj_filo3, use_csv_speed)
import sys, os, json, subprocess, numpy as np
from concurrent.futures import ThreadPoolExecutor
sys.path.insert(0, '..'); import tune_mpc as T
HERE=os.path.dirname(os.path.abspath(__file__))
VARIANTS=['N25_dt04','N38_dt04','N50_dt04','N25_dt06','N38_dt06']
SETS={'v4.4 default':{'mpc_w_ey':20,'mpc_w_course':32,'mpc_w_yaw':3,'mpc_w_du':45,'grip_scale':0.90},
      'set 1\'47"':{'mpc_w_ey':5,'mpc_w_course':8,'mpc_w_du':90,'grip_scale':0.795}}
def run(var,params,scen):
  T.BIN=os.path.join(HERE,'tb_'+var)
  name,iz,sf,sr,rg=scen
  args=[T.BIN,str(iz),str(sf),str(sr),'1326.3','5','-','0',f'plant_rear_grip={rg}','use_csv_speed=1']+[f'{k}={v}' for k,v in params.items()]
  out=subprocess.run(args,capture_output=True,text=True,env=dict(os.environ,TRAJ=os.environ.get("TRAJ",T.TRAJ_DEFAULT))).stdout
  mpc=[l for l in out.splitlines() if l.startswith('SUMMARY')][0].split('mpc avg=')[1].split(' ms')[0]
  r=json.loads([l for l in out.splitlines() if l.startswith('RESULT ')][-1][7:]); r['mpc_ms']=float(mpc); return r
jobs=[(v,s,sc) for v in VARIANTS for s in SETS for sc in T.SCENARIOS]
with ThreadPoolExecutor(18) as ex: res=list(ex.map(lambda j: run(j[0],SETS[j[1]],j[2]),jobs))
R={(j[0],j[1],j[2][0]):r for j,r in zip(jobs,res)}
for s in SETS:
  print('\n=== parametri:',s)
  print('  variante (orizzonte) | testacoda/4 scen. | giro medio 2-5 (nominale) | rms 4Hz nom. | max|ar| nom. | mpc ms')
  for v in VARIANTS:
    N=int(v[1:3]); dt=0.01*int(v.split('dt')[1]); sp=sum(R[(v,s,sc[0])]['spins']>0 for sc in T.SCENARIOS)
    n=R[(v,s,'nominale')]; lt=np.mean(n['laps'][1:]) if len(n['laps'])==5 else float('nan')
    print('  %-9s (%.2f s)    | %d  %-22s | %7.2f s | %5.2f mrad | %5.2f deg | %.3f'%(v,N*dt,sp,'['+','.join(sc[0] for sc in T.SCENARIOS if R[(v,s,sc[0])]['spins']>0)+']',lt,n['rms4hz_mrad'],n['max_ar_deg'],n['mpc_ms']))
