from pathlib import Path
import sys,json,hashlib
import numpy as np
HERE=Path(__file__).resolve().parent
from scara_env import ScaraReachEnv,ReachConfig
import mujoco
report={'scope':'Simulation only. Test oracle not used in SAC training.','tasks':[]}
env=ScaraReachEnv()
expected=np.array([[-90,90],[-180,180],[0,.177]])*np.array([[np.pi/180],[np.pi/180],[1.]])
assert np.allclose(np.column_stack([env.low,env.high]),expected)
assert np.allclose(np.array([env.model.jnt_range[env.model.joint(n).id] for n in ['joint_1','joint_2','joint_z']]),expected)
assert np.allclose(env.config.goal_low,[-90,-180,0]) and np.allclose(env.config.goal_high,[90,180,.177])
assert np.allclose(env.config.start_low,env.config.command_low) and np.allclose(env.config.start_high,env.config.command_high)
assert env.dt*env.config.max_steps==20
# All three actuator and commanded position ranges match the joint limits.
assert np.allclose(env.model.actuator_ctrlrange[env.aids],expected)
report['actuator_command_and_joint_ranges_match']=True
# Single-axis sweeps, combined long travel and exact endpoint commands.
tasks=[([-85,-170,.005],[85,170,.172]),([85,170,.172],[-85,-170,.005]),
 ([-90,0,.0885],[90,0,.0885]),([90,0,.0885],[-90,0,.0885]),
 ([0,-180,.0885],[0,160,.0885]),([0,180,.0885],[0,-160,.0885]),
 ([0,0,0],[0,0,.177]),([0,0,.177],[0,0,0]),
 ([-80,150,.02],[80,-150,.16]),([80,-150,.16],[-80,150,.02]),
 ([0,0,.0885],[0,180,.0885]),([0,0,.0885],[0,-180,.0885]),
 ([0,0,.0885],[90,180,.177]),([0,0,.0885],[-90,-180,0])]
for start,target in tasks:
 start=np.array(start)*env.scale;target=np.array(target)*env.scale
 goal=env.tcp_at_q(target);env.reset(seed=1,options={'start_q':start,'goal_xyz':goal})
 clipped=0;violation=False
 for k in range(env.config.max_steps):
  a=np.clip((target-env.command)/(env.rate*env.dt),-1,1).astype(np.float32)
  _,_,term,trunc,info=env.step(a)
  clipped+=info['control_clipped_substeps'];violation|=info['joint_limit_violation']
  if term or trunc:break
 row={'start_deg_deg_m':(start/env.scale).tolist(),'target_deg_deg_m':(target/env.scale).tolist(),'steps':k+1,'success':info['is_success'],'final_distance_mm':info['distance_m']*1000,'joint_limit_violation':violation,'control_clipped_substeps':clipped}
 report['tasks'].append(row)
 print(json.dumps(row),flush=True)
assert all(x['success'] and not x['joint_limit_violation'] for x in report['tasks'])
env.close()
report['full_range_oracle_checks_passed']=True
report['physical_robot_limits_calibrated']=False
(HERE/'verificacion_rango_completo.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print('OK: full-range physics, goals/starts, controls and14 reach tests.')
