"""Goal-reaching SCARA v1 in real MuJoCo dynamics. No serial or ROS access."""
from dataclasses import dataclass, asdict
from pathlib import Path
import hashlib, json
import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np
HERE=Path(__file__).resolve().parent

@dataclass(frozen=True)
class ReachConfig:
    control_substeps:int=20
    max_steps:int=500
    tolerance_m:float=.005
    hold_seconds:float=.20
    max_success_tcp_speed_m_s:float=.02
    # Full XML joint range requested by user; physical angular limits remain uncalibrated.
    command_low:tuple=(-90.,-180.,0.)
    command_high:tuple=(90.,180.,.177)
    # Velocity and acceleration limits matched to SR-Code-V6.5 firmware (ScaraController.cpp).
    action_rate:tuple=(100.,100.,.020)    # deg/s, deg/s, m/s
    action_accel:tuple=(100.,100.,.015)   # deg/s^2, deg/s^2, m/s^2
    goal_low:tuple=(-90.,-180.,0.)
    goal_high:tuple=(90.,180.,.177)
    start_low:tuple=(-90.,-180.,0.)
    start_high:tuple=(90.,180.,.177)

class ScaraReachEnv(gym.Env):
    metadata={'render_modes':['human'],'render_fps':25}
    def __init__(self,config=None,render_mode=None):
        super().__init__()
        self.config=ReachConfig() if config is None else config
        if render_mode not in (None,'human'):raise ValueError('render_mode must be None or human')
        self.render_mode=render_mode
        self.model=mujoco.MjModel.from_xml_path(str(HERE/'scara_sac.xml'))
        self.data=mujoco.MjData(self.model)
        self.sample_data=mujoco.MjData(self.model)
        self.qids=np.array([self.model.jnt_qposadr[self.model.joint(n).id] for n in ['joint_1','joint_2','joint_z']])
        self.vids=np.array([self.model.jnt_dofadr[self.model.joint(n).id] for n in ['joint_1','joint_2','joint_z']])
        self.aids=np.array([self.model.actuator(n).id for n in ['hombro_objetivo_rad','codo_objetivo_rad','z_objetivo_m']])
        if (self.model.nq,self.model.nv,self.model.nu)!=(3,3,3):raise ValueError('Expected three axes')
        self.site=self.model.site('tcp_propuesto').id
        self.marker=self.model.body_mocapid[self.model.body('objetivo_trayectoria').id]
        self.dt=self.model.opt.timestep*self.config.control_substeps
        self.required_hold=max(1,round(self.config.hold_seconds/self.dt))
        self.scale=np.array([np.pi/180,np.pi/180,1.])
        self.low=np.array(self.config.command_low)*self.scale
        self.high=np.array(self.config.command_high)*self.scale
        self.rate=np.array(self.config.action_rate)*self.scale
        self.max_accel=np.array(self.config.action_accel)*self.scale
        self.ratios=-self.model.actuator_biasprm[self.aids,2]/self.model.actuator_gainprm[self.aids,0]
        self.action_space=spaces.Box(-1.,1.,shape=(3,),dtype=np.float32)
        self.observation_space=spaces.Box(-np.inf,np.inf,shape=(22,),dtype=np.float32)
        self.viewer=None;self.steps=0;self.held=0;self.done=True
        self.command=np.zeros(3);self.command_velocity=np.zeros(3);self.goal=np.zeros(3);self.previous_action=np.zeros(3)
        self.jac=np.zeros((3,self.model.nv))

    def sample_q(self,low,high):
        return self.np_random.uniform(np.array(low)*self.scale,np.array(high)*self.scale)

    def tcp_at_q(self,q):
        """Used only by reachable-goal sampler and verifier, never by the policy."""
        mujoco.mj_resetData(self.model,self.sample_data)
        self.sample_data.qpos[self.qids]=q
        mujoco.mj_forward(self.model,self.sample_data)
        return self.sample_data.site_xpos[self.site].copy()

    def tcp_velocity(self):
        mujoco.mj_jacSite(self.model,self.data,self.jac,None,self.site)
        return self.jac@self.data.qvel

    def _obs(self):
        q=self.data.qpos[self.qids];qd=self.data.qvel[self.vids]
        mid=(self.low+self.high)/2;span=(self.high-self.low)/2
        tcp=self.data.site_xpos[self.site]
        return np.concatenate([(q-mid)/span,qd/self.rate,(self.command-mid)/span,
                               tcp/.4,self.goal/.4,(self.goal-tcp)/.1,
                               self.previous_action,[self.held/self.required_hold]]).astype(np.float32)

    def _info(self):
        return {'distance_m':float(np.linalg.norm(self.goal-self.data.site_xpos[self.site])),
                'is_success':bool(self.held>=self.required_hold),'hold_steps':int(self.held),
                'tcp_speed_m_s':float(np.linalg.norm(self.tcp_velocity()))}

    def reset(self,seed=None,options=None):
        super().reset(seed=seed)
        options={} if options is None else options
        mujoco.mj_resetData(self.model,self.data)
        q=self.sample_q(self.config.start_low,self.config.start_high)
        if 'start_q' in options:
            q=np.asarray(options['start_q'],dtype=float)
            if q.shape!=(3,) or not np.isfinite(q).all() or np.any(q<self.low) or np.any(q>self.high):
                raise ValueError('start_q outside configured workspace (rad, rad, m)')
        self.data.qpos[self.qids]=q
        self.command=q.copy();self.command_velocity=np.zeros(3);self.previous_action=np.zeros(3)
        self.steps=0;self.held=0;self.done=False
        self.data.ctrl[self.aids]=q
        mujoco.mj_forward(self.model,self.data)
        # Targets come from FK solely to guarantee nominal kinematic reachability.
        # The joint solution is NOT kept or exposed in observation/reward.
        for _ in range(100):
            candidate=self.tcp_at_q(self.sample_q(self.config.goal_low,self.config.goal_high))
            if np.linalg.norm(candidate-self.data.site_xpos[self.site])>.03:break
        self.goal=candidate
        if 'goal_xyz' in options:
            goal=np.asarray(options['goal_xyz'],dtype=float)
            if goal.shape!=(3,) or not np.isfinite(goal).all():raise ValueError('Invalid goal_xyz')
            self.goal=goal.copy()  # Caller responsible for reachability of manual targets.
        self.data.mocap_pos[self.marker]=self.goal
        mujoco.mj_forward(self.model,self.data)
        if self.render_mode=='human':self.render()
        return self._obs(),self._info()

    def step(self,action):
        if self.done:raise RuntimeError('Call reset before stepping after episode completion')
        action=np.asarray(action,dtype=float)
        if action.shape!=(3,) or not np.isfinite(action).all():raise ValueError('Action must be three finite values')
        action=np.clip(action,-1,1)
        old_command=self.command.copy()
        desired_velocity=action*self.rate
        max_dv=self.max_accel*self.dt
        limited_velocity=np.clip(desired_velocity,self.command_velocity-max_dv,self.command_velocity+max_dv)
        raw=self.command+limited_velocity*self.dt
        self.command=np.clip(raw,self.low,self.high)
        velocity=(self.command-old_command)/self.dt
        self.command_velocity=velocity.copy()
        # Interpolate the setpoint continuously over the 20 physical substeps.
        clipped=0;peak_force=np.zeros(3)
        for k in range(self.config.control_substeps):
            ref=old_command+(k+1)/self.config.control_substeps*(self.command-old_command)
            u=ref+self.ratios*velocity
            actual_u=np.clip(u,self.model.actuator_ctrlrange[self.aids,0],self.model.actuator_ctrlrange[self.aids,1])
            clipped+=int(np.any(np.abs(u-actual_u)>1e-12))
            self.data.ctrl[self.aids]=actual_u
            mujoco.mj_step(self.model,self.data)
            peak_force=np.maximum(peak_force,np.abs(self.data.actuator_force[self.aids]))
        mujoco.mj_forward(self.model,self.data)
        if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all() or any(w.number for w in self.data.warning):
            raise FloatingPointError('Non-finite physics or MuJoCo warning; training stopped')
        self.steps+=1
        distance=float(np.linalg.norm(self.goal-self.data.site_xpos[self.site]))
        speed=float(np.linalg.norm(self.tcp_velocity()))
        in_goal=distance<=self.config.tolerance_m and speed<=self.config.max_success_tcp_speed_m_s
        self.held=self.held+1 if in_goal else 0
        limits=self.model.jnt_range[[self.model.joint(n).id for n in ['joint_1','joint_2','joint_z']]]
        q=self.data.qpos[self.qids]
        violation=bool(np.any(q<limits[:,0]-1e-4) or np.any(q>limits[:,1]+1e-4))
        success=self.held>=self.required_hold and not violation
        suavidad = np.mean((action - self.previous_action) ** 2)
        reward = -(0.8 * distance + 0.2 * suavidad)

        if in_goal:
            reward += 1.0

        if violation:
            reward -= 25.0

        self.previous_action=action.copy()
        terminated=bool(success or violation)
        truncated=bool(self.steps>=self.config.max_steps and not terminated)
        self.done=terminated or truncated
        info=self._info()
        info.update(is_success=bool(success),joint_limit_violation=violation,
                    command_clipped=bool(np.any(np.abs(raw-self.command)>1e-12)),
                    accel_clipped=bool(np.any(np.abs(desired_velocity-limited_velocity)>1e-12)),
                    control_clipped_substeps=clipped,peak_effort_Nm_Nm_N=peak_force.tolist())
        obs=self._obs()
        if not np.isfinite(obs).all() or not np.isfinite(reward):raise FloatingPointError('Invalid observation/reward')
        if self.render_mode=='human':self.render()
        return obs,float(reward),terminated,truncated,info

    def render(self):
        if self.render_mode!='human':return None
        if self.viewer is None:
            from mujoco import viewer
            self.viewer=viewer.launch_passive(self.model,self.data)
            with self.viewer.lock():
                self.viewer.cam.lookat[:]=self.model.stat.center
                self.viewer.cam.distance=.95
                self.viewer.cam.azimuth=110;self.viewer.cam.elevation=-20
                self.viewer.opt.sitegroup[:]=1;self.viewer.opt.sitegroup[5]=0
        if self.viewer.is_running():self.viewer.sync()

    def close(self):
        if self.viewer is not None:self.viewer.close();self.viewer=None

def env_manifest(config=None):
    c=ReachConfig() if config is None else config
    return {'reward':{
                'version':'position_smoothness_80_20_meters',
                'formula':'-(0.8 * position_cost + 0.2 * smoothness_cost) + 1 * in_goal - 25 * violation',
                'position_cost':'distance_m',
                'smoothness_cost':'mean((action - previous_action)**2)',
                'position_weight':0.8,'smoothness_weight':0.2,
                'in_goal_bonus':1.0,'violation_penalty':25.0,'success_bonus':0.0,
                'time_penalty':0.0,'action_magnitude_penalty':0.0,
                'smoothness_scope':'Command changes; not measured mechanical jerk or energy.'},
            'task':'Reach XYZ, hold 0.2 s with low TCP speed. Fixed gripper; no grasping.',
            'environment_config':asdict(c),'observation_dim':22,'action_dim':3,
            'action_units':'normalized commanded joint rates with SR-Code-V6.5 velocity/acceleration limits, integrated into PD setpoints',
            'MuJoCo_timestep_s':.002,'control_period_s':.04,'max_episode_s':20.,
            'source_hashes':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [HERE/'scara_env.py',HERE/'scara_sac.xml']},
            'limitations':'Estimated inertias, provisional actuators, fixed base, contacts disabled, virtual Z datum; no real hardware validation.'}
