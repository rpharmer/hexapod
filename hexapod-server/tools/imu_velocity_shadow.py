"""Test-local direct velocity/attitude error-state experiment (no devices).

Right-local attitude errors; nominal velocity is at the IMU point in a declared
inertial frame. Twelve physical errors plus six held-input nuisance errors keep
sample-noise correlation when intervals are split by velocity observations.
Covariance is an assumed linearised model, never calibrated confidence.
"""
from dataclasses import asdict, dataclass
from collections import deque
import heapq
import math
import random
import statistics

from imu_motion_shadow import MotionSettings, finite
from imu_noise_shadow import NoiseSettings
from imu_shadow import GRAVITY, ImuShadowEstimator, gravity_alignment, increment, multiply, normalise, rotate
from imu_source import ImuSourceIdentity, ImuSourceKind


def eye(n): return [[float(i == j) for j in range(n)] for i in range(n)]
def zeros(n, m): return [[0.]*m for _ in range(n)]
def transpose(a): return list(map(list, zip(*a)))
def _fallback_sumprod(a, b): return sum(x*y for x, y in zip(a, b))
_dot = getattr(math, "sumprod", _fallback_sumprod)  # Python >=3.12 C path; older hosts retain semantics.
def mm(a, b):
    bt = transpose(b)
    return [[_dot(row, col) for col in bt] for row in a]
def mv(a, b): return [_dot(row, b) for row in a]
def plus(a, b): return [[x+y for x, y in zip(ar, br)] for ar, br in zip(a, b)]
def scale(a, s): return [[x*s for x in row] for row in a]
def skew(v):
    x, y, z = v
    return [[0., -z, y], [z, 0., -x], [-y, x, 0.]]
def rotation(q): return transpose([rotate(q, tuple(float(i == j) for i in range(3))) for j in range(3)])
def yaw(q):
    w,x,y,z=q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def jacobian(phi):
    """SO(3) left Jacobian; right Jacobian is J(-phi)."""
    t = math.hypot(*phi)
    a, b = ((.5-t*t/24, 1/6-t*t/120) if t < 1e-4 else
            ((1-math.cos(t))/t**2, (t-math.sin(t))/t**3))
    s = skew(phi)
    return plus(plus(eye(3), scale(s, a)), scale(mm(s, s), b))
def sym(a): return [[(a[i][j]+a[j][i])/2 for j in range(len(a))] for i in range(len(a))]
def solve_spd(a, b):
    """Small Cholesky solve; reject singular/invalid covariance, no inverse."""
    n = len(a); l = zeros(n, n)
    for i in range(n):
        for j in range(i+1):
            value = a[i][j]-sum(l[i][k]*l[j][k] for k in range(j))
            if i == j:
                if not math.isfinite(value) or value <= 0: raise ValueError("non-positive innovation covariance")
                l[i][j] = math.sqrt(value)
            else: l[i][j] = value/l[j][j]
    y, x = [0.]*n, [0.]*n
    for i in range(n): y[i] = (b[i]-sum(l[i][j]*y[j] for j in range(i)))/l[i][i]
    for i in reversed(range(n)): x[i] = (y[i]-sum(l[j][i]*x[j] for j in range(i+1,n)))/l[i][i]
    return x


@dataclass(frozen=True)
class VelocityFusionSettings:
    accel_model_std_mps2: float = 0.5
    gyro_model_std_radps: float = 0.02
    initial_tilt_std_deg: float = 30
    initial_accel_bias_std_mps2: float = 0.1
    initial_gyro_bias_std_radps: float = 0.02
    accel_bias_walk_mps2: float = 0.005  # per sqrt(second)
    gyro_bias_walk_radps: float = 0.0005  # per sqrt(second)
    velocity_innovation_gate: float = 25  # Assumed NIS screen, not safety policy.
    bootstrap_max_velocity_std_mps: float = 0.005  # 3-sigma 120 ms difference implies <~0.31 m/s².
    restart_bootstrap_max_speed_mps: float = 0.05  # No moving-source rebootstrap after an epoch loss.
    restart_bootstrap_max_gyro_radps: float = 0.1
    restart_bootstrap_samples: int = 4
    restart_bootstrap_window_ms: float = 120
    source_quarantine_rejections: int = 3  # Repeated disagreement needs a new source epoch.
    source_quarantine_window_ms: float = 250
    history_ms: float = 300
    velocity_colored_rho: float = 0  # Generator challenge; filter assumes white.
    velocity_outlier_mps: float = 0  # Generator challenge, 2.0 <= t < 2.2 s.
    velocity_drift_mps2: float = 0  # Generator systematic-error counterexample.

    def __post_init__(self):
        for value, low, high in ((self.accel_model_std_mps2,0,10), (self.gyro_model_std_radps,0,2),
            (self.initial_tilt_std_deg,1,60), (self.initial_accel_bias_std_mps2,0,2),
            (self.initial_gyro_bias_std_radps,0,1), (self.accel_bias_walk_mps2,0,1),
            (self.gyro_bias_walk_radps,0,1), (self.velocity_innovation_gate,1,100),
            (self.bootstrap_max_velocity_std_mps,0,1), (self.history_ms,200,1000),
            (self.restart_bootstrap_max_speed_mps,0,1),
            (self.restart_bootstrap_max_gyro_radps,0,2),
            (self.restart_bootstrap_window_ms,120,2000),
            (self.source_quarantine_window_ms,1,10000),
            (self.velocity_colored_rho,0,.99),
            (self.velocity_outlier_mps,0,10), (self.velocity_drift_mps2,-10,10)):
            finite(value, low, high)
        if type(self.source_quarantine_rejections) is not int or not 2 <= self.source_quarantine_rejections <= 20:
            raise ValueError("invalid source quarantine rejection count")
        if type(self.restart_bootstrap_samples) is not int or not 4 <= self.restart_bootstrap_samples <= 8:
            raise ValueError("invalid restart bootstrap sample count")


@dataclass(frozen=True)
class VelocityObservation:
    identity: ImuSourceIdentity
    sequence: int
    acquisition_ms: float
    delivered_ms: float
    velocity_world_mps: tuple
    point_body_m: tuple = (0.,0.,0.)
    frame: str = "analytic_inertial_world_assumed"
    world_frame_id: str = "analytic-world-v1"
    acquisition_clock: str = "simulation_time"
    declared_std_mps: float | None = None
    quality: str = "nominal"
    quality_detail: str = ""

    def __post_init__(self):
        if not isinstance(self.identity, ImuSourceIdentity) or self.identity.kind is not ImuSourceKind.PHYSICS_SIMULATION:
            raise ValueError("velocity observation must be simulated")
        if type(self.sequence) is not int or self.sequence < 1: raise ValueError("invalid velocity sequence")
        finite(self.acquisition_ms,0,1e12); finite(self.delivered_ms, self.acquisition_ms,1e12)
        for triple, limit in ((self.velocity_world_mps,100),(self.point_body_m,1)):
            if type(triple) is not tuple or len(triple)!=3: raise ValueError("immutable SI triple required")
            for value in triple: finite(value,-limit,limit)
        if (self.frame, self.world_frame_id) not in (
                ("analytic_inertial_world_assumed", "analytic-world-v1"),
                ("simulated_server_inertial_world", "physics-sim-server-world-v1")):
            raise ValueError("unsupported velocity frame")
        if self.acquisition_clock != "simulation_time":
            raise ValueError("unmapped velocity world frame or acquisition clock")
        if self.declared_std_mps is None:
            raise ValueError("velocity uncertainty must be declared explicitly")
        finite(self.declared_std_mps,0,10)
        if self.quality not in ("nominal","degraded","invalid"):
            raise ValueError("invalid velocity quality state")
        if not isinstance(self.quality_detail,str) or len(self.quality_detail)>80:
            raise ValueError("invalid velocity quality detail")
        if self.quality != "nominal" and not self.quality_detail:
            raise ValueError("non-nominal velocity requires a reason")


class PointVelocityProgram:
    """Independent prescribed point-trajectory derivative, not reference attitude.

    This is a synthetic external velocity sensor, NOT real odometry. Only its
    velocity is exposed; trajectory angles never enter the estimator interface.
    """
    def __init__(self, case, point=(0.,0.,0.)):
        self.case, self.point = case, point
        if case not in ("stand","static_tilt","tilt_rotation","yaw_turn","acceleration_stop",
                        "tilted_acceleration","accelerated_start","smooth_acceleration","rotating_translation"):
            raise ValueError("unknown point trajectory")
        if any(point) and case == "yaw_turn": raise ValueError("offset yaw step has undefined angular acceleration")

    def velocity(self, t):
        x=y=z=0.
        if self.case in ("acceleration_stop","tilted_acceleration"):
            x = 1.5*max(0.,min(2.,t-1))
            if self.case == "tilted_acceleration": x,z = x*math.cos(.35),-x*math.sin(.35)
        elif self.case == "accelerated_start": x=1.5*t
        elif self.case in ("smooth_acceleration","rotating_translation"):
            u=max(0.,min(2.,t-1)); x=.75*(u-math.sin(math.pi*u)/math.pi)
        rx,ry,rz=self.point
        if self.case == "rotating_translation":
            # Derivative of the independently prescribed rotating point path.
            c,s=math.cos(.4*t),math.sin(.4*t)
            x+=-.4*(s*rx+c*ry); y+=.4*(c*rx-s*ry)
        elif self.case == "tilt_rotation":
            a=.25*math.sin(.8*t); rate=.2*math.cos(.8*t)
            y+=rate*(-math.sin(a)*ry-math.cos(a)*rz)
            z+=rate*(math.cos(a)*ry-math.sin(a)*rz)
        return (x,y,z)


class SimulatedVelocitySource:
    def __init__(self, case, noise, timing, fusion):
        self.noise_settings, self.timing, self.fusion = noise,timing,fusion
        self.program = PointVelocityProgram(case, timing.sensor_point_body_m)
        self.rng=random.Random(timing.seed ^ 0x56454c)
        self.transit=random.Random(timing.seed ^ 0x4d4f54)
        self.epoch=1; self.index=self.sequence=self.restart_index=0; self.origin=0.
        self.queue=[]; self.colored=(0.,0.,0.); self.last_poll=None
        self.counts=dict(acquired=0,delivered=0,queue_overflow=0,restarts=0,clock_discarded=0)

    def _acquire(self, now):
        s=self.noise_settings
        while True:
            t=round(self.origin+self.index*1000/s.velocity_hz,6)
            if t>now: break
            self.index+=1; self.sequence+=1; self.counts["acquired"]+=1
            rho=self.fusion.velocity_colored_rho
            draws=tuple(self.rng.gauss(0,s.velocity_noise_std_mps) for _ in range(3))
            self.colored=tuple(rho*old+math.sqrt(1-rho*rho)*new for old,new in zip(self.colored,draws))
            v=list(a+b for a,b in zip(self.program.velocity(t/1000),self.colored))
            v[0]+=self.fusion.velocity_drift_mps2*t/1000
            if 2000<=t<2200: v[0]+=self.fusion.velocity_outlier_mps
            stamp=round(t+s.velocity_timestamp_offset_ms,6)
            if stamp<0:
                self.counts["clock_discarded"]+=1; continue
            delay=max(0.,s.velocity_delay_ms+self.transit.uniform(-s.velocity_jitter_ms,s.velocity_jitter_ms))
            if len(self.queue)>=1024:
                self.counts["queue_overflow"]+=1; continue
            heapq.heappush(self.queue,(max(t+delay,stamp),self.sequence,stamp,tuple(v)))

    def poll(self, now):
        finite(now,0,1e12)
        if self.last_poll is not None and now<=self.last_poll: raise ValueError("velocity source clock must increase")
        self.last_poll=now
        while self.restart_index<len(self.timing.restart_times_ms) and self.timing.restart_times_ms[self.restart_index]<=now:
            t=self.timing.restart_times_ms[self.restart_index]
            self._acquire(math.nextafter(t,-math.inf)); self.queue.clear()
            self.epoch+=1; self.index=self.sequence=0; self.origin=t; self.colored=(0.,0.,0.)
            self.restart_index+=1; self.counts["restarts"]+=1
        self._acquire(now); delivered=[]
        while self.queue and self.queue[0][0]<=now:
            when,seq,stamp,v=heapq.heappop(self.queue)
            identity=ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,"analytic-point-velocity","0"*31+"2",self.epoch)
            delivered.append(VelocityObservation(identity,seq,stamp,when,v,self.timing.sensor_point_body_m,
                declared_std_mps=self.noise_settings.velocity_noise_assumed_mps))
            self.counts["delivered"]+=1
        return tuple(delivered)


class VelocityErrorState:
    """12 physical + 6 held-input errors; exact constant-input integration."""
    def __init__(self, settings, noise, restart_bootstrap=False):
        self.settings,self.noise=settings,noise
        self.restart_bootstrap=restart_bootstrap
        self.q=(1.,0.,0.,0.); self.v=[0.]*3; self.ba=[0.]*3; self.bg=[0.]*3
        self.ea=[0.]*3; self.eg=[0.]*3
        variances=([1.]*3 + [math.radians(settings.initial_tilt_std_deg)**2]*2+[math.pi**2]
            +[settings.initial_accel_bias_std_mps2**2]*3+[settings.initial_gyro_bias_std_radps**2]*3
            +[noise.accel_noise_assumed_mps2**2+settings.accel_model_std_mps2**2]*3
            +[noise.gyro_noise_assumed_radps**2+settings.gyro_model_std_radps**2]*3)
        self.p=[[variances[i] if i==j else 0. for j in range(18)] for i in range(18)]
        self.accepted=self.rejected=0; self.last_velocity_ms=None; self.last_nis=None
        self.nis_count=0; self.nis_sum=0.; self.nis_over_chi2_95=0
        self.last_observation=None; self.gravity_bootstrapped=False; self.aiding_healthy=False
        self.last_aiding_issue=None
        self.bootstrap_velocity=deque(maxlen=8); self.bootstrap_imu=deque(maxlen=24)
        self.consecutive_rejections=0; self.last_rejection_ms=None; self.source_quarantined=False

    def copy(self):
        other=VelocityErrorState(self.settings,self.noise,self.restart_bootstrap)
        other.q=self.q; other.v=self.v[:]; other.ba=self.ba[:]; other.bg=self.bg[:]; other.p=[r[:] for r in self.p]
        other.ea=self.ea[:]; other.eg=self.eg[:]
        other.accepted,other.rejected,other.last_velocity_ms,other.last_nis=self.accepted,self.rejected,self.last_velocity_ms,self.last_nis
        other.nis_count,other.nis_sum,other.nis_over_chi2_95=self.nis_count,self.nis_sum,self.nis_over_chi2_95
        other.last_observation=self.last_observation; other.gravity_bootstrapped=self.gravity_bootstrapped
        other.aiding_healthy=self.aiding_healthy
        other.last_aiding_issue=self.last_aiding_issue
        other.bootstrap_velocity=deque(self.bootstrap_velocity,maxlen=8)
        other.bootstrap_imu=deque(self.bootstrap_imu,maxlen=24)
        other.consecutive_rejections=self.consecutive_rejections
        other.last_rejection_ms=self.last_rejection_ms
        other.source_quarantined=self.source_quarantined
        return other

    def try_stationary_bootstrap(self, observation, accel):
        """Initial alignment after a short, independently sampled quiet window.

        No ongoing velocity differentiation as an acceleration observation.
        This is a weak synthetic stationarity assumption and remains unqualified.
        """
        if self.gravity_bootstrapped or observation.quality != "nominal": return False
        self.bootstrap_velocity.append(observation)
        required=self.settings.restart_bootstrap_samples if self.restart_bootstrap else 4
        window=list(self.bootstrap_velocity)[-required:]
        required_span=self.settings.restart_bootstrap_window_ms if self.restart_bootstrap else 120
        if len(window)<required or window[-1].acquisition_ms-window[0].acquisition_ms<required_span: return False
        if any(b.acquisition_ms-a.acquisition_ms>200 for a,b in zip(window,window[1:])): return False
        noise=max(self.noise.velocity_noise_assumed_mps,
                  *(item.declared_std_mps for item in window))
        if noise>self.settings.bootstrap_max_velocity_std_mps: return False
        if self.restart_bootstrap and any(
                math.hypot(*item.velocity_world_mps)>self.settings.restart_bootstrap_max_speed_mps
                for item in window): return False
        threshold=self.noise.noise_tube_sigma*math.sqrt(6)*noise
        if any(math.hypot(*(a-b for a,b in zip(item.velocity_world_mps,window[0].velocity_world_mps)))>threshold
               for item in window[1:]): return False
        imu_window=[item for item in self.bootstrap_imu if item[0]>=window[0].acquisition_ms]
        if len(imu_window)<4: return False
        if self.restart_bootstrap and any(
                math.hypot(*item[2])>self.settings.restart_bootstrap_max_gyro_radps
                for item in imu_window): return False
        accel_spread=self.noise.noise_tube_sigma*math.sqrt(6)*(
            self.noise.accel_noise_assumed_mps2+self.settings.initial_accel_bias_std_mps2)
        if any(math.hypot(*(a-b for a,b in zip(item[1],imu_window[0][1])))>accel_spread
               for item in imu_window[1:]): return False
        # A single contact-vibration sample can point several degrees away
        # from gravity even when the chassis is almost still. Re-alignment
        # after a lost epoch uses the whole quiet window, not the last spike.
        alignment_accel=(tuple(statistics.median(item[1][axis] for item in imu_window)
                               for axis in range(3)) if self.restart_bootstrap else accel)
        norm=math.hypot(*alignment_accel)
        if abs(norm-GRAVITY)>self.noise.noise_tube_sigma*math.sqrt(3)*(
                self.noise.accel_noise_assumed_mps2+self.settings.initial_accel_bias_std_mps2): return False
        up=tuple(a/norm for a in alignment_accel); self.q=gravity_alignment(up)
        tiltvar=(self.settings.accel_model_std_mps2**2+self.noise.accel_noise_assumed_mps2**2
                 +self.settings.initial_accel_bias_std_mps2**2)/GRAVITY**2
        yawvar=math.pi**2
        for i in range(3):
            for j in range(18):
                self.p[3+i][j]=self.p[j][3+i]=0.
        for i in range(3):
            for j in range(3):
                self.p[3+i][3+j]=tiltvar*(float(i==j)-up[i]*up[j])+yawvar*up[i]*up[j]
        self.gravity_bootstrapped=True
        return True

    def transition(self, accel, gyro, dt):
        if not 0<dt<=.2: raise ValueError("velocity model integration gap")
        f=[a-b-e for a,b,e in zip(accel,self.ba,self.ea)]; w=[a-b-e for a,b,e in zip(gyro,self.bg,self.eg)]
        phi=[a*dt for a in w]; r=rotation(self.q); jl=jacobian(phi); jr=jacobian([-a for a in phi])
        integral=mv(jl,[a*dt for a in f])
        rotation_integral=scale(mm(r,jl),dt)
        dtheta=scale(mm(r,skew(integral)),-1)
        # Three central derivatives of the exact rotation integral. Bias/gyro
        # signs and all remaining blocks are analytic, tested independently.
        dv_dgyro=zeros(3,3); eps=1e-5
        for j in range(3):
            a=phi[:]; b=phi[:]; a[j]+=eps*dt; b[j]-=eps*dt
            av=mv(r,mv(jacobian(a),[v*dt for v in f])); bv=mv(r,mv(jacobian(b),[v*dt for v in f]))
            for i in range(3): dv_dgyro[i][j]=(av[i]-bv[i])/(2*eps)
        transition=eye(18); rate_rotation=rotation(increment(w,-dt))
        for i in range(3):
            for j in range(3):
                transition[i][3+j]=dtheta[i][j]
                transition[i][6+j]=-rotation_integral[i][j]
                transition[i][9+j]=-dv_dgyro[i][j]
                transition[3+i][3+j]=rate_rotation[i][j]
                transition[3+i][9+j]=-jr[i][j]*dt
                transition[i][12+j]=-rotation_integral[i][j]
                transition[i][15+j]=-dv_dgyro[i][j]
                transition[3+i][15+j]=-jr[i][j]*dt
        return transition,rotation_integral,dv_dgyro,jr,integral,w

    def propagate(self, accel, gyro, dt):
        if dt==0: return
        a,ga,dg,jr,integral,w=self.transition(accel,gyro,dt)
        self.v=[v+u for v,u in zip(self.v,rotate(self.q,integral))]; self.v[2]-=GRAVITY*dt
        self.q=normalise(multiply(self.q,increment(w,dt)))
        # Held sample errors are nuisance states, not fresh noise at each
        # subinterval. Only a NEW IMU frame re-seeds those six coordinates.
        q=zeros(18,18)
        for i in range(3):
            q[6+i][6+i]+=self.settings.accel_bias_walk_mps2**2*dt
            q[9+i][9+i]+=self.settings.gyro_bias_walk_radps**2*dt
        self.p=sym(plus(mm(mm(a,self.p),transpose(a)),q))
        self.validate()

    def new_imu_frame(self, sample):
        self.bootstrap_imu.append((sample.acquisition_time_ms,sample.accel_mps2,sample.gyro_radps))
        self.ea=[0.]*3; self.eg=[0.]*3
        avar=self.noise.accel_noise_assumed_mps2**2+self.settings.accel_model_std_mps2**2
        gvar=self.noise.gyro_noise_assumed_radps**2+self.settings.gyro_model_std_radps**2
        for i in range(12,18):
            for j in range(18): self.p[i][j]=self.p[j][i]=0.
            self.p[i][i]=avar if i<15 else gvar

    def update_velocity(self, observation):
        if self.source_quarantined:
            self.rejected+=1; self.aiding_healthy=False
            self.last_aiding_issue="velocity_source_quarantined"
            return False
        if observation.quality != "nominal":
            self.reject_velocity(observation,"velocity_quality_"+observation.quality)
            return False
        sigma=max(1e-6,self.noise.velocity_noise_assumed_mps,observation.declared_std_mps)
        variance=sigma*sigma+(self.noise.motion_accel_bound_mps2*self.noise.timestamp_uncertainty_ms/1000)**2
        s=[[self.p[i][j]+(variance if i==j else 0.) for j in range(3)] for i in range(3)]
        residual=[a-b for a,b in zip(observation.velocity_world_mps,self.v)]
        solved=solve_spd(s,residual); self.last_nis=sum(a*b for a,b in zip(residual,solved))
        self.nis_count+=1; self.nis_sum+=self.last_nis
        self.nis_over_chi2_95+=self.last_nis>7.814728  # Chi-square(3) 95%; diagnostic, not calibration.
        if self.last_nis>self.settings.velocity_innovation_gate:
            self.reject_velocity(observation,"velocity_innovation_rejected")
            return False
        gain=[solve_spd(s,self.p[i][:3]) for i in range(18)]
        # Heading is a gauge in this unsurveyed synthetic external frame. A
        # trial that enabled yaw correction on per-frame velocity excitation
        # produced 13-degree yaw spikes from small innovations with a pi-rad
        # prior, violating the local-error linearisation. Do not disguise this
        # with a clipped gain or claim absolute heading from velocity noise.
        up=rotate((self.q[0],-self.q[1],-self.q[2],-self.q[3]),(0.,0.,1.))
        for offset in (3,9):
            for j in range(3):
                component=sum(up[i]*gain[offset+i][j] for i in range(3))
                for i in range(3): gain[offset+i][j]-=up[i]*component
        delta=mv(gain,residual)
        heading=yaw(self.q)
        self.v=[v+d for v,d in zip(self.v,delta[:3])]
        self.q=normalise(multiply(self.q,increment(delta[3:6],1)))
        self.q=normalise(multiply(increment((0.,0.,1.),math.remainder(heading-yaw(self.q),2*math.pi)),self.q))
        self.ba=[v+d for v,d in zip(self.ba,delta[6:9])]; self.bg=[v+d for v,d in zip(self.bg,delta[9:12])]
        self.ea=[v+d for v,d in zip(self.ea,delta[12:15])]; self.eg=[v+d for v,d in zip(self.eg,delta[15:18])]
        ikh=eye(18)
        for i in range(18):
            for j in range(3): ikh[i][j]-=gain[i][j]
        posterior=plus(mm(mm(ikh,self.p),transpose(ikh)),scale(mm(gain,transpose(gain)),variance))
        reset=eye(18); right=jacobian([-a for a in delta[3:6]])
        for i in range(3):
            for j in range(3): reset[3+i][3+j]=right[i][j]
        self.p=sym(mm(mm(reset,posterior),transpose(reset)))
        self.accepted+=1; self.last_velocity_ms=observation.acquisition_ms; self.aiding_healthy=True
        self.consecutive_rejections=0; self.last_rejection_ms=None
        self.last_aiding_issue=None
        self.last_observation=observation
        self.validate(); return True

    def reject_velocity(self, observation, issue):
        # Before quiet-window alignment, the velocity prediction has not yet
        # been anchored. Its early innovation cannot diagnose a bad source.
        if self.gravity_bootstrapped:
            if (self.last_rejection_ms is None or observation.acquisition_ms-self.last_rejection_ms
                    > self.settings.source_quarantine_window_ms):
                self.consecutive_rejections=0
            self.consecutive_rejections+=1
            self.last_rejection_ms=observation.acquisition_ms
        self.rejected+=1; self.aiding_healthy=False; self.bootstrap_velocity.clear()
        self.source_quarantined=(self.consecutive_rejections>=self.settings.source_quarantine_rejections)
        self.last_aiding_issue="velocity_source_quarantined" if self.source_quarantined else issue

    def validate(self):
        if not all(math.isfinite(v) for v in (*self.q,*self.v,*self.ba,*self.bg,*self.ea,*self.eg,*(v for row in self.p for v in row))):
            raise ValueError("non-finite velocity filter state")
        if any(self.p[i][i]<-1e-10 for i in range(18)): raise ValueError("negative filter covariance")

    def tilt_radius(self):
        up=rotate((self.q[0],-self.q[1],-self.q[2],-self.q[3]),(0,0,1))
        p=[row[3:6] for row in self.p[3:6]]
        variance=max(0.,sum(p[i][i] for i in range(3))-sum(a*b for a,b in zip(up,mv(p,up))))
        return self.noise.noise_tube_sigma*math.sqrt(variance)


class _SourceGuard(ImuShadowEstimator):
    """Reuse ONLY base identity/time/frame validation, not its attitude filter."""
    def _gravity_vector(self,sample,accel): return (0.,0.,GRAVITY)
    def _initialise_attitude(self,up): self.q=(1.,0.,0.,0.)
    def _advance_attitude(self,gyro,dt,up,usable_gravity): pass


class DirectVelocityShadowEstimator:
    def __init__(self, fusion=None, noise=None, settings=None, point=(0.,0.,0.)):
        self.fusion=fusion or VelocityFusionSettings(); self.noise=noise or NoiseSettings(); self.settings=settings or MotionSettings()
        if not isinstance(self.fusion,VelocityFusionSettings) or not isinstance(self.noise,NoiseSettings) or not isinstance(self.settings,MotionSettings):
            raise ValueError("invalid direct velocity settings")
        self.point=point; self.guard=_SourceGuard(); self.identity=None; self.motion_context=None
        self.events={}; self.cache={}; self.checkpoint=None; self.latest=None
        self.pending_velocity={}
        self.motion_seen={}; self.imu_key=None; self.sequence=self.resets=self.attitude_generation=0
        self.reason="waiting_for_imu_and_velocity"; self.replayed=self.too_old=0
        self.model=None; self.model_time=None; self.last_imu=None
        self.rebootstrap_required=False

    def observe(self,*args): raise ValueError("direct velocity experiment accepts simulated input only")

    def _clear(self,reason):
        if self.model is not None:
            self.resets+=1; self.rebootstrap_required=True
        self.events.clear(); self.cache.clear(); self.checkpoint=self.latest=None
        self.model=self.model_time=self.last_imu=None; self.imu_key=None; self.reason=reason

    def observe_simulated(self,sample,now,motion=()):
        guard=self.guard.observe_simulated(sample,now)
        if not isinstance(motion,tuple): raise ValueError("delivered velocity tuple required")
        valid=[]
        for packet in motion:
            if not isinstance(packet,VelocityObservation) or packet.delivered_ms>now: raise ValueError("velocity has not arrived")
            if packet.point_body_m!=self.point: raise ValueError("velocity/IMU point mismatch")
            context=(packet.identity.sensor_id,packet.identity.stream_id,
                     packet.frame,packet.world_frame_id,packet.acquisition_clock)
            if self.motion_context is not None and context!=self.motion_context: raise ValueError("unmapped velocity stream")
            self.motion_context=context
            key=(packet.identity,packet.sequence)
            old=self.motion_seen.get(key)
            if old is not None and old!=packet: raise ValueError("velocity frame rewritten")
            if old is None:
                self.motion_seen[key]=packet; self.pending_velocity[key]=packet
            if len(self.motion_seen)>1024: self.motion_seen.pop(next(iter(self.motion_seen)))
        if not guard["estimate_available"]:
            self._clear(guard["reason"])
            self.pending_velocity={k:v for k,v in self.pending_velocity.items() if now-v.acquisition_ms<self.fusion.history_ms}
            return self.snapshot(now)
        if sample.identity!=self.identity:
            if self.identity is not None: self.rebootstrap_required=True
            self._clear("source_changed"); self.identity=sample.identity
        if math.hypot(*sample.gyro_radps)>self.settings.max_true_angular_rate_radps+self.settings.gyro_error_bound_radps:
            self._clear("gyro_rate_assumption_violated"); return self.snapshot(now)
        changed=[]
        key=(sample.acquisition_time_ms,0,sample.identity.epoch,sample.frame_sequence)
        if key!=self.imu_key:
            self.imu_key=key; changed.append((key,sample))
        for key,packet in tuple(self.pending_velocity.items()):
            if packet.identity.epoch==self.identity.epoch:
                changed.append(((packet.acquisition_ms,1,packet.identity.epoch,packet.sequence),packet))
                del self.pending_velocity[key]
            elif packet.identity.epoch<self.identity.epoch:
                del self.pending_velocity[key]; self.too_old+=1
        if len(self.pending_velocity)>512: raise ValueError("pending velocity capacity exceeded")
        first=None
        for key,value in changed:
            if self.checkpoint is not None and key<=self.checkpoint[0]: self.too_old+=1; continue
            self.events[key]=value; first=min(first,key) if first is not None else key
        if len(self.events)>512: raise ValueError("velocity history capacity exceeded")
        if first is not None: self._replay(first)
        self.reason="direct_velocity_fusion" if self.model is not None else "waiting_for_velocity_bootstrap"
        return self.snapshot(now)

    def _replay(self,first):
        before=[k for k in self.cache if k<first]
        start=(max(before),self.cache[max(before)]) if before else self.checkpoint
        if start:
            previous,(saved,t,imu)=start; model=saved.copy()
        else:
            previous=None; model=None; t=imu=None
        for key in sorted(self.events):
            if previous is not None and key<=previous: continue
            value=self.events[key]
            if model is None:
                if key[1]!=0: continue
                model=VelocityErrorState(self.fusion,self.noise,self.rebootstrap_required); t=key[0]; imu=value
                model.bootstrap_imu.append((value.acquisition_time_ms,value.accel_mps2,value.gyro_radps))
                if self.model is None: self.attitude_generation+=1
            else:
                model.propagate(imu.accel_mps2,imu.gyro_radps,(key[0]-t)/1000); t=key[0]
                if key[1]==0: imu=value; model.new_imu_frame(value)
                else:
                    model.try_stationary_bootstrap(value,imu.accel_mps2)
                    model.update_velocity(value)
            self.cache[key]=(model.copy(),t,imu); self.replayed+=1
        if model is None: return
        self.model,self.model_time,self.last_imu=model,t,imu
        older=[k for k in self.cache if k[0]<t-self.fusion.history_ms]
        if older:
            key=max(older); self.checkpoint=(key,self.cache[key])
            self.events={k:v for k,v in self.events.items() if k>key}
            self.cache={k:v for k,v in self.cache.items() if k>key}

    def snapshot(self,now):
        self.sequence+=1
        result=dict(type="imu_shadow",schema_version=1,shadow_sequence=self.sequence,shadow_only=True,
            qualified_for_control=False,estimate_available=False,reason=self.reason,published_monotonic_ms=now,
            reset_count=self.resets,attitude_generation=self.attitude_generation,
            estimator_variant="direct_point_velocity_eskf_v2",
            estimate_frame=self.motion_context[2] if self.motion_context else "unknown_until_velocity",
            velocity_world_frame_id=self.motion_context[3] if self.motion_context else None,
            mounting_verified=False,absolute_heading_observable=False,uncertainty_qualified=False,
            tilt_valid=False,velocity_aiding_valid=False,heading_valid=False,
            heading_reason="unsurveyed_world_frame_and_unresolved_yaw_bias",
            uncertainty_model="assumed_linearised_covariance_not_calibrated_confidence",
            motion_assumptions=asdict(self.settings),fusion_assumptions=asdict(self.fusion),
            source_stream_id=self.identity.stream_id if self.identity else None,
            source_epoch=self.identity.epoch if self.identity else 0,prediction_applied=False,
            velocity_source_quarantined=False,velocity_rejection_streak=0,
            current_tilt_error_bound_rad=None,integration_clock="simulation_acquisition_time",
            replayed_events=self.replayed,too_old_velocity_events=self.too_old,buffered_events=len(self.events))
        if self.model is None or self.guard.sample is None: return result
        sample=self.guard.sample; age=now-sample.acquisition_time_ms
        result.update(receipt_age_upper_ms=age,velocity_updates=self.model.accepted,
            velocity_rejections=self.model.rejected,velocity_innovation_nis=self.model.last_nis,
            velocity_nis_count=self.model.nis_count,
            velocity_nis_mean=self.model.nis_sum/self.model.nis_count if self.model.nis_count else None,
            velocity_nis_over_chi2_95=self.model.nis_over_chi2_95,
            velocity_acquisition_ms=self.model.last_velocity_ms,model_acquisition_ms=self.model_time)
        result["last_aiding_issue"]=self.model.last_aiding_issue
        result["velocity_source_quarantined"]=self.model.source_quarantined
        result["velocity_rejection_streak"]=self.model.consecutive_rejections
        result["velocity_aiding_valid"]=(self.model.aiding_healthy and self.model.last_velocity_ms is not None
            and now-self.model.last_velocity_ms<sample.stale_after_ms)
        if not sample.recent(now): result["reason"]="stale_imu"; return result
        if age>0 and age>=self.settings.prediction_ms: result["reason"]="prediction_horizon_exceeded"; return result
        if not result["velocity_aiding_valid"]:
            result["reason"]=self.model.last_aiding_issue or "velocity_aiding_unavailable_or_stale"
            return result
        if not self.model.gravity_bootstrapped:
            result["reason"]="waiting_for_quiet_window_bootstrap"; return result
        current=self.model.copy(); current.propagate(self.last_imu.accel_mps2,self.last_imu.gyro_radps,(now-self.model_time)/1000)
        radius=current.tilt_radius(); result["current_tilt_error_bound_rad"]=radius
        if radius>math.radians(self.settings.max_tilt_uncertainty_deg): result["reason"]="tilt_covariance_exceeded"; return result
        q=current.q; w,x,y,z=q
        result.update(estimate_available=True,tilt_valid=True,
            reason="direct_velocity_prediction" if now>self.model_time else "direct_velocity_acquisition",
            quaternion_wxyz=q,acquisition_quaternion_wxyz=self.model.q,estimate_acquisition_time_ms=self.model_time,
            roll_pitch_yaw_rad=(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1.,min(1.,2*(w*y-z*x)))),math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))),
            prediction_applied=now>self.model_time,prediction_age_ms=age,
            velocity_world_mps=tuple(current.v),accel_bias_mps2=tuple(current.ba),gyro_bias_radps=tuple(current.bg),
            covariance_diagonal=tuple(current.p[i][i] for i in range(18)),
            gravity_bootstrapped=current.gravity_bootstrapped,
            covariance_state_order="velocity,local_attitude,accel_bias,gyro_bias,held_accel_error,held_gyro_error")
        return result
