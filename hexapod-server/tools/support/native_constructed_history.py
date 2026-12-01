"""Truth-free, restricted continuous-history construction from sensor values.

No reference trajectory import/read. Nominal shared geometry/bias are one
construction family, not replacements for the full uncertainty model. Every
candidate has C2 position and normalized-quaternion quintics over the full
retained window, including the older sonar supports and unchanged query.
Numerical fitting is never feasibility or qualification.
"""
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path


def need(test,message):
    if not test:raise ValueError(message)


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(path):
    def unique(items):
        result = {}
        for key,value in items:
            need(key not in result,"duplicate JSON field");result[key] = value
        return result
    return json.loads(Path(path).read_text(),object_pairs_hook=unique,
                      parse_constant=lambda _:(_ for _ in ()).throw(ValueError("nonfinite JSON")))


def product(a,b):
    w,x,y,z = a;v,i,j,k = b
    return [w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v]


def hermite(a,b,dt):
    """Exact when inputs are Fractions; same shared endpoint derivative datums."""
    out = []
    for x,v,acc,y,w,bc in zip(*a,*b):
        c0,c1,c2 = x,dt*v,dt*dt*acc/2
        d,e,f = y-c0-c1-c2,dt*w-c1-2*c2,dt*dt*bc-2*c2
        out.append([c0,c1,c2,10*d-4*e+f/2,-15*d+7*e-f,6*d-3*e+f/2])
    return list(map(list,zip(*out)))


def evaluate(power,u,dt,order=0):
    return [sum(row[a]*F(math.factorial(k),math.factorial(k-order))*u**(k-order)/dt**order
                for k,row in enumerate(power) if k >= order) for a in range(len(power[0]))]


def exact_powers(knots):
    result = []
    for a,b in zip(knots,knots[1:]):
        dt = F(b["time_us"]-a["time_us"],1000000)
        item = {"start_us":a["time_us"],"end_us":b["time_us"]}
        for kind,keys in (("position",("position","velocity","acceleration")),
                          ("orientation",("raw_quaternion","raw_quaternion_dot","raw_quaternion_ddot"))):
            power = hermite([[F(v) for v in a[key]] for key in keys],[[F(v) for v in b[key]] for key in keys],dt)
            item[kind] = power
        result.append(item)
    return result


def context(bundle_path,graph_path,packets_path,force_path,parent_path,policy_path):
    bundle = load(bundle_path)
    need(bundle["kind"] == "guarded_relaxed_extrema_and_shared_moments_not_physical_witness" and
         bundle["control_admission"] is False,"wrong frozen proposal bundle")
    guards = bundle["source_and_input_sha256"]
    for name,digest in guards.items():need(sha(name) == digest,"frozen source/input changed")
    for path in (graph_path,packets_path,force_path,parent_path):
        need(guards.get(str(Path(path).resolve())) == sha(path),"unbound construction input")
    graph = [json.loads(line) for line in Path(graph_path).read_text().splitlines()]
    header = graph[0];frames = [r for r in graph[1:-1] if bundle["sequence"]-7 <= r["sequence"] <= bundle["sequence"]]
    need(len(frames) == 8 and all(a["latest_end_us"] == b["nodes"][0]["time_us"] for a,b in zip(frames,frames[1:])),
         "missing/gapped eight-exposure history")
    need(header["source_trace_sha256"] == bundle["source_trace_sha256"] and sha(packets_path) == header["packets_sha256"],"crossed source")
    packets = [json.loads(line) for line in Path(packets_path).read_text().splitlines()]
    indexed = {}
    for row in packets[1:]:
        key = row["role"],row["sequence"]
        need(key not in indexed,"duplicate original packet");indexed[key] = row
    roles = {1:"flow",2:"sonar",3:"imu_raw",4:"imu_quaternion"};supports = {}
    for frame in frames:
        for source in frame["support"]:
            key = roles[source["role"]],source["sequence"];row = indexed[key]
            need(row["earliest_end_us"] == row["latest_end_us"] == source["earliest_end_us"] == source["latest_end_us"] and
                 row["arrival_us"] <= frame["evaluated_us"],"retimed/late original support")
            need(key not in supports or supports[key] == row,"conflicting original support");supports[key] = row
    end = frames[-1]["latest_end_us"];query = frames[-1]["evaluated_us"]
    start = min(frames[0]["nodes"][0]["time_us"],min(row["acquired_us"] for row in supports.values()))
    need(query == bundle["query_us_unchanged"] and end+2000 == query,"query changed")
    observations = {role:[r for r in packets[1:] if r["role"] == role and start <= r["acquired_us"] <= end and r["arrival_us"] <= query]
                    for role in ("imu_raw","imu_quaternion")}
    stamps = [row["acquired_us"] for row in observations["imu_raw"]]
    need(stamps == [r["acquired_us"] for r in observations["imu_quaternion"]] and stamps[0] == start and stamps[-1] == end and
         all(b-a == 5000 for a,b in zip(stamps,stamps[1:])),"uncovered construction knots")
    need(sha(policy_path) == "1e26b81fff9e589b6dc8823717db226e133eb80b5296992e321cb81a1bfe13bb","declared policy changed")
    policy = load(policy_path);need(policy["profile_revision"] == 1003 and policy["qualification_admitted"] is False,"wrong declared errors")
    factor = F(bundle["attitude_error_factor"])
    model = load(parent_path)["projection"]["lift_model"]
    need(model["body_from_imu_wxyz"] == [1.,0.,0.,0.] and model["body_from_camera_wxyz"] == [0.,1.,0.,0.],"unsupported construction mounts")
    force = load(force_path)
    mean = {row["start_us"]:row["sensor_axis_integral_mps"] for row in force["segments"]
            if frames[0]["nodes"][0]["time_us"] <= row["start_us"] < end}
    need(len(mean) == 32,"missing hypothetical force-integral observations")
    result = {"schema_version":1,"sequence":bundle["sequence"],"source_trace_sha256":bundle["source_trace_sha256"],
        "start_us":start,"flow_start_us":frames[0]["nodes"][0]["time_us"],"end_us":end,"query_us":query,
        "frames":frames,"supports":list(supports.values()),"construction_packets":observations,
        "force_integrals":mean,"geometry":packets[0]["geometry"],"model":model,"policy":policy,
        "attitude_error_factor":str(factor),"attitude_family_radius_rad":float(F(policy["attitude_base_error_rad"])*factor),
        "proposal_extrema":bundle["final_numerical_primals"],"frozen_bundle_sha256":sha(bundle_path),
        "original_admissions_and_query_unchanged":True,"truth_trajectory_read":False,
        "geometry_and_bias_nominal_in_construction_only":True,"earlier_epoch_extension_proved":False}
    return result


class Model:
    def __init__(self,context):
        import numpy as np
        self.np = np;self.c = context;self.g = context["geometry"]
        rows = context["construction_packets"]
        self.times = [r["acquired_us"] for r in rows["imu_raw"]]+[context["query_us"]]
        self.raw = np.asarray([r["values"] for r in rows["imu_raw"]],dtype=float)
        self.quats = np.asarray([r["values"][:4] for r in rows["imu_quaternion"]],dtype=float)
        self.quats /= np.linalg.norm(self.quats,axis=1)[:,None]
        for k in range(1,len(self.quats)):
            if np.dot(self.quats[k],self.quats[k-1]) < 0:self.quats[k] *= -1
        self.alpha = np.gradient(self.raw[:,3:],.005,axis=0,edge_order=2)
        x,w = np.polynomial.legendre.leggauss(8);self.u = (x+1)/2;self.weights = w/2
        self.last_rotation = None

    def state(self,qpower,u,dt):
        np = self.np
        derivatives = [np.asarray(evaluate(qpower,float(u),float(dt),k),dtype=float) for k in range(3)]
        raw,d,dd = derivatives;s = np.dot(raw,raw);q = raw/np.sqrt(s)
        w,x,y,z = q
        r = np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                      [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                      [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
        conjugate = [raw[0],*-raw[1:]]
        omega = 2*np.array(product(conjugate,d)[1:])/s
        alpha = 2*np.array(product(conjugate,dd)[1:])/s-omega*2*np.dot(raw,d)/s
        return r,omega,alpha

    def prepare(self,rotation=(0.,0.,0.)):
        np = self.np
        if self.last_rotation == tuple(rotation):return
        self.last_rotation = tuple(rotation)
        need(len(rotation) in (3,27),"unsupported restricted attitude family")
        controls = np.asarray(rotation).reshape((-1,3))
        def left_at(t):
            if len(controls) == 1:delta = controls[0]
            else:
                u = min(8.,max(0.,(t-self.c["flow_start_us"])/20000))
                k = min(7,int(u));delta = (1-(u-k))*controls[k]+(u-k)*controls[k+1]
            theta = np.linalg.norm(delta)
            return [math.cos(theta/2),*(delta*(.5 if theta == 0 else math.sin(theta/2)/theta))]
        nodes = []
        for t,q,w,alpha in zip(self.times,self.quats,self.raw[:,3:],self.alpha):
            q = np.array(product(left_at(t),q));d = .5*np.array(product(q,[0.,*w]))
            dd = .5*(np.array(product(d,[0.,*w]))+np.array(product(q,[0.,*alpha])))
            nodes.append((q,d,dd))
        q,d,dd = nodes[-1];h = .002
        tail = q+h*d+.5*h*h*dd;tail /= np.linalg.norm(tail)
        w = self.raw[-1,3:]+h*self.alpha[-1];td = .5*np.array(product(tail,[0.,*w]))
        tdd = .5*(np.array(product(td,[0.,*w]))+np.array(product(tail,[0.,*self.alpha[-1]])))
        nodes.append((tail,td,tdd));self.qnodes = nodes
        ri = np.asarray(self.g["imu_origin_body_m"]);gravity = np.array([0.,0.,-self.g["gravity_mps2"]])
        position = np.zeros(3);velocity = np.zeros(3);body = [];segments = []
        for k,(ta,tb) in enumerate(zip(self.times,self.times[1:])):
            dt = (tb-ta)*1e-6;qpower = np.asarray(hermite(nodes[k],nodes[k+1],dt),dtype=float)
            f0 = self.raw[min(k,len(self.raw)-1),:3];f1 = self.raw[min(k+1,len(self.raw)-1),:3]
            mean = np.asarray(self.c["force_integrals"].get(ta,((f0+f1)*dt/2).tolist()))/dt
            delta = f1-f0;fc = np.asarray([f0,6*(mean-f0)-2*delta,3*delta-6*(mean-f0)])
            r,w,alpha = self.state(qpower,0.,dt);aI = r@f0+gravity
            body.append((position-r@ri,velocity-r@np.cross(w,ri),aI-r@(np.cross(alpha,ri)+np.cross(w,np.cross(w,ri)))))
            aa = []
            for u in self.u:
                r,_,_ = self.state(qpower,u,dt);f = fc[0]+u*(fc[1]+u*fc[2]);aa.append(r@f+gravity)
            aa = np.asarray(aa);position += dt*velocity+dt*dt*np.sum((self.weights*(1-self.u))[:,None]*aa,axis=0)
            velocity += dt*np.sum(self.weights[:,None]*aa,axis=0)
            segments.append({"start_us":ta,"end_us":tb,"dt":dt,"qpower":qpower,"force_seed_power":fc})
        s = segments[-1];r,w,alpha = self.state(s["qpower"],1.,s["dt"])
        aI = r@self.raw[-1,:3]+gravity
        body.append((position-r@ri,velocity-r@np.cross(w,ri),aI-r@(np.cross(alpha,ri)+np.cross(w,np.cross(w,ri)))))
        for k,s in enumerate(segments):s["ppower"] = np.asarray(hermite(body[k],body[k+1],s["dt"]),dtype=float)
        self.body_nodes = body;self.segments = segments
        self.samples = []
        for s in segments:
            for u,weight in zip(self.u,self.weights):
                r,w,_ = self.state(s["qpower"],u,s["dt"])
                pos = np.array(evaluate(s["ppower"],u,s["dt"]),dtype=float)
                vel = np.array(evaluate(s["ppower"],u,s["dt"],1),dtype=float)
                self.samples.append((s["start_us"]+u*(s["end_us"]-s["start_us"]),s["dt"]*weight,r,w,pos,vel))

    def predictions(self,parameters):
        np = self.np
        z,vx,vy,vz,*rotation = parameters;self.prepare(rotation or (0.,0.,0.));v = np.array([vx,vy,vz])
        rc = np.asarray(self.g["camera_origin_body_m"]);rs = np.asarray(self.g["sonar_origin_body_m"])
        flows = {f["sequence"]:np.zeros(2) for f in self.c["frames"]}
        for t,weight,r,w,p0,v0 in self.samples:
            p = p0+v*((t-self.c["start_us"])*1e-6)+[0.,0.,z];vel = v0+v
            depth = (p[2]+(r@rc)[2])/r[2,2]
            need(depth > .02,"construction depth outside positive family")
            cv = r.T@vel+np.cross(w,rc);image = np.array([cv[0]/depth-w[1],-cv[1]/depth-w[0]])
            for frame in self.c["frames"]:
                if frame["nodes"][0]["time_us"] < t < frame["latest_end_us"]:flows[frame["sequence"]] += weight*image
        ranges = {}
        for row in self.c["supports"]:
            if row["role"] != "sonar":continue
            t = row["acquired_us"];index = min(len(self.segments)-1,max(0,self.np.searchsorted(self.times,t,side="right")-1))
            s = self.segments[index];u = (t-s["start_us"])/(s["end_us"]-s["start_us"]);r,_,_ = self.state(s["qpower"],u,s["dt"])
            p = np.asarray(evaluate(s["ppower"],u,s["dt"]),dtype=float)+v*((t-self.c["start_us"])*1e-6)+[0.,0.,z]
            ranges[row["sequence"]] = (p[2]+(r@rs)[2])/r[2,2]+self.g["range_bias_m"]
        end = self.body_nodes[-1][1]+v
        return flows,ranges,end

    def residual(self,parameters):
        flows,ranges,_ = self.predictions(parameters);out = []
        policy = self.c["policy"]
        for row in self.c["supports"]:
            if row["role"] == "flow":
                out.extend((flows[row["sequence"]][a]-row["values"][a]*self.g["raw_to_angular_integral"])/policy["flow_integral_error_rad"][a] for a in range(2))
            elif row["role"] == "sonar":out.append((ranges[row["sequence"]]-row["values"][0])/policy["range_base_error_m"])
        return self.np.asarray(out)

    def knots(self,parameters):
        np = self.np;z,vx,vy,vz,*rotation = parameters;self.prepare(rotation or (0.,0.,0.));v = np.array([vx,vy,vz]);out = []
        for t,state,q in zip(self.times,self.body_nodes,self.qnodes):
            p,velocity,accel = state
            out.append({"time_us":t,"position":(p+v*((t-self.c["start_us"])*1e-6)+[0.,0.,z]).tolist(),
                        "velocity":(velocity+v).tolist(),"acceleration":accel.tolist(),"raw_quaternion":q[0].tolist(),
                        "raw_quaternion_dot":q[1].tolist(),"raw_quaternion_ddot":q[2].tolist()})
        return out
