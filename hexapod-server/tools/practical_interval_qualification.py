"""One frozen 200-trajectory interval uncertainty component campaign.

No robot, runtime selector, hypothesis pruning, noise adaptation or retry loop.
Raw measurements/references/results are retained separately. Re-scoring never
executes a candidate. The old point-profile certificates are not reused.
"""
from concurrent.futures import ThreadPoolExecutor, as_completed
import argparse
import hashlib
import json
import math
from pathlib import Path
import platform
import re
import shutil
import subprocess

from audit_practical_probabilistic_contract import read_json, wilson_lower
from generate_practical_interval_qualification import generate, candidate_model, PROFILE, REGIMES
from score_practical_probabilistic_replay import covariance, vector

ROOT=Path(__file__).resolve().parents[2]
BASE='docs/testing-baselines/gates/practical-probabilistic-v1.json'
BASE_SHA='4c3184da77666dc0e20f75efbd3f7f126e9b85b95b5b7e26ed803b3473120560'
SCOPE='docs/testing-baselines/gates/practical-interval-uncertainty-v1.json'
SCOPE_SHA='1e2a687b98481482d8beb51dd827dca260a71f27bac83b848bfe133504069442'
CANDIDATE='hexapod-server/build-tests/replay_practical_interval_imu'
ARGUMENT='--completed-endpoint-qualification'
FLAGS={k:False for k in ('software_qualified','uncertainty_qualified','hardware_qualified','control_authority','joint_package_admission')}
CASES=tuple(('nominal',s) for s in ('stationary','forward','reverse','strafe_left','strafe_right','diagonal',
    'turn_in_place','changing_velocity','heave_tilt','moving_start'))+(
    ('height_low','moving_start'),('height_low','reverse'),('height_low','strafe_right'),
    ('height_high','forward'),('height_high','strafe_left'),('height_high','diagonal'),
    ('tilt_turn','heave_tilt'),('tilt_turn','turn_in_place'),('tilt_turn','changing_velocity'),('rapid_changes','changing_velocity'))
SOURCES=(
    'hexapod-server/tools/practical_interval_qualification.py',
    'hexapod-server/tools/generate_practical_interval_qualification.py',
    'hexapod-server/tools/generate_practical_probabilistic_trial.py',
    'hexapod-server/tools/audit_practical_probabilistic_contract.py',
    'hexapod-server/tools/score_practical_probabilistic_replay.py',
    'hexapod-server/tools/replay_practical_interval_imu.cpp',
    'hexapod-server/tools/support/practical_interval_imu.hpp',
    'hexapod-server/tools/support/practical_interval_session.hpp',
    'hexapod-server/tools/support/practical_probabilistic_filter.hpp',
    'hexapod-server/tools/support/practical_probabilistic_tilt.hpp',
    'hexapod-server/tools/support/practical_probabilistic_json.hpp',
    'hexapod-server/tools/support/practical_probabilistic_publication.hpp',
    'hexapod-server/include/observation/practical_v1/relative_navigation_covariance.hpp',
    'hexapod-server/include/sensors/imu_source.hpp',
    'hexapod-server/tests/test_practical_interval_qualification.py',
    'hexapod-server/CMakeLists.txt',
    'hexapod-server/build-tests/CMakeFiles/replay_practical_interval_imu.dir/flags.make',BASE,SCOPE)


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def encoded(value):return (json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode()
def digest(value):return hashlib.sha256(encoded(value)).hexdigest()
def write(path,value):
    with Path(path).open('xb') as out:out.write(encoded(value))
def host():return {'platform':platform.platform(),'python':platform.python_version(),
                  'compiler':subprocess.check_output(['c++','--version'],text=True).splitlines()[0]}


def specifications(launch):
    if not isinstance(launch,str) or not re.fullmatch('[a-z0-9][a-z0-9-]{0,95}',launch):raise ValueError('safe launch ID required')
    specs=[]
    for k in range(200):
        variant,scenario=CASES[(k//3)%20];regime=REGIMES[k%3];replicate=k//60;stratum=(k+5*replicate)%20
        domain=f'interval-completed-uncertainty-v1/{launch}/{regime}/{variant}/{scenario}/{replicate}'
        key=hashlib.sha256(domain.encode()).hexdigest()
        specs.append({'trial_key':key[:24],'seed':int(key[:16],16)&((1<<63)-1),'scenario':scenario,'motion_variant':variant,
                      'regime':regime,'replicate':replicate,'time_stratum':stratum,
                      'coverage_query_us':1000000+2000000+(2*stratum+1)*250000})
    specs.sort(key=lambda s:hashlib.sha256((launch+'/order/'+s['trial_key']).encode()).digest())
    assert len({s['trial_key'] for s in specs})==200 and len({s['seed'] for s in specs})==200
    return specs


def freeze(launch,directory):
    if sha(ROOT/BASE)!=BASE_SHA or sha(ROOT/SCOPE)!=SCOPE_SHA:raise ValueError('prospective contract changed')
    directory=Path(directory).resolve()
    if directory.exists() or not directory.parent.is_dir() or directory.is_relative_to(ROOT):raise ValueError('unused external artifact directory required')
    m={'schema':'practical-interval-uncertainty-launch-v1-200','launch_id':launch,'artifact_directory':str(directory),
       'scope_sha256':SCOPE_SHA,'base_contract_sha256':BASE_SHA,'host':host(),
       'source_sha256':{name:sha(ROOT/name) for name in SOURCES},'candidate_sha256':sha(ROOT/CANDIDATE),
       'candidate_argument':ARGUMENT,'model':candidate_model(),'trials':specifications(launch),**FLAGS}
    m['manifest_sha256']=digest(m);return m


def validate(m,current=True):
    fields={'schema','launch_id','artifact_directory','scope_sha256','base_contract_sha256','host','source_sha256',
            'candidate_sha256','candidate_argument','model','trials','manifest_sha256',*FLAGS}
    if not isinstance(m,dict) or set(m)!=fields:raise ValueError('manifest fields')
    if m['manifest_sha256']!=digest({k:v for k,v in m.items() if k!='manifest_sha256'}):raise ValueError('manifest checksum')
    if m['schema']!='practical-interval-uncertainty-launch-v1-200' or m['scope_sha256']!=SCOPE_SHA or m['base_contract_sha256']!=BASE_SHA:
        raise ValueError('manifest scope')
    if any(m[k] is not False for k in FLAGS):raise ValueError('manifest grants authority')
    if m['trials']!=specifications(m['launch_id']) or m['candidate_argument']!=ARGUMENT or m['model']!=candidate_model():raise ValueError('trial/model/policy drift')
    if set(m['source_sha256'])!=set(SOURCES):raise ValueError('incomplete source ledger')
    directory=Path(m['artifact_directory'])
    if not directory.is_absolute() or str(directory.resolve())!=str(directory) or directory.is_relative_to(ROOT):raise ValueError('artifact path')
    if sha(ROOT/BASE)!=BASE_SHA or sha(ROOT/SCOPE)!=SCOPE_SHA:raise ValueError('contract drift')
    if current:
        if m['host']!=host() or m['candidate_sha256']!=sha(ROOT/CANDIDATE):raise ValueError('candidate/build host drift')
        for name,expected in m['source_sha256'].items():
            if sha(ROOT/name)!=expected:raise ValueError('source drift: '+name)
    return directory


def mahalanobis(error,p):
    p=[vector(row,2) for row in p];det=p[0][0]*p[1][1]-p[0][1]*p[1][0]
    if p[0][1]!=p[1][0] or p[0][0]<=0 or p[1][1]<=0 or det<=0:raise ValueError('invalid 2D covariance')
    return (p[1][1]*error[0]**2-2*p[0][1]*error[0]*error[1]+p[0][0]*error[1]**2)/det


def score_trial(spec,refs,rows):
    if len(rows)!=2401 or len(refs)!=2401:raise ValueError('incomplete scheduled output')
    errors={k:[] for k in ('height','velocity','tilt')};usable={k:0 for k in errors};coverage={k:False for k in errors}
    positions=[];shared=True;peak_age=0;peak_pending=0;selected=0;compute=[]
    for k,(r,truth) in enumerate(zip(rows,refs)):
        q=1000000+k*5000
        if r['query_us']!=q or truth['query_us']!=q or r['epoch']!=1 or r['profile_id']!=PROFILE or r['trial']!='interval-q-'+spec['trial_key']:
            raise ValueError('identity/time/frame mismatch')
        if r['candidate_operator']!='completed_interval_reconstruction' or r['tilt_region_probability']!=.99:raise ValueError('wrong measurement/region operator')
        if type(r['available']) is not bool:raise ValueError('availability must be boolean')
        if any(r.get(f) is not False for f in FLAGS) or r.get('physical_qualified') is not False:raise ValueError('candidate grants authority')
        for field in ('compute_us','completed_us','data_ready_us','pending_events','max_assimilated_end_us','retained','last_replay_applications'):
            if type(r[field]) is not int or r[field]<0:raise ValueError('invalid timing/resource counter')
        if r['collection_allowance_us']!=20000 or r['data_ready_us']!=q+20000 or r['completed_us']!=q+20000+r['compute_us'] or r['max_assimilated_end_us']>q:
            raise ValueError('collection policy or future information violation')
        shared=shared and r['pending_events']<=64 and r['retained']<=256 and r['last_replay_applications']<=256
        peak_pending=max(peak_pending,r['pending_events']);compute.append(r['compute_us'])
        have=all(name in r for name in ('mean_h_vx_vy','covariance_h_vx_vy','tilt_rp_rad','tilt_covariance_rp','position_xy_m','estimate_us'))
        if not have:
            if r['available']:raise ValueError('available without state')
            positions.append(None);continue
        if r['estimate_us']!=q:raise ValueError('old or future state relabeled as endpoint')
        mean=vector(r['mean_h_vx_vy'],3);p=covariance(r['covariance_h_vx_vy']);angle=vector(r['tilt_rp_rad'],2);position=vector(r['position_xy_m'],2)
        d=[math.remainder(angle[a]-truth['tilt_rp_rad'][a],2*math.pi) for a in range(2)]
        tm=mahalanobis(d,r['tilt_covariance_rp']);tc=r['tilt_covariance_rp']
        vm=mahalanobis([mean[a+1]-truth['velocity_xy_mps'][a] for a in range(2)],[[p[a][b] for b in (1,2)] for a in (1,2)])
        major=lambda a,b,c:.5*(a+c)+math.hypot(.5*(a-c),b)
        valid={'height':.05<=mean[0]<=.35 and math.hypot(*mean[1:])<=.25 and 1.959963984540054*math.sqrt(p[0][0])<=.04,
               'velocity':math.sqrt(5.99146454710798*major(p[1][1],p[1][2],p[2][2]))<=.12,
               'tilt':math.sqrt(-2*math.log(.01)*major(tc[0][0],tc[0][1],tc[1][1]))<=math.radians(5)}
        fresh=lambda name,age: type(r[name]) is int and 0<r[name]<=q and r['completed_us']-r[name]<=age
        ready=bool(r['available']) and r['completed_us']-q<=50000 and fresh('last_fast_us',50000) and fresh('last_range_us',150000) and fresh('last_flow_us',50000)
        if r['available'] and (not ready or not all(valid.values())):raise ValueError('invalid usable publication')
        positions.append(position);peak_age=max(peak_age,r['completed_us']-q)
        if not truth['measurement_window']:continue
        e={'height':abs(mean[0]-truth['height_m']),'velocity':math.hypot(*(mean[a+1]-truth['velocity_xy_mps'][a] for a in range(2))),
           'tilt':math.degrees(math.hypot(*d))}
        for output in errors:errors[output].append(e[output]);usable[output]+=ready and valid[output]
        if q==spec['coverage_query_us']:
            selected+=1
            coverage={'height':ready and valid['height'] and e['height']<=1.959963984540054*math.sqrt(p[0][0]),
                      'velocity':ready and valid['velocity'] and vm<=5.99146454710798,
                      'tilt':ready and valid['tilt'] and tm<=-2*math.log(.01)}
    displacement=True;worst_displacement=0.
    for k in range(401):
        a,b=positions[k],positions[k+2000]
        if a is None or b is None:displacement=False;continue
        error=math.hypot(*[(b[j]-a[j])-(refs[k+2000]['position_xy_m'][j]-refs[k]['position_xy_m'][j]) for j in range(2)])
        worst_displacement=max(worst_displacement,error)
        displacement=displacement and error<=.05+.1*(refs[k+2000]['path_length_m']-refs[k]['path_length_m'])
    metrics={};gates={};targets={'height':(.01,.02),'velocity':(.03,.06),'tilt':(None,2.)}
    for output,values in errors.items():
        rmse=math.sqrt(sum(x*x for x in values)/len(values)) if values else None
        p95=sorted(values)[math.ceil(.95*len(values))-1] if values else None
        metrics[output]={'rmse':rmse,'p95':p95,'availability':usable[output]/2001,'numeric_queries':len(values)}
        lo,hi=targets[output];gates[output]=shared and displacement and selected==1 and len(values)==2001 and usable[output]/2001>=.95 and p95<=hi and (lo is None or rmse<=lo)
    return {'trial_key':spec['trial_key'],'regime':spec['regime'],'metrics':metrics,'accuracy_and_integrity_pass':gates,
            'coverage_success':coverage,'coverage_query_us':spec['coverage_query_us'],'displacement_pass':displacement,
            'worst_10s_displacement_error_m':worst_displacement,'peak_completion_age_us':peak_age,'peak_pending':peak_pending,**FLAGS}


def execute_one(root,spec,binary):
    directory=root/spec['trial_key'];directory.mkdir()
    try:
        inputs,refs,diagnostics=generate(spec);write(directory/'inputs.json',inputs);write(directory/'references.json',refs)
        write(directory/'source-diagnostics.json',diagnostics)
        with (directory/'candidate.jsonl').open('xb') as out,(directory/'candidate.stderr').open('xb') as err:
            completed=subprocess.run([str(binary),str(directory/'inputs.json'),ARGUMENT],stdout=out,stderr=err,timeout=45)
        write(directory/'execution.json',{'returncode':completed.returncode,'attempts':1})
        if completed.returncode:raise ValueError('candidate failed; retained without retry')
        rows=[json.loads(line) for line in (directory/'candidate.jsonl').read_text().splitlines()]
        result=score_trial(spec,refs,rows)
    except (ValueError,KeyError,TypeError,OverflowError,subprocess.TimeoutExpired) as error:
        result={'trial_key':spec['trial_key'],'regime':spec['regime'],'failure':str(error),
                'accuracy_and_integrity_pass':{k:False for k in ('height','velocity','tilt')},
                'coverage_success':{k:False for k in ('height','velocity','tilt')},**FLAGS}
    result['artifact_sha256']={p.name:sha(p) for p in directory.iterdir() if p.is_file()}
    write(directory/'result.json',result);return result


def aggregate(m,results):
    if len(results)!=200 or {r['trial_key'] for r in results}!={s['trial_key'] for s in m['trials']}:raise ValueError('one result per frozen trial required')
    expected_regimes={s['trial_key']:s['regime'] for s in m['trials']}
    if any(r['regime']!=expected_regimes[r['trial_key']] for r in results):raise ValueError('trial regime reassigned')
    outputs={};per_regime={}
    for regime in REGIMES:
        group=[r for r in results if r['regime']==regime];expected=(67,67,66)[REGIMES.index(regime)]
        if len(group)!=expected:raise ValueError('regime allocation')
        per_regime[regime]={}
        for output in ('height','velocity','tilt'):
            successes=sum(r['coverage_success'][output] is True for r in group)
            accuracy=all(r['accuracy_and_integrity_pass'][output] is True for r in group)
            per_regime[regime][output]={'trials':len(group),'successes':successes,'wilson_lower':wilson_lower(successes,len(group)),
                                      'all_trial_accuracy_integrity':accuracy,'pass':accuracy and wilson_lower(successes,len(group))>=.9}
    for output in ('height','velocity','tilt'):outputs[output]=all(per_regime[r][output]['pass'] for r in REGIMES)
    return {'schema':'practical-interval-uncertainty-result-v1','manifest_sha256':m['manifest_sha256'],'completed_trials':200,
            'component_pass':outputs,'all_components_pass':all(outputs.values()),'per_regime':per_regime,
            'failed_trial_count':sum('failure' in r for r in results),'scope':read_json(ROOT/SCOPE)['scope'],
            'native_contact_impulse_reconstruction_qualified':False,'variable_lag_runtime_observer_qualified':False,
            'simultaneous_joint_package_coverage_claim':False,**FLAGS}


def run_campaign(m):
    root=validate(m)
    if root.exists():raise ValueError('artifact directory exists; reruns forbidden')
    if shutil.disk_usage(root.parent).free<6*1024**3:raise ValueError('need 6 GiB free including reserve')
    root.mkdir();write(root/'frozen-manifest.json',m);(root/'frozen').mkdir()
    binary=root/'frozen/candidate';shutil.copy2(ROOT/CANDIDATE,binary)
    for name in SOURCES:
        target=root/'frozen'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target)
    results=[]
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs=[pool.submit(execute_one,root,s,binary) for s in m['trials']]
        for job in as_completed(jobs):
            results.append(job.result())
            if len(results)%10==0:print(json.dumps({'completed':len(results),'total':200}),flush=True)
    validate(m);result=aggregate(m,results);write(root/'qualification-result.json',result)
    print(json.dumps(result),flush=True);return result


def rescore(m):
    root=validate(m,current=False);results=[]
    if read_json(root/'frozen-manifest.json')!=m or sha(root/'frozen/candidate')!=m['candidate_sha256']:raise ValueError('frozen package mismatch')
    for name,expected in m['source_sha256'].items():
        if sha(root/'frozen'/name)!=expected:raise ValueError('frozen source mismatch')
    for spec in m['trials']:
        directory=root/spec['trial_key'];saved=read_json(directory/'result.json')
        for name,expected in saved['artifact_sha256'].items():
            if sha(directory/name)!=expected:raise ValueError('trial artifact checksum mismatch')
        if 'failure' in saved:results.append(saved);continue
        rows=[json.loads(line) for line in (directory/'candidate.jsonl').read_text().splitlines()]
        recalculated=score_trial(spec,read_json(directory/'references.json'),rows)
        if any(recalculated[k]!=v for k,v in saved.items() if k!='artifact_sha256'):raise ValueError('raw rescore differs')
        results.append(recalculated)
    result=aggregate(m,results)
    if result!=read_json(root/'qualification-result.json'):raise ValueError('aggregate rescore differs')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='mode',required=True)
    f=sub.add_parser('freeze');f.add_argument('--launch-id',required=True);f.add_argument('--artifact-dir',type=Path,required=True);f.add_argument('--manifest',type=Path,required=True)
    for mode in ('run','score'):
        p=sub.add_parser(mode);p.add_argument('--manifest',type=Path,required=True)
    args=parser.parse_args()
    try:
        if args.mode=='freeze':
            m=freeze(args.launch_id,args.artifact_dir);write(args.manifest,m);print(json.dumps({'frozen':str(args.manifest),'trials':200,'sha256':m['manifest_sha256']}))
        else:
            m=read_json(args.manifest);result=run_campaign(m) if args.mode=='run' else rescore(m)
            if args.mode=='score':print(json.dumps(result))
    except (ValueError,OSError,KeyError,TypeError,subprocess.SubprocessError) as error:parser.exit(2,f'interval qualification rejected: {error}\n')


if __name__=='__main__':main()
