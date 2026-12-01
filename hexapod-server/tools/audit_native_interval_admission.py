#!/usr/bin/env python3
"""Rescore retained native results and compare baseline collection; never rerun trials."""
import argparse
import math
import pathlib
import json
import native_interval_replay_campaign as n


def baseline(bundle):
    inputs, refs, meta = n.capture(bundle)
    imu = {e['acquired_end_us']: e['values'] for e in inputs['events'] if e['kind']=='imu'}
    progress=command=0.
    for k, row in enumerate(refs):
        if not row['scoring_window']:continue
        vx=vy=0.
        if meta['case']=='wave':vx=.04
        elif meta['case']=='transitions':
            phase=(k-400)//500
            if phase==0:vx=.08
            elif phase==1:vx=-.06
            elif phase==2:vy=.06
        speed=math.hypot(vx,vy)
        if not speed:continue
        roll,pitch,yaw=imu[row['query_us']][:3]
        cr,sr,cp,sp,cy,sy=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
        wx,wy=row['velocity_mps'];wz=row['vertical_velocity_mps']
        bx=cp*cy*wx+cp*sy*wy-sp*wz
        by=(sr*sp*cy-cr*sy)*wx+(sr*sp*sy+cr*cy)*wy+sr*cp*wz
        progress+=.005*(bx*vx+by*vy)/speed;command+=.005*speed
    selected=[r for r in refs if r['scoring_window']]
    return {'case':meta['case'],'commanded_distance_m':command,'collected_progress_m':progress,
            'collection_ratio':progress/command if command else None,
            'collection_70_percent_gate':progress>=.7*command if command else None,
            'min_height_m':min(r['height_m'] for r in selected),
            'peak_planar_speed_mps':max(math.hypot(*r['velocity_mps']) for r in selected)}


def audit(root):
    manifest=n.read(root/'manifest.json');saved=n.read(root/'result.json')
    if n.sha(root/'manifest.json')!=saved['manifest_sha256'] or len(manifest['trials'])!=200:
        raise ValueError('frozen manifest mismatch')
    counts=dict.fromkeys(('height','velocity','tilt'),0);accuracy=dict.fromkeys(counts,True)
    captures=[n.capture(pathlib.Path(c['path'])) for c in manifest['captures']]
    worst={k:{'rmse':0.,'p95':0.,'availability':1.} for k in counts}
    for spec in manifest['trials']:
        folder=root/f"trial-{spec['index']:03d}"
        inputs=n.read(folder/'inputs.json');refs=captures[spec['capture']][1]
        rows=[n.loads(line) for line in (folder/'candidate.jsonl').read_text().splitlines()]
        rescored=n.score(inputs,refs,rows,spec['coverage_query_us'])
        recorded=n.read(folder/'score.json')
        for key,value in rescored.items():
            if recorded[key]!=value:raise ValueError('saved score changed')
        # Separate selected-endpoint arithmetic, not a tally of saved booleans.
        index=(spec['coverage_query_us']-inputs['start_us'])//5000
        row,truth=rows[index],refs[index];mean=row['mean_h_vx_vy'];p=row['covariance_h_vx_vy'];t=row['tilt_covariance_rp']
        dv=[mean[i+1]-truth['velocity_mps'][i] for i in range(2)]
        da=[math.remainder(row['tilt_rp_rad'][i]-truth['tilt_rp_rad'][i],2*math.pi) for i in range(2)]
        qform=lambda e,a,b,c:(c*e[0]*e[0]-2*b*e[0]*e[1]+a*e[1]*e[1])/(a*c-b*b)
        independent={'height':row['available'] and (mean[0]-truth['height_m'])**2<=1.959963984540054**2*p[0][0],
                     'velocity':row['available'] and qform(dv,p[1][1],p[1][2],p[2][2])<=5.99146454710798,
                     'tilt':row['available'] and qform(da,t[0][0],t[0][1],t[1][1])<=-2*math.log(.01)}
        if independent!=rescored['coverage']:raise ValueError('independent coverage calculation differs')
        for name in counts:
            counts[name]+=independent[name];accuracy[name]&=rescored['accuracy_integrity'][name]
            for metric in ('rmse','p95'):worst[name][metric]=max(worst[name][metric],rescored['metrics'][name][metric])
            worst[name]['availability']=min(worst[name]['availability'],rescored['metrics'][name]['availability'])
    for name,k in counts.items():
        expected=saved['components'][name]
        if expected['successes']!=k or expected['wilson_lower']!=n.wilson_lower(k,200) or expected['all_accuracy_integrity_pass']!=accuracy[name]:
            raise ValueError('aggregate mismatch')
    return {'schema_version':1,'independent_selected_coverage_counts':counts,'rescored_trials':200,
            'candidate_trials_rerun':0,'worst_metrics':worst,
            'baseline_collection':[baseline(pathlib.Path(c['path'])) for c in manifest['captures']],
            'manifest_sha256':n.sha(root/'manifest.json'),'result_sha256':n.sha(root/'result.json'),
            'control_authority':False,'physical_qualified':False}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--campaign',type=pathlib.Path,required=True)
    p.add_argument('--out',type=pathlib.Path,required=True);args=p.parse_args()
    result=audit(args.campaign);n.write(args.out,result);print(json.dumps(result,sort_keys=True))
