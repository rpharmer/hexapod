#!/usr/bin/env python3
"""Check early publication's numerical identity on saved inputs, not fresh trials."""
import argparse
import json
import pathlib
import subprocess
import native_interval_replay_campaign as n


def check(campaign, out):
    m=n.read(campaign/'manifest.json');out.mkdir()
    if n.sha(m['binary'])!=m['binary_sha256']:raise ValueError('candidate binary changed')
    examples=[]
    for c in m['captures']:
        base=pathlib.Path(c['path']);examples.append((c['case'],base/'inputs.json',pathlib.Path(str(base)+'-audit')/'candidate.jsonl'))
    examples.append(('saved-noisy-trial-000',campaign/'trial-000'/'inputs.json',campaign/'trial-000'/'candidate.jsonl'))
    result=[]
    for name,inputs,expected in examples:
        data=n.read(inputs)
        # Atomic fast publication is ONLY applicable when every due packet is
        # already acquired/delivered and the native source owns a complete bundle.
        if any(e['delivered_us']!=e['acquired_end_us'] for e in data['events']):raise ValueError('non-atomic arrival schedule')
        p=subprocess.run([m['binary'],str(inputs)],capture_output=True,text=True,timeout=30)
        (out/(name+'.jsonl')).write_text(p.stdout)
        if p.returncode:raise ValueError('early-publication replay rejected: '+p.stderr)
        actual=[n.loads(s) for s in p.stdout.splitlines()];old=[n.loads(s) for s in expected.read_text().splitlines()]
        if len(actual)!=len(old):raise ValueError('replay count mismatch')
        for a,b in zip(actual,old):
            for field in ('query_us','estimate_us','mean_h_vx_vy','covariance_h_vx_vy','tilt_rp_rad','tilt_covariance_rp'):
                if a[field]!=b[field]:raise ValueError('changed posterior at completed endpoint')
        result.append({'case':name,'exact_posterior_endpoints':len(actual),'input_sha256':n.sha(inputs)})
    report={'schema_version':1,'scope':'same_atomic_acquisitions_same_query_same_posterior_earlier_publication_only',
            'comparisons':result,'candidate_sha256':m['binary_sha256'],'new_independent_trials':0,
            'generic_delayed_source_supported':False,'physical_qualified':False,'control_authority':False}
    n.write(out/'result.json',report);return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--campaign',type=pathlib.Path,required=True)
    p.add_argument('--out',type=pathlib.Path,required=True);a=p.parse_args()
    print(json.dumps(check(a.campaign,a.out),sort_keys=True))
