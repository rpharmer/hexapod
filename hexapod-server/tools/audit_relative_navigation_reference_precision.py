#!/usr/bin/env python3
"""Read-only rank/folded and functional-ESS audit; never a convergence certificate.

Equations: Vehtari et al. (2021), https://arxiv.org/abs/1903.08008.
Ties use pooled average ranks and Blom's (rank-3/8)/(S+1/4).
ESS uses paired Geyer initial-positive/monotone autocorrelation sums; this
explicit estimator does not claim bitwise parity with Stan's improved final
unpaired-even correction. No new external Python/runtime dependency is added.
"""
import argparse
import cmath
import copy
import hashlib
import json
import math
from pathlib import Path
import statistics
import run_relative_navigation_wide_history_pg as wide


def fft(values,inverse=False):
    n=len(values);assert n and not n&(n-1)
    out=[complex(v) for v in values];j=0
    for i in range(1,n):
        bit=n//2
        while j&bit:j^=bit;bit//=2
        j^=bit
        if i<j:out[i],out[j]=out[j],out[i]
    width=2
    while width<=n:
        angle=(2 if inverse else -2)*math.pi/width;step=cmath.exp(1j*angle)
        for start in range(0,n,width):
            phase=1+0j
            for k in range(width//2):
                a=out[start+k];b=phase*out[start+k+width//2]
                out[start+k]=a+b;out[start+k+width//2]=a-b;phase*=step
        width*=2
    return [v/n for v in out] if inverse else out


def autocovariance(values):
    n=len(values);mean=statistics.fmean(values);width=1
    while width<2*n:width*=2
    spectrum=fft([v-mean for v in values]+[0.]*(width-n))
    # Biased 1/n normalization is the multi-chain ESS convention. Padding
    # prevents circular wraparound; no window or lag truncation occurs here.
    return [v.real/n for v in fft([v.real*v.real+v.imag*v.imag for v in spectrum],True)[:n]]


def ranks(chains):
    length=len(chains[0]);flat=[v for c in chains for v in c];order=sorted(range(len(flat)),key=flat.__getitem__)
    normalized=[0.]*len(flat);i=0;normal=statistics.NormalDist()
    while i<len(order):
        end=i+1
        while end<len(order) and flat[order[end]]==flat[order[i]]:end+=1
        rank=(i+1+end)/2;value=normal.inv_cdf((rank-.375)/(len(flat)+.25))
        for j in range(i,end):normalized[order[j]]=value
        i=end
    return [normalized[i*length:(i+1)*length] for i in range(len(chains))]


def split(chains):
    assert len(chains)>=2 and len(chains[0])>=16 and len(chains[0])%2==0
    n=len(chains[0]);assert all(len(c)==n and all(type(v) in (int,float) and math.isfinite(v) for v in c) for c in chains)
    return [c[offset:offset+n//2] for c in chains for offset in (0,n//2)]


def variance_parts(chains):
    n=len(chains[0]);means=[statistics.fmean(c) for c in chains]
    within=statistics.fmean(statistics.variance(c) for c in chains)
    var_plus=(n-1)*within/n+statistics.variance(means)
    return within,var_plus


def basic_rhat(chains):
    within,total=variance_parts(chains)
    return math.sqrt(total/within) if within>0 else None


def effective_rows(chains):
    n=len(chains[0]);within,total=variance_parts(chains)
    if not within or not total:return None
    acov=[autocovariance(c) for c in chains];rho=[1.]
    rho.extend(1-(within-statistics.fmean(c[k] for c in acov))/total for k in range(1,n))
    pairs=[]
    for k in range(0,n-1,2):
        pair=rho[k]+rho[k+1]
        if pair<=0:break
        pairs.append(min(pair,pairs[-1]) if pairs else pair)
    if not pairs:return None
    count=len(chains)*n;raw_tau=-1+2*math.fsum(pairs);bound=1/math.log10(count)
    return dict(ESS=count/max(raw_tau,bound),autocorrelation_time=max(raw_tau,bound),
        antithetic_stability_cap_used=raw_tau<bound,retained_lag_pairs=len(pairs))


def quantile(values,p):
    ordered=sorted(values);at=(len(ordered)-1)*p;lo=int(at);fraction=at-lo
    return ordered[lo]*(1-fraction)+ordered[min(lo+1,len(ordered)-1)]*fraction


def diagnose(chains):
    halves=split(chains);flat=[v for c in chains for v in c];median=statistics.median(flat)
    rank=ranks(halves);folded=ranks([[abs(v-median) for v in c] for c in halves])
    bulk_rhat=basic_rhat(rank);fold_rhat=basic_rhat(folded)
    raw_ess=effective_rows(halves);bulk_ess=effective_rows(rank)
    tails=[]
    for p in (.05,.95):
        cut=quantile(flat,p);indicator=[[float(v<=cut) for v in c] for c in halves]
        tails.append(dict(probability=p,threshold=cut,metric=effective_rows(indicator)))
    tail_values=[v['metric']['ESS'] for v in tails if v['metric'] is not None]
    return dict(rank_split_rhat=bulk_rhat,folded_rank_split_rhat=fold_rhat,
        maximum_rank_folded_rhat=max(bulk_rhat,fold_rhat) if bulk_rhat is not None and fold_rhat is not None else None,
        mean_functional_ESS=raw_ess,bulk_rank_ESS=bulk_ess,tail_indicator_ESS=tails,
        minimum_tail_ESS=min(tail_values) if len(tail_values)==2 else None,
        mean_functional_MCSE=math.sqrt(statistics.variance(flat)/raw_ess['ESS']) if raw_ess else None,
        constant_over_all_draws=len(set(flat))==1,
        constant_chains=[len(set(c))==1 for c in chains],
        constant_or_undefined_is_not_convergence=True,unvisited_modes_certified=False,convergence_certified=False)


def self_test():
    checks=0
    for n in (1,2,3,4,7,8,16,31,32,64,128):
        x=[math.sin((i+1)*1.37)+.2*math.cos(i*.73) for i in range(n)];mean=statistics.fmean(x)
        actual=autocovariance(x)
        for lag in range(n):
            expected=math.fsum((x[i]-mean)*(x[i+lag]-mean) for i in range(n-lag))/n
            assert abs(expected-actual[lag])<2e-12;checks+=1
    tied=ranks([[0.,0.,1.,2.],[2.,1.,0.,3.]])
    assert tied[0][0]==tied[0][1]==tied[1][2] and tied[0][2]==tied[1][1];checks+=1
    assert abs(tied[0][0]-statistics.NormalDist().inv_cdf((2-.375)/(8+.25)))<1e-14;checks+=1
    assert abs(statistics.fmean(v for c in ranks([[0.,1.,2.,3.],[4.,5.,6.,7.]]) for v in c))<1e-14;checks+=1
    constant=diagnose([[1.]*64 for _ in range(4)])
    assert constant['constant_over_all_draws'] and constant['mean_functional_ESS'] is None and constant['maximum_rank_folded_rhat'] is None;checks+=1
    separated=diagnose([[float(c)]*64 for c in range(4)])
    assert not separated['constant_over_all_draws'] and separated['mean_functional_ESS'] is None and separated['rank_split_rhat'] is None;checks+=1
    base=[[math.sin((i+1)*1.43+c*.29) for i in range(128)] for c in range(4)]
    shifted=diagnose([[v+4*c for v in chain] for c,chain in enumerate(base)])
    assert shifted['rank_split_rhat']>1.5;checks+=1
    scales=diagnose([[v*(1 if c<2 else 12) for v in chain] for c,chain in enumerate(base)])
    assert scales['folded_rank_split_rhat']>scales['rank_split_rhat'] and scales['folded_rank_split_rhat']>1.2;checks+=1
    before=copy.deepcopy(base);a=diagnose(base);b=diagnose(list(reversed(base)))
    assert base==before and abs(a['rank_split_rhat']-b['rank_split_rhat'])<1e-13;checks+=1
    transformed=diagnose([[math.exp(v) for v in chain] for chain in base])
    assert abs(a['rank_split_rhat']-transformed['rank_split_rhat'])<1e-13;checks+=1
    # Independent direct-convolution evaluation of the scalar defining sums,
    # with no FFT, variance_parts or effective_rows reuse.
    for values in (base,[[v+2*c for v in chain] for c,chain in enumerate(base)],[[(-1.)**i+.03*v for i,v in enumerate(chain)] for chain in base]):
        halves=split(values);n=len(halves[0]);m=len(halves);means=[sum(c)/n for c in halves]
        w=sum(sum((v-mean)**2 for v in c)/(n-1) for c,mean in zip(halves,means))/m
        center=sum(means)/m;b=sum((v-center)**2 for v in means)/(m-1);total=(n-1)*w/n+b
        rho=[1.]
        for lag in range(1,n):
            gamma=sum(sum((c[i]-mean)*(c[i+lag]-mean) for i in range(n-lag))/n for c,mean in zip(halves,means))/m
            rho.append(1-(w-gamma)/total)
        pairs=[]
        for k in range(n//2):
            pair=rho[2*k]+rho[2*k+1]
            if pair<=0:break
            pairs.append(min(pair,pairs[-1]) if pairs else pair)
        expected=(m*n)/max(-1+2*sum(pairs),1/math.log10(m*n))
        assert abs(expected-effective_rows(halves)['ESS'])<1e-9;checks+=1
    for bad in ([[0.]*15]*4,[[0.]*65]*4,[[float('nan')]*64]*4,[[True]*64]*4):
        try:diagnose(bad)
        except AssertionError:checks+=1;continue
        raise AssertionError('invalid precision diagnostic input accepted')
    print(json.dumps(dict(passed=True,checks=checks,sampling_performed=False)))


def audit(raw):
    rows=[[r for r in c['rows'] if r['retained']] for c in raw['traces']];probes=[]
    def add(kind,name,function):
        probes.append(dict(kind=kind,name=name,**diagnose([[float(function(r)) for r in c] for c in rows])))
    for i,a in enumerate(raw['axes']):
        add('state_mean',a['axis'],lambda r,i=i:r['mean'][i])
        for inclusive in (False,True):
            def value(r,i=i,truth=a['truth'],inclusive=inclusive):
                mean=r['mean'][i];var=r['motion_covariance'][i][i] if i<6 else 0
                return .5*math.erfc((mean-truth)/math.sqrt(2*var)) if var else float(mean<=truth if inclusive else mean<truth)
            add('CDF_inclusive' if inclusive else 'CDF_left',a['axis'],value)
    for i in range(6):
        add('model_indicator',str(i),lambda r,i=i:float(r['model']==i))
        add('model_conditional_probability',str(i),lambda r,i=i:r['model_probability'][i])
    for i,identifier in enumerate(raw['packet_ids']):add('fault_label',str(identifier),lambda r,i=i:float(r['all_raw_fault_labels'][i]))
    for i in range(len(rows[0][0]['input_innovations'])):add('original_input',str(i),lambda r,i=i:r['input_innovations'][i])
    add('log_likelihood','full_original',lambda r:r['log_likelihood'])
    return dict(probes=probes,probe_count=len(probes),original_chain_count=len(rows),retained_rows_per_chain=len(rows[0]),
        all_original_inputs_and_labels_included=True,new_draws=0,original_scores_regraded=False,
        rank_formula='average_ties_then_Phi_inverse((rank-3/8)/(S+1/4))',
        ESS_formula='split_multi_chain_autocorrelation_Geyer_paired_initial_positive_monotone',
        source='https://arxiv.org/abs/1903.08008',reference_qualified=False,confidence_qualified=False,
        held_out_opened=False,production_connected=False,deadline_qualified=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--self-test',action='store_true')
    parser.add_argument('--result',type=Path);parser.add_argument('--output',type=Path);args=parser.parse_args()
    if args.self_test:
        assert not args.result and not args.output;self_test();return
    assert args.result and args.output
    raw=json.loads(args.result.read_text());source=Path(raw['source_path']);context=json.loads(source.read_text())
    validation=wide.validate_wide(raw,context,raw['steps']==512,raw.get('mh_ancestor',False),raw.get('innovation_bridge',False),raw.get('bridge_sweep',False),raw.get('joint_root',False))
    result=dict(schema_version=1,result_sha256=wide.sha(args.result),source_sha256=wide.sha(source),
        auditor_sha256=wide.sha(Path(__file__)),validation=validation,**audit(raw))
    wide.write(args.output,result);print(json.dumps(dict(output=str(args.output),probes=result['probe_count'],reference_qualified=False)))


if __name__=='__main__':main()
