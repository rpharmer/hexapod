import importlib.util
import math
from pathlib import Path
import sys
import unittest

TOOLS=Path(__file__).resolve().parents[1]/'tools'
sys.path.insert(0,str(TOOLS))
SPEC=importlib.util.spec_from_file_location('joint_AIS',TOOLS/'run_relative_navigation_joint_annealing.py')
M=importlib.util.module_from_spec(SPEC);SPEC.loader.exec_module(M)


def output(slot,zero=0):
    d=2+2*slot['frame'];m=slot['frame'];active=32-zero
    beta=[0]+[2**(-12*(1-i/32)) for i in range(1,33)]
    probes=[dict(axis=str(a),kind=k,value=v,inclusive=i,candidate_cdf_raw=v) for a in range(15)
            for k,v,i in [('lower',0,True),('upper',1,True),('left',.5,False),('right',.5,True)]]
    return dict(case='bounded_joint_input_fault_annealing',steps=slot['frame'],paths_per_node=32,temperatures=32,input_pcn_step=.25,
        seed=77,profile='drift',stimulus_fnv1a64='123',hypotheses_pruned=0,resampling=False,fitted_input_proposal=False,
        confidence_qualified=False,control_qualified=False,deadline_qualified=False,computed=True,status='completed',
        weights_accumulated_before_each_invariant_move=True,unseen_histories_not_zero_probability=True,
        mean=[0]*15,covariance=[[float(i==j) for i in range(15)] for j in range(15)],log_evidence_estimate=0,beta=beta,raw_count=m,
        nodes=[dict(node=n,computed=True,attempted_paths=32,domain_zero_paths_not_redrawn=zero,stream_seed=n+1,
                    bit_draws=32*2*d+active*(m+32*(2*d+1+m)),maximum_bit_draws=32*(2*d+m+32*(2*d+1+m)),
                    model_points=32+active*32,input_proposals=active*32,input_accepts=active*16,label_updates=active*32*m) for n in range(6)],
        model_points=6*(32+active*32),maximum_model_points=6336,attempted_paths=192,CDF_probes=probes,CDF_probes_valid=True)


class Contracts(unittest.TestCase):
    def setUp(self):
        self.slot=M.requests()[0];self.raw=output(self.slot);self.source={k:self.raw[k] for k in ('seed','profile','stimulus_fnv1a64')}

    def classify(self):return M.classify(self.raw,self.slot,self.source,list(range(1,7)))

    def test_frozen_roles_and_plan(self):
        slots=M.requests();roles=M.roles(slots)
        self.assertEqual(len(slots),32);self.assertEqual(len(roles),192)
        self.assertEqual([s['frame'] for s in slots],sorted(s['frame'] for s in slots))
        self.assertEqual(M.H.T.cycle_audit(roles)['streams'],192)
        with self.assertRaises(ValueError):M.H.audit_new_against_history(roles,{'overlap':next(iter(roles.values()))})
        self.assertEqual(M.H.audit_new_against_history(M.roles(slots,'marginal-slice'),roles)['streams'],192)
        with self.assertRaises(ValueError):M.roles(slots,'unknown')
        combined={**roles,**{f'context:{k}':v for k,v in M.roles(slots,'marginal-slice').items()}}
        self.assertEqual(M.H.audit_new_against_history(M.roles(slots,method='smc'),combined)['streams'],192)
        combined.update({f'smc:{k}':v for k,v in M.roles(slots,method='smc').items()})
        self.assertEqual(M.H.audit_new_against_history(M.roles(slots,'marginal-slice','smc'),combined)['streams'],192)
        combined.update({f'context-smc:{k}':v for k,v in M.roles(slots,'marginal-slice','smc').items()})
        self.assertEqual(M.H.audit_new_against_history(M.roles(slots,'marginal-slice','smc','ess-half'),combined)['streams'],192)
        with self.assertRaises(ValueError):M.roles(slots,resample_rule='ess-half')

    def test_complete_not_qualified(self):
        self.assertEqual(self.classify(),'completed');self.raw['control_qualified']=True
        self.assertEqual(self.classify(),'invalid_output')

    def test_no_domain_redraw_or_subset_normalization(self):
        self.raw=output(self.slot,zero=3);self.assertEqual(self.classify(),'completed')
        self.raw['nodes'][0]['bit_draws']+=1;self.assertEqual(self.classify(),'invalid_output')
        self.raw=output(self.slot);self.raw['nodes'][0]['computed']=False
        self.assertEqual(self.classify(),'invalid_output')

    def test_weight_scan_and_model_budget(self):
        self.raw['weights_accumulated_before_each_invariant_move']=False
        self.assertEqual(self.classify(),'invalid_output')
        self.raw=output(self.slot);self.raw['model_points']+=1
        self.assertEqual(self.classify(),'invalid_output')

    def test_probabilities_order_and_finiteness(self):
        self.raw['CDF_probes'][2]['candidate_cdf_raw']=.6
        self.assertEqual(self.classify(),'probability_invalid')
        self.raw['CDF_probes'][2]['candidate_cdf_raw']=math.nan
        self.assertEqual(self.classify(),'probability_invalid')

    def test_identity_failure_and_duplicate_nodes(self):
        self.raw['seed']=78;self.assertEqual(self.classify(),'invalid_output')
        self.raw=output(self.slot);self.raw['nodes'][5]=self.raw['nodes'][0]
        self.assertEqual(self.classify(),'invalid_output')
        self.raw['computed']=False;self.assertEqual(self.classify(),'numerically_unresolved')

    def test_context_slice_bounded_work_and_refresh(self):
        d=2+2*self.slot['frame'];m=self.slot['frame'];self.raw.update(input_move='marginal-slice',input_pcn_step=None,maximum_model_points=196800)
        for node in self.raw['nodes']:
            node.update(input_proposals=2048,input_accepts=1024,model_points=2080,label_updates=1024*(m+min(4,m)),
                        bit_draws=32*2*d+32*(m+32*(2*d+2+m))+2048,maximum_bit_draws=32*(2*d+m+32*(2*d+34+m)))
        self.raw['model_points']=6*2080
        self.assertEqual(M.classify(self.raw,self.slot,self.source,list(range(1,7)),'marginal-slice'),'completed')
        self.raw['nodes'][0]['label_updates']-=4
        self.assertEqual(M.classify(self.raw,self.slot,self.source,list(range(1,7)),'marginal-slice'),'invalid_output')

    def smc_output(self):
        self.raw=output(self.slot)
        self.raw.update(case='bounded_joint_input_fault_SMC',method='smc',resampling=True,all_prior_nodes_preserved=True,
                        resampling_only_computational_samples=True,path_weight_concentration_ESS=None)
        for node in self.raw['nodes']:
            node.update(bit_draws=node['bit_draws']+32,maximum_bit_draws=node['maximum_bit_draws']+32,path_weight_concentration_ESS=None,
                        original_node_prior_mass=1/6,island_log_evidence_estimate=0,posterior_node_mass=1/6,
                        SMC_stages=[dict(beta=b,pre_resampling_ESS=20,maximum_weight=.1,selected_parents=20,initial_ancestors=16)
                                    for b in self.raw['beta'][1:]])

    def classify_smc(self):return M.classify(self.raw,self.slot,self.source,list(range(1,7)),method='smc')

    def test_smc_evidence_islands_and_genealogy(self):
        self.smc_output();self.assertEqual(self.classify_smc(),'completed')
        self.raw['nodes'][0]['SMC_stages'][3]['initial_ancestors']=17
        self.assertEqual(self.classify_smc(),'invalid_output')
        self.smc_output();self.raw['all_prior_nodes_preserved']=False
        self.assertEqual(self.classify_smc(),'invalid_output')

    def test_smc_not_qualified_by_uniform_weights(self):
        self.smc_output();self.raw['path_weight_concentration_ESS']=192
        self.assertEqual(self.classify_smc(),'invalid_output')
        self.smc_output();self.raw['nodes'][0]['SMC_stages'][0]['pre_resampling_ESS']=math.nan
        self.assertEqual(self.classify_smc(),'invalid_output')
        self.smc_output();self.raw['nodes'][0]['bit_draws']+=1
        self.assertEqual(self.classify_smc(),'invalid_output')

    def test_smc_context_draws_and_mandatory_refresh(self):
        self.smc_output();d=2+2*self.slot['frame'];m=self.slot['frame'];self.raw.update(input_move='marginal-slice',input_pcn_step=None,maximum_model_points=196800)
        for node in self.raw['nodes']:
            node.update(input_proposals=2048,input_accepts=1024,model_points=2080,label_updates=1024*(m+min(4,m)),
                        bit_draws=32*(2*d+m+32*(2*d+2+m))+2048+32,maximum_bit_draws=32*(2*d+m+32*(2*d+34+m))+32)
        self.raw['model_points']=6*2080
        self.assertEqual(M.classify(self.raw,self.slot,self.source,list(range(1,7)),'marginal-slice','smc'),'completed')
        self.raw['nodes'][0]['label_updates']-=1
        self.assertEqual(M.classify(self.raw,self.slot,self.source,list(range(1,7)),'marginal-slice','smc'),'invalid_output')

    def test_ess_half_event_policy_and_unequal_island_masses(self):
        self.smc_output();self.raw['resample_rule']='ess-half'
        for node in self.raw['nodes']:
            for stage in node['SMC_stages']:stage.update(resampled=False,selected_parents=32)
        classify=lambda:M.classify(self.raw,self.slot,self.source,list(range(1,7)),method='smc',resample_rule='ess-half')
        self.assertEqual(classify(),'completed')
        self.raw['nodes'][0]['SMC_stages'][3].update(pre_resampling_ESS=12,resampled=True,selected_parents=16)
        self.assertEqual(classify(),'completed')
        self.raw['nodes'][0]['SMC_stages'][3]['resampled']=False
        self.assertEqual(classify(),'invalid_output')
        self.smc_output();self.raw['nodes'][0]['posterior_node_mass']=.5
        self.assertEqual(self.classify_smc(),'invalid_output')

    def test_smc_nonfinite_normalizer_and_prior_mass(self):
        self.smc_output();self.raw['nodes'][0]['island_log_evidence_estimate']=math.nan
        self.assertEqual(self.classify_smc(),'invalid_output')
        self.smc_output();self.raw['nodes'][0]['original_node_prior_mass']=0
        self.assertEqual(self.classify_smc(),'invalid_output')


if __name__=='__main__':unittest.main()
