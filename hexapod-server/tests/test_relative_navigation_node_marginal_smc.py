import importlib.util
import math
from pathlib import Path
import sys
import unittest
TOOLS=Path(__file__).resolve().parents[1]/'tools';sys.path.insert(0,str(TOOLS))
SPEC=importlib.util.spec_from_file_location('node_marginal',TOOLS/'run_relative_navigation_node_marginal_smc.py')
M=importlib.util.module_from_spec(SPEC);SPEC.loader.exec_module(M)

def output(slot,seed=123):
    d=2+2*slot['frame'];m=slot['frame'];bits=32*(2*d+m)+32*(1+32*(2*d+1+m))
    return dict(case='bounded_exact_node_marginal_SMC',steps=slot['frame'],particles=32,temperatures=32,input_pcn_step=.25,resample_rule='ess-half',population_seed=seed,
        exact_all_six_node_marginalization=True,resampling=True,hypotheses_pruned=0,fault_law_unchanged=True,fitted_input_proposal=False,new_truth_histories=0,
        confidence_qualified=False,control_qualified=False,deadline_qualified=False,numerical_error_bound_available=False,status='completed',computed=True,
        seed=77,profile='drift',stimulus_fnv1a64='123',raw_count=m,input_dimension=d,bit_draws=bits,maximum_bit_draws=bits,model_points=6336,maximum_model_points=6336,
        input_proposals=1024,input_accepts=512,label_proposals=1024*m,label_accepts=300,initial_domain_zero_not_redrawn=0,final_components=192,
        nodes=[dict(node=n,original_prior_mass=1/6,posterior_mass=1/6) for n in range(6)],
        mean=[0]*15,covariance=[[float(a==b) for a in range(15)] for b in range(15)],log_evidence_estimate=0,
        stages=[dict(beta=2**(-12*(1-i/32)),pre_resampling_ESS=24,maximum_weight=.1,selected_parents=32,initial_ancestors=16,resampled=False,input_accepts=16,label_accepts=8 if i<32 else 52) for i in range(1,33)],
        CDF_probes=[dict(axis=str(a),kind=k,value=v,inclusive=i,candidate_cdf_raw=v) for a in range(15) for k,v,i in [('lower',0,True),('upper',1,True),('left',.5,False),('right',.5,True)]],CDF_probes_valid=True)

class Contracts(unittest.TestCase):
    def setUp(self):
        self.slot=M.J.requests()[0];self.raw=output(self.slot);self.source={k:self.raw[k] for k in ('seed','profile','stimulus_fnv1a64')}
    def classify(self):return M.classify(self.raw,self.slot,self.source,123)
    def test_plan_and_roots(self):
        roles=M.roles(M.J.requests());self.assertEqual(len(roles),32);self.assertEqual(M.J.H.T.cycle_audit(roles)['streams'],32)
        previous={}
        for rule in ('always','ess-half'):
            previous.update({rule+':'+k:v for k,v in M.J.roles(M.J.requests(),'marginal-slice','smc',rule).items()})
        self.assertEqual(M.J.H.audit_new_against_history(roles,previous)['streams'],32)
        self.assertEqual(M.J.H.audit_new_against_history(M.roles(M.J.requests(),.8),roles)['streams'],32)
        with self.assertRaises(ValueError):M.roles(M.J.requests(),.7)
        with self.assertRaises(ValueError):M.J.H.audit_new_against_history(roles,{'overlap':next(iter(roles.values()))})
    def test_success_not_confidence(self):
        self.assertEqual(self.classify(),'completed');self.raw['confidence_qualified']=True;self.assertEqual(self.classify(),'invalid_output')
    def test_all_nodes_not_a_subset(self):
        self.raw['nodes'].pop();self.assertEqual(self.classify(),'invalid_output')
        self.raw=output(self.slot);self.raw['nodes'][0]['posterior_mass']=0;self.assertEqual(self.classify(),'invalid_output')
        self.raw=output(self.slot);self.raw['nodes'][0]['posterior_mass']=math.nan;self.assertEqual(self.classify(),'invalid_output')
    def test_genealogy_and_event_schedule(self):
        self.raw['stages'][2]['initial_ancestors']=17;self.assertEqual(self.classify(),'invalid_output')
        self.raw=output(self.slot);self.raw['stages'][0].update(pre_resampling_ESS=12,resampled=True,selected_parents=20)
        self.assertEqual(self.classify(),'completed');self.raw['stages'][0]['resampled']=False;self.assertEqual(self.classify(),'invalid_output')
    def test_draws_and_work(self):
        self.raw['bit_draws']+=1;self.assertEqual(self.classify(),'invalid_output')
        self.raw=output(self.slot);self.raw['model_points']+=1;self.assertEqual(self.classify(),'invalid_output')
    def test_probability_and_identity(self):
        self.raw['CDF_probes'][2]['candidate_cdf_raw']=.7;self.assertEqual(self.classify(),'probability_invalid')
        self.raw=output(self.slot);self.raw['population_seed']=124;self.assertEqual(self.classify(),'invalid_output')
    def test_withheld_not_partial_success(self):
        self.raw['computed']=False;self.assertEqual(self.classify(),'numerically_unresolved')
    def test_wide_step_is_a_distinct_declared_comparison(self):
        self.raw['input_pcn_step']=.8;self.assertEqual(self.classify(),'invalid_output')
        self.assertEqual(M.classify(self.raw,self.slot,self.source,123,.8),'completed')
        self.raw['stages'][-1]['input_accepts']-=1
        self.assertEqual(M.classify(self.raw,self.slot,self.source,123,.8),'invalid_output')

if __name__=='__main__':unittest.main()
