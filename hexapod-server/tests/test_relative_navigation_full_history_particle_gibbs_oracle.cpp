#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

// Finite, exhaustively enumerated design oracle, not a continuous RBPF kernel.
// Two latent times, two particles, all six model alternatives. Both fault
// branches are analytically included at each observation. A conditional SMC
// sweep retains one full reference trajectory, not just the current boundary.
namespace {
constexpr size_t models=6,paths=4,states=models*paths;
using Row=std::array<double,states>;
using Matrix=std::array<Row,states>;
using PathRow=std::array<double,paths>;
using PathMatrix=std::array<PathRow,paths>;
unsigned first(size_t path){return unsigned(path>>1);}
unsigned last(size_t path){return unsigned(path&1);}
double bit(unsigned value,double p){return value?p:1-p;}
double priorModel(size_t model){return double(model+1)/21.;}
double priorInitial(size_t model,unsigned x){return bit(x,.2+.1*double(model));}
double transition(size_t model,unsigned x,unsigned y){return bit(y,.18+.08*double(model)+.2*double(x));}
double likelihood0(size_t model,unsigned x){
    // Raw good/fault alternatives remain in the law; neither is screened out.
    return .88*(x?.72-.04*double(model):.17+.06*double(model))+.12*.35;
}
double likelihood1(size_t model,unsigned x,unsigned y){
    return .80*((x==y)?.78-.05*double(model):.09+.03*double(model))+.20*.28;
}
double density(size_t model,size_t path){return priorModel(model)*priorInitial(model,first(path))*
    likelihood0(model,first(path))*transition(model,first(path),last(path))*likelihood1(model,first(path),last(path));}
PathMatrix conditionalSmc(size_t model,unsigned referenceSlot=0,bool wrongUniformParents=false,bool ancestorSampling=false,bool omitFuture=false,bool ancestorMh=false){PathMatrix result{};
    for(size_t reference=0;reference<paths;++reference){
        const unsigned x0=first(reference),x1=last(reference);
        for(unsigned other0=0;other0<2;++other0){
            const std::array<unsigned,2> initial=referenceSlot?std::array<unsigned,2>{other0,x0}:std::array<unsigned,2>{x0,other0};
            const double w0=likelihood0(model,initial[0]),w1=likelihood0(model,initial[1]);
            std::array<double,2> ancestor{};double ancestorTotal=0;
            for(unsigned a=0;a<2;++a){ancestor[a]=(a?w1:w0)*transition(model,initial[a],x1)*(omitFuture?1.:likelihood1(model,initial[a],x1));ancestorTotal+=ancestor[a];}
            for(unsigned referenceParent=0;referenceParent<2;++referenceParent){
            // Exact forced-move MH within AS, from the conditioned slot to
            // the other slot. The two-state proposal is symmetric. The FULL
            // future factor remains in the target ratio (JMLR 2014, Sec. 6.1).
            const double acceptance=std::min(1.,ancestor[1-referenceSlot]/ancestor[referenceSlot]);
            const double ancestorProbability=ancestorSampling?(ancestorMh?
                (referenceParent==referenceSlot?1-acceptance:acceptance):ancestor[referenceParent]/ancestorTotal):double(referenceParent==referenceSlot);
            const size_t referencePath=2*initial[referenceParent]+x1;
            for(unsigned parent=0;parent<2;++parent)for(unsigned other1=0;other1<2;++other1){
                const double parentProbability=wrongUniformParents?.5:(parent?w1:w0)/(w0+w1);
                const double proposal=priorInitial(model,other0)*ancestorProbability*parentProbability*transition(model,initial[parent],other1);
                const size_t other=2*initial[parent]+other1;
                const double final0=likelihood1(model,first(referencePath),x1),final1=likelihood1(model,initial[parent],other1);
                result[reference][referencePath]+=proposal*final0/(final0+final1);
                result[reference][other]+=proposal*final1/(final0+final1);
            }}
        }
    }
    return result;
}
// A distinct factorization: model occurs ONCE, in the initial variable.
// The future reference fixes x1, not another copy of the old model tag.
Matrix jointRootSmc(unsigned referenceSlot=0,bool ancestorSampling=true,bool wrongModelJoin=false,bool wrongUniformPrior=false){Matrix result{};
    for(size_t model=0;model<models;++model)for(size_t reference=0;reference<paths;++reference){
        const auto row=model*paths+reference;const unsigned ref0=first(reference),ref1=last(reference);
        for(size_t otherModel=0;otherModel<models;++otherModel)for(unsigned other0=0;other0<2;++other0){
            const std::array<size_t,2> node=referenceSlot?std::array<size_t,2>{otherModel,model}:std::array<size_t,2>{model,otherModel};
            const std::array<unsigned,2> initial=referenceSlot?std::array<unsigned,2>{other0,ref0}:std::array<unsigned,2>{ref0,other0};
            const std::array<double,2> weight{likelihood0(node[0],initial[0]),likelihood0(node[1],initial[1])};
            std::array<double,2> rho{};for(size_t a=0;a<2;++a)rho[a]=weight[a]*transition(node[a],initial[a],ref1)*likelihood1(node[a],initial[a],ref1);
            for(unsigned refParent=0;refParent<2;++refParent){
                const double as=ancestorSampling?rho[refParent]/(rho[0]+rho[1]):double(refParent==referenceSlot);
                const size_t refNode=wrongModelJoin?model:node[refParent],refPath=2*initial[refParent]+ref1;
                for(unsigned parent=0;parent<2;++parent)for(unsigned other1=0;other1<2;++other1){
                    const double p=(wrongUniformPrior?1./models:priorModel(otherModel))*priorInitial(otherModel,other0)*as*
                        weight[parent]/(weight[0]+weight[1])*transition(node[parent],initial[parent],other1);
                    const size_t otherPath=2*initial[parent]+other1;
                    const double a=likelihood1(refNode,initial[refParent],ref1),b=likelihood1(node[parent],initial[parent],other1);
                    result[row][refNode*paths+refPath]+=p*a/(a+b);
                    result[row][node[parent]*paths+otherPath]+=p*b/(a+b);
                }
            }
        }
    }
    return result;
}
Row push(const Row& weights,const Matrix& kernel){Row result{};
    for(size_t i=0;i<states;++i)for(size_t j=0;j<states;++j)result[j]+=weights[i]*kernel[i][j];
    return result;}
double difference(const Row& a,const Row& b){double result=0;
    for(size_t i=0;i<states;++i)result=std::max(result,std::abs(a[i]-b[i]));
    return result;}
size_t checks{};void check(bool ok,const char* reason){++checks;if(!ok)throw std::runtime_error(reason);}
// Independent raw-label oracle: n occurs at the root, while the two future
// coordinates (innovation and fault) do not carry a duplicate model tag.
// Unlike the original collapsed example, p_n(b) varies with n. Exhaustively
// sum every proposal, ancestor and terminal selection (no Monte Carlo test).
void rawLabelRootOracle(){
    constexpr size_t pathsPerModel=16,total=models*pathsPerModel;
    using RawRow=std::array<double,total>;using RawMatrix=std::array<RawRow,total>;
    const auto fault=[](size_t n,unsigned b){return bit(b,.08+.13*double(n));};
    const auto obs0=[](size_t n,unsigned u,unsigned b){return .15+.035*double(n)+.23*double(u)+.16*double(b);};
    const auto obs1=[](size_t n,unsigned u,unsigned b,unsigned v,unsigned c){
        return .12+.025*double(n)+.19*double(u==v)+.14*double(b!=c)+.08*double(u==c);};
    const auto index=[](size_t n,unsigned u,unsigned b,unsigned v,unsigned c){return 16*n+8*u+4*b+2*v+c;};
    RawRow target{};double normalizer=0;
    for(size_t n=0;n<models;++n)for(unsigned u=0;u<2;++u)for(unsigned b=0;b<2;++b)
        for(unsigned v=0;v<2;++v)for(unsigned c=0;c<2;++c){
            const double p=priorModel(n)*bit(u,.37)*fault(n,b)*obs0(n,u,b)*bit(v,.43)*fault(n,c)*obs1(n,u,b,v,c);
            target[index(n,u,b,v,c)]=p;normalizer+=p;
        }
    for(double& p:target)p/=normalizer;
    const auto kernel=[&](unsigned slot,bool mh,bool omitSuffix,bool duplicateRoot){RawMatrix out{};
        for(size_t n=0;n<models;++n)for(unsigned u=0;u<2;++u)for(unsigned b=0;b<2;++b)
        for(unsigned v=0;v<2;++v)for(unsigned c=0;c<2;++c)
        for(size_t other=0;other<models;++other)for(unsigned x=0;x<2;++x)for(unsigned d=0;d<2;++d){
            std::array<size_t,2> nodes{n,other};std::array<unsigned,2> initial{u,x},labels{b,d};
            if(slot){std::swap(nodes[0],nodes[1]);std::swap(initial[0],initial[1]);std::swap(labels[0],labels[1]);}
            std::array<double,2> w{},rho{};
            for(size_t a=0;a<2;++a){w[a]=obs0(nodes[a],initial[a],labels[a]);
                rho[a]=w[a]*obs1(nodes[a],initial[a],labels[a],v,c)*(omitSuffix?1.:fault(nodes[a],c))*(duplicateRoot?priorModel(nodes[a]):1.);}
            const double acceptance=std::min(1.,rho[1-slot]/rho[slot]);
            for(unsigned ref=0;ref<2;++ref)for(unsigned parent=0;parent<2;++parent)
            for(unsigned y=0;y<2;++y)for(unsigned e=0;e<2;++e){
                const double as=mh?(ref==slot?1-acceptance:acceptance):rho[ref]/(rho[0]+rho[1]);
                const double proposal=priorModel(other)*bit(x,.37)*fault(other,d)*as*w[parent]/(w[0]+w[1])*bit(y,.43)*fault(nodes[parent],e);
                const double a=obs1(nodes[ref],initial[ref],labels[ref],v,c),z=obs1(nodes[parent],initial[parent],labels[parent],y,e);
                const size_t row=index(n,u,b,v,c);
                out[row][index(nodes[ref],initial[ref],labels[ref],v,c)]+=proposal*a/(a+z);
                out[row][index(nodes[parent],initial[parent],labels[parent],y,e)]+=proposal*z/(a+z);
            }
        }
        return out;
    };
    for(bool mh:{false,true}){
        const auto good=kernel(0,mh,false,false),permuted=kernel(1,mh,false,false);
        const auto missing=kernel(0,mh,true,false),doubled=kernel(0,mh,false,true);
        RawRow pushed{},bad{},badRoot{};
        for(size_t i=0;i<total;++i){double sum=0;
            for(size_t j=0;j<total;++j){sum+=good[i][j];
                check(std::isfinite(good[i][j])&&good[i][j]>=0,"raw-label root transition finite/nonnegative");
                check(std::abs(good[i][j]-permuted[i][j])<1e-14,"raw-label root reference-slot permutation");
                pushed[j]+=target[i]*good[i][j];bad[j]+=target[i]*missing[i][j];badRoot[j]+=target[i]*doubled[i][j];}
            check(std::abs(sum-1)<1e-14,"raw-label root transition stochastic");
        }
        double error=0,missingError=0,rootError=0;
        for(size_t i=0;i<total;++i){error=std::max(error,std::abs(pushed[i]-target[i]));
            missingError=std::max(missingError,std::abs(bad[i]-target[i]));rootError=std::max(rootError,std::abs(badRoot[i]-target[i]));}
        check(error<1e-14,"joint root preserves model-dependent raw-label target");
        check(missingError>1e-6,"omitted model-dependent suffix label prior must fail");
        check(rootError>1e-6,"duplicated root prior in ancestor target must fail");
    }
}
}
int main(){try{
    rawLabelRootOracle();
    Row target{};std::array<double,models> modelMass{};double normalizer=0;Matrix within{},joint{},wrongAncestors{},asWithin{},asJoint{},badFuture{},mhWithin{},mhJoint{},badMhFuture{};
    std::array<PathMatrix,models> kernels{};
    for(size_t m=0;m<models;++m)for(size_t p=0;p<paths;++p){target[m*paths+p]=density(m,p);normalizer+=density(m,p);modelMass[m]+=density(m,p);}
    for(double& x:target)x/=normalizer;
    const auto root=jointRootSmc(),rootPermuted=jointRootSmc(1),rootPg=jointRootSmc(0,false);
    for(size_t i=0;i<states;++i){double sum=0,pgSum=0;
        for(size_t j=0;j<states;++j){
            check(std::isfinite(root[i][j])&&root[i][j]>0,"joint-root PGAS reaches every model/path");
            check(std::abs(root[i][j]-rootPermuted[i][j])<1e-14,"joint-root reference slot permutation");
            sum+=root[i][j];pgSum+=rootPg[i][j];
        }
        check(std::abs(sum-1)<1e-14&&std::abs(pgSum-1)<1e-14,"joint-root PG/PGAS rows stochastic");
    }
    check(difference(push(target,root),target)<1e-14,"joint-root full-future PGAS preserves original joint target");
    check(difference(push(target,rootPg),target)<1e-14,"joint-root ordinary PG preserves original joint target");
    check(difference(push(target,jointRootSmc(0,true,true)),target)>1e-6,"wrong calibration on ancestor join violates target");
    check(difference(push(target,jointRootSmc(0,true,false,true)),target)>1e-6,"uncorrected uniform root model prior violates target");
    for(size_t m=0;m<models;++m){kernels[m]=conditionalSmc(m);
        const auto permuted=conditionalSmc(m,1),invalid=conditionalSmc(m,0,true);
        const auto as=conditionalSmc(m,0,false,true),asPermuted=conditionalSmc(m,1,false,true),bad=conditionalSmc(m,0,false,true,true);
        const auto mh=conditionalSmc(m,0,false,true,false,true),mhPermuted=conditionalSmc(m,1,false,true,false,true),badMh=conditionalSmc(m,0,false,true,true,true);
        for(size_t p=0;p<paths;++p){double sum=0,asSum=0,mhSum=0;
            for(size_t q=0;q<paths;++q){const double k=kernels[m][p][q];sum+=k;
                check(std::isfinite(k)&&k>0,"full-history kernel reaches every original path");
                check(std::abs(k-permuted[p][q])<1e-14,"reference particle slot permutation preserves the transition law");
                within[m*paths+p][m*paths+q]=k;
                check(std::abs(as[p][q]-asPermuted[p][q])<1e-14,"ancestor-sampling slot permutation preserves target kernel");
                check(std::isfinite(as[p][q])&&as[p][q]>0,"ancestor-sampling transition is finite and positive");asSum+=as[p][q];
                asWithin[m*paths+p][m*paths+q]=as[p][q];badFuture[m*paths+p][m*paths+q]=bad[p][q];
                check(std::isfinite(mh[p][q])&&mh[p][q]>=0,"MH-AS finite transition");
                mhSum+=mh[p][q];
                check(std::abs(mh[p][q]-mhPermuted[p][q])<1e-14,"MH-AS reference slot permutation");
                mhWithin[m*paths+p][m*paths+q]=mh[p][q];badMhFuture[m*paths+p][m*paths+q]=badMh[p][q];
                wrongAncestors[m*paths+p][m*paths+q]=invalid[p][q];
                double conditionalTotal=0;for(size_t n=0;n<models;++n)conditionalTotal+=density(n,q);
                for(size_t n=0;n<models;++n){joint[m*paths+p][n*paths+q]=k*density(n,q)/conditionalTotal;
                    asJoint[m*paths+p][n*paths+q]=as[p][q]*density(n,q)/conditionalTotal;
                    mhJoint[m*paths+p][n*paths+q]=mh[p][q]*density(n,q)/conditionalTotal;}
            }
            check(std::abs(sum-1)<1e-14,"conditional SMC row is stochastic");
            check(std::abs(asSum-1)<1e-14,"ancestor-sampling row is stochastic");
            check(std::abs(mhSum-1)<1e-14,"MH-AS row is stochastic");
        }
    }
    check(difference(push(target,within),target)<1e-14,"full-history conditional SMC preserves every model conditional");
    check(difference(push(target,wrongAncestors),target)>1e-6,"discarding ancestor likelihood weights violates the original target");
    check(difference(push(target,joint),target)<1e-14,"full-history sweep plus exact model Gibbs preserves joint target");
    check(difference(push(target,asWithin),target)<1e-14,"full-future ancestor sampling preserves every model conditional");
    check(difference(push(target,asJoint),target)<1e-14,"ancestor sampling plus exact model Gibbs preserves joint target");
    check(difference(push(target,badFuture),target)>1e-6,"omitting future likelihood from ancestor weights violates the target");
    check(difference(push(target,mhWithin),target)<1e-14,"exact full-future MH-AS preserves every model conditional");
    check(difference(push(target,mhJoint),target)<1e-14,"MH-AS plus model Gibbs preserves joint target");
    check(difference(push(target,badMhFuture),target)>1e-6,"MH-AS must not omit future likelihood");
    // Separate >=3-index asymmetric-proposal control: a nonuniform forced
    // move needs the Hastings correction, even when current slot is valid.
    const std::array<double,3> rho{.1,.3,.6};
    const std::array<std::array<double,3>,3> proposal{{{0,.8,.2},{.4,0,.6},{.7,.3,0}}};
    for(bool correction:{true,false}){std::array<double,3> advanced{};
        for(size_t i=0;i<3;++i){double diagonal=1;
            for(size_t j=0;j<3;++j)if(i!=j){const double a=std::min(1.,rho[j]/rho[i]*(correction?proposal[j][i]/proposal[i][j]:1.));
                const double p=proposal[i][j]*a;advanced[j]+=rho[i]*p;diagonal-=p;}
            advanced[i]+=rho[i]*diagonal;check(diagonal>=-1e-14,"MH row stochastic");
        }
        double error=0;for(size_t j=0;j<3;++j)error=std::max(error,std::abs(advanced[j]-rho[j]));
        check(correction?error<1e-14:error>1e-6,"MH proposal correction control");
    }
    Row wrong{};
    for(size_t m=0;m<models;++m)for(size_t p=0;p<paths;++p)
        wrong[m*paths+p]=priorModel(m)*density(m,p)/modelMass[m];
    double totalVariation=0;
    for(size_t i=0;i<states;++i)totalVariation+=.5*std::abs(wrong[i]-target[i]);
    check(totalVariation>.01,"wrong historical model evidence is a material mixture error");
    check(difference(push(wrong,within),wrong)<1e-14,"even perfectly mixed model conditionals do NOT repair frozen wrong evidence weights");
    Row collapsed{};collapsed[0]=1;
    const auto refreshed=push(collapsed,joint);double recoveredBoundaryMass=0;
    for(size_t m=0;m<models;++m)for(size_t p=2;p<paths;++p)recoveredBoundaryMass+=refreshed[m*paths+p];
    check(recoveredBoundaryMass>0,"full-history refresh can restore an absent old boundary");
    auto evolving=wrong;for(size_t repeat=0;repeat<1000;++repeat)evolving=push(evolving,joint);
    check(difference(evolving,target)<1e-12,"joint sweeps correct the deliberately wrong model distribution in this finite oracle");
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"models\":6,\"paths_per_model\":4,\"particles\":2,\"full_history_support_restored\":true,\"full_future_ancestor_sampling_verified\":true,\"full_future_MH_AS_verified\":true,\"asymmetric_proposal_control\":true,\"joint_root_model_PGAS_verified\":true,\"model_dependent_raw_label_prior_verified\":true,\"wrong_suffix_prior_control\":true,\"duplicated_root_prior_control\":true,\"wrong_model_join_control\":true,\"within_model_moves_do_not_repair_evidence\":true,\"continuous_kernel_implemented\":false,\"production_connected\":false}\n";
    return 0;
}catch(const std::exception& error){std::cerr<<"full-history particle Gibbs oracle: "<<error.what()<<'\n';return 1;}}
