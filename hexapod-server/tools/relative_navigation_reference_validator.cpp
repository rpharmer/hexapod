#include "../tests/support/relative_navigation_chain_comparison.hpp"
#include <fstream>
#include <iostream>
int main(int argc,char** argv){try{
    if(argc!=2)throw std::runtime_error("usage: reference-validator complete-cold-trace.json");
    std::ifstream input(argv[1]);if(!input)throw std::runtime_error("reference input unavailable");
    const auto raw=nlohmann::json::parse(input);
    const auto checked=test_local::relative_navigation::conditional_likelihood::validatedCollapsedRecords(raw);
    nlohmann::json left=nlohmann::json::array(),right=nlohmann::json::array();
    for(size_t i=0;i<15;++i){left.push_back(checked.posterior.cdf(i,checked.truth[i],false));right.push_back(checked.posterior.cdf(i,checked.truth[i]));}
    std::cout<<nlohmann::json{{"schema_version",1},{"all_retained_rows_validated",true},{"mean",checked.posterior.mean},
        {"covariance",checked.posterior.covariance},{"cdf_left_at_truth",left},{"cdf_at_truth",right},
        {"node_probability",checked.posterior.node_probability},{"reference_qualified",false},{"confidence_qualified",false},{"control_qualified",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"reference validation: "<<e.what()<<'\n';return 1;}}
