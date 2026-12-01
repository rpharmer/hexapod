#pragma once
#include <array>
#include <cstddef>
#include <exception>
#include <future>
#include <type_traits>
#include <utility>
namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY foundation. Each copied callable owns its mutable chain/RNG. Only
// immutable model data may be shared. Collect in original chain order, wait for
// every launched job on failure, and never return a partial posterior summary.
template<class Result,class Run>
void runIndependentFourChains(Run run,std::array<Result,4>& result){
    static_assert(std::is_nothrow_move_assignable_v<Result>,"complete-chain commit must not throw");
    std::array<std::future<Result>,4> jobs;
    for(size_t chain=0;chain<4;++chain)
        jobs[chain]=std::async(std::launch::async,[run,chain]()mutable{return run(chain);});
    std::array<Result,4> next;std::exception_ptr failure;
    for(size_t chain=0;chain<4;++chain){
        try{next[chain]=jobs[chain].get();}
        catch(...){if(!failure)failure=std::current_exception();}
    }
    if(failure)std::rethrow_exception(failure);
    result=std::move(next);
}
} // namespace test_local::relative_navigation::conditional_likelihood
