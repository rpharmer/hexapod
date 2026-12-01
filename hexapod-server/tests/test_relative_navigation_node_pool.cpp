#include "support/relative_navigation_node_pool.hpp"
#include <future>
#include <iostream>
#include <latch>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {size_t checks{};void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}}
int main(){try{
    for(size_t count:{1U,2U,6U}){cl::RbpfNodePool pool(count);
        for(unsigned batch=0;batch<20;++batch){std::array<std::atomic<unsigned>,12> visited{};
            check(pool.run(12,[&](size_t index){++visited[index];return true;}),"bounded population dispatch completes");
            for(const auto& value:visited)check(value==1,"each model population processed once");}
        check(pool.workers()==count&&!pool.run(0,[](size_t){return true;})&&!pool.run(13,[](size_t){return true;}),"fixed worker and batch bounds");
        check(!pool.run(12,[](size_t i){if(i==4)throw std::runtime_error("injection");return true;}),"exception refuses batch without killing workers");
        check(pool.exceptions()==1&&pool.run(12,[](size_t){return true;}),"pool recovers for a new owned transaction");
        std::stop_source stop;stop.request_stop();check(!pool.run(12,[](size_t){return true;},stop.get_token()),"pre-cancelled batch never starts");
        std::latch entered(1),release(1);
        auto task=std::async(std::launch::async,[&]{return pool.run(1,[&](size_t){entered.count_down();release.wait();return true;});});
        entered.wait();check(!pool.run(1,[](size_t){return true;}),"nested/concurrent coordinator is refused rather than queued");
        release.count_down();check(task.get(),"owned batch survives refused competing coordinator");
        std::stop_source cancellation;std::latch started(1),finish(1);
        auto cancelled=std::async(std::launch::async,[&]{return pool.run(1,[&](size_t){started.count_down();finish.wait();return true;},cancellation.get_token());});
        started.wait();cancellation.request_stop();finish.count_down();check(!cancelled.get(),"cancellation before commit invalidates a completed job");
    }
    for(size_t count:{0U,7U}){bool refused=false;try{cl::RbpfNodePool pool(count);}catch(const std::invalid_argument&){refused=true;}
        check(refused,"invalid worker capacity refused");}
    std::cout<<"{\"case\":\"rbpf_node_pool_contracts\",\"passed\":true,\"checks\":"<<checks<<",\"production_connected\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<"RBPF node pool: "<<e.what()<<'\n';return 1;}}
