// Write-free procedure preview: no serial, network, GPIO or configuration transport.
#include "yahboom_calibration_plan.hpp"
#include <iostream>
int main(int argc,char** argv){try {
    using namespace hexapod_bridge::body_imu::calibration;
    bool chosen=false,durationChosen=false;Kind kind=Kind::GyroAccelerometer;unsigned seconds=60;
    for(int n=1;n<argc;++n){const std::string option=argv[n];
        if(n+1>=argc)throw std::invalid_argument("missing preview argument; execution is unavailable");
        const std::string value=argv[++n];
        if(option=="--kind"&&!chosen){
            if(value=="gyro-accelerometer")kind=Kind::GyroAccelerometer;
            else if(value=="magnetometer")kind=Kind::Magnetometer;
            else throw std::invalid_argument("preview only gyro-accelerometer or magnetometer");
            chosen=true;
        }else if(option=="--duration-s"&&!durationChosen){
            if(value.empty()||value.find_first_not_of("0123456789")!=std::string::npos)throw std::invalid_argument("duration must be an integer");
            const auto number=std::stoul(value);if(!number||number>600)throw std::invalid_argument("duration must be 1..600");
            seconds=unsigned(number);durationChosen=true;
        }else throw std::invalid_argument("only preview kind/duration are supported; no device or execute options");
    }
    if(!chosen)throw std::invalid_argument("choose --kind gyro-accelerometer or magnetometer; no calibration is executed");
    std::cout<<preview(kind,seconds)<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
