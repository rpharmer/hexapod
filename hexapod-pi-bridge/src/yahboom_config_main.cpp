#include "yahboom_configuration.hpp"
int main(int argc,char** argv) {
    return hexapod_bridge::body_imu::configuration::run(argc,argv,false);
}
