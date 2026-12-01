#include "yahboom_configuration.hpp"
// Compatibility entry point: old flags/schema remain strictly rate-only.
int main(int argc,char** argv) {
    return hexapod_bridge::body_imu::configuration::run(argc,argv,true);
}
