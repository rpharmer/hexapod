#include "twist_field.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool nearlyEq(double a, double b, double eps = 1e-9) {
    return std::abs(a - b) <= eps;
}

} // namespace

int main() {
    BodyTwist twist{};
    twist.linear_mps = Vec3{0.2, 0.0, 0.0};
    twist.angular_radps = Vec3{0.0, 0.0, 0.5};
    const Vec3 p{0.0, 0.15, 0.0};

    const Vec3 v_point = TwistField::pointVelocity(twist, p);
    // v + w×p = (0.2,0,0) + (0,0,0.5)×(0,0.15,0) = (0.2,0,0) + (-0.075, 0, 0) = (0.125, 0, 0)
    if (!nearlyEq(v_point.x, 0.125) || !nearlyEq(v_point.y, 0.0) || !nearlyEq(v_point.z, 0.0)) {
        std::cerr << "FAIL: pointVelocity\n";
        return EXIT_FAILURE;
    }

    const Vec3 v_stance = TwistField::stanceFootVelocity(twist, p);
    if (!nearlyEq(v_stance.x, -0.125) || !nearlyEq(v_stance.y, 0.0) || !nearlyEq(v_stance.z, 0.0)) {
        std::cerr << "FAIL: stanceFootVelocity should negate point velocity\n";
        return EXIT_FAILURE;
    }

    const Vec3 delta = TwistField::worldFixedContactBodyDelta(twist, p, 0.5);
    if (!nearlyEq(delta.x, v_stance.x * 0.5) || !nearlyEq(delta.y, 0.0) || !nearlyEq(delta.z, 0.0)) {
        std::cerr << "FAIL: worldFixedContactBodyDelta\n";
        return EXIT_FAILURE;
    }

    const auto same=[](const Vec3& a,const Vec3& b,double eps=1e-9){
        return nearlyEq(a.x,b.x,eps)&&nearlyEq(a.y,b.y,eps)&&nearlyEq(a.z,b.z,eps);
    };
    BodyTwist translation{};
    translation.linear_mps={.2,-.1,.03};
    if(!same(TwistField::worldFixedContactBodyPointPlanar(translation,p,.5),
             p+TwistField::worldFixedContactBodyDelta(translation,p,.5))){
        std::cerr<<"FAIL: exact stance translation\n";return EXIT_FAILURE;
    }
    BodyTwist rotation{};
    rotation.angular_radps.z=std::acos(-1.)/2;
    if(!same(TwistField::worldFixedContactBodyPointPlanar(rotation,{1,0,.2},1),{0,-1,.2})){
        std::cerr<<"FAIL: exact stance quarter turn\n";return EXIT_FAILURE;
    }
    // Constant body twist is a group action: one long step and two short
    // steps must transport the same world-fixed point identically.
    const auto full=TwistField::worldFixedContactBodyPointPlanar(twist,p,.8);
    const auto half=TwistField::worldFixedContactBodyPointPlanar(twist,p,.4);
    if(!same(full,TwistField::worldFixedContactBodyPointPlanar(twist,half,.4))){
        std::cerr<<"FAIL: exact stance composition\n";return EXIT_FAILURE;
    }
    Vec3 numerical=p;
    for(int k=0;k<100000;++k)
        numerical=numerical+TwistField::worldFixedContactBodyDelta(twist,numerical,.8/100000);
    if(!same(full,numerical,1e-6)){
        std::cerr<<"FAIL: exact stance differential equation\n";return EXIT_FAILURE;
    }
    translation.angular_radps.z=1e-12;
    if(!same(TwistField::worldFixedContactBodyPointPlanar(translation,p,.5),
             p+TwistField::worldFixedContactBodyDelta(translation,p,.5))||
       !same(TwistField::worldFixedContactBodyPointPlanar(twist,p,0),p)||
       !same(TwistField::worldFixedContactBodyPointPlanar(twist,p,-1),p)){
        std::cerr<<"FAIL: exact stance small angle / nonpositive time\n";return EXIT_FAILURE;
    }
    twist.angular_radps.x=.1;
    if(!same(TwistField::worldFixedContactBodyPointPlanar(twist,p,.5),
             p+TwistField::worldFixedContactBodyDelta(twist,p,.5))){
        std::cerr<<"FAIL: nonplanar stance retains legacy approximation\n";return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
