#include "support/native_geometry_fixture.hpp"
#include <iostream>
#include <random>
#include <stdexcept>

namespace n=practical_native;namespace g=n::geometry_detail;using namespace native_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
std::array<double,3> maximum_width{};
void measure(const n::NativeGeometryObservation& value){for(size_t i=0;i<3;++i)maximum_width[i]=std::max(maximum_width[i],value.enclosure[i].upper-value.enclosure[i].lower);}
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&value<=x.upper;}
n::NativeGeometryProfile model(){return geometry();}
n::NativeVerticalMotion vertical(){return verticalMotion();}
n::HistoryView prepared(std::array<double,2> flow={}){const auto d=descriptor();n::NativeHistory<> history(d);
    for(size_t r=0;r<4;++r){auto s=sample(r);if(r==3){s.values[0]=flow[0];s.values[1]=flow[1];}history.insert(s,d.source_epoch,1000000);}
    return history.query(1000000,bounds(d));}
// Independent Rz*Ry*Rx matrices and cross products generate forward truth.
// They do not use the inverse/projector's interval or quaternion implementation.
using V=std::array<double,3>;using M=std::array<V,3>;
M rotation(double roll,double pitch,double yaw){const double cr=std::cos(roll),sr=std::sin(roll),cp=std::cos(pitch),sp=std::sin(pitch),cy=std::cos(yaw),sy=std::sin(yaw);
    return {{{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},{sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}}};}
V rotate(const M& m,const V& v){V result{};for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)result[i]+=m[i][j]*v[j];return result;}
V cross(const V& a,const V& b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
g::Quaternion quaternion(double r,double p,double y){return {
    std::cos(r/2)*std::cos(p/2)*std::cos(y/2)+std::sin(r/2)*std::sin(p/2)*std::sin(y/2),
    std::sin(r/2)*std::cos(p/2)*std::cos(y/2)-std::cos(r/2)*std::sin(p/2)*std::sin(y/2),
    std::cos(r/2)*std::sin(p/2)*std::cos(y/2)+std::sin(r/2)*std::cos(p/2)*std::sin(y/2),
    std::cos(r/2)*std::cos(p/2)*std::sin(y/2)-std::sin(r/2)*std::sin(p/2)*std::cos(y/2)};}
void known(){const auto d=descriptor();auto h=prepared({.1*.02/.174/.001,.05*.02/.174/.001});auto m=model();auto v=vertical();
    auto out=n::projectNativeGeometry(d,h,m,v);check(out.available,"known level geometry unavailable");
    check(contains(out.enclosure[0],.174)&&contains(out.enclosure[1],.1)&&contains(out.enclosure[2],-.05),"down-camera flow signs or height wrong");
    check(out.enclosure[0].upper-out.enclosure[0].lower<.004&&out.enclosure[1].upper-out.enclosure[1].lower<.02,"matched static enclosure unexpectedly huge");
    check(out.exposure_earliest_start_us==968000&&out.exposure_latest_end_us==990000&&out.flow_sequence==1,"geometry retimed uncertain exposure");
    check(!out.control_authority&&!out.uncertainty_qualified&&!out.native_qualified,"geometry granted qualification");
    n::NativeExposureHeight certified;certified.evidence=v.evidence;certified.geometry_sha256=m.evidence.artifact_sha256;
    certified.profile_revision=d.profile_revision;certified.source_epoch=d.source_epoch;certified.clock_domain=d.clock_domain;
    certified.earliest_start_us=968000;certified.latest_end_us=990000;certified.body_height_m={.173,.175};
    const auto joined=n::projectNativeGeometry(d,h,m,v,&certified);
    check(joined.available&&contains(joined.enclosure[0],.174)&&joined.enclosure[0].lower>=.173&&joined.enclosure[0].upper<=.175,"certified exposure height not used");
    certified.earliest_start_us=980000;check(!n::projectNativeGeometry(d,h,m,v,&certified).available,"height proof did not cover entire possible exposure");
    certified.earliest_start_us=968000;certified.geometry_sha256[0]^=1;
    check(!n::projectNativeGeometry(d,h,m,v,&certified).available,"different plane/mount height model admitted");certified.geometry_sha256=m.evidence.artifact_sha256;
    certified.body_height_m={.5,.6};check(!n::projectNativeGeometry(d,h,m,v,&certified).available,"inconsistent shared height bounds repaired into validity");
    m.range_bias_m=.035;out=n::projectNativeGeometry(d,h,m,v);check(contains(out.enclosure[0],.139),"explicit range datum bias ignored");
    // IMU pointing backwards is a mount rotation, not a sign change in
    // particular hinges/legs or an inferred world heading.
    m=model();m.body_from_imu={0,0,0,1};h.intervals.original_payload.quaternion_vendor=m.body_from_imu;
    out=n::projectNativeGeometry(d,h,m,v);check(out.available&&contains(out.enclosure[1],.1),"IMU mount composed in wrong direction");
    h.intervals.original_payload.quaternion_vendor={0,0,0,-1};out=n::projectNativeGeometry(d,h,m,v);
    check(out.available&&contains(out.enclosure[1],.1),"quaternion sign changed orientation");
    m=model();h=prepared();m.camera_origin_body={.04,0,.02};h.intervals.original_payload.gyro_sensor_radps={0,.1,0};
    h.intervals.original_payload.flow_raw={(-.1+.002/.194)*.02/.001,0};out=n::projectNativeGeometry(d,h,m,v);
    check(out.available&&contains(out.enclosure[1],0),"rotation/lever-arm correction created planar velocity");
}
void refusal(){const auto d=descriptor();const auto h=prepared();const auto m=model();const auto v=vertical();
    for(size_t kind=0;kind<25;++kind){auto mm=m;auto vv=v;auto hh=h;
        if(kind==0)mm.flow_calibration.state=n::State::Unknown;
        if(kind==1)mm.flat_horizontal_plane.state=n::State::Declared;
        if(kind==2)++mm.profile_revision;
        if(kind==3)++mm.source_epoch;
        if(kind==4)mm.streams[1][0]=9;
        if(kind==5)mm.body_from_imu={};
        if(kind==6)mm.camera_origin_error_m=-1;
        if(kind==7)mm.raw_to_angular_integral={};
        if(kind==8)vv.evidence.state=n::State::Unknown;
        if(kind==9)vv.command_echo_as_measurement=true;
        if(kind==10)vv.earliest_start_us=980000;
        if(kind==11)vv.latest_end_us=980000;
        if(kind==12)++vv.profile_revision;
        if(kind==13)mm.body_from_camera={1,0,0,0};
        if(kind==14)mm.sonar_mount_angle_error_rad=2;
        if(kind==15)vv.local_vertical_velocity_mps={1,-1};
        if(kind==16)hh.intervals.original_payload.flow_quality=0;
        if(kind==17)hh.intervals.range_radius_m=NAN;
        if(kind==18)hh.intervals.original_timing[1].basis=t::Basis::SyntheticExact;
        if(kind==19)hh.intervals.exposure_earliest_start_us=980000;
        if(kind==20)mm.range_geometry=n::NativeRangeGeometry::Unknown;
        if(kind==21)mm.flow_geometry=n::NativeFlowGeometry::Unknown;
        if(kind==22)mm.projection_error_radps=std::numeric_limits<double>::max();
        if(kind==23)hh.intervals.original_payload.specific_force_sensor_mps2[0]=NAN;
        if(kind==24)hh.temporal_model_sha256={};
        check(!n::projectNativeGeometry(d,hh,mm,vv).available,"missing/invalid native geometry premise accepted");
    }
    auto unknown=d;unknown.evidence[size_t(n::Premise::RelativeHeadingRegistration)].state=n::State::Unknown;
    check(!n::projectNativeGeometry(unknown,h,m,v).available,"prepared flag bypassed unknown descriptor");
    auto singular=m;singular.body_from_camera=quaternion(1.5707963267948966,0,0);
    check(!n::projectNativeGeometry(d,h,singular,v).available,"grazing camera permitted singular division");
}
void changingMotion(){const auto d=descriptor();std::mt19937 random(0x93af);std::uniform_real_distribution<double> u(-1,1);
    for(size_t trial=0;trial<400;++trial){auto mm=model();auto vv=vertical();auto bb=bounds();n::NativeHistory<> history(d);
        const double roll=.12*u(random),pitch=.12*u(random),yaw=3.141592653589793+.3*u(random);
        const double rrate=.04*u(random),prate=.04*u(random),yrate=.08*u(random),height=.15+.02*u(random),vz=.008*u(random);
        const double vx=.10*u(random),vy=.10*u(random),ax=.05*u(random),ay=.05*u(random);
        mm.sonar_origin_body={.02,-.01,.015};mm.camera_origin_body={.035,.01,.04};mm.planar_acceleration_bound_mps2=.08;
        vv.local_vertical_velocity_mps={vz,vz};bb.range_rate_mps=.04;bb.attitude_rate_radps=.2;bb.gyro_rate_radps2=.04;
        constexpr double dt=.020;std::array<double,2> integral{};V mean_velocity{};
        // Midpoint quadrature forward-generates a time-integrated measurement.
        // No midpoint is chosen for any native evidence timestamp.
        for(size_t k=0;k<400;++k){const double time=-.02+(double(k)+.5)*dt/400;
            const double r=roll+rrate*time,p=pitch+prate*time,y=yaw+yrate*time;
            const auto R=rotation(r,p,y);const V gyro{rrate-yrate*std::sin(p),prate*std::cos(r)+yrate*std::sin(r)*std::cos(p),
                -prate*std::sin(r)+yrate*std::cos(r)*std::cos(p)};
            const auto wx=rotate(R,{1,0,0}),wy=rotate(R,{0,-1,0}),beam=rotate(R,{0,0,-1});
            const auto origin=rotate(R,mm.camera_origin_body);const double depth=(height+vz*time+origin[2])/(-beam[2]);
            const auto spin=cross(gyro,{0,0,-1}),lever=cross(gyro,mm.camera_origin_body);const double x=vx+ax*time,yy=vy+ay*time;
            integral[0]+=dt/400*((wx[0]*x+wx[1]*yy+wx[2]*vz+lever[0])/depth+spin[0]);
            integral[1]+=dt/400*((wy[0]*x+wy[1]*yy+wy[2]*vz-lever[1])/depth-spin[1]);
            mean_velocity[0]+=x/400;mean_velocity[1]+=yy/400;
        }
        // Actual samples are at uncertain ends in [988,990] ms; the exposure
        // ends at 989 ms. Pick support samples anywhere within those bounds.
        const double offset=.001*u(random);
        for(size_t role=0;role<4;++role){auto s=sample(role);const double actual=role==3?0:offset;
            const auto R=rotation(roll+rrate*actual,pitch+prate*actual,yaw+yrate*actual);
            if(role==0){const auto axis=rotate(R,{0,0,-1}),origin=rotate(R,mm.sonar_origin_body);
                s.values[0]=(height+vz*actual+origin[2])/(-axis[2]);}
            if(role==1){const double r=roll+rrate*actual,p=pitch+prate*actual;
                const V gyro{rrate-yrate*std::sin(p),prate*std::cos(r)+yrate*std::sin(r)*std::cos(p),-prate*std::sin(r)+yrate*std::cos(r)*std::cos(p)};
                for(size_t i=0;i<3;++i)s.values[i+3]=gyro[i];}
            if(role==2){const auto q=quaternion(roll+rrate*actual,pitch+prate*actual,yaw+yrate*actual);for(size_t i=0;i<4;++i)s.values[i]=q[i];}
            if(role==3){s.values[0]=integral[0]/.001;s.values[1]=integral[1]/.001;}
            check(history.insert(s,d.source_epoch,1000000)==n::HistoryError::None,"changing-motion insert failed");
        }
        const auto h=history.query(1000000,bb);const auto out=n::projectNativeGeometry(d,h,mm,vv);
        check(out.available,"changing-motion geometry unexpectedly unavailable");
        measure(out);
        check(contains(out.enclosure[1],mean_velocity[0])&&contains(out.enclosure[2],mean_velocity[1]),"true exposure-mean velocity escaped enclosure");
        for(size_t k=0;k<=20;++k){const double time=-.021+.022*double(k)/20;
            check(contains(out.enclosure[0],height+vz*time),"height escaped full possible exposure enclosure");}
    }
}
void sharedPerturbations(){const auto d=descriptor();std::mt19937 random(0x11bc);std::uniform_real_distribution<double> u(-1,1);
    for(size_t trial=0;trial<600;++trial){auto mm=model();auto vv=vertical();auto bb=bounds();n::NativeHistory<> history(d);
        const double roll=.08*u(random),pitch=.08*u(random),yaw=.5*u(random);
        const auto true_rotation=rotation(roll+.004*u(random),pitch+.004*u(random),yaw+.004*u(random));
        const double height=.15+.02*u(random),vx=.1*u(random),vy=.1*u(random),vz=.008*u(random);
        mm.sonar_origin_body={.02,-.01,.01};mm.camera_origin_body={.03,.01,.04};
        mm.sonar_origin_error_m=mm.camera_origin_error_m=.001;
        mm.sonar_mount_angle_error_rad=mm.camera_mount_angle_error_rad=.01;
        mm.range_bias_m=.035;mm.range_bias_error_m=.0003;mm.flow_integral_error_rad={.00002,.00002};
        bb.attitude_base_error_rad=.02;vv.local_vertical_velocity_mps={vz-.001,vz+.001};
        V true_sonar_origin=mm.sonar_origin_body,true_camera_origin=mm.camera_origin_body;
        for(size_t i=0;i<3;++i){true_sonar_origin[i]+=.0003*u(random);true_camera_origin[i]+=.0003*u(random);}
        const auto sonar_mount=rotation(0,.008*u(random),0),camera_mount=rotation(3.141592653589793,.008*u(random),0);
        const auto ray=rotate(true_rotation,rotate(sonar_mount,{0,0,-1}));
        const auto os=rotate(true_rotation,true_sonar_origin),oc=rotate(true_rotation,true_camera_origin);
        const auto wx=rotate(true_rotation,rotate(camera_mount,{1,0,0})),wy=rotate(true_rotation,rotate(camera_mount,{0,1,0}));
        const auto cb=rotate(true_rotation,rotate(camera_mount,{0,0,1}));const double depth=(height+oc[2])/(-cb[2]);
        for(size_t role=0;role<4;++role){auto data=sample(role);
            if(role==0)data.values[0]=(height+os[2])/(-ray[2])+mm.range_bias_m+.0002*u(random);
            if(role==2){const auto q=quaternion(roll,pitch,yaw);for(size_t i=0;i<4;++i)data.values[i]=q[i];}
            if(role==3){data.values[0]=((wx[0]*vx+wx[1]*vy+wx[2]*vz)/depth*.02+.00001*u(random))/.001;
                data.values[1]=((wy[0]*vx+wy[1]*vy+wy[2]*vz)/depth*.02+.00001*u(random))/.001;}
            check(history.insert(data,d.source_epoch,1000000)==n::HistoryError::None,"perturbed input rejected");
        }
        const auto out=n::projectNativeGeometry(d,history.query(1000000,bb),mm,vv);
        check(out.available,"joint mount/range/attitude perturbation lost geometry");
        measure(out);
        check(contains(out.enclosure[0],height)&&contains(out.enclosure[1],vx)&&contains(out.enclosure[2],vy),"shared perturbations escaped enclosure");
    }
}
}
int main(){try{known();refusal();changingMotion();sharedPerturbations();
    std::cout<<"{\"scope\":\"declared_native_geometry_properties_not_confidence\",\"changing_trajectories\":400,\"shared_perturbations\":600,\"maximum_full_width\":["
        <<maximum_width[0]<<','<<maximum_width[1]<<','<<maximum_width[2]<<"],\"native_qualified\":false,\"control_authority\":false}\n";
    std::cout<<"native_geometry checks="<<checks<<" conditional_enclosures_only=true control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
