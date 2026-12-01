// Explicit rail-OFF bench only. No relay commands, pose choice or automatic rearm.
#include "async_drive_bridge.hpp"
#include "async_clock_health.hpp"
#include "hardware_state_codec.hpp"
#include "protocol_ids.hpp"
#include <openssl/rand.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <deque>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
namespace wire = hexapod_bridge::async_link;
struct Options {
    std::string host, ca, cert, key, scenario{"echo-starve"};
    unsigned port{9872}, bound{}, count{100};
    bool execute{}, confirmed{};
};
unsigned number(const std::string& s, unsigned max) {
    if (s.empty() || !std::all_of(s.begin(), s.end(), [](char c){return c >= '0' && c <= '9';}))
        throw std::invalid_argument("invalid unsigned argument");
    const auto v = std::stoul(s);
    if (v == 0 || v > max) throw std::invalid_argument("argument outside bench bounds");
    return static_cast<unsigned>(v);
}
Options parse(const std::vector<std::string>& args) {
    Options o;
    for (size_t i=0; i<args.size(); ++i) {
        const auto& a=args[i];
        if (a=="--execute") {o.execute=true; continue;}
        if (a=="--confirm-servo-rail-off") {o.confirmed=true; continue;}
        if (a!="--host" && a!="--port" && a!="--ca-file" && a!="--client-cert" &&
            a!="--client-key" && a!="--clock-bound-us" && a!="--target-count" && a!="--case")
            throw std::invalid_argument("unknown bench option");
        if (++i==args.size()) throw std::invalid_argument("missing bench option value");
        const auto& v=args[i];
        if (a=="--host") o.host=v;
        else if (a=="--port") o.port=number(v,65535);
        else if (a=="--ca-file") o.ca=v;
        else if (a=="--client-cert") o.cert=v;
        else if (a=="--client-key") o.key=v;
        else if (a=="--clock-bound-us") o.bound=number(v,50000);
        else if (a=="--target-count") o.count=number(v,100);
        else o.scenario=v;
    }
    if (o.scenario!="echo-starve" && o.scenario!="expired-target")
        throw std::invalid_argument("unknown bench case");
    if (o.execute && (!o.confirmed || o.host.empty() || o.ca.empty() ||
                      o.cert.empty() || o.key.empty() || !o.bound))
        throw std::invalid_argument("execute needs rail-OFF confirmation, host, separate TLS files and measured clock bound");
    return o;
}
uint64_t wall() {return std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();}
uint64_t mono() {return std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();}
JointTargets unchanged(const RobotState& state) {
    if (!state.bus_ok || !std::isfinite(state.voltage) || state.voltage<0 || state.voltage>=0.5 ||
        !std::isfinite(state.current)) throw std::runtime_error("invalid or powered rail state");
    JointTargets echo{};
    for (size_t l=0; l<state.leg_states.size(); ++l)
        for (size_t j=0; j<state.leg_states[l].joint_state.size(); ++j) {
            const auto angle=state.leg_states[l].joint_state[j].pos_rad;
            if (!std::isfinite(angle.value)) throw std::runtime_error("nonfinite angle echo");
            echo.leg_states[l].joint_state[j].pos_rad=angle;
        }
    return echo;
}
void verify_echo(const RobotState& state, const std::vector<uint8_t>& original) {
    if (HardwareStateCodec{}.encode_joint_targets(unchanged(state))!=original)
        throw std::runtime_error("command echo changed during unchanged-target bench");
}
int starve(std::unique_ptr<TcpPacketEndpoint> endpoint, const Options& o) {
    AsyncDriveBridge bridge(std::move(endpoint),o.bound);
    if (!bridge.init()) throw std::runtime_error("async owner init failed");
    JointTargets echo{}; std::vector<uint8_t> original;
    uint64_t states=0, max_state_age=0, max_apply_gap=0, submissions=0, observed_applied=0, last_applied_at=0;
    const auto poll=[&]() {
        const auto sample=bridge.pollAsyncDrivingState();
        if (sample.status==AsyncStatePollStatus::Fault) throw std::runtime_error("async link fault before intended starvation");
        if (sample.status==AsyncStatePollStatus::NewSample) {
            const auto target=unchanged(sample.state);
            if (original.empty()) {echo=target; original=HardwareStateCodec{}.encode_joint_targets(echo);}
            else verify_echo(sample.state,original);
            ++states;
            const auto now=mono();
            if (sample.state.timestamp_us.value>now) throw std::runtime_error("invalid conservative state time");
            max_state_age=std::max(max_state_age,now-sample.state.timestamp_us.value);
        }
    };
    const auto initial=mono();
    while (original.empty() && mono()-initial<1'000'000) {poll(); std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    if (original.empty()) throw std::runtime_error("no initial rail-OFF state");
    const auto observe_applied=[&]() {
        const auto current=bridge.lastAppliedSequence();
        if (current>observed_applied) {
            const auto now=mono();
            if (last_applied_at) max_apply_gap=std::max(max_apply_gap,now-last_applied_at);
            observed_applied=current; last_applied_at=now;
        }
    };
    auto next=mono(); const auto started=next;
    // Match the 4 ms control producer. Never wait for an ACK before submitting
    // a fresh echo; the real bridge owns dispatch cadence and latest-only queue.
    while (observed_applied<o.count && mono()-started<5'000'000) {
        poll(); observe_applied();
        if (observed_applied>=o.count) break;
        if (mono()>=next) {
            if (!bridge.submitAsyncJointTargets(echo)) throw std::runtime_error("unchanged target rejected");
            ++submissions; next=mono()+4'000;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (observed_applied<o.count) throw std::runtime_error("applied-count deadline");
    // No more targets: the active lease must expire and the one-use link close.
    const auto last=mono();
    while (!bridge.faulted() && mono()-last<350'000) {
        observe_applied(); std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    observe_applied();
    // At stop there can be one queued and one in-flight echo. Both retain
    // original creation times; neither may restart production after starvation.
    if (!bridge.faulted() || observed_applied<o.count || observed_applied>o.count+2)
        throw std::runtime_error("target starvation did not fail closed");
    const auto elapsed=mono()-last;
    std::cout<<"{\"status\":\"rail_off_echo_starvation_pass\",\"targets_applied\":"<<observed_applied
        <<",\"minimum_applied_requested\":"<<o.count<<",\"producer_submissions\":"<<submissions
        <<",\"producer_period_us\":4000"
        <<",\"states_checked\":"<<states<<",\"max_state_age_upper_us\":"<<max_state_age
        <<",\"max_observed_applied_gap_us\":"<<max_apply_gap<<",\"fault_after_producer_stop_us\":"<<elapsed
        <<",\"relay_commands_sent\":false,\"target\":\"unchanged_command_echo_not_measured\"}\n";
    return 0;
}
struct Reader {wire::Decoder decoder; std::deque<wire::Message> ready;};
wire::Message receive(TcpPacketEndpoint& endpoint, Reader& reader, uint64_t deadline) {
    while (mono()<deadline) {
        if (!reader.ready.empty()) {
            auto message=std::move(reader.ready.front()); reader.ready.pop_front(); return message;
        }
        const auto bytes=endpoint.recv_raw_tls(10);
        if (!bytes) throw std::runtime_error("link closed before initial state");
        for (auto b:*bytes) {
            wire::Message message;
            const auto result=reader.decoder.byte(b,message);
            if (result==wire::Decoder::Result::Reject) throw std::runtime_error("invalid async frame");
            if (result==wire::Decoder::Result::Complete) reader.ready.push_back(std::move(message));
        }
    }
    throw std::runtime_error("async receive deadline");
}
int expired(std::unique_ptr<TcpPacketEndpoint> endpoint, const Options& o) {
    // Fault-injection path only: production AsyncDriveBridge refuses stale targets locally.
    uint64_t epoch{};
    if (RAND_bytes(reinterpret_cast<unsigned char*>(&epoch),sizeof(epoch))!=1)
        throw std::runtime_error("epoch randomization failed");
    if (!epoch) epoch=1;
    const auto sent=wall();
    if (!endpoint->send_raw_tls(wire::encode({wire::Kind::DriveHello,epoch,0,sent,0,{}})))
        throw std::runtime_error("hello send failed");
    Reader reader;
    const auto hello=receive(*endpoint,reader,mono()+1'000'000);
    const auto bound=hexapod_bridge::async_clock_health::round_trip_offset_bound_us(sent,hello.created_unix_us,wall());
    if (hello.kind!=wire::Kind::DriveHello || hello.epoch!=epoch || hello.payload!=std::vector<uint8_t>{6} || !bound || *bound>o.bound)
        throw std::runtime_error("clock/grant preflight rejected");
    const auto state=receive(*endpoint,reader,mono()+100'000);
    RobotState decoded{};
    if (state.kind!=wire::Kind::State || state.epoch!=epoch ||
        !wire::remaining_validity_us(state,wall(),o.bound) ||
        !HardwareStateCodec{}.decode_full_hardware_state(state.payload,decoded))
        throw std::runtime_error("invalid initial state");
    decoded.bus_ok=true;
    const auto target=HardwareStateCodec{}.encode_joint_targets(unchanged(decoded));
    const auto started=mono();
    if (!endpoint->send_raw_tls(wire::encode({wire::Kind::Target,epoch,1,wall()-250'000,100'000,target})))
        throw std::runtime_error("stale injection write failed");
    bool closed=false;
    while (mono()-started<350'000 && !closed) {
        const auto bytes=endpoint->recv_raw_tls(10);
        if (!bytes) {closed=true; break;}
        for (auto b:*bytes) {
            wire::Message message;
            const auto result=reader.decoder.byte(b,message);
            if (result==wire::Decoder::Result::Reject) throw std::runtime_error("malformed rejection");
            if (result==wire::Decoder::Result::Complete && message.kind==wire::Kind::TargetAck &&
                (message.payload==std::vector<uint8_t>{1} || message.payload==std::vector<uint8_t>{2}))
                throw std::runtime_error("expired target was accepted/applied");
        }
    }
    if (!closed) throw std::runtime_error("expired target did not close session");
    std::cout<<"{\"status\":\"rail_off_expired_target_rejected\",\"clock_preflight_bound_us\":"<<*bound
        <<",\"closed_after_injection_us\":"<<mono()-started
        <<",\"accepted_or_applied_acks\":0,\"relay_commands_sent\":false}\n";
    return 0;
}
void self_test() {
    unsigned checks=0;
    const auto check=[&](bool ok){++checks; if(!ok) throw std::runtime_error("bench policy test failed");};
    check(!parse({}).execute);
    for (const auto& args:std::vector<std::vector<std::string>>{{"--execute"},{"--port","0"},
        {"--target-count","101"},{"--clock-bound-us","50001"},{"--case","walk"},{"--host"},{"--unknown"}}) {
        bool reject=false; try {(void)parse(args);} catch (...) {reject=true;} check(reject);
    }
    auto o=parse({"--execute","--confirm-servo-rail-off","--host","test","--ca-file","ca",
        "--client-cert","cert","--client-key","key","--clock-bound-us","20000"}); check(o.execute);
    RobotState state{}; state.bus_ok=true; state.voltage=.05;
    const auto bytes=HardwareStateCodec{}.encode_joint_targets(unchanged(state)); check(bytes.size()==72);
    state.voltage=5.2; bool reject=false; try{(void)unchanged(state);}catch(...){reject=true;} check(reject);
    std::cout<<checks<<" rail-OFF bench policy checks passed\n";
}
}
int main(int argc,char** argv) {
    std::signal(SIGPIPE,SIG_IGN);
    try {
        if (argc==2 && std::string(argv[1])=="--self-test") {self_test(); return 0;}
        const auto o=parse(std::vector<std::string>(argv+1,argv+argc));
        if (!o.execute) {std::cout<<"{\"status\":\"dry_run\",\"hardware_opened\":false,\"targets_sent\":0}\n"; return 0;}
        auto endpoint=TcpPacketEndpoint::connect_authenticated(o.host,static_cast<uint16_t>(o.port),2000,o.ca,o.cert,o.key);
        if (!endpoint) throw std::runtime_error("authenticated connection failed");
        return o.scenario=="echo-starve" ? starve(std::move(endpoint),o) : expired(std::move(endpoint),o);
    } catch(const std::exception& error) {std::cerr<<"rail-OFF bench stopped: "<<error.what()<<'\n'; return 1;}
}
