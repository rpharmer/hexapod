#pragma once
#include "observation/probabilistic_observer.hpp"
#include <string>

namespace probabilistic_observer {
// Loads ONLY public inputs.json before runtime starts. Does not open references,
// read sensors, synthesize from RobotState or perform file IO in tryTake().
// One file/epoch, no automatic loop/restart. At most 64 due packets may backlog.
class ReplayInputSource final:public IInputSource {
public:
    explicit ReplayInputSource(const std::string& path,Profile expected=Profile::DeclaredSyntheticPointImuFlowRange);
    ~ReplayInputSource();
    Settings settings()const;
    const std::string& trial()const;
    const std::string& inputSha256()const;
    uint64_t originalStartUs()const;
    std::optional<Message> tryTake(uint64_t now_us)noexcept override;
private:struct Impl;std::unique_ptr<Impl> impl_;
};
} // namespace probabilistic_observer
