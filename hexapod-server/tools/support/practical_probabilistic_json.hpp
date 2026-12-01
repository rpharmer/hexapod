#pragma once
#include <nlohmann/json.hpp>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace practical_probabilistic {
inline nlohmann::json parse_message(const char* text){
    // Default JSON parsers often silently keep the last duplicate member.
    // A replay identity/profile must have exactly one interpretation instead.
    std::vector<std::set<std::string>> objects;
    return nlohmann::json::parse(text,[&](int,nlohmann::json::parse_event_t event,nlohmann::json& value){
        if(event==nlohmann::json::parse_event_t::object_start)objects.emplace_back();
        else if(event==nlohmann::json::parse_event_t::key){
            if(objects.empty()||!objects.back().insert(value.get<std::string>()).second)throw std::runtime_error("duplicate JSON member");
        }else if(event==nlohmann::json::parse_event_t::object_end)objects.pop_back();
        return true;
    });
}
} // namespace practical_probabilistic
