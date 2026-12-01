#include "visualiser/parsing/json_extract.hpp"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace visualiser::parsing {

std::size_t SkipWhitespace(std::string_view payload, std::size_t index) {
  while (index < payload.size()
         && std::isspace(static_cast<unsigned char>(payload[index])) != 0) {
    ++index;
  }
  return index;
}

std::optional<std::string> ExtractStringField(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":\"";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = start + needle.size();
  const std::size_t value_end = payload.find('"', value_start);
  if (value_end == std::string_view::npos) {
    return std::nullopt;
  }
  return std::string(payload.substr(value_start, value_end - value_start));
}

std::optional<std::string_view> ExtractStructuredField(
    std::string_view payload,
    std::string_view key,
    char open_char,
    char close_char) {
  const std::string needle = "\"" + std::string(key) + "\":";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }

  std::size_t cursor = SkipWhitespace(payload, start + needle.size());
  if (cursor >= payload.size() || payload[cursor] != open_char) {
    return std::nullopt;
  }
  const std::size_t value_start = cursor + 1;
  int depth = 0;
  for (; cursor < payload.size(); ++cursor) {
    if (payload[cursor] == open_char) {
      ++depth;
    } else if (payload[cursor] == close_char) {
      --depth;
      if (depth == 0) {
        return payload.substr(value_start, cursor - value_start);
      }
    }
  }
  return std::nullopt;
}

std::optional<std::string_view> ExtractObjectField(std::string_view payload, std::string_view key) {
  return ExtractStructuredField(payload, key, '{', '}');
}

std::optional<std::string_view> ExtractArrayField(std::string_view payload, std::string_view key) {
  return ExtractStructuredField(payload, key, '[', ']');
}

std::optional<std::uint32_t> ExtractUintField(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = start + needle.size();
  const std::size_t value_end = payload.find_first_of(",}", value_start);
  const std::string token(payload.substr(value_start, value_end - value_start));
  char* end_ptr = nullptr;
  errno = 0;
  const unsigned long parsed = std::strtoul(token.c_str(), &end_ptr, 10);
  if (end_ptr == token.c_str() || errno != 0) {
    return std::nullopt;
  }
  return static_cast<std::uint32_t>(parsed);
}

std::optional<std::uint64_t> ExtractUint64Field(std::string_view payload, std::string_view key) {
  const std::string needle="\""+std::string(key)+"\"";
  const auto start=payload.find(needle);
  if(start==std::string_view::npos||payload.find(needle,start+needle.size())!=std::string_view::npos)return std::nullopt;
  auto cursor=SkipWhitespace(payload,start+needle.size());
  if(cursor>=payload.size()||payload[cursor]!=':')return std::nullopt;
  cursor=SkipWhitespace(payload,cursor+1);
  const auto end=payload.find_first_of(",}",cursor);
  auto token=payload.substr(cursor,end==std::string_view::npos?end:end-cursor);
  while(!token.empty()&&std::isspace(static_cast<unsigned char>(token.back())))token.remove_suffix(1);
  if(token.empty()||(token.size()>1&&token.front()=='0'))return std::nullopt;
  for(char c:token)if(c<'0'||c>'9')return std::nullopt;
  std::uint64_t result{};const auto parsed=std::from_chars(token.data(),token.data()+token.size(),result);
  if(parsed.ec!=std::errc{}||parsed.ptr!=token.data()+token.size())return std::nullopt;
  return result;
}

std::optional<std::vector<double>> ExtractDoubleArrayField(std::string_view payload, std::string_view key) {
  const auto array=ExtractArrayField(payload,key);if(!array)return std::nullopt;
  std::vector<double> values;std::size_t cursor=SkipWhitespace(*array,0);
  if(cursor==array->size())return values;
  while(cursor<array->size()){
    const auto start=cursor;auto leading=cursor;
    if((*array)[leading]=='-')++leading;
    if(leading>=array->size()||(*array)[leading]<'0'||(*array)[leading]>'9')return std::nullopt;
    if((*array)[leading]=='0'&&leading+1<array->size()&&(*array)[leading+1]>='0'&&(*array)[leading+1]<='9')return std::nullopt;
    const auto digit=[&](std::size_t i){return i<array->size()&&(*array)[i]>='0'&&(*array)[i]<='9';};
    while(digit(leading))++leading;
    if(leading<array->size()&&(*array)[leading]=='.'){
      ++leading;if(!digit(leading))return std::nullopt;while(digit(leading))++leading;
    }
    if(leading<array->size()&&((*array)[leading]=='e'||(*array)[leading]=='E')){
      ++leading;if(leading<array->size()&&((*array)[leading]=='+'||(*array)[leading]=='-'))++leading;
      if(!digit(leading))return std::nullopt;
      while(digit(leading))++leading;
    }
    double value{};const auto parsed=std::from_chars(array->data()+start,array->data()+leading,value);
    if(parsed.ec!=std::errc{}||parsed.ptr!=array->data()+leading||!std::isfinite(value))return std::nullopt;
    values.push_back(value);if(values.size()>64)return std::nullopt;
    cursor=SkipWhitespace(*array,leading);
    if(cursor==array->size())return values;
    if((*array)[cursor]!=',')return std::nullopt;
    cursor=SkipWhitespace(*array,cursor+1);if(cursor==array->size())return std::nullopt;
  }
  return std::nullopt;
}

std::optional<float> ExtractFloatField(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = start + needle.size();
  const std::size_t value_end = payload.find_first_of(",}", value_start);
  const std::string token(payload.substr(value_start, value_end - value_start));
  char* end_ptr = nullptr;
  errno = 0;
  const float parsed = std::strtof(token.c_str(), &end_ptr);
  if (end_ptr == token.c_str() || errno != 0) {
    return std::nullopt;
  }
  return parsed;
}

std::optional<std::array<float, 3>> ExtractFloat3Field(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":[";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = start + needle.size();
  const std::size_t value_end = payload.find(']', value_start);
  if (value_end == std::string_view::npos) {
    return std::nullopt;
  }
  std::string values(payload.substr(value_start, value_end - value_start));
  std::replace(values.begin(), values.end(), ',', ' ');
  std::istringstream in(values);
  std::array<float, 3> out{};
  if (!(in >> out[0] >> out[1] >> out[2])) {
    return std::nullopt;
  }
  return out;
}

std::optional<std::array<float, 4>> ExtractFloat4Field(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":[";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = start + needle.size();
  const std::size_t value_end = payload.find(']', value_start);
  if (value_end == std::string_view::npos) {
    return std::nullopt;
  }
  std::string values(payload.substr(value_start, value_end - value_start));
  std::replace(values.begin(), values.end(), ',', ' ');
  std::istringstream in(values);
  std::array<float, 4> out{};
  if (!(in >> out[0] >> out[1] >> out[2] >> out[3])) {
    return std::nullopt;
  }
  return out;
}

std::optional<int> ExtractIntField(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = start + needle.size();
  const std::size_t value_end = payload.find_first_of(",}", value_start);
  const std::string token(payload.substr(value_start, value_end - value_start));
  char* end_ptr = nullptr;
  errno = 0;
  const long parsed = std::strtol(token.c_str(), &end_ptr, 10);
  if (end_ptr == token.c_str() || errno != 0) {
    return std::nullopt;
  }
  return static_cast<int>(parsed);
}

std::optional<double> ExtractDoubleField(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = start + needle.size();
  const std::size_t value_end = payload.find_first_of(",}", value_start);
  const std::string token(payload.substr(value_start, value_end - value_start));
  char* end_ptr = nullptr;
  errno = 0;
  const double parsed = std::strtod(token.c_str(), &end_ptr);
  if (end_ptr == token.c_str() || errno != 0) {
    return std::nullopt;
  }
  return parsed;
}

std::optional<bool> ExtractBoolField(std::string_view payload, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\":";
  const std::size_t start = payload.find(needle);
  if (start == std::string_view::npos) {
    return std::nullopt;
  }
  const std::size_t value_start = SkipWhitespace(payload, start + needle.size());
  if (payload.substr(value_start, 4) == "true") {
    return true;
  }
  if (payload.substr(value_start, 5) == "false") {
    return false;
  }
  return std::nullopt;
}

std::optional<std::vector<float>> ExtractFloatArrayField(std::string_view payload, std::string_view key) {
  const auto array_value = ExtractArrayField(payload, key);
  if (!array_value.has_value()) {
    return std::nullopt;
  }

  std::string values(*array_value);
  std::replace(values.begin(), values.end(), ',', ' ');
  std::istringstream in(values);
  std::vector<float> out;
  float value = 0.0f;
  while (in >> value) {
    out.push_back(value);
  }
  if (out.empty()) {
    return std::nullopt;
  }
  return out;
}

}  // namespace visualiser::parsing
