#pragma once

#include <cctype>
#include <cstddef>
#include <map>
#include <stdexcept>
#include <string>

namespace agt_relocalization {

// Minimal flat JSON object used by the persistent (--serve) backend
// protocol.  The protocol is intentionally flat: one JSON object per line on
// stdin, one JSON result per line on stdout.  Nested objects/arrays are not
// supported because no current request needs them.
struct ServeRequest {
  std::map<std::string, std::string> values;

  bool has(const std::string& key) const { return values.count(key) != 0; }

  std::string get_string(const std::string& key, const std::string& fallback = "") const {
    const auto it = values.find(key);
    if (it == values.end() || it->second.empty()) return fallback;
    return it->second;
  }

  double get_double(const std::string& key, double fallback) const {
    const auto it = values.find(key);
    if (it == values.end() || it->second.empty()) return fallback;
    try {
      return std::stod(it->second);
    } catch (...) {
      return fallback;
    }
  }

  int get_int(const std::string& key, int fallback) const {
    const auto it = values.find(key);
    if (it == values.end() || it->second.empty()) return fallback;
    try {
      return std::stoi(it->second);
    } catch (...) {
      return fallback;
    }
  }

  std::size_t get_size(const std::string& key, std::size_t fallback) const {
    const auto it = values.find(key);
    if (it == values.end() || it->second.empty()) return fallback;
    try {
      return static_cast<std::size_t>(std::stoul(it->second));
    } catch (...) {
      return fallback;
    }
  }

  bool get_bool(const std::string& key, bool fallback) const {
    const auto it = values.find(key);
    if (it == values.end() || it->second.empty()) return fallback;
    const std::string& value = it->second;
    return value == "true" || value == "True" || value == "1";
  }
};

// Parses a flat JSON object such as
//   {"map": "/data/map.pcd", "timeout_sec": 18.0, "serve": true}
// String values may contain escaped quotes/backslashes.  Numeric and boolean
// values are stored as raw text and converted by the typed getters above.
inline ServeRequest parse_flat_json(const std::string& line) {
  ServeRequest request;
  std::size_t i = 0;
  const auto skip_ws = [&]() {
    while (i < line.size() && std::isspace(static_cast<unsigned char>(line[i]))) ++i;
  };
  const auto fail = [](const char* why) {
    throw std::runtime_error(std::string("serve request parse error: ") + why);
  };

  skip_ws();
  if (i >= line.size() || line[i] != '{') fail("expected opening brace");
  ++i;
  while (true) {
    skip_ws();
    if (i < line.size() && line[i] == '}') {
      ++i;
      break;
    }
    if (i >= line.size() || line[i] != '"') fail("expected key string");
    std::string key;
    ++i;
    while (i < line.size() && line[i] != '"') {
      if (line[i] == '\\' && i + 1 < line.size()) ++i;
      key.push_back(line[i]);
      ++i;
    }
    if (i >= line.size()) fail("unterminated key");
    ++i;  // closing quote
    skip_ws();
    if (i >= line.size() || line[i] != ':') fail("expected colon");
    ++i;
    skip_ws();
    if (i >= line.size()) fail("missing value");

    std::string value;
    if (line[i] == '"') {
      ++i;
      while (i < line.size() && line[i] != '"') {
        if (line[i] == '\\' && i + 1 < line.size()) ++i;
        value.push_back(line[i]);
        ++i;
      }
      if (i >= line.size()) fail("unterminated string value");
      ++i;  // closing quote
    } else {
      while (i < line.size() && line[i] != ',' && line[i] != '}') {
        value.push_back(line[i]);
        ++i;
      }
      while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back()))) {
        value.pop_back();
      }
      std::size_t start = 0;
      while (start < value.size() &&
             std::isspace(static_cast<unsigned char>(value[start]))) {
        ++start;
      }
      value = value.substr(start);
    }
    request.values[key] = value;

    skip_ws();
    if (i < line.size() && line[i] == ',') {
      ++i;
      continue;
    }
    if (i < line.size() && line[i] == '}') {
      ++i;
      break;
    }
    fail("expected comma or closing brace");
  }
  return request;
}

// Escapes a plain string for inclusion in a single-line JSON response.
inline std::string json_escape(const std::string& text) {
  std::string out;
  out.reserve(text.size());
  for (const char ch : text) {
    switch (ch) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(ch) < 0x20) {
          out += ' ';
        } else {
          out += ch;
        }
    }
  }
  return out;
}

inline std::string failure_json(const std::string& message) {
  return "{\"success\":false,\"message\":\"" + json_escape(message) + "\"}";
}

}  // namespace agt_relocalization
