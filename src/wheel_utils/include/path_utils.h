#pragma once

#include <cstdlib>
#include <string>

namespace wheel_utils {

inline std::string rokae_home() {
    if (const char* env = std::getenv("ROKAE_HOME")) {
        if (env[0] != '\0') {
            return std::string(env);
        }
    }
    if (const char* env = std::getenv("HOME")) {
        if (env[0] != '\0') {
            return std::string(env) + "/rokae";
        }
    }
    return "/tmp/rokae";
}

inline std::string rokae_path(const std::string& relative) {
    const std::string base = rokae_home();
    if (relative.empty()) {
        return base;
    }
    if (!relative.empty() && relative.front() == '/') {
        return base + relative;
    }
    return base + "/" + relative;
}

}  // namespace wheel_utils
