// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

//
// Created by Geoff Twardokus on 6/30/26.
//

#ifndef CV_DIGITAL_TWIN_CONFIG_HPP
#define CV_DIGITAL_TWIN_CONFIG_HPP

#include <cstdint>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

struct Config
{
    std::optional<std::uint64_t> duration;
    std::optional<std::string> scenario_path;
    std::optional<bool> unity_enabled;
    std::optional<std::string> unity_ip_address;
    std::optional<std::uint16_t> unity_port;
    std::optional<std::uint64_t> seed;
    std::optional<std::string> runtime_log_dir;

    /// Traffic source: "sumo", "uniD", or "deterministic". When absent it is
    /// inferred from scenario_path (a directory means uniD, otherwise SUMO).
    std::optional<std::string> scenario_type;

    /// Launch sumo-gui instead of sumo (SUMO scenarios only).
    std::optional<bool> sumo_gui;
};

/**
 * @brief Effective scenario type: the explicit value, or one inferred from scenario_path.
 */
std::string effectiveScenarioType(const Config& c);

enum ConfigState {
    VALID,
    NO_DURATION,
    INVALID_DURATION,
    NO_SCENARIO_PATH,
    INVALID_SCENARIO_PATH,
    MISSING_UNITY_IP,
    INVALID_UNITY_IP,
    MISSING_UNITY_PORT,
    INVALID_UNITY_PORT,
    INVALID_SCENARIO_TYPE
};

Config loadConfig(const std::string& filename);
ConfigState validateConfig(Config& c);

#endif //CV_DIGITAL_TWIN_CONFIG_HPP
