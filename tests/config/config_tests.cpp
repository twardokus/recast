// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <catch2/catch_test_macros.hpp>

#include "config.hpp"

#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace
{
    std::filesystem::path fixture(const std::string& filename)
    {
        return std::filesystem::path{CONFIG_FIXTURE_DIR} / filename;
    }
}

TEST_CASE("A valid configuration file is loaded", "[config]")
{
    const Config config = loadConfig(fixture("valid.conf").string());

    REQUIRE(config.duration.has_value());
    REQUIRE(config.duration.value() == 5000);

    REQUIRE(config.scenario_path.has_value());

    REQUIRE(config.unity_enabled.has_value());

    REQUIRE(config.unity_ip_address.has_value());
    REQUIRE(config.unity_ip_address.value() == "127.0.0.1");

    REQUIRE(config.unity_port.has_value());
    REQUIRE(config.unity_port.value() == 6000);

    REQUIRE(config.seed.has_value());
    REQUIRE(config.seed.value() == 12345);

    REQUIRE(config.runtime_log_dir.has_value());
    REQUIRE(config.runtime_log_dir.value() == "runtime_logs");
}

TEST_CASE("A relative scenario path is resolved against the configuration file's directory", "[config]")
{
    const Config config = loadConfig(fixture("valid.conf").string());

    REQUIRE(config.scenario_path.has_value());

    const std::filesystem::path expected =
            (std::filesystem::path{CONFIG_FIXTURE_DIR} / "sumo_test_scenario" / "osm.sumocfg").lexically_normal();
    REQUIRE(std::filesystem::path{config.scenario_path.value()} == expected);
    REQUIRE(std::filesystem::exists(config.scenario_path.value()));
}

TEST_CASE("A malformed configuration line is rejected", "[config]")
{
    REQUIRE_THROWS_AS(
        loadConfig(fixture("malformed.conf").string()),
        std::runtime_error
    );
}

TEST_CASE("A partially correct configuration file is rejected")
{
    REQUIRE_THROWS_AS(
        loadConfig(fixture("partially_malformed.conf").string()),
        std::runtime_error
    );
}

TEST_CASE("A configuration file with trailing blank lines is accepted")
{
    const Config config = loadConfig(fixture("valid.conf").string());

    REQUIRE(config.duration.has_value());

    REQUIRE(config.scenario_path.has_value());

    REQUIRE(config.seed.has_value());
    REQUIRE(config.seed.value() == 12345);

    REQUIRE(config.runtime_log_dir.has_value());
    REQUIRE(config.runtime_log_dir.value() == "runtime_logs");
}


TEST_CASE("A missing configuration file is rejected", "[config]")
{
    REQUIRE_THROWS_AS(
        loadConfig(fixture("does-not-exist.conf").string()),
        std::runtime_error
    );
}

TEST_CASE("A file with all required parameters returns the correct code") {
    Config c = loadConfig(fixture("valid.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::VALID);
}

TEST_CASE("A configuration file without a duration returns the correct error type", "[config]") {
    Config c = loadConfig(fixture("missing_duration.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::NO_DURATION);
}

TEST_CASE("A configuration file with an invalid duration returns the correct error", "[config]") {
    Config c = loadConfig(fixture("invalid_duration.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::INVALID_DURATION);
}

TEST_CASE("A configuration file without a SUMO scenario returns the correct error type", "[config]") {

    Config c = loadConfig(fixture("missing_scenario.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::NO_SCENARIO_PATH);
}

TEST_CASE("A configuration file with a SUMO scenario path that does not exist returns the correct error", "[config]") {
    Config c = loadConfig(fixture("invalid_scenario_path.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::INVALID_SCENARIO_PATH);
}

TEST_CASE("A configuration file with unity enabled, an IP address, and a port does not raise an error") {
    Config c = loadConfig(fixture("unity_valid.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::VALID);
}

TEST_CASE("A configuration file with unity enabled and an invalid IP address raises an error") {
    Config c = loadConfig(fixture("unity_enabled_bad_ip.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::INVALID_UNITY_IP);
}

TEST_CASE("A configuration file with unity enabled and an invalid port raises an error") {
    Config c = loadConfig(fixture("unity_enabled_bad_port.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::INVALID_UNITY_PORT);
}

TEST_CASE("A configuration file with unity enabled but no unity IP address returns an error", "[config]") {
    Config c = loadConfig(fixture("unity_enabled_no_ip.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::MISSING_UNITY_IP);
}

TEST_CASE("A configuration file with unity enabled but no unity port returns an error", "[config]") {
    Config c = loadConfig(fixture("unity_enabled_no_port.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::MISSING_UNITY_PORT);
}

TEST_CASE("A configuration file with unity disabled and no IP address does not raise an error") {
    Config c = loadConfig(fixture("unity_disabled_no_ip.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::VALID);
}

TEST_CASE("A configuration file with unity disabled and no port specified does not raise an error") {
    Config c = loadConfig(fixture("unity_disabled_no_port.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::VALID);
}

TEST_CASE("A deterministic scenario does not require a scenario path", "[config]") {
    Config c = loadConfig(fixture("deterministic.conf").string());
    REQUIRE(effectiveScenarioType(c) == "deterministic");
    REQUIRE(validateConfig(c) == ConfigState::VALID);
}

TEST_CASE("An unknown scenario type is rejected", "[config]") {
    Config c = loadConfig(fixture("invalid_scenario_type.conf").string());
    REQUIRE(validateConfig(c) == ConfigState::INVALID_SCENARIO_TYPE);
}

TEST_CASE("The scenario type is inferred from the scenario path", "[config]") {
    Config c = loadConfig(fixture("valid.conf").string());
    REQUIRE(effectiveScenarioType(c) == "sumo");

    c.scenario_path = (std::filesystem::path{CONFIG_FIXTURE_DIR} / "sumo_test_scenario").string();
    REQUIRE(effectiveScenarioType(c) == "uniD");
}