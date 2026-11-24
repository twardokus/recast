// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <filesystem>

#include "config.hpp"


namespace
{
    // Relative paths in a configuration file are interpreted relative to the
    // directory containing that file, so configs work regardless of the
    // current working directory. Absolute paths are returned unchanged.
    std::string resolveRelativeTo(const std::string& config_filename, const std::string& value)
    {
        const std::filesystem::path path{value};
        if (value.empty() || path.is_absolute())
        {
            return value;
        }

        const std::filesystem::path config_dir =
                std::filesystem::absolute(config_filename).parent_path();
        return (config_dir / path).lexically_normal().string();
    }

    std::string trim(const std::string& s)
    {
        const auto first = s.find_first_not_of(" \t\r\n");
        if (first == std::string::npos)
        {
            return "";
        }

        const auto last = s.find_last_not_of(" \t\r\n");
        return s.substr(first, last - first + 1);
    }

    std::uint64_t parseUint64(const std::string& value, const std::string& key)
    {
        try
        {
            size_t pos = 0;
            const auto parsed = std::stoull(value, &pos, 10);

            if (pos != value.size())
            {
                throw std::invalid_argument("trailing characters");
            }

            return static_cast<std::uint64_t>(parsed);
        }
        catch (const std::exception&)
        {
            throw std::runtime_error("Invalid uint64_t value for '" + key + "': " + value);
        }
    }

    std::uint16_t parseUint16(const std::string& value, const std::string& key)
    {
        const std::uint64_t parsed = parseUint64(value, key);

        if (parsed > UINT16_MAX)
        {
            throw std::runtime_error("Value for '" + key + "' is out of uint16_t range: " + value);
        }

        return static_cast<std::uint16_t>(parsed);
    }

    bool parseBool(const std::string& value, const std::string& key)
    {
        if (value == "true")
        {
            return true;
        }

        if (value == "false")
        {
            return false;
        }

        throw std::runtime_error("Value for '" + key + "' is not a valid boolean: " + value);
    }
}


// Helper for IP address validation
bool isValidIpAddress(const std::string& value)
{
    std::size_t start = 0;
    int octetCount = 0;

    while (start < value.size())
    {
        const std::size_t end = value.find('.', start);
        const std::string octet = value.substr(
                start,
                end == std::string::npos ? std::string::npos : end - start
        );

        if (octet.empty())
        {
            return false;
        }

        for (const char c : octet)
        {
            if (!std::isdigit(static_cast<unsigned char>(c)))
            {
                return false;
            }
        }

        const std::uint64_t parsed = std::stoull(octet);

        if (parsed > 255)
        {
            return false;
        }

        ++octetCount;

        if (end == std::string::npos)
        {
            break;
        }

        start = end + 1;
    }

    return octetCount == 4;
}

// Helper for port validation
bool isValidPortNumber(const std::uint16_t value)
{
    return value >= 1 && value <= 65535;
}

Config loadConfig(const std::string& filename)
{
    std::ifstream file(filename);

    if (!file.is_open())
    {
        throw std::runtime_error("Could not open configuration file: " + filename);
    }

    Config config;

    std::string line;
    std::size_t line_number = 0;

    while (std::getline(file, line))
    {
        ++line_number;

        line = trim(line);

        // Skip empty lines and comments.
        if (line.empty() || line[0] == '#')
        {
            continue;
        }

        const auto equals_pos = line.find('=');

        if (equals_pos == std::string::npos)
        {
            throw std::runtime_error(
                    "Invalid config line " + std::to_string(line_number) +
                    ": expected key=value"
            );
        }

        const std::string key = trim(line.substr(0, equals_pos));
        const std::string value = trim(line.substr(equals_pos + 1));

        if (key == "duration")
        {
            config.duration = parseUint64(value, key);
        }
        else if (key == "scenario_path")
        {
            config.scenario_path = resolveRelativeTo(filename, value);
        }
        else if (key == "unity_enabled")
        {
            config.unity_enabled = parseBool(value, key);
        }
        else if (key == "unity_ip_address")
        {
            config.unity_ip_address = value;
        }
        else if (key == "unity_port")
        {
            config.unity_port = parseUint16(value, key);
        }
        else if (key == "seed")
        {
            config.seed = parseUint64(value, key);
        }
        else if (key == "runtime_log_dir")
        {
            config.runtime_log_dir = value;
        }
        else if (key == "scenario_type")
        {
            config.scenario_type = value;
        }
        else if (key == "sumo_gui")
        {
            config.sumo_gui = parseBool(value, key);
        }
        else
        {
            throw std::runtime_error(
                    "Unknown config key on line " + std::to_string(line_number) +
                    ": " + key
            );
        }
    }

    return config;
}

std::string effectiveScenarioType(const Config& c) {
    if (c.scenario_type.has_value()) {
        return c.scenario_type.value();
    }
    if (c.scenario_path.has_value() && std::filesystem::is_directory(c.scenario_path.value())) {
        return "uniD";
    }
    return "sumo";
}

ConfigState validateConfig(Config& c) {
    if(!c.duration.has_value()) {
        return NO_DURATION;
    }
    else if(c.duration.value() <= 0) {
        return INVALID_DURATION;
    }

    const std::string type = effectiveScenarioType(c);
    if (type != "sumo" && type != "uniD" && type != "deterministic") {
        return INVALID_SCENARIO_TYPE;
    }

    // The built-in deterministic scenario needs no input files.
    if (type != "deterministic") {
        if(!c.scenario_path.has_value()) {
            return NO_SCENARIO_PATH;
        }
        else if(!std::filesystem::exists(c.scenario_path.value())) {
            return INVALID_SCENARIO_PATH;
        }
    }

    // If unity_enabled is present and true, then validate IP address and port number are each present and valid
    if(c.unity_enabled.has_value() && c.unity_enabled.value()) {

        if(!c.unity_ip_address.has_value()) {
            return MISSING_UNITY_IP;
        }
        else if(!isValidIpAddress(c.unity_ip_address.value())) {
            return INVALID_UNITY_IP;
        }

        if(!c.unity_port.has_value()) {
            return MISSING_UNITY_PORT;
        }
        else if(!isValidPortNumber(c.unity_port.value())) {
            return INVALID_UNITY_PORT;
        }
    }

    return VALID;
}
