// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <cmath>
#include <filesystem>
#include <iostream>
#include <libsumo/libsumo.h>
#include <limits>
#include <string>
#include <vector>
#include <unordered_map>

#include "cli.hpp"
#include "config.hpp"
#include "utilities.hpp"

#include "Log.h"
#include "Vehicle.hpp"
#include "Channel.hpp"
#include "ChannelModel.hpp"
#include "SimManager.hpp"
#include "SumoInterface.hpp"
#include "DeterministicTrafficBackend.hpp"
#include "uniD.hpp"



int main(int argc, char* argv[]) {

    /// Parse command-line arguments
    CommandLineArgs args = parseArguments(argc, argv);

    // Check for help flag and print usage information if present
    if ((args.options.find("-h") != args.options.end()) ||
         args.options.find("--help") != args.options.end()) {
        std::cout << "Usage: " << argv[0]
                  << " (--path <config_file> | --sumo -p <file> | --deterministic | --uniD <dir>) [-t <time_ms>] [--seed <uint>] [options]\n\n"

                  << "Scenario (a config file, or source flags that override/replace it):\n"
                  << "  --sumo -p <file>           SUMO scenario (.sumocfg); --sumo-gui to show the GUI\n"
                  << "  --deterministic            Built-in deterministic two-vehicle scenario\n"
                  << "  --uniD <dir>               uniD dataset directory\n"
                  << "  --with-unity [--server-ip <ip>] [--port <port>]  Stream to Unity (default 127.0.0.1:6000)\n"
                  << "  --path <file>              Configuration file (key = value lines). Keys:\n"
                  << "                               duration        run length in ms (required)\n"
                  << "                               scenario_type   sumo, uniD, or deterministic (inferred if absent)\n"
                  << "                               scenario_path   .sumocfg file or uniD directory; relative paths\n"
                  << "                                               resolve against the config file's directory\n"
                  << "                               sumo_gui        true to launch sumo-gui\n"
                  << "                               seed            run seed\n"
                  << "                               unity_enabled, unity_ip_address, unity_port\n"
                  << "                               runtime_log_dir directory for runtime logs (default: runtime_logs)\n\n"

                  << "Overrides:\n"
                  << "  -t <time_ms>               Override the configured duration\n"
                  << "  --seed <uint>              Override the configured seed\n\n"

                  << "Simulation options:\n"
                  << "  --pen-rate <rate>          Fraction of vehicles equipped with V2X (default: 1.0)\n"
                  << "  --measurement-drop-rate <p> Probability each position measurement is dropped (default: 0)\n"
                  << "  --measurement-noise <m>    Position measurement noise stddev in meters (default: 2.0)\n"
                  << "  --measurement-noise-dof <v> Student-t noise with v > 2 degrees of freedom, same stddev;\n"
                  << "                             the filter still assumes Gaussian R (default: 0 = Gaussian)\n"
                  << "  --maneuver-rate <per min>  Random sudden braking events per vehicle per minute (default: 0)\n"
                  << "  --maneuver-decel <m/s^2>   Braking deceleration for random maneuvers (default: 6)\n"
                  << "  --maneuver-duration <s>    Braking duration for random maneuvers (default: 2)\n"
                  << "  --timeline-window <ms>     Measurement history kept for replay (default: --delay-max + 1000)\n\n"
                  << "  --framework-mode <mode>    replay, naive-shadow, repaired-shadow, ctc-kff,\n"
                  << "                             baseline-kf, baseline-oosm, baseline-particle, or custom\n"
                  << "  --estimator-method <mode>  kf, oosm-kf, compensated-kf, dead-reckoning,\n"
                  << "                             measurement-only, or particle-filter\n"
                  << "  --particle-count <n>       Particle count for particle-filter (default: 200)\n"
                  << "  --measurement-interval <ms> Position measurement interval in ms (default: 100)\n"
                  << "  --trajectory-log-interval <ms> Behavior/map log interval in ms (default: 100)\n"
                  << "  --state-log-interval <ms>  Estimator/error log interval in ms (default: 1)\n"
                  << "  --process-noise-q <q>      Continuous white-noise acceleration spectral density, m^2/s^3 (default: 49)\n"
                  << "  --channel-model <mode>     stochastic, ideal, replay, or spatial-replay (default: stochastic)\n"
                  << "  --channel-replay-csv <file> Replay channel_events-style CSV for --channel-model replay\n"
                  << "  --channel-map-csv <file>   Spatial channel-map CSV for --channel-model spatial-replay\n"
                  << "  --scenario-brake-vehicle <id> Apply a reproducible lead-vehicle brake perturbation\n"
                  << "  --scenario-brake-time <ms> Time for --scenario-brake-vehicle perturbation\n"
                  << "  --scenario-brake-speed <m/s> Target speed for perturbation (default: 0)\n"
                  << "  --scenario-brake-decel <m/s^2> Deceleration for perturbation (default: 6)\n"
                  << "  --reactive-reaction-delay <ms> Responsive-driver reaction delay before control (default: 0)\n"
                  << "  --reactive-same-lane-ttc <s> Same-lane emergency braking TTC threshold (default: 4)\n"
                  << "  --reactive-crossing-tca <s> Crossing-conflict time horizon (default: 4)\n"
                  << "  --reactive-crossing-dca <m> Crossing-conflict DCA threshold (default: 20)\n"
                  << "  --reactive-lane-decel <m/s^2> Same-lane braking deceleration (default: 8)\n"
                  << "  --reactive-crossing-decel <m/s^2> Crossing-conflict braking deceleration (default: 9)\n"
                  << "  --unsafe-vehicle <id>    SUMO-only: this vehicle ignores right-of-way/speed checks and V2V warnings\n"
                  << "  --attack-mode <mode>      none or jam-v2x\n"
                  << "  --attack-start <ms>       Attack start time in ms\n"
                  << "  --attack-end <ms>         Attack end time in ms\n"
                  << "  --attack-drop-rate <p>    Jamming packet drop probability in [0,1] (default: 1)\n"
                  << "  --attack-target-vehicle <id|all> Vehicle affected by attack (default: all)\n"
                  << "  --attack-seed <uint>      Attack RNG seed (default: --seed + 4, or 9999)\n"
                  << "  --measurement-delay        Deliver measurements after a random delay\n"
                  << "  --delay-min <ms>           Minimum measurement delay in ms (default: 0)\n"
                  << "  --delay-max <ms>           Maximum measurement delay in ms (default: 10000)\n"
                  << "  --timeline-kf              Apply delayed measurements at their observation time\n"
                  << "  --standard-kf              Apply delayed measurements at arrival time\n"
                  << "  --run-name <name>          Append a readable label to the result directory\n"
                  << "  --results-root <dir>       Root directory for result folders (default: results)\n"
                  << "  --channel-log <mode>       full (per-link channel_events.csv) or none (default: full)\n"
                  << "  --history-log              With --timeline-kf: write history_estimates.csv (final reconstructed states)\n"
                  << "  --safety-log-range <m>     Write safety_events.csv rows for pairs within this distance (default: 100)\n\n"

                  << "Responsive V2V (with --reactive-v2x):\n"
                  << "  --alert-source <src>       bsm (react only to received BSMs) or ground-truth (oracle) (default: bsm)\n"
                  << "  --bsm-max-age <ms>         Ignore BSMs older than this (default: 300)\n"
                  << "  --reaction-model <m>       human (sampled reaction time) or fixed (--reactive-reaction-delay) (default: human)\n"
                  << "  --reaction-log-mean <x>    Human model: lognormal mean of log reaction time (default: 0.17)\n"
                  << "  --reaction-log-std <x>     Human model: lognormal std of log reaction time (default: 0.44)\n"
                  << "  --reaction-min <s>         Human model: minimum base reaction time (default: 0.5)\n"
                  << "  --reaction-max <s>         Human model: maximum base reaction time (default: 3.31)\n"
                  << "  --driver-age <years>       Human model driver age (default: 30)\n"
                  << "  --driver-alcohol <level>   sober, tipsy, drunk, heavily-drunk (default: sober)\n"
                  << "  --driver-drowsiness <lvl>  rested or drowsy (default: rested)\n"
                  << "  --driver-phone <use>       none, talking, or texting (default: none)\n"
                  << "  --warning-ignore-chance <p> Probability a driver ignores a warning (default: 0)\n"
                  << "  --braking-policy <p>       required (needed decel, bounded) or fixed (--reactive-*-decel) (default: required)\n"
                  << "  --comfortable-decel <m/s^2> Minimum deceleration for the required policy (default: 3.4)\n\n"

                  << "Safety metrics:\n"
                  << "  --emergency-brake-fraction <f> Emergency braking above this fraction of emergencyDecel (default: 0.8)\n"
                  << "  --metric-ttc <s>           Same-lane hazard TTC threshold (default: 4)\n"
                  << "  --metric-tca <s>           Crossing hazard TCA threshold (default: 4)\n"
                  << "  --metric-dca <m>           Crossing hazard DCA threshold (default: 8)\n\n"

                  << "Channel and traffic models:\n"
                  << "  --stochastic-tx-power <dBm>       (default: 23)\n"
                  << "  --stochastic-sensitivity <dBm>    Receive threshold (default: -90)\n"
                  << "  --stochastic-path-loss-exponent <n> (default: 3.5)\n"
                  << "  --stochastic-fading <f>           rayleigh or none (default: rayleigh)\n"
                  << "  --car-following-model <m>  SUMO default car-following model, e.g. Krauss, IDM, W99 (default: SUMO's)\n"
                  << "  --sumo-route-file <file>   Route file replacing the config's, relative to the SUMO config\n"
                  << "                             (e.g. routes.bg2.rou.xml from scripts/scale_background_traffic.py)\n"
                  << "  --collision-action <a>     SUMO collision action: none, warn, teleport, remove (default: scenario/SUMO)\n"
                  << "  --collision-check-junctions <b> true or false (default: true)\n\n"

                  << "Logging:\n"
                  << "  -v                          Enable verbose logging\n\n"

                  << "General:\n"
                  << "  -h                          Show this help message and exit\n\n"

                  << "Examples:\n"
                  << "  " << argv[0] << " --path experiments/configs/fixture_sumo.conf\n"
                  << "  " << argv[0] << " --path run.conf -t 60000 --seed 7 --measurement-delay --timeline-kf --run-name timeline-delay\n"
                  << "  " << argv[0] << " --path run.conf --pen-rate 0.5 --channel-model spatial-replay --channel-map-csv channel_map.csv\n";

        return 0;
    }


    Config config;
    const bool has_config_file = args.options.find("--path") != args.options.end();
    const bool has_source_flag = args.options.contains("--sumo") ||
                                 args.options.contains("--deterministic") ||
                                 args.options.contains("--uniD");
    if (!has_config_file && !has_source_flag) {
        std::cerr << "Error: give a configuration file (--path) or a traffic source "
                     "(--sumo -p <file>, --deterministic, or --uniD <dir>)" << std::endl;
        return 1;
    }
    if (has_config_file) {
        try {
            config = loadConfig(args.options.at("--path"));
        } catch(std::runtime_error &e) {
            std::cerr << e.what() << std::endl;
            return 1;
        };
    }

    /// Command-line overrides (also allow running without a config file).
    try {
        if (args.options.find("-t") != args.options.end()) {
            config.duration = std::stoull(args.options.at("-t"));
            if (config.duration.value() == 0) {
                throw std::invalid_argument("-t must be a positive number of milliseconds");
            }
        }
        if (args.options.find("--seed") != args.options.end()) {
            config.seed = std::stoull(args.options.at("--seed"));
        }
        const int source_flags = static_cast<int>(args.options.contains("--sumo")) +
                                 static_cast<int>(args.options.contains("--deterministic")) +
                                 static_cast<int>(args.options.contains("--uniD"));
        if (source_flags > 1) {
            throw std::invalid_argument("use only one of --sumo, --deterministic, or --uniD");
        }
        if (args.options.contains("--sumo")) {
            if (!args.options.contains("-p") || args.options.at("-p").empty()) {
                throw std::invalid_argument("--sumo requires -p <scenario.sumocfg>");
            }
            config.scenario_type = "sumo";
            config.scenario_path = args.options.at("-p");
        }
        if (args.options.contains("--deterministic")) {
            config.scenario_type = "deterministic";
        }
        if (args.options.contains("--uniD")) {
            config.scenario_type = "uniD";
            config.scenario_path = args.options.at("--uniD");
        }
        if (args.options.contains("--sumo-gui")) {
            config.sumo_gui = true;
        }
        if (args.options.contains("--with-unity")) {
            config.unity_enabled = true;
            config.unity_ip_address = args.options.contains("--server-ip") ? args.options.at("--server-ip") : "127.0.0.1";
            config.unity_port = static_cast<std::uint16_t>(
                args.options.contains("--port") ? std::stoul(args.options.at("--port")) : 6000UL);
        }
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    {

        /// Validate that loaded configuration includes all required parameters
        switch(validateConfig(config)) {
            case ConfigState::VALID:
                break;
            case ConfigState::NO_DURATION:
                std::cerr << "Fatal error parsing config: `duration` parameter required, not found" << std::endl;
                Logger::logFatal("`duration` parameter not found in specified configuration file. Exiting.");
                return 1;
            case ConfigState::INVALID_DURATION:
                std::cerr << "Fatal error parsing config: `duration` parameter must be greater than zero" << std::endl;
                Logger::logFatal("`duration` parameter cannot be less than or equal to zero. Exiting.");
                return 1;
            case ConfigState::NO_SCENARIO_PATH:
                std::cerr << "Fatal error parsing config: `scenario_path` parameter required, not found" << std::endl;
                Logger::logFatal("`scenario_path` parameter not found in specified configuration file. Exiting.");
                return 1;
            case ConfigState::INVALID_SCENARIO_PATH:
                std::cerr << "Fatal error parsing config: specified value for `scenario_path` does not exist" << std::endl;
                Logger::logFatal("`scenario_path` file does not exist. Exiting.");
                return 1;
            case ConfigState::MISSING_UNITY_IP:
                std::cerr << "Fatal error parsing config: when unity_enabled = true, unity_ip_address is required (not found)" << std::endl;
                Logger::logFatal("Unity requested but no Unity IP address provided");
                return 1;
            case ConfigState::MISSING_UNITY_PORT:
                std::cerr << "Fatal error parsing config: when unity_enabled = true, unity_port is required (not found)" << std::endl;
                Logger::logFatal("Unity requested but no Unity port provided");
                return 1;
            case ConfigState::INVALID_UNITY_IP:
                std::cerr << "Fatal error parsing config: provided unity_ip_address value is not a valid IP address" << std::endl;
                Logger::logFatal("Unity requested but invalid Unity IP address provided");
                return 1;
            case ConfigState::INVALID_SCENARIO_TYPE:
                std::cerr << "Fatal error parsing config: scenario_type must be sumo, uniD, or deterministic" << std::endl;
                Logger::logFatal("Invalid scenario_type in configuration file. Exiting.");
                return 1;
            case ConfigState::INVALID_UNITY_PORT:
                std::cerr << "Fatal error parsing config: provided unity_port value is not a valid port number" << std::endl;
                Logger::logFatal("Unity requested but invalid Unity port number provided");
                return 1;
        }

        namespace fs = std::filesystem;

        std::string log_dir = config.runtime_log_dir.value_or("runtime_logs");

        try {
            if (std::filesystem::create_directories(log_dir)) {
                std::cout << "Created directory: " << log_dir << '\n';
            } else {
                std::cout << "Directory already exists: " << log_dir << '\n';
            }
        } catch (const std::filesystem::filesystem_error& e) {
            std::cerr << "Filesystem error: " << e.what() << '\n';
        }

        std::string log_path = log_dir + "/" + Utilities::currentDateTimeString() + ".log";
        Logger::startLog(log_path);
    }

    Logger::logInfo("Config loaded and log initialized");

    std::shared_ptr<SimManager> manager;

    /// Create SimManager either with or without a connection to Unity
    if(config.unity_enabled.value_or(false)) {
        manager = std::make_shared<SimManager>(config.unity_ip_address.value(),
                                               static_cast<int>(config.unity_port.value())
        );
    }
    else {
        manager = std::make_shared<SimManager>();
    }


    if(config.seed.has_value()) {
        manager->setSeed(config.seed.value());
    }

    try {
        if (args.options.contains("--measurement-noise-dof")) {
            manager->setMeasurementNoiseStudentT(std::stod(args.options.at("--measurement-noise-dof")));
        }
        if (args.options.contains("--maneuver-rate")) {
            const auto number = [&args](const std::string& flag, double fallback) {
                return args.options.contains(flag) ? std::stod(args.options.at(flag)) : fallback;
            };
            manager->setRandomManeuvers(number("--maneuver-rate", 0.0),
                                        number("--maneuver-decel", 6.0),
                                        number("--maneuver-duration", 2.0));
        }
        if (args.options.contains("--timeline-window")) {
            manager->setTimelineWindowOverride(
                    std::chrono::milliseconds(std::stoll(args.options.at("--timeline-window"))));
        }
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    if(args.options.find("--measurement-noise") != args.options.end()) {
        try {
            double measurement_noise = std::stod(args.options.at("--measurement-noise"));
            manager->setMeasurementNoiseStd(measurement_noise);
        }
        catch(const std::invalid_argument& e) {
            std::cerr << "Error: " << args.options.at("--measurement-noise")
                      << " cannot be converted to a nonnegative finite double" << std::endl;
            return 1;
        }
        catch(const std::out_of_range& e) {
            std::cerr << "Error: " << args.options.at("--measurement-noise")
                      << " is outside the supported range" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--pen-rate") != args.options.end()) {
        try {
            double penetration = std::stod(args.options.at("--pen-rate"));
            manager->setV2XPenetration(penetration);
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --pen-rate must be a finite value in [0,1]" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--safety-log-range") != args.options.end()) {
        try {
            manager->setSafetyLogRange(std::stod(args.options.at("--safety-log-range")));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --safety-log-range must be a positive distance in meters" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--history-log") != args.options.end()) {
        manager->setHistoryLogging(true);
    }

    if(args.options.find("--channel-log") != args.options.end()) {
        const std::string mode = args.options.at("--channel-log");
        if (mode != "full" && mode != "none") {
            std::cerr << "Error: --channel-log must be full or none" << std::endl;
            return 1;
        }
        manager->setChannelEventLogging(mode == "full");
    }

    if(args.options.find("--measurement-drop-rate") != args.options.end()) {
        try {
            double drop_rate = std::stod(args.options.at("--measurement-drop-rate"));
            manager->setMeasurementDropRate(drop_rate);
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --measurement-drop-rate must be a finite value in [0,1]" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--measurement-interval") != args.options.end()) {
        try {
            int interval_ms = std::stoi(args.options.at("--measurement-interval"));
            manager->setMeasurementInterval(std::chrono::milliseconds(interval_ms));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --measurement-interval must be a positive integer number of milliseconds" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--trajectory-log-interval") != args.options.end()) {
        try {
            int interval_ms = std::stoi(args.options.at("--trajectory-log-interval"));
            manager->setTrajectoryLogInterval(std::chrono::milliseconds(interval_ms));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --trajectory-log-interval must be a positive integer number of milliseconds" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--state-log-interval") != args.options.end()) {
        try {
            int interval_ms = std::stoi(args.options.at("--state-log-interval"));
            manager->setStateLogInterval(std::chrono::milliseconds(interval_ms));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --state-log-interval must be a positive integer number of milliseconds" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--process-noise-q") != args.options.end()) {
        try {
            double q = std::stod(args.options.at("--process-noise-q"));
            manager->setProcessNoiseQ(q);
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --process-noise-q must be a nonnegative finite double" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--reactive-reaction-delay") != args.options.end()) {
        try {
            int delay_ms = std::stoi(args.options.at("--reactive-reaction-delay"));
            manager->setReactiveReactionDelay(std::chrono::milliseconds(delay_ms));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --reactive-reaction-delay must be a nonnegative integer number of milliseconds" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--reactive-same-lane-ttc") != args.options.end()) {
        try {
            manager->setReactiveSameLaneTTCThreshold(std::stod(args.options.at("--reactive-same-lane-ttc")));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --reactive-same-lane-ttc must be a positive finite number of seconds" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--reactive-crossing-tca") != args.options.end()) {
        try {
            manager->setReactiveCrossingTCAHorizon(std::stod(args.options.at("--reactive-crossing-tca")));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --reactive-crossing-tca must be a positive finite number of seconds" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--reactive-crossing-dca") != args.options.end()) {
        try {
            manager->setReactiveCrossingDCAThreshold(std::stod(args.options.at("--reactive-crossing-dca")));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --reactive-crossing-dca must be a positive finite distance in meters" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--reactive-lane-decel") != args.options.end()) {
        try {
            manager->setReactiveLaneBrakeDecel(std::stod(args.options.at("--reactive-lane-decel")));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --reactive-lane-decel must be a positive finite deceleration in m/s^2" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--reactive-crossing-decel") != args.options.end()) {
        try {
            manager->setReactiveCrossingBrakeDecel(std::stod(args.options.at("--reactive-crossing-decel")));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --reactive-crossing-decel must be a positive finite deceleration in m/s^2" << std::endl;
            return 1;
        }
    }

    /// V2V alert pipeline, driver reaction, braking policy, and safety-metric options
    try {
        auto has = [&args](const char* flag) { return args.options.find(flag) != args.options.end(); };
        auto text = [&args](const char* flag) { return args.options.at(flag); };
        auto number = [&args](const char* flag) {
            const double value = std::stod(args.options.at(flag));
            if (!std::isfinite(value)) {
                throw std::invalid_argument(std::string(flag) + " must be finite");
            }
            return value;
        };

        if (has("--alert-source")) {
            const std::string source = text("--alert-source");
            if (source == "bsm") manager->setAlertSource(AlertSource::Bsm);
            else if (source == "ground-truth") manager->setAlertSource(AlertSource::GroundTruth);
            else throw std::invalid_argument("--alert-source must be bsm or ground-truth");
        }
        if (has("--bsm-max-age")) {
            manager->setBsmMaxAge(std::chrono::milliseconds(std::stoi(text("--bsm-max-age"))));
        }
        if (has("--reaction-model")) {
            const std::string model = text("--reaction-model");
            if (model == "human") manager->setReactionModel(ReactionModel::Human);
            else if (model == "fixed") manager->setReactionModel(ReactionModel::Fixed);
            else throw std::invalid_argument("--reaction-model must be human or fixed");
        }
        driver_behavior::reaction_distribution distribution{};
        if (has("--reaction-log-mean")) distribution.log_mean = number("--reaction-log-mean");
        if (has("--reaction-log-std")) distribution.log_std = number("--reaction-log-std");
        if (has("--reaction-min")) distribution.min_seconds = number("--reaction-min");
        if (has("--reaction-max")) distribution.max_seconds = number("--reaction-max");
        manager->setReactionDistribution(distribution);

        int age = 30;
        auto alcohol = driver_behavior::alcohol_level::sober;
        auto drowsy = driver_behavior::drowsiness::rested;
        auto phone = driver_behavior::phone_use::none;
        if (has("--driver-age")) age = std::stoi(text("--driver-age"));
        if (has("--driver-alcohol")) {
            const std::string level = text("--driver-alcohol");
            if (level == "sober") alcohol = driver_behavior::alcohol_level::sober;
            else if (level == "tipsy") alcohol = driver_behavior::alcohol_level::tipsy;
            else if (level == "drunk") alcohol = driver_behavior::alcohol_level::drunk;
            else if (level == "heavily-drunk") alcohol = driver_behavior::alcohol_level::heavily_drunk;
            else throw std::invalid_argument("--driver-alcohol must be sober, tipsy, drunk, or heavily-drunk");
        }
        if (has("--driver-drowsiness")) {
            const std::string level = text("--driver-drowsiness");
            if (level == "rested") drowsy = driver_behavior::drowsiness::rested;
            else if (level == "drowsy") drowsy = driver_behavior::drowsiness::drowsy;
            else throw std::invalid_argument("--driver-drowsiness must be rested or drowsy");
        }
        if (has("--driver-phone")) {
            const std::string use = text("--driver-phone");
            if (use == "none") phone = driver_behavior::phone_use::none;
            else if (use == "talking") phone = driver_behavior::phone_use::talking;
            else if (use == "texting") phone = driver_behavior::phone_use::texting;
            else throw std::invalid_argument("--driver-phone must be none, talking, or texting");
        }
        manager->setDriverProfile(age, alcohol, drowsy, phone);
        if (has("--warning-ignore-chance")) manager->setWarningIgnoreChance(number("--warning-ignore-chance"));

        if (has("--braking-policy")) {
            const std::string policy = text("--braking-policy");
            if (policy == "required") manager->setBrakingPolicy(BrakingPolicy::Required);
            else if (policy == "fixed") manager->setBrakingPolicy(BrakingPolicy::Fixed);
            else throw std::invalid_argument("--braking-policy must be required or fixed");
        }
        if (has("--comfortable-decel")) manager->setComfortableDecel(number("--comfortable-decel"));
        if (has("--emergency-brake-fraction")) manager->setEmergencyBrakeFraction(number("--emergency-brake-fraction"));
        manager->setSafetyMetricThresholds(
            has("--metric-ttc") ? number("--metric-ttc") : 4.0,
            has("--metric-tca") ? number("--metric-tca") : 4.0,
            has("--metric-dca") ? number("--metric-dca") : 8.0);
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    if(args.options.find("--scenario-brake-vehicle") != args.options.end()) {
        try {
            unsigned long vehicle_id = std::stoul(args.options.at("--scenario-brake-vehicle"));
            if (vehicle_id > std::numeric_limits<unsigned int>::max()) {
                throw std::out_of_range("vehicle id");
            }

            if(args.options.find("--scenario-brake-time") == args.options.end()) {
                std::cerr << "Error: --scenario-brake-time is required when --scenario-brake-vehicle is set" << std::endl;
                return 1;
            }

            int brake_time_ms = std::stoi(args.options.at("--scenario-brake-time"));
            if (brake_time_ms < 0) {
                throw std::invalid_argument("negative brake time");
            }

            double brake_speed = 0.0;
            if(args.options.find("--scenario-brake-speed") != args.options.end()) {
                brake_speed = std::stod(args.options.at("--scenario-brake-speed"));
            }

            double brake_decel = 6.0;
            if(args.options.find("--scenario-brake-decel") != args.options.end()) {
                brake_decel = std::stod(args.options.at("--scenario-brake-decel"));
            }

            manager->setScenarioBrake(static_cast<unsigned int>(vehicle_id),
                                      std::chrono::milliseconds(brake_time_ms),
                                      brake_speed,
                                      brake_decel);
        }
        catch(const std::exception& e) {
            std::cerr << "Error: invalid scenario brake parameters" << std::endl;
            return 1;
        }
    }

    int unsafe_vehicle_id = -1;
    if(args.options.find("--unsafe-vehicle") != args.options.end()) {
        try {
            unsafe_vehicle_id = std::stoi(args.options.at("--unsafe-vehicle"));
            if (unsafe_vehicle_id < 0) {
                throw std::invalid_argument("negative unsafe vehicle id");
            }
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --unsafe-vehicle must be a nonnegative integer vehicle id" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--attack-mode") != args.options.end()) {
        const std::string attack_mode = args.options.at("--attack-mode");
        if (attack_mode == "none") {
        }
        else if (attack_mode == "jam-v2x") {
            try {
                if(args.options.find("--attack-start") == args.options.end() ||
                   args.options.find("--attack-end") == args.options.end()) {
                    std::cerr << "Error: --attack-start and --attack-end are required for --attack-mode jam-v2x" << std::endl;
                    return 1;
                }

                int attack_start_ms = std::stoi(args.options.at("--attack-start"));
                int attack_end_ms = std::stoi(args.options.at("--attack-end"));
                if (attack_start_ms < 0 || attack_end_ms < 0) {
                    throw std::invalid_argument("negative attack time");
                }

                double drop_rate = 1.0;
                if(args.options.find("--attack-drop-rate") != args.options.end()) {
                    drop_rate = std::stod(args.options.at("--attack-drop-rate"));
                }

                int target_vehicle_id = -1;
                if(args.options.find("--attack-target-vehicle") != args.options.end()) {
                    const std::string target = args.options.at("--attack-target-vehicle");
                    if (target != "all") {
                        target_vehicle_id = std::stoi(target);
                        if (target_vehicle_id < 0) {
                            throw std::invalid_argument("negative attack target");
                        }
                    }
                }

                uint32_t attack_seed = 9999;
                if(args.options.find("--attack-seed") != args.options.end()) {
                    unsigned long parsed_seed = std::stoul(args.options.at("--attack-seed"));
                    if (parsed_seed > std::numeric_limits<uint32_t>::max()) {
                        throw std::out_of_range("attack seed");
                    }
                    attack_seed = static_cast<uint32_t>(parsed_seed);
                }
                else if(config.seed.has_value()) {
                    if (config.seed.value() > std::numeric_limits<uint32_t>::max() - 4UL) {
                        throw std::out_of_range("derived attack seed");
                    }
                    attack_seed = static_cast<uint32_t>(config.seed.value() + 4UL);
                }

                manager->configureJammingAttack(std::chrono::milliseconds(attack_start_ms),
                                                std::chrono::milliseconds(attack_end_ms),
                                                drop_rate,
                                                target_vehicle_id,
                                                attack_seed);
            }
            catch(const std::exception& e) {
                std::cerr << "Error: invalid jamming attack parameters" << std::endl;
                return 1;
            }
        }
        else {
            std::cerr << "Error: --attack-mode must be none or jam-v2x" << std::endl;
            return 1;
        }
    }

    std::string channel_model_name = "stochastic";
    std::string channel_replay_csv;
    std::string channel_map_csv;
    if(args.options.find("--channel-model") != args.options.end()) {
        channel_model_name = args.options.at("--channel-model");
        if (channel_model_name != "stochastic" &&
            channel_model_name != "ideal" &&
            channel_model_name != "replay" &&
            channel_model_name != "spatial-replay") {
            std::cerr << "Error: --channel-model must be stochastic, ideal, replay, or spatial-replay" << std::endl;
            return 1;
        }
    }
    if(args.options.find("--channel-replay-csv") != args.options.end()) {
        channel_replay_csv = args.options.at("--channel-replay-csv");
    }
    if(args.options.find("--channel-map-csv") != args.options.end()) {
        channel_map_csv = args.options.at("--channel-map-csv");
    }
    if (channel_model_name == "replay") {
        if (channel_replay_csv.empty()) {
            std::cerr << "Error: --channel-replay-csv is required when --channel-model replay is used" << std::endl;
            return 1;
        }
        if (!std::filesystem::exists(channel_replay_csv)) {
            std::cerr << "Error: channel replay CSV not found at " << channel_replay_csv << std::endl;
            return 1;
        }
    }
    if (channel_model_name == "spatial-replay") {
        if (channel_map_csv.empty()) {
            std::cerr << "Error: --channel-map-csv is required when --channel-model spatial-replay is used" << std::endl;
            return 1;
        }
        if (!std::filesystem::exists(channel_map_csv)) {
            std::cerr << "Error: channel map CSV not found at " << channel_map_csv << std::endl;
            return 1;
        }
    }

    if(args.options.find("--results-root") != args.options.end()) {
        try {
            manager->setOutputRoot(args.options.at("--results-root"));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --results-root must not be empty" << std::endl;
            return 1;
        }
    }

    if(args.options.find("--run-name") != args.options.end()) {
        manager->setRunName(args.options.at("--run-name"));
    }

    std::string estimator_method_name = "kf";
    EstimatorMethod estimator_method = EstimatorMethod::Kalman;
    if(args.options.find("--estimator-method") != args.options.end()) {
        estimator_method_name = args.options.at("--estimator-method");
        if (estimator_method_name == "kf") {
            estimator_method = EstimatorMethod::Kalman;
        }
        else if (estimator_method_name == "oosm-kf") {
            estimator_method = EstimatorMethod::OOSMKalman;
        }
        else if (estimator_method_name == "compensated-kf") {
            estimator_method = EstimatorMethod::CompensatedKalman;
        }
        else if (estimator_method_name == "dead-reckoning") {
            estimator_method = EstimatorMethod::DeadReckoning;
        }
        else if (estimator_method_name == "measurement-only") {
            estimator_method = EstimatorMethod::MeasurementOnly;
        }
        else if (estimator_method_name == "particle-filter") {
            estimator_method = EstimatorMethod::ParticleFilter;
        }
        else {
            std::cerr << "Error: --estimator-method must be kf, oosm-kf, compensated-kf, dead-reckoning, measurement-only, or particle-filter" << std::endl;
            return 1;
        }
    }
    manager->setEstimatorMethod(estimator_method, estimator_method_name);

    if(args.options.find("--particle-count") != args.options.end()) {
        try {
            int parsed = std::stoi(args.options.at("--particle-count"));
            if (parsed < 10) {
                throw std::invalid_argument("particle count too small");
            }
            manager->setParticleCount(static_cast<size_t>(parsed));
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --particle-count must be an integer >= 10" << std::endl;
            return 1;
        }
    }

    std::string framework_mode = "custom";
    if(args.options.find("--framework-mode") != args.options.end()) {
        framework_mode = args.options.at("--framework-mode");
        if (framework_mode != "replay" &&
            framework_mode != "naive-shadow" &&
            framework_mode != "repaired-shadow" &&
            framework_mode != "ctc-kff" &&
            framework_mode != "baseline-kf" &&
            framework_mode != "baseline-oosm" &&
            framework_mode != "baseline-particle" &&
            framework_mode != "custom") {
            std::cerr << "Error: --framework-mode must be replay, naive-shadow, repaired-shadow, ctc-kff, baseline-kf, baseline-oosm, baseline-particle, or custom" << std::endl;
            return 1;
        }
    }

    bool use_measurement_delay = args.options.find("--measurement-delay") != args.options.end();
    bool use_timeline_kf = args.options.find("--timeline-kf") != args.options.end();
    bool reactive_v2x = args.options.find("--reactive-v2x") != args.options.end();
    const bool estimator_method_was_set = args.options.find("--estimator-method") != args.options.end();

    if (framework_mode == "replay") {
        use_measurement_delay = false;
        use_timeline_kf = false;
        reactive_v2x = false;
    }
    else if (framework_mode == "naive-shadow") {
        use_measurement_delay = true;
        use_timeline_kf = false;
        reactive_v2x = true;
    }
    else if (framework_mode == "repaired-shadow") {
        use_measurement_delay = true;
        use_timeline_kf = true;
        reactive_v2x = true;
    }
    else if (framework_mode == "ctc-kff") {
        use_measurement_delay = true;
        use_timeline_kf = true;
        reactive_v2x = false;
        if (!estimator_method_was_set) {
            estimator_method = EstimatorMethod::Kalman;
            estimator_method_name = "kf";
            manager->setEstimatorMethod(estimator_method, estimator_method_name);
        }
    }
    else if (framework_mode == "baseline-kf") {
        use_measurement_delay = true;
        use_timeline_kf = false;
        reactive_v2x = false;
        if (!estimator_method_was_set) {
            estimator_method = EstimatorMethod::Kalman;
            estimator_method_name = "kf";
            manager->setEstimatorMethod(estimator_method, estimator_method_name);
        }
    }
    else if (framework_mode == "baseline-oosm") {
        use_measurement_delay = true;
        use_timeline_kf = false;
        reactive_v2x = false;
        if (!estimator_method_was_set) {
            estimator_method = EstimatorMethod::OOSMKalman;
            estimator_method_name = "oosm-kf";
            manager->setEstimatorMethod(estimator_method, estimator_method_name);
        }
    }
    else if (framework_mode == "baseline-particle") {
        use_measurement_delay = true;
        use_timeline_kf = false;
        reactive_v2x = false;
        if (!estimator_method_was_set) {
            estimator_method = EstimatorMethod::ParticleFilter;
            estimator_method_name = "particle-filter";
            manager->setEstimatorMethod(estimator_method, estimator_method_name);
        }
    }

    if(args.options.find("--standard-kf") != args.options.end()) {
        if (use_timeline_kf) {
            std::cerr << "Error: --timeline-kf and --standard-kf are mutually exclusive" << std::endl;
            return 1;
        }
        use_timeline_kf = false;
    }

    unsigned int delay_min_ms = 0;
    unsigned int delay_max_ms = 10000;
    if(args.options.find("--delay-min") != args.options.end()) {
        try {
            int parsed = std::stoi(args.options.at("--delay-min"));
            if (parsed < 0) {
                throw std::invalid_argument("negative delay");
            }
            delay_min_ms = static_cast<unsigned int>(parsed);
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --delay-min must be a nonnegative integer number of milliseconds" << std::endl;
            return 1;
        }
    }
    if(args.options.find("--delay-max") != args.options.end()) {
        try {
            int parsed = std::stoi(args.options.at("--delay-max"));
            if (parsed < 0) {
                throw std::invalid_argument("negative delay");
            }
            delay_max_ms = static_cast<unsigned int>(parsed);
        }
        catch(const std::exception& e) {
            std::cerr << "Error: --delay-max must be a nonnegative integer number of milliseconds" << std::endl;
            return 1;
        }
    }
    if (delay_min_ms > delay_max_ms) {
        std::cerr << "Error: --delay-min must be less than or equal to --delay-max" << std::endl;
        return 1;
    }
    if (use_timeline_kf && estimator_method == EstimatorMethod::ParticleFilter) {
        std::cerr << "Error: --timeline-kf (and framework modes that use it) cannot be combined with "
                     "--estimator-method particle-filter" << std::endl;
        return 1;
    }
    manager->set_experiment_vals(delay_min_ms, delay_max_ms, use_measurement_delay, use_timeline_kf);
    manager->setFrameworkMode(framework_mode);

    /// Optional: enable reactive V2X vehicle behavior
    if(reactive_v2x) {
        manager->setReactiveV2X(true);
        std::cout << "Reactive V2X vehicle behavior ENABLED\n";
    }

    std::shared_ptr<Channel> ch = std::make_shared<Channel>(manager);
    if (channel_model_name == "stochastic") {
        StochasticChannelModel::Parameters params;
        try {
            if (args.options.contains("--stochastic-tx-power")) params.tx_power_dbm = std::stod(args.options.at("--stochastic-tx-power"));
            if (args.options.contains("--stochastic-sensitivity")) params.rx_sensitivity_dbm = std::stod(args.options.at("--stochastic-sensitivity"));
            if (args.options.contains("--stochastic-path-loss-exponent")) params.path_loss_exponent = std::stod(args.options.at("--stochastic-path-loss-exponent"));
            if (args.options.contains("--stochastic-fading")) {
                const std::string fading = args.options.at("--stochastic-fading");
                if (fading != "rayleigh" && fading != "none") throw std::invalid_argument("fading");
                params.rayleigh_fading = fading == "rayleigh";
            }
            if (!(params.path_loss_exponent > 0.0)) throw std::invalid_argument("path loss exponent");
        }
        catch (const std::exception& e) {
            std::cerr << "Error: invalid stochastic channel parameter (numbers expected; --stochastic-fading rayleigh|none)" << std::endl;
            return 1;
        }
        ch->setChannelModel(std::make_shared<StochasticChannelModel>(params));
        manager->addMetadata("stochastic_tx_power_dbm", std::to_string(params.tx_power_dbm));
        manager->addMetadata("stochastic_rx_sensitivity_dbm", std::to_string(params.rx_sensitivity_dbm));
        manager->addMetadata("stochastic_path_loss_exponent", std::to_string(params.path_loss_exponent));
        manager->addMetadata("stochastic_rayleigh_fading", params.rayleigh_fading ? "1" : "0");
    }
    else if (channel_model_name == "ideal") {
        ch->setChannelModel(std::make_shared<IdealChannelModel>());
    }
    else if (channel_model_name == "replay") {
        try {
            ch->setChannelModel(std::make_shared<ReplayChannelModel>(channel_replay_csv));
        }
        catch (const std::exception& e) {
            std::cerr << "Error loading replay channel CSV: " << e.what() << std::endl;
            return 1;
        }
    }
    else if (channel_model_name == "spatial-replay") {
        try {
            ch->setChannelModel(std::make_shared<SpatialReplayChannelModel>(channel_map_csv));
        }
        catch (const std::exception& e) {
            std::cerr << "Error loading spatial channel map CSV: " << e.what() << std::endl;
            return 1;
        }
    }
    /// It is crucial to create a SimManager and assign it a channel before adding any other components
    manager->set_channel(ch);

    /// Create the traffic backend selected by the configuration
    const std::string scenario_type = effectiveScenarioType(config);
    const std::string scenario_path = config.scenario_path.value_or("");
    try {
        if (scenario_type == "sumo") {
            const bool sumo_gui = config.sumo_gui.value_or(false);
            auto sumo = std::make_shared<SumoInterface>(scenario_path, manager, sumo_gui);
            if (args.options.contains("--car-following-model")) {
                sumo->setCarFollowingModel(args.options.at("--car-following-model"));
            }
            if (args.options.contains("--sumo-route-file")) {
                sumo->setRouteFile(args.options.at("--sumo-route-file"));
            }
            if (args.options.contains("--collision-action")) {
                sumo->setCollisionAction(args.options.at("--collision-action"));
            }
            if (args.options.contains("--collision-check-junctions")) {
                const std::string value = args.options.at("--collision-check-junctions");
                if (value != "true" && value != "false") {
                    throw std::invalid_argument("--collision-check-junctions must be true or false");
                }
                sumo->setCollisionCheckJunctions(value == "true");
            }
            if (unsafe_vehicle_id >= 0) {
                // An unsafe vehicle ignores right-of-way and does not act on V2V warnings.
                sumo->addUnsafeVehicle(static_cast<unsigned int>(unsafe_vehicle_id));
                manager->addNonResponsiveVehicle(static_cast<unsigned int>(unsafe_vehicle_id));
            }
            manager->set_traffic_backend(sumo);
            manager->set_using_sumo();
            manager->setScenarioMetadata("sumo", scenario_path, sumo_gui);
        }
        else if (scenario_type == "deterministic") {
            manager->set_traffic_backend(std::make_shared<DeterministicTrafficBackend>());
            manager->set_using_deterministic();
            manager->setScenarioMetadata("deterministic", "built-in");
        }
        else {
            std::string unid_path = scenario_path; // uniDInterface takes a mutable reference
            manager->set_traffic_backend(std::make_shared<uniDInterface>(unid_path, manager));
            manager->set_using_uniD();
            manager->setScenarioMetadata("uniD", scenario_path);
        }

        manager->run(std::chrono::milliseconds(config.duration.value()));
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        Logger::logFatal(std::string("Run failed: ") + e.what());
        return 1;
    }

    return 0;
}
