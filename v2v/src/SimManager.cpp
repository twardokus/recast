// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <iostream>
#include <ctime>
#include <random>
#include <filesystem>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <fstream>
#include <stdexcept>
#include <unordered_map>
#include <string_view>
#include <unordered_set>
#include <cctype>
#include <algorithm>
#include <optional>
#include <sys/resource.h>

#include "SimManager.hpp"
#include "Log.h"
#include "Vehicle.hpp"
#include "helpers.hpp"

SimManager::SimManager() {

    initialize_common_values();
    set_experiment_vals(0, 10000, false, false);
    set_using_unity(false);
}

SimManager::SimManager(const std::string server_address, const int server_port_number) {

    initialize_common_values();
    set_experiment_vals(0, 10000, false, false);
    set_using_unity(true, server_address, server_port_number);

}

void SimManager::initialize_common_values() {
    timestep = std::chrono::milliseconds(1);
    sim_time = std::chrono::milliseconds(0);
}

void SimManager::set_using_unity(bool _using_unity,
                                 std::string server_address,
                                 const int server_port_number) {
    if(!_using_unity) {
        using_unity = false;
    }
    else {
        using_unity = true;
        // dt_bridge is macOS-focused; if you’re not on macOS, this will not activate.
        const double update_interval_sec = timestep.count() / 1000.0; // 1ms -> 0.001

        // TCP server the bridge creates (Unity/relay connects to this)
        const std::string tcp_host = server_address;                  // e.g. "127.0.0.1"
        const std::string tcp_port = std::to_string(server_port_number);

        // WebSocket relay the bridge’s Node script creates
        const std::string ws_host = "127.0.0.1";
        const std::string ws_port = "6002";                           // choose a free port

        const std::string origin = "https://dl6822.github.io";                // must match Unity Origin header (or empty behavior)
        const std::string token  = "digital-twin";               // must match Unity token

        dt = std::make_unique<wisp::dt::bridge>(
                update_interval_sec,
                tcp_host, tcp_port,
                ws_host, ws_port,
                origin, token
                // optional: cloudflared_path, node_path
        );

        std::cout << std::endl << "Tunnel:" << std::endl;
        std::cout << dt->get_tunnel() << std::endl << std::endl;

        std::string string = std::string();
        std::cout << "Press Enter to continue..." << std::endl;
        std::getline(std::cin, string);

        using_unity = dt && dt->is_active();
        if (using_unity) {
            std::cout << "DT tunnel hostname: " << dt->get_tunnel() << "\n";
        } else {
            std::cerr << "DT bridge not active; Unity streaming disabled.\n";
        }
    }
}

void SimManager::set_experiment_vals(unsigned int _delay_min_ms,
                                     unsigned int _delay_max_ms,
                                     bool _use_measurement_delay,
                                     bool _use_timeline_kf) {
    delay_min_ms = _delay_min_ms;
    delay_max_ms = _delay_max_ms;
    delay_dist = std::uniform_int_distribution<>(delay_min_ms, delay_max_ms);
    use_measurement_delay = _use_measurement_delay;
    use_timeline_kf = _use_timeline_kf;

    for (auto& vehicle : vehicles) {
        vehicle->setTimelineWindow(timelineWindow());
    }

}

void SimManager::setHistoryLogging(bool enabled) {
    history_logging = enabled;
    for (auto& vehicle : vehicles) {
        vehicle->setRecordFinalizedStates(enabled);
    }
}

void SimManager::logFinalizedStates(Vehicle& vehicle, bool finalize_all) {
    if (!history_logging) {
        return;
    }
    if (finalize_all) {
        vehicle.finalizeTimeline();
    }
    for (const auto& state : vehicle.takeFinalizedStates()) {
        history_logs.push_back({
            .time = state.time.count() / 1000.0,
            .vehicle_id = vehicle.get_id(),
            .est_x = state.x(0),
            .est_y = state.x(1),
            .est_vx = state.x(2),
            .est_vy = state.x(3)
        });
    }
}

void SimManager::add_vehicle(std::shared_ptr<Vehicle> v) {
    // TODO: replace with map of id: Vehicle()
    vehicles.push_back(v);
}

void SimManager::set_traffic_backend(std::shared_ptr<TrafficBackend> backend) {
    this->traffic_backend = std::move(backend);
    if (seed_configured && this->traffic_backend) {
        this->traffic_backend->setSeed(rng_seed);
    }
}

void SimManager::set_channel(std::shared_ptr<Channel> ch) {
    this->channel = std::move(ch);
    if (seed_configured && this->channel) {
        this->channel->setSeed(rng_seed + 2);
    }
}

std::vector<std::shared_ptr<Vehicle>> SimManager::getVehicles() const {
    return this->vehicles;
}

void SimManager::syncVehiclesFromTruths(const std::vector<VehicleTruth>& truths) {
    std::unordered_set<unsigned int> active_ids;
    active_ids.reserve(truths.size());

    for (const auto& truth : truths) {
        if (!truth.active) {
            continue;
        }
        active_ids.insert(truth.id);

        auto it = std::find_if(
                vehicles.begin(), vehicles.end(),
                [&truth](const std::shared_ptr<Vehicle>& vehicle) {
                    return vehicle->get_id() == truth.id;
                });

        std::shared_ptr<Vehicle> vehicle;
        if (it == vehicles.end()) {
            vehicle = std::make_shared<Vehicle>(shared_from_this(), nextInitialBsmOffset());
            vehicle->set_id(truth.id);
            vehicle->set_channel(channel);
            vehicle->setProcessNoiseQ(default_process_noise_q);
            vehicle->setEstimatorMethod(estimator_method);
            vehicle->setParticleCount(particle_count);
            vehicle->setTimelineWindow(timelineWindow());
            vehicle->setRecordFinalizedStates(history_logging);
            if (seed_configured) {
                vehicle->setEstimatorSeed(rng_seed + 1000 + truth.id);
            }
            add_vehicle(vehicle);
        }
        else {
            vehicle = *it;
        }

        vehicle->updateLocation(truth.latitude, truth.longitude, truth.elevation);
        vehicle->updateSimPosition(truth.sim_x, truth.sim_y);
        vehicle->updateMotion(truth.speed, truth.heading);
    }

    std::erase_if(vehicles, [this, &active_ids](const std::shared_ptr<Vehicle>& vehicle) {
        if (active_ids.contains(vehicle->get_id())) {
            return false;
        }
        departed_stale_measurements += vehicle->staleMeasurementCount();
        departed_replayed_updates += vehicle->replayedUpdateCount();
        departed_timeline_peak_entries = std::max(departed_timeline_peak_entries,
                                                  vehicle->timelinePeakEntries());
        logFinalizedStates(*vehicle, true);
        maneuver_release_at.erase(vehicle->get_id());
        return true;
    });

    std::erase_if(delayed_queue, [&active_ids](const DelayedMeasurement& delayed) {
        return !delayed.vehicle || !active_ids.contains(delayed.vehicle->get_id());
    });
}

bool SimManager::requestTrafficControl(const VehicleControlCommand& command) {
    control_requests++;
    switch (command.type) {
        case VehicleControlType::SetSpeed:
            set_speed_requests++;
            break;
        case VehicleControlType::SlowDown:
            slow_down_requests++;
            break;
        case VehicleControlType::ReleaseSpeedControl:
            release_speed_requests++;
            break;
        case VehicleControlType::MoveTo:
            move_to_requests++;
            break;
    }

    auto typeName = [&command](VehicleControlType type) {
        if (!command.log_label.empty()) {
            return command.log_label;
        }
        switch (type) {
            case VehicleControlType::SetSpeed:
                return std::string("set_speed");
            case VehicleControlType::SlowDown:
                return std::string("slow_down");
            case VehicleControlType::ReleaseSpeedControl:
                return std::string("release_speed_control");
            case VehicleControlType::MoveTo:
                return std::string("move_to");
        }
        return std::string("unknown");
    };

    if (!traffic_backend) {
        control_event_logs.push_back({
            .time = sim_time.count() / 1000.0,
            .vehicle_id = command.vehicle_id,
            .type = typeName(command.type),
            .target_speed = command.target_speed,
            .decel = command.decel,
            .duration_seconds = command.duration_seconds,
            .edge_id = command.edge_id,
            .lane_pos = command.lane_pos,
            .successful = false
        });
        return false;
    }

    const bool applied = traffic_backend->applyControl(command);
    control_event_logs.push_back({
        .time = sim_time.count() / 1000.0,
        .vehicle_id = command.vehicle_id,
        .type = typeName(command.type),
        .target_speed = command.target_speed,
        .decel = command.decel,
        .duration_seconds = command.duration_seconds,
        .edge_id = command.edge_id,
        .lane_pos = command.lane_pos,
        .successful = applied
    });
    if (applied) {
        control_successes++;
    }
    return applied;
}

namespace {

// Adds the lifetime of the scope to an accumulator.
class ScopedTimer {
public:
    explicit ScopedTimer(std::chrono::nanoseconds& total)
        : total(total), start(std::chrono::steady_clock::now()) {}
    ~ScopedTimer() { total += std::chrono::steady_clock::now() - start; }
    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;
private:
    std::chrono::nanoseconds& total;
    std::chrono::steady_clock::time_point start;
};

// Peak resident set size of this process in MB (SUMO runs in-process via libsumo).
double peakRssMegabytes() {
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
#ifdef __APPLE__
    return static_cast<double>(usage.ru_maxrss) / (1024.0 * 1024.0);   // bytes
#else
    return static_cast<double>(usage.ru_maxrss) / 1024.0;              // kilobytes
#endif
}

} // namespace

void SimManager::setSeed(uint64_t seed) {
    seed_configured = true;
    rng_seed = seed;
    measurement_gen.seed(seed);
    maneuver_gen.seed(seed + 5);
    delay_gen.seed(seed + 1);
    bsm_offset_gen.seed(seed + 3);
    if (channel) {
        channel->setSeed(seed + 2);
    }
    if (traffic_backend) {
        traffic_backend->setSeed(seed);
    }
    for (auto& vehicle : vehicles) {
        vehicle->setEstimatorSeed(seed + 1000 + vehicle->get_id());
    }
}

std::chrono::milliseconds SimManager::nextInitialBsmOffset() {
    std::uniform_int_distribution<int> dis(0, 100);
    return std::chrono::milliseconds(dis(bsm_offset_gen));
}

void SimManager::setMeasurementNoiseStd(double stddev_meters) {
    if (!std::isfinite(stddev_meters) || stddev_meters < 0.0) {
        throw std::invalid_argument("measurement noise standard deviation must be finite and nonnegative");
    }

    measurement_noise_std = stddev_meters;
}

void SimManager::setV2XPenetration(double penetration) {
    if (!std::isfinite(penetration) || penetration < 0.0 || penetration > 1.0) {
        throw std::invalid_argument("V2X penetration must be finite and in [0,1]");
    }

    v2x_penetration = penetration;
}

void SimManager::setMeasurementDropRate(double drop_rate) {
    if (!std::isfinite(drop_rate) || drop_rate < 0.0 || drop_rate > 1.0) {
        throw std::invalid_argument("measurement drop rate must be finite and in [0,1]");
    }

    measurement_drop_rate = drop_rate;
}

void SimManager::setMeasurementInterval(std::chrono::milliseconds interval) {
    if (interval.count() <= 0) {
        throw std::invalid_argument("measurement interval must be positive");
    }

    measurement_interval = interval;
}

void SimManager::setTrajectoryLogInterval(std::chrono::milliseconds interval) {
    if (interval.count() <= 0) {
        throw std::invalid_argument("trajectory log interval must be positive");
    }

    trajectory_log_interval = interval;
}

void SimManager::setStateLogInterval(std::chrono::milliseconds interval) {
    if (interval.count() <= 0) {
        throw std::invalid_argument("state log interval must be positive");
    }

    state_log_interval = interval;
}

void SimManager::setProcessNoiseQ(double q) {
    if (!std::isfinite(q) || q < 0.0) {
        throw std::invalid_argument("process noise q must be finite and nonnegative");
    }

    default_process_noise_q = q;
}

void SimManager::setOutputRoot(std::filesystem::path root) {
    if (root.empty()) {
        throw std::invalid_argument("output root must not be empty");
    }

    output_root = std::move(root);
}

void SimManager::setRunName(std::string name) {
    run_name = std::move(name);
}

void SimManager::setScenarioMetadata(std::string type,
                                     std::string path,
                                     bool gui_enabled) {
    source_type = std::move(type);
    source_path = std::move(path);
    sumo_gui_enabled = gui_enabled;
}

void SimManager::setFrameworkMode(std::string mode) {
    framework_mode = std::move(mode);
}

void SimManager::setEstimatorMethod(EstimatorMethod method, std::string method_name) {
    estimator_method = method;
    estimator_method_name = std::move(method_name);

    for (auto& vehicle : vehicles) {
        vehicle->setEstimatorMethod(estimator_method);
    }
}

void SimManager::setParticleCount(size_t count) {
    particle_count = std::max<size_t>(10, count);
    for (auto& vehicle : vehicles) {
        vehicle->setParticleCount(particle_count);
    }
}

void SimManager::setScenarioBrake(unsigned int vehicle_id,
                                  std::chrono::milliseconds brake_time,
                                  double target_speed,
                                  double decel) {
    if (!std::isfinite(target_speed) || target_speed < 0.0) {
        throw std::invalid_argument("scenario brake target speed must be finite and nonnegative");
    }
    if (!std::isfinite(decel) || decel <= 0.0) {
        throw std::invalid_argument("scenario brake deceleration must be finite and positive");
    }

    scenario_brake_enabled = true;
    scenario_brake_applied = false;
    scenario_brake_vehicle_id = vehicle_id;
    scenario_brake_time = brake_time;
    scenario_brake_target_speed = target_speed;
    scenario_brake_decel = decel;
}

void SimManager::configureJammingAttack(std::chrono::milliseconds start_time,
                                        std::chrono::milliseconds end_time,
                                        double drop_rate,
                                        int target_vehicle_id,
                                        uint64_t seed) {
    if (end_time <= start_time) {
        throw std::invalid_argument("jamming attack end time must be after start time");
    }
    if (!std::isfinite(drop_rate) || drop_rate < 0.0 || drop_rate > 1.0) {
        throw std::invalid_argument("jamming attack drop rate must be in [0,1]");
    }

    jamming_attack_enabled = true;
    jamming_attack_start = start_time;
    jamming_attack_end = end_time;
    jamming_attack_drop_rate = drop_rate;
    jamming_attack_target_vehicle_id = target_vehicle_id;
    jamming_attack_seed = seed;
    jamming_attack_rng.seed(seed);
}

bool SimManager::shouldJamV2XMessage(unsigned int sender_id,
                                     unsigned int receiver_id,
                                     std::chrono::milliseconds time) {
    if (!jamming_attack_enabled || time < jamming_attack_start || time > jamming_attack_end) {
        return false;
    }
    if (jamming_attack_target_vehicle_id >= 0 &&
        static_cast<unsigned int>(jamming_attack_target_vehicle_id) != sender_id &&
        static_cast<unsigned int>(jamming_attack_target_vehicle_id) != receiver_id) {
        return false;
    }

    std::bernoulli_distribution drop_dist(jamming_attack_drop_rate);
    const bool jammed = drop_dist(jamming_attack_rng);
    if (jammed) {
        attack_event_logs.push_back({
            .time = time.count() / 1000.0,
            .type = "jam_v2x_drop",
            .sender_id = sender_id,
            .receiver_id = receiver_id,
            .affected = true,
            .detail = "V2X packet dropped by jamming attack"
        });
    }
    return jammed;
}

bool SimManager::isSafetyInputJammed(unsigned int vehicle_id,
                                     std::chrono::milliseconds time) const {
    if (!jamming_attack_enabled || time < jamming_attack_start || time > jamming_attack_end) {
        return false;
    }
    return jamming_attack_target_vehicle_id < 0 ||
           static_cast<unsigned int>(jamming_attack_target_vehicle_id) == vehicle_id;
}

bool SimManager::isVehicleV2XEquipped(unsigned int vehicle_id) const {
    if (v2x_penetration >= 1.0) {
        return true;
    }
    if (v2x_penetration <= 0.0) {
        return false;
    }

    // Unseeded runs use a fixed default so equipment is still reproducible.
    const uint64_t seed = seed_configured ? rng_seed : 12345u;
    return Helpers::keyed_uniform01(seed, vehicle_id) < v2x_penetration;
}

std::chrono::milliseconds SimManager::timelineWindow() const {
    if (timeline_window_override) {
        return *timeline_window_override;
    }
    // Keep every measurement that a maximally delayed arrival could precede,
    // plus a margin for the measurement interval.
    return std::chrono::milliseconds(delay_max_ms) + std::chrono::milliseconds(1000);
}

void SimManager::setTimelineWindowOverride(std::chrono::milliseconds window) {
    if (window.count() <= 0) {
        throw std::invalid_argument("timeline window must be positive");
    }
    timeline_window_override = window;
    for (auto& vehicle : vehicles) {
        vehicle->setTimelineWindow(window);
    }
}

void SimManager::setMeasurementNoiseStudentT(double dof) {
    if (dof > 0.0 && (!std::isfinite(dof) || dof <= 2.0)) {
        throw std::invalid_argument("Student-t measurement noise needs more than 2 degrees of freedom");
    }
    measurement_noise_dof = dof > 0.0 ? dof : 0.0;
}

void SimManager::setRandomManeuvers(double rate_per_minute, double decel, double duration_s) {
    if (!std::isfinite(rate_per_minute) || rate_per_minute < 0.0) {
        throw std::invalid_argument("maneuver rate must be finite and nonnegative");
    }
    if (!std::isfinite(decel) || decel <= 0.0) {
        throw std::invalid_argument("maneuver deceleration must be finite and positive");
    }
    if (!std::isfinite(duration_s) || duration_s <= 0.0) {
        throw std::invalid_argument("maneuver duration must be finite and positive");
    }
    maneuver_rate_per_minute = rate_per_minute;
    maneuver_decel = decel;
    maneuver_duration_s = duration_s;
}

void SimManager::run(std::chrono::milliseconds duration)
{
    if (use_timeline_kf && estimator_method == EstimatorMethod::ParticleFilter) {
        throw std::invalid_argument("timeline measurement replay is not supported with the particle filter");
    }

    std::cout << "Starting run for " << duration.count() << " ms" << std::endl;
    run_started_at = std::chrono::steady_clock::now();
    initializeResultsDirectory();
    openLogs();

    // Set process noise for vehicles that already exist before the backend advances.
    for (auto& v : vehicles)
        v->setProcessNoiseQ(default_process_noise_q);

    while (sim_time < duration) {
        std::vector<VehicleTruth> current_truths;
        if (traffic_backend) {
            traffic_backend->advance(sim_time);
            current_truths = traffic_backend->currentVehicles();
            syncVehiclesFromTruths(current_truths);
            applyScenarioBrakeIfDue();
            applyRandomManeuvers(current_truths);
            updateEmergencyBraking(current_truths);
            updateCollisions();
            vehicle_seconds += static_cast<double>(current_truths.size()) * (timestep.count() / 1000.0);
        }

        // --------------------------------------------------
        // 1) Deliver delayed measurements (per vehicle)
        // --------------------------------------------------
        for (auto& v : vehicles)
        {
            auto it = delayed_queue.begin();
            while (it != delayed_queue.end())
            {
                if (it->vehicle == v && it->arrival_time <= sim_time)
                {
                    ScopedTimer timer(estimator_time);
                    if (use_timeline_kf)
                        v->applyMeasurementAtTime(it->meas, sim_time);
                    else
                        v->setMeasurement(it->meas);

                    it = delayed_queue.erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }

        // --------------------------------------------------
        // 2) Should we generate a measurement this step?
        // --------------------------------------------------
        bool do_measurement = false;
        if (sim_time - last_measurement_time >= measurement_interval)
        {
            do_measurement = true;
            last_measurement_time = sim_time;
        }

        // --------------------------------------------------
        // 3) Vehicle loop
        // --------------------------------------------------
        for (auto& v : vehicles) {
            if (using_uniD) {
                {
                    ScopedTimer timer(estimator_time);
                    v->tick(sim_time);
                }

                if (using_unity && dt && dt->is_active()) {
                    const auto [latitude, longitude] = v->get_location();
                    const std::string name = "veh_" + std::to_string(v->get_id());
                    dt->update_agent_type(name, "vehicle");
                    dt->update_agent_latitude(name, latitude);
                    dt->update_agent_longitude(name, longitude);

                    dt->update_agent_speed(name, v->get_speed());
                    dt->update_agent_angle(name, v->get_heading());
                }

                continue;
            }

            auto truth_it = std::find_if(
                    current_truths.begin(), current_truths.end(),
                    [&v](const VehicleTruth& truth) {
                        return truth.id == v->get_id() && truth.active;
                    });
            if (truth_it == current_truths.end()) {
                continue;
            }

            const VehicleTruth& raw = *truth_it;

            // Guard: raw must be degrees
            if (std::abs(raw.latitude) > 90.0 || std::abs(raw.longitude) > 180.0) {
                std::cerr << "[BAD_RAW] veh=" << v->get_id()
                          << " t=" << sim_time.count()/1000.0
                          << " lat=" << raw.latitude
                          << " lon=" << raw.longitude
                          << " (expected degrees)\n";
                continue; // DO NOT initialize/filter on this
            }

            if (!origin_initialized &&
                std::abs(raw.latitude) > 1e-6 &&
                std::abs(raw.longitude) > 1e-6)
            {
                lat0 = raw.latitude;
                lon0 = raw.longitude;
                origin_initialized = true;

                std::cout << "Origin set to: "
                          << lat0 << ", " << lon0 << std::endl;

                // purge any pre-origin timeline history / bad snapshots
                for (auto& veh : vehicles) {
                    veh->clearHistory();
                    veh->resetFilterTiming();      // sets last_tick_time=0, accumulated_dt=0, flags false
                    veh->markUninitialized();      // state_initialized=false
                }
                delayed_queue.clear();             // also important (see #3)

            }
            if (!origin_initialized)
                continue;   // skip until we have a valid origin

            GroundTruth gt;


            if(raw.longitude == -1 || raw.latitude == -1)
                continue;

            // position (meters)
            latLonToXY(raw.latitude, raw.longitude, lat0, lon0, gt.x, gt.y);


            // velocity (m/s in local frame)
            gt.vx = raw.vx;
            gt.vy = raw.vy;
//            if (v->get_id() == 0 && sim_time.count() % 1000 == 0) {
//                std::cout << "    gt.x=" << gt.x << " gt.y=" << gt.y
//                          << " gt.vx=" << gt.vx << " gt.vy=" << gt.vy
//                          << "\n";
//            }
            v->setGroundTruth(gt);

            // Only initialize once we are sure we are in the LOCAL frame
            if (!v->isStateInitialized())
            {
                // If conversion is wrong, gt will be millions. Never initialize from that.
                if (std::abs(gt.x) > 100000.0 || std::abs(gt.y) > 100000.0) {
                    std::cerr << "[REFUSE_INIT] veh=" << v->get_id()
                              << " t=" << sim_time.count()/1000.0
                              << " gt.x=" << gt.x << " gt.y=" << gt.y
                              << " origin=(" << lat0 << "," << lon0 << ")\n";
                    continue;
                }

                v->initializeStateFromTruth();
                v->resetTimeline(sim_time);   // timeline must start in the local frame
            }

            // --- Generate measurement BEFORE tick (important) ---
            if (do_measurement)
            {
                std::bernoulli_distribution drop_dist(measurement_drop_rate);
                if (drop_dist(measurement_gen)) {
                    {
                        ScopedTimer timer(estimator_time);
                        v->tick(sim_time);
                    }
                    logNisEvent(v, gt);
                    if (using_unity && dt && dt->is_active()) {
                        const std::string name = "veh_" + std::to_string(v->get_id());

                        dt->update_agent_type(name, "vehicle");
                        dt->update_agent_latitude(name, raw.latitude);
                        dt->update_agent_longitude(name, raw.longitude);

                        double speed = std::sqrt(raw.vx * raw.vx + raw.vy * raw.vy);
                        dt->update_agent_speed(name, speed);
                        dt->update_agent_angle(name, v->get_heading());
                    }

                    if (sim_time.count() % state_log_interval.count() == 0) {
                        logVehicleState(v, gt);
                    }
                    if (sim_time.count() % trajectory_log_interval.count() == 0) {
                        logTrajectoryState(v, raw, gt);
                    }
                    continue;
                }

                Measurement m = buildMeasurement(gt);

                if (use_measurement_delay)
                {
                    int delay_ms = delay_dist(delay_gen);
                    auto arrival_time = sim_time + std::chrono::milliseconds(delay_ms);
                    logMeasurement(v->get_id(), m, arrival_time, true);

                    delayed_queue.push_back({
                                                    v,
                                                    m,
                                                    arrival_time
                                            });
                }
                else
                {
                    logMeasurement(v->get_id(), m, sim_time, false);
                    ScopedTimer timer(estimator_time);
                    if (use_timeline_kf)
                        v->applyMeasurementAtTime(m, sim_time);
                    else
                        v->setMeasurement(m);
                }
            }

            // --- KF step ---
            {
                ScopedTimer timer(estimator_time);
                v->tick(sim_time);
            }
            logNisEvent(v, gt);

            if (using_unity && dt && dt->is_active()) {
                const std::string name = "veh_" + std::to_string(v->get_id());

                dt->update_agent_type(name, "vehicle");
                dt->update_agent_latitude(name, raw.latitude);
                dt->update_agent_longitude(name, raw.longitude);

                // If you have speed/heading, fill them; otherwise omit or compute.
                // Example: speed from vx/vy (if those are meters/sec in local frame)
                double speed = std::sqrt(raw.vx * raw.vx + raw.vy * raw.vy);
                dt->update_agent_speed(name, speed);

                // If you have heading in degrees (or compute from vx/vy):
                dt->update_agent_angle(name, v->get_heading());

                // Optional tags
                // dt->update_agent_attributes(name, {"kf", v->wasUpdatedThisStep() ? "meas" : "pred"});
            }

            if (sim_time.count() % state_log_interval.count() == 0) {
                logVehicleState(v, gt);
            }
            if (sim_time.count() % trajectory_log_interval.count() == 0) {
                logTrajectoryState(v, raw, gt);
            }
        }

        if (channel != nullptr) {
            channel->deliver_messages(sim_time);
        }

        if (alert_source == AlertSource::GroundTruth) {
            updateLaneAwareReactiveSafety(current_truths);
            updateCrossingReactiveSafety(current_truths);
        }
        else {
            updateV2XAlerts(current_truths);
        }
        updateSafetyMetrics(current_truths);

        if (using_unity && dt && dt->is_active()) {
            if (reactive_v2x_enabled)
            {
                for (size_t i = 0; i < vehicles.size(); ++i)
                {
                    for (size_t j = i + 1; j < vehicles.size(); ++j)
                    {
                        auto v1 = vehicles[i];
                        auto v2 = vehicles[j];


                        auto dist = Helpers::haversine_distance(v1->get_location().first, v1->get_location().second,
                                                                v2->get_location().first, v2->get_location().second);
//                        RawTruth r1 = get_sumo_interface()->getVehicleTruth(v1->get_id());
//                        RawTruth r2 = get_sumo_interface()->getVehicleTruth(v2->get_id());
//
//                        double dx = r1.vx - r2.vx;
//                        double dy = r1.vy - r2.vy;
//
//                        double dist = std::sqrt(dx*dx + dy*dy);

                        if (dist < 3000.0) // 30 meter interaction range
                        {
                            std::string n1 = "veh_" + std::to_string(v1->get_id());
                            std::string n2 = "veh_" + std::to_string(v2->get_id());
//                            std::cout << "[DT-CONN] " << n1 << " -> " << n2
//                                      << " dist=" << dist
//                                      << " t=" << sim_time.count() / 1000.0
//                                      << "\n";
                            dt->visualize_agent_connection(
                                    n1,
                                    n2,
                                    5,
                                    { {"distance", dist} }
                            );
                        }
                    }
                }
            }

            if (reactive_v2x_enabled && channel != nullptr) {
                try {
                    for (const auto& connection : channel->get_connections_by_time(sim_time)) {
                        if (!connection.successful) {
                            continue;
                        }

                        dt->visualize_agent_connection(
                            "veh_" + std::to_string(connection.sender_and_receiver.first->get_id()),
                            "veh_" + std::to_string(connection.sender_and_receiver.second->get_id()),
                            0.15,
                            {
                                {"colorR", 0.10},
                                {"colorG", 0.95},
                                {"colorB", 0.10},
                                {"radius", 0.08}
                            }
                        );
                    }
                }
                catch (...) {
                }
            }

            if (!dt->step()) {
                std::cerr << "DT transmit failed; disabling Unity streaming.\n";
                using_unity = false;
            }
        }

        sim_time += timestep;
    }

    writeMetadataCSV();
    finalizeLogs();
}

std::shared_ptr<Channel> SimManager::get_channel() {
    return this->channel;
}

std::chrono::milliseconds SimManager::get_sim_time() const {
    return sim_time;
}

void SimManager::enableVerboseLogging() {
    this->verbose_logging = true;
}

bool SimManager::verbose() const {
    return verbose_logging;
}

void SimManager::enableReactiveV2X() {
    setReactiveV2X(true);
}

void SimManager::setReactiveV2X(bool enabled) {
    reactive_v2x_enabled = enabled;
}

bool SimManager::reactiveV2XEnabled() const {
    return reactive_v2x_enabled;
}

bool SimManager::useLegacyVehicleReactiveV2X() const {
    return reactive_v2x_enabled && !using_sumo && alert_source == AlertSource::GroundTruth;
}

void SimManager::setReactiveReactionDelay(std::chrono::milliseconds delay) {
    if (delay.count() < 0) {
        throw std::invalid_argument("reactive reaction delay must be nonnegative");
    }
    reactive_reaction_delay = delay;
}

void SimManager::setReactiveSameLaneTTCThreshold(double threshold_seconds) {
    if (!std::isfinite(threshold_seconds) || threshold_seconds <= 0.0) {
        throw std::invalid_argument("same-lane TTC threshold must be positive and finite");
    }
    reactive_same_lane_ttc_threshold_s = threshold_seconds;
}

void SimManager::setReactiveCrossingTCAHorizon(double horizon_seconds) {
    if (!std::isfinite(horizon_seconds) || horizon_seconds <= 0.0) {
        throw std::invalid_argument("crossing TCA horizon must be positive and finite");
    }
    reactive_crossing_tca_horizon_s = horizon_seconds;
}

void SimManager::setReactiveCrossingDCAThreshold(double threshold_meters) {
    if (!std::isfinite(threshold_meters) || threshold_meters <= 0.0) {
        throw std::invalid_argument("crossing DCA threshold must be positive and finite");
    }
    reactive_crossing_dca_threshold_m = threshold_meters;
}

void SimManager::setReactiveLaneBrakeDecel(double decel_mps2) {
    if (!std::isfinite(decel_mps2) || decel_mps2 <= 0.0) {
        throw std::invalid_argument("lane brake deceleration must be positive and finite");
    }
    reactive_lane_brake_decel = decel_mps2;
}

void SimManager::setReactiveCrossingBrakeDecel(double decel_mps2) {
    if (!std::isfinite(decel_mps2) || decel_mps2 <= 0.0) {
        throw std::invalid_argument("crossing brake deceleration must be positive and finite");
    }
    reactive_crossing_brake_decel = decel_mps2;
}

void SimManager::addMetadata(const std::string& key, const std::string& value) {
    extra_metadata.emplace_back(key, value);
}

void SimManager::setBsmMaxAge(std::chrono::milliseconds age) {
    if (age.count() <= 0) {
        throw std::invalid_argument("BSM max age must be positive");
    }
    bsm_max_age = age;
}

void SimManager::setReactionDistribution(const driver_behavior::reaction_distribution& distribution) {
    if (!std::isfinite(distribution.log_mean) || !std::isfinite(distribution.log_std) ||
        distribution.log_std <= 0.0 || distribution.min_seconds < 0.0 ||
        distribution.max_seconds < distribution.min_seconds) {
        throw std::invalid_argument("reaction distribution needs finite log_mean, log_std > 0, and 0 <= min <= max");
    }
    reaction_distribution = distribution;
}

void SimManager::setDriverProfile(int age_years,
                                  driver_behavior::alcohol_level alcohol,
                                  driver_behavior::drowsiness drowsy,
                                  driver_behavior::phone_use phone) {
    driver_age_years = age_years;
    driver_alcohol = alcohol;
    driver_drowsiness = drowsy;
    driver_phone = phone;
}

void SimManager::setWarningIgnoreChance(double chance) {
    if (!std::isfinite(chance) || chance < 0.0 || chance > 1.0) {
        throw std::invalid_argument("warning ignore chance must be in [0,1]");
    }
    warning_ignore_chance = chance;
}

void SimManager::setComfortableDecel(double decel_mps2) {
    if (!std::isfinite(decel_mps2) || decel_mps2 <= 0.0) {
        throw std::invalid_argument("comfortable deceleration must be positive and finite");
    }
    comfortable_decel = decel_mps2;
}

void SimManager::setEmergencyBrakeFraction(double fraction) {
    if (!std::isfinite(fraction) || fraction <= 0.0 || fraction > 1.0) {
        throw std::invalid_argument("emergency brake fraction must be in (0,1]");
    }
    emergency_brake_fraction = fraction;
}

void SimManager::setSafetyMetricThresholds(double ttc_s, double tca_s, double dca_m) {
    if (!(ttc_s > 0.0) || !(tca_s > 0.0) || !(dca_m > 0.0) ||
        !std::isfinite(ttc_s) || !std::isfinite(tca_s) || !std::isfinite(dca_m)) {
        throw std::invalid_argument("safety metric thresholds must be positive and finite");
    }
    metric_ttc_threshold_s = ttc_s;
    metric_tca_threshold_s = tca_s;
    metric_dca_threshold_m = dca_m;
}

std::optional<SimManager::AlertThreat> SimManager::detectBsmThreat(const VehicleTruth& ego,
                                                                   const Vehicle& ego_vehicle) const {
    // Same geometry as the ground-truth reactive logic, but the other vehicle
    // is known only through its latest received BSM, dead-reckoned forward
    // by the BSM's age. The ego vehicle knows its own state exactly.
    constexpr double forward_gap_limit_m = 40.0;
    constexpr double forward_heading_tolerance_deg = 20.0;
    constexpr double forward_lateral_limit_m = 1.8;  // about half a lane
    constexpr double min_forward_closing_mps = 0.75;
    constexpr double forward_stop_buffer_m = 7.0;    // one car length plus standstill gap
    constexpr double crossing_min_speed_mps = 2.0;
    constexpr double crossing_range_limit_m = 90.0;
    constexpr double min_crossing_angle_deg = 35.0;
    constexpr double max_crossing_angle_deg = 145.0;

    double ex = 0.0;
    double ey = 0.0;
    latLonToXY(ego.latitude, ego.longitude, lat0, lon0, ex, ey);
    const Eigen::Vector2d ego_pos(ex, ey);
    const Eigen::Vector2d ego_vel = velocityFromHeading(ego.speed, ego.heading);
    const Eigen::Vector2d ego_dir = velocityFromHeading(1.0, ego.heading);

    std::optional<AlertThreat> best;
    for (const auto& [other_id, info] : ego_vehicle.getNeighbors()) {
        if (other_id == ego.id) {
            continue;
        }
        const auto age = sim_time - info.timestamp;
        if (age.count() < 0 || age > bsm_max_age) {
            continue;
        }
        const double age_s = age.count() / 1000.0;

        double ox = 0.0;
        double oy = 0.0;
        latLonToXY(info.latitude, info.longitude, lat0, lon0, ox, oy);
        const Eigen::Vector2d other_vel = velocityFromHeading(info.speed, info.heading);
        const Eigen::Vector2d other_pos = Eigen::Vector2d(ox, oy) + other_vel * age_s;
        const Eigen::Vector2d rel = other_pos - ego_pos;

        double heading_diff = std::fmod(std::abs(info.heading - ego.heading), 360.0);
        if (heading_diff > 180.0) {
            heading_diff = 360.0 - heading_diff;
        }

        std::optional<AlertThreat> candidate;
        if (heading_diff <= forward_heading_tolerance_deg) {
            // Rear-end risk: the other vehicle is ahead in (approximately) our lane.
            const double longitudinal = rel.dot(ego_dir);
            const double lateral = std::abs(ego_dir.x() * rel.y() - ego_dir.y() * rel.x());
            if (longitudinal > 0.0 && longitudinal <= forward_gap_limit_m && lateral <= forward_lateral_limit_m) {
                const double other_speed_along = other_vel.dot(ego_dir);
                const double closing = ego.speed - other_speed_along;
                if (closing >= min_forward_closing_mps) {
                    const double ttc = longitudinal / closing;
                    if (ttc <= reactive_same_lane_ttc_threshold_s) {
                        const double room = std::max(longitudinal - forward_stop_buffer_m, 0.5);
                        candidate = AlertThreat{
                            .other_id = other_id,
                            .forward = true,
                            .time_to_conflict_s = ttc,
                            .required_decel = closing * closing / (2.0 * room),
                            .target_speed = std::max(0.0, other_speed_along),
                            .bsm_age_s = age_s
                        };
                    }
                }
            }
        }
        else if (heading_diff >= min_crossing_angle_deg && heading_diff <= max_crossing_angle_deg &&
                 ego.speed >= crossing_min_speed_mps && info.speed >= crossing_min_speed_mps &&
                 rel.norm() <= crossing_range_limit_m) {
            // Crossing conflict: closest approach soon and close.
            const Eigen::Vector2d dv = other_vel - ego_vel;
            const double vv = dv.squaredNorm();
            if (vv > 1e-6) {
                const double tca = -rel.dot(dv) / vv;
                if (tca >= 0.0 && tca <= reactive_crossing_tca_horizon_s) {
                    const double dca = (rel + dv * tca).norm();
                    if (dca <= reactive_crossing_dca_threshold_m) {
                        candidate = AlertThreat{
                            .other_id = other_id,
                            .forward = false,
                            .time_to_conflict_s = tca,
                            .dca_m = dca,
                            // Stop within the distance travelled before closest approach.
                            .required_decel = ego.speed / (2.0 * std::max(tca, 0.1)),
                            .target_speed = 0.0,
                            .bsm_age_s = age_s
                        };
                    }
                }
            }
        }

        if (candidate && (!best || candidate->time_to_conflict_s < best->time_to_conflict_s)) {
            best = candidate;
        }
    }
    return best;
}

bool SimManager::crossingVehicleHasPriority(const VehicleTruth& ego, const Vehicle& ego_vehicle) const {
    // Before resuming after a crossing stop, yield to a crossing vehicle that
    // is still close ahead and either moving or, if both are stopped, has the
    // lower ID. Without this, two vehicles that stopped for each other resume
    // together and re-create the conflict.
    constexpr double clearance_range_m = 30.0;
    constexpr double moving_speed_mps = 0.5;
    constexpr double min_crossing_angle_deg = 35.0;
    constexpr double max_crossing_angle_deg = 145.0;

    double ex = 0.0;
    double ey = 0.0;
    latLonToXY(ego.latitude, ego.longitude, lat0, lon0, ex, ey);
    const Eigen::Vector2d ego_pos(ex, ey);
    const Eigen::Vector2d ego_dir = velocityFromHeading(1.0, ego.heading);

    for (const auto& [other_id, info] : ego_vehicle.getNeighbors()) {
        const auto age = sim_time - info.timestamp;
        if (other_id == ego.id || age.count() < 0 || age > bsm_max_age) {
            continue;
        }
        double heading_diff = std::fmod(std::abs(info.heading - ego.heading), 360.0);
        if (heading_diff > 180.0) {
            heading_diff = 360.0 - heading_diff;
        }
        if (heading_diff < min_crossing_angle_deg || heading_diff > max_crossing_angle_deg) {
            continue;
        }
        double ox = 0.0;
        double oy = 0.0;
        latLonToXY(info.latitude, info.longitude, lat0, lon0, ox, oy);
        const Eigen::Vector2d other_pos = Eigen::Vector2d(ox, oy) +
                                          velocityFromHeading(info.speed, info.heading) * (age.count() / 1000.0);
        const Eigen::Vector2d rel = other_pos - ego_pos;
        if (rel.norm() > clearance_range_m || rel.dot(ego_dir) <= 0.0) {
            continue;
        }
        if (info.speed >= moving_speed_mps || other_id < ego.id) {
            return true;
        }
    }
    return false;
}

void SimManager::logAlert(unsigned int ego_id, const AlertThreat& threat,
                          const std::string& event, double decel) {
    alert_logs.push_back({
        .time = sim_time.count() / 1000.0,
        .ego_id = ego_id,
        .other_id = threat.other_id,
        .kind = threat.forward ? "forward" : "crossing",
        .event = event,
        .time_to_conflict_s = threat.time_to_conflict_s,
        .dca_m = threat.dca_m,
        .decel = decel,
        .bsm_age_s = threat.bsm_age_s
    });
}

void SimManager::updateV2XAlerts(const std::vector<VehicleTruth>& truths) {
    if (!reactive_v2x_enabled || !origin_initialized || !traffic_backend) {
        return;
    }

    std::unordered_map<unsigned int, const Vehicle*> vehicle_by_id;
    for (const auto& vehicle : vehicles) {
        vehicle_by_id[vehicle->get_id()] = vehicle.get();
    }
    const double now_s = sim_time.count() / 1000.0;

    for (const auto& ego : truths) {
        if (!ego.active || !isVehicleV2XEquipped(ego.id) || non_responsive_vehicles.contains(ego.id)) {
            continue;
        }
        const auto vehicle_it = vehicle_by_id.find(ego.id);
        if (vehicle_it == vehicle_by_id.end()) {
            continue;
        }

        auto [state_it, created] = alert_states.try_emplace(ego.id);
        AlertState& state = state_it->second;
        if (created && reaction_model == ReactionModel::Human) {
            const uint64_t seed = seed_configured ? rng_seed : 12345u;
            state.driver.emplace(driver_age_years, driver_alcohol, driver_drowsiness, driver_phone,
                                 Helpers::splitmix64(Helpers::splitmix64(seed) ^ (0xD71E0000ULL + ego.id)),
                                 reaction_distribution, warning_ignore_chance);
        }

        const auto threat = detectBsmThreat(ego, *vehicle_it->second);
        if (threat) {
            state.last_threat = sim_time;

            // A new warning: the driver starts reacting (or decides to ignore it).
            if (!state.warned) {
                state.warned = true;
                state.warned_at = sim_time;
                if (state.driver) {
                    state.driver->notify_warning(now_s);
                    state.ignoring = state.driver->get_state() == driver_behavior::driver_state::ignoring;
                }
                if (state.ignoring) {
                    alerts_ignored++;
                    logAlert(ego.id, *threat, "ignored", 0.0);
                }
                else {
                    alerts_issued++;
                    logAlert(ego.id, *threat, "warned", 0.0);
                }
            }

            const bool can_brake = state.driver
                                   ? state.driver->can_brake(now_s)
                                   : !state.ignoring && sim_time - state.warned_at >= reactive_reaction_delay;
            if (can_brake) {
                double decel = 0.0;
                double target_speed = 0.0;
                if (braking_policy == BrakingPolicy::Fixed) {
                    decel = threat->forward ? reactive_lane_brake_decel : reactive_crossing_brake_decel;
                }
                else {
                    decel = std::clamp(threat->required_decel, comfortable_decel,
                                       std::max(comfortable_decel, ego.emergency_decel));
                    target_speed = threat->target_speed;
                }

                const bool escalate = state.braking && decel > state.commanded_decel + 0.5;
                if (!state.braking || escalate) {
                    requestTrafficControl({
                        .vehicle_id = ego.id,
                        .type = VehicleControlType::SlowDown,
                        .target_speed = target_speed,
                        .decel = decel,
                        // Same labels as the ground-truth logic so analysis tools treat both alike.
                        .log_label = threat->forward ? "slow_down" : "crossing_slow_down"
                    });
                    if (escalate) {
                        alert_escalations++;
                        logAlert(ego.id, *threat, "escalate", decel);
                    }
                    else {
                        alert_brakes++;
                        logAlert(ego.id, *threat, "brake", decel);
                        if (!state.braking) {
                            emitStoppingVisualization(ego.id, 3.0);
                        }
                    }
                    state.braking = true;
                    state.commanded_decel = decel;
                }
                state.hold_until = sim_time + alert_hold;
            }
        }
        else if (state.braking && sim_time >= state.hold_until &&
                 crossingVehicleHasPriority(ego, *vehicle_it->second)) {
            // A crossing vehicle we stopped for has not cleared yet: keep holding.
            state.hold_until = sim_time + std::chrono::milliseconds(200);
        }
        else if (state.braking && sim_time >= state.hold_until) {
            requestTrafficControl({
                .vehicle_id = ego.id,
                .type = VehicleControlType::ReleaseSpeedControl,
                .log_label = "release_speed_control"
            });
            alert_releases++;
            alert_logs.push_back({
                .time = now_s,
                .ego_id = ego.id,
                .event = "release"
            });
            state.braking = false;
            state.warned = false;
            state.ignoring = false;
            state.commanded_decel = 0.0;
            if (state.driver) {
                state.driver->reset();
            }
        }
        else if (!state.braking && state.warned && sim_time - state.last_threat >= alert_clear_time) {
            // Threat went away before the driver acted; the next one is a new warning.
            state.warned = false;
            state.ignoring = false;
            if (state.driver) {
                state.driver->reset();
            }
        }
    }
}

void SimManager::updateEmergencyBraking(const std::vector<VehicleTruth>& truths) {
    std::unordered_set<unsigned int> braking_now;
    for (const auto& truth : truths) {
        if (!truth.active || !(truth.emergency_decel > 0.0)) {
            continue;
        }
        const double threshold = emergency_brake_fraction * truth.emergency_decel;
        if (truth.acceleration <= -threshold) {
            braking_now.insert(truth.id);
            if (!emergency_braking_now.contains(truth.id)) {
                emergency_brake_events++;
                emergency_braking_vehicles.insert(truth.id);
                emergency_brake_logs.push_back({
                    .time = sim_time.count() / 1000.0,
                    .vehicle_id = truth.id,
                    .acceleration = truth.acceleration,
                    .threshold = -threshold
                });
            }
        }
    }
    emergency_braking_now = std::move(braking_now);
}

void SimManager::updateCollisions() {
    std::set<std::pair<unsigned int, unsigned int>> pairs_now;
    for (const auto& collision : traffic_backend->collisionsThisStep()) {
        const auto key = std::minmax(collision.collider_id, collision.victim_id);
        pairs_now.insert(key);
        // With collision.action=warn a collision is reported every step until
        // the vehicles separate; count it once.
        if (!colliding_pairs.contains(key)) {
            collision_count++;
            collision_logs.push_back({
                .time = sim_time.count() / 1000.0,
                .collider_id = collision.collider_id,
                .victim_id = collision.victim_id,
                .type = collision.type,
                .lane = collision.lane,
                .collider_speed = collision.collider_speed,
                .victim_speed = collision.victim_speed
            });
        }
    }
    colliding_pairs = std::move(pairs_now);
}

void SimManager::emitStoppingVisualization(unsigned int vehicle_id, double duration_seconds) {
    if (!(using_unity && reactive_v2x_enabled && dt && dt->is_active())) {
        return;
    }

    dt->visualize_agent(
        "veh_" + std::to_string(vehicle_id),
        duration_seconds,
        {
            {"stopFlash", 1.0},
            {"colorR", 1.0},
            {"colorG", 0.15},
            {"colorB", 0.15}
        }
    );
}

void SimManager::set_using_sumo() {
    this->using_sumo = true;
}

void SimManager::set_using_uniD() {
    this->using_uniD = true;
}

void SimManager::set_using_deterministic() {
    this->using_deterministic = true;
}

std::vector<std::shared_ptr<Vehicle>> &SimManager::get_vehicles_ref() {
    return vehicles;
}

Measurement SimManager::buildMeasurement(const GroundTruth &gt) {
    std::normal_distribution<double> noise(0.0, measurement_noise_std);

    Measurement m;
    m.time = sim_time;

    if (measurement_noise_dof > 0.0) {
        // Student-t scaled to the same variance as the Gaussian case.
        std::student_t_distribution<double> t(measurement_noise_dof);
        const double scale = measurement_noise_std *
                             std::sqrt((measurement_noise_dof - 2.0) / measurement_noise_dof);
        m.z << gt.x + scale * t(measurement_gen),
                gt.y + scale * t(measurement_gen);
    }
    else {
        m.z << gt.x + noise(measurement_gen),
                gt.y + noise(measurement_gen);
    }

    m.R = Eigen::Matrix2d::Identity() *
          measurement_noise_std * measurement_noise_std;

    return m;
}

void SimManager::logMeasurement(unsigned int vehicle_id,
                                const Measurement& measurement,
                                std::chrono::milliseconds arrival_time,
                                bool delayed) {
    measurement_logs.push_back({
        .vehicle_id = vehicle_id,
        .observe_time = measurement.time,
        .arrival_time = arrival_time,
        .z_x = measurement.z(0),
        .z_y = measurement.z(1),
        .r_xx = measurement.R(0,0),
        .r_yy = measurement.R(1,1),
        .delayed = delayed
    });
}

void SimManager::logVehicleState(const std::shared_ptr<Vehicle> &v,
                                 const GroundTruth &gt) {
    auto x = v->getState();
    auto P = v->getCovariance();

    double dx = x(0) - gt.x;
    double dy = x(1) - gt.y;
    double dvx = x(2) - gt.vx;
    double dvy = x(3) - gt.vy;

    LogEntry entry;
    entry.time = sim_time.count() / 1000.0;
    entry.vehicle_id = std::to_string(v->get_id());

    entry.true_x = gt.x;
    entry.true_y = gt.y;
    entry.true_vx = gt.vx;
    entry.true_vy = gt.vy;

    entry.est_x = x(0);
    entry.est_y = x(1);
    entry.est_vx = x(2);
    entry.est_vy = x(3);

//    std::cout << "GT: " << gt.x << ", " << gt.y << std::endl;
//    std::cout << "EST: " << x(0) << ", " << x(1) << std::endl;

    entry.pos_error = std::sqrt(dx * dx + dy * dy);

//    if (sim_time.count() % 1000 == 0 && v->get_id() == 0) {
//        std::cout << "t=" << sim_time.count()/1000.0
//                  << "s  pos_err=" << entry.pos_error
//                  << "  traceP=" << P.trace()
//                  << std::endl;
//    }

    entry.vel_error = std::sqrt(dvx * dvx + dvy * dvy);
    entry.traceP = P.trace();
    entry.updated_this_step = v->wasUpdatedThisStep();

    if (entry.updated_this_step)
        entry.nis = v->getNIS();
    else
        entry.nis = 0.0;

    pos_error_stats.add(entry.pos_error);
    vel_error_stats.add(entry.vel_error);
    trace_stats.add(entry.traceP);

    global_logs.push_back(entry);

}

void SimManager::logNisEvent(const std::shared_ptr<Vehicle>& v,
                             const GroundTruth& gt) {
    if (!v->wasUpdatedThisStep()) {
        return;
    }
    const auto x = v->getState();
    const double nis = v->getNIS();
    nis_stats.add(nis);
    nis_event_logs.push_back({
        .time = sim_time.count() / 1000.0,
        .vehicle_id = v->get_id(),
        .nis = nis,
        .pos_error = std::hypot(x(0) - gt.x, x(1) - gt.y)
    });
}

void SimManager::logTrajectoryState(const std::shared_ptr<Vehicle>& v,
                                    const VehicleTruth& truth,
                                    const GroundTruth& gt) {
    const auto state = v->getState();
    trajectory_logs.push_back({
        .time = sim_time.count() / 1000.0,
        .vehicle_id = v->get_id(),
        .latitude = truth.latitude,
        .longitude = truth.longitude,
        .sim_x = truth.sim_x,
        .sim_y = truth.sim_y,
        .edge_id = truth.edge_id,
        .lane_id = truth.lane_id,
        .lane_index = truth.lane_index,
        .lane_pos = truth.lane_pos,
        .local_x = gt.x,
        .local_y = gt.y,
        .speed = truth.speed,
        .heading = truth.heading,
        .true_vx = gt.vx,
        .true_vy = gt.vy,
        .est_x = state(0),
        .est_y = state(1),
        .est_vx = state(2),
        .est_vy = state(3),
        .updated = v->wasUpdatedThisStep()
    });
}

void SimManager::updateLaneAwareReactiveSafety(const std::vector<VehicleTruth>& truths) {
    if (!reactive_v2x_enabled || !using_sumo || truths.size() < 2) {
        return;
    }

    constexpr double max_intervention_gap_m = 40.0;
    constexpr double min_closing_speed_mps = 0.75;
    constexpr auto avoidance_hold = std::chrono::milliseconds(3000);

    std::unordered_set<unsigned int> threatened_this_step;
    std::unordered_set<unsigned int> actionable_this_step;

    // Group vehicles by lane once per step (preserving order, so ties break
    // the same way) instead of comparing lane IDs for every vehicle pair.
    std::unordered_map<std::string_view, std::vector<const VehicleTruth*>> vehicles_by_lane;
    for (const auto& truth : truths) {
        if (truth.active && !truth.lane_id.empty()) {
            vehicles_by_lane[truth.lane_id].push_back(&truth);
        }
    }

    for (const auto& ego : truths) {
        if (!ego.active || ego.lane_id.empty()) {
            continue;
        }
        if (!isVehicleV2XEquipped(ego.id) || isSafetyInputJammed(ego.id, sim_time)) {
            continue;
        }

        double best_ttc = std::numeric_limits<double>::infinity();
        const VehicleTruth* best_leader = nullptr;
        double best_gap = std::numeric_limits<double>::infinity();

        for (const VehicleTruth* leader_ptr : vehicles_by_lane[ego.lane_id]) {
            const VehicleTruth& leader = *leader_ptr;
            if (leader.id == ego.id) {
                continue;
            }

            const double gap = leader.lane_pos - ego.lane_pos;
            if (gap <= 0.0 || gap > max_intervention_gap_m) {
                continue;
            }

            const double closing_speed = ego.speed - leader.speed;
            if (closing_speed < min_closing_speed_mps) {
                continue;
            }

            const double ttc = gap / closing_speed;
            if (ttc <= reactive_same_lane_ttc_threshold_s && ttc < best_ttc) {
                best_ttc = ttc;
                best_gap = gap;
                best_leader = &leader;
            }
        }

        if (!best_leader) {
            continue;
        }

        threatened_this_step.insert(ego.id);
        auto [seen_it, inserted] = lane_threat_first_seen.emplace(ego.id, sim_time);
        const bool reaction_elapsed = sim_time - seen_it->second >= reactive_reaction_delay;
        if (!reaction_elapsed) {
            continue;
        }
        actionable_this_step.insert(ego.id);
        lane_avoidance_hold_until[ego.id] = sim_time + avoidance_hold;

        if (!lane_avoiding_vehicles.contains(ego.id)) {
            if (verbose()) {
                std::cout << "[LANE-SAFETY] veh=" << ego.id
                          << " leader=" << best_leader->id
                          << " lane=" << ego.lane_id
                          << " gap=" << best_gap
                          << " ttc=" << best_ttc
                          << " t=" << sim_time.count() / 1000.0
                          << "\n";
            }
            requestTrafficControl({
                .vehicle_id = ego.id,
                .type = VehicleControlType::SlowDown,
                .target_speed = 0.0,
                .decel = reactive_lane_brake_decel
            });
            lane_avoiding_vehicles.insert(ego.id);
        }
    }
    std::erase_if(lane_threat_first_seen, [&threatened_this_step](const auto& item) {
        return !threatened_this_step.contains(item.first);
    });

    std::vector<unsigned int> to_release;
    for (const auto vehicle_id : lane_avoiding_vehicles) {
        const auto hold_it = lane_avoidance_hold_until.find(vehicle_id);
        const bool hold_expired = hold_it == lane_avoidance_hold_until.end() || sim_time >= hold_it->second;
        if (hold_expired && !actionable_this_step.contains(vehicle_id)) {
            to_release.push_back(vehicle_id);
        }
    }

    for (const auto vehicle_id : to_release) {
        requestTrafficControl({
            .vehicle_id = vehicle_id,
            .type = VehicleControlType::ReleaseSpeedControl
        });
        lane_avoiding_vehicles.erase(vehicle_id);
        lane_avoidance_hold_until.erase(vehicle_id);
    }
}

void SimManager::updateCrossingReactiveSafety(const std::vector<VehicleTruth>& truths) {
    if (!reactive_v2x_enabled || !using_sumo || truths.size() < 2) {
        return;
    }

    constexpr double min_speed_mps = 2.0;
    constexpr double max_current_range_m = 90.0;
    constexpr double min_crossing_angle_deg = 35.0;
    constexpr double max_crossing_angle_deg = 145.0;
    constexpr auto avoidance_hold = std::chrono::milliseconds(3500);

    auto speed_norm = [](const VehicleTruth& truth) {
        return std::hypot(truth.vx, truth.vy);
    };

    auto crossing_angle_deg = [](const VehicleTruth& a, const VehicleTruth& b) {
        const double av = std::hypot(a.vx, a.vy);
        const double bv = std::hypot(b.vx, b.vy);
        if (av < 1e-6 || bv < 1e-6) {
            return 0.0;
        }
        double cos_angle = (a.vx * b.vx + a.vy * b.vy) / (av * bv);
        cos_angle = std::clamp(cos_angle, -1.0, 1.0);
        return std::acos(cos_angle) * 180.0 / M_PI;
    };

    struct ConflictCandidate {
        unsigned int yield_id = 0;
        unsigned int other_id = 0;
        double tca = 0.0;
        double dca = std::numeric_limits<double>::infinity();
        double range = std::numeric_limits<double>::infinity();
    };

    std::unordered_map<unsigned int, ConflictCandidate> best_by_yield;

    for (size_t i = 0; i < truths.size(); ++i) {
        const auto& a = truths[i];
        if (!a.active || speed_norm(a) < min_speed_mps || a.edge_id.empty() || a.lane_id.empty()) {
            continue;
        }

        for (size_t j = i + 1; j < truths.size(); ++j) {
            const auto& b = truths[j];
            if (!b.active || speed_norm(b) < min_speed_mps || b.edge_id.empty() || b.lane_id.empty()) {
                continue;
            }

            // Cheap range check first; string comparisons only for nearby pairs.
            const double dx = b.sim_x - a.sim_x;
            const double dy = b.sim_y - a.sim_y;
            const double range = std::hypot(dx, dy);
            if (!std::isfinite(range) || range > max_current_range_m) {
                continue;
            }
            if (a.lane_id == b.lane_id || a.edge_id == b.edge_id) {
                continue;
            }

            const double angle = crossing_angle_deg(a, b);
            if (angle < min_crossing_angle_deg || angle > max_crossing_angle_deg) {
                continue;
            }

            const double dvx = b.vx - a.vx;
            const double dvy = b.vy - a.vy;
            const double vv = dvx * dvx + dvy * dvy;
            if (vv < 1e-6) {
                continue;
            }

            const double unconstrained_tca = -((dx * dvx + dy * dvy) / vv);
            if (unconstrained_tca < 0.0 || unconstrained_tca > reactive_crossing_tca_horizon_s) {
                continue;
            }

            const double closest_dx = dx + dvx * unconstrained_tca;
            const double closest_dy = dy + dvy * unconstrained_tca;
            const double dca = std::hypot(closest_dx, closest_dy);
            if (!std::isfinite(dca) || dca > reactive_crossing_dca_threshold_m) {
                continue;
            }

            // In the two-vehicle mined scenarios veh1 is the responsive vehicle.
            // For denser traffic, yielding the higher id keeps the choice stable
            // and avoids both vehicles braking for the same crossing conflict.
            const VehicleTruth& yield = a.id > b.id ? a : b;
            const VehicleTruth& other = a.id > b.id ? b : a;
            if (!isVehicleV2XEquipped(yield.id) ||
                !isVehicleV2XEquipped(other.id) ||
                isSafetyInputJammed(yield.id, sim_time)) {
                continue;
            }

            ConflictCandidate candidate{
                .yield_id = yield.id,
                .other_id = other.id,
                .tca = unconstrained_tca,
                .dca = dca,
                .range = range
            };

            auto it = best_by_yield.find(yield.id);
            if (it == best_by_yield.end() || candidate.dca < it->second.dca ||
                (std::abs(candidate.dca - it->second.dca) < 1e-6 && candidate.tca < it->second.tca)) {
                best_by_yield[yield.id] = candidate;
            }
        }
    }

    std::unordered_set<unsigned int> threatened_this_step;
    std::unordered_set<unsigned int> actionable_this_step;
    for (const auto& [yield_id, candidate] : best_by_yield) {
        threatened_this_step.insert(yield_id);
        auto [seen_it, inserted] = crossing_threat_first_seen.emplace(yield_id, sim_time);
        const bool reaction_elapsed = sim_time - seen_it->second >= reactive_reaction_delay;
        if (!reaction_elapsed) {
            continue;
        }
        actionable_this_step.insert(yield_id);
        crossing_avoidance_hold_until[yield_id] = sim_time + avoidance_hold;

        if (!crossing_avoiding_vehicles.contains(yield_id)) {
            if (verbose()) {
                std::cout << "[CROSSING-SAFETY] yield=" << yield_id
                          << " other=" << candidate.other_id
                          << " tca=" << candidate.tca
                          << " dca=" << candidate.dca
                          << " range=" << candidate.range
                          << " t=" << sim_time.count() / 1000.0
                          << "\n";
            }
            requestTrafficControl({
                .vehicle_id = yield_id,
                .type = VehicleControlType::SlowDown,
                .target_speed = 0.0,
                .decel = reactive_crossing_brake_decel,
                .log_label = "crossing_slow_down"
            });
            crossing_avoiding_vehicles.insert(yield_id);
        }
    }
    std::erase_if(crossing_threat_first_seen, [&threatened_this_step](const auto& item) {
        return !threatened_this_step.contains(item.first);
    });

    std::vector<unsigned int> to_release;
    for (const auto vehicle_id : crossing_avoiding_vehicles) {
        const auto hold_it = crossing_avoidance_hold_until.find(vehicle_id);
        const bool hold_expired = hold_it == crossing_avoidance_hold_until.end() || sim_time >= hold_it->second;
        if (hold_expired && !actionable_this_step.contains(vehicle_id)) {
            to_release.push_back(vehicle_id);
        }
    }

    for (const auto vehicle_id : to_release) {
        requestTrafficControl({
            .vehicle_id = vehicle_id,
            .type = VehicleControlType::ReleaseSpeedControl,
            .log_label = "release_crossing_speed_control"
        });
        crossing_avoiding_vehicles.erase(vehicle_id);
        crossing_avoidance_hold_until.erase(vehicle_id);
    }
}

void SimManager::applyRandomManeuvers(const std::vector<VehicleTruth>& truths) {
    if (maneuver_rate_per_minute <= 0.0 || !traffic_backend) {
        return;
    }
    const double start_probability = maneuver_rate_per_minute * (timestep.count() / 60000.0);
    std::bernoulli_distribution starts(std::min(1.0, start_probability));
    const auto duration = std::chrono::milliseconds(static_cast<long long>(maneuver_duration_s * 1000.0));

    for (const auto& truth : truths) {
        const auto active = maneuver_release_at.find(truth.id);
        if (active != maneuver_release_at.end()) {
            if (sim_time < active->second) {
                continue;
            }
            VehicleControlCommand release{.vehicle_id = truth.id, .type = VehicleControlType::ReleaseSpeedControl};
            const bool released = traffic_backend->applyControl(release);
            control_event_logs.push_back({
                .time = sim_time.count() / 1000.0,
                .vehicle_id = truth.id,
                .type = "maneuver_release",
                .target_speed = -1.0,
                .decel = 0.0,
                .duration_seconds = 0.0,
                .edge_id = "",
                .lane_pos = 0.0,
                .successful = released
            });
            maneuver_release_at.erase(active);
            continue;
        }
        // Draw for every vehicle each step so the event stream does not depend on speeds.
        if (!starts(maneuver_gen) || truth.speed < 1.0) {
            continue;
        }
        const double target_speed = std::max(0.0, truth.speed - maneuver_decel * maneuver_duration_s);
        VehicleControlCommand brake{
            .vehicle_id = truth.id,
            .type = VehicleControlType::SlowDown,
            .target_speed = target_speed,
            .decel = maneuver_decel
        };
        const bool applied = traffic_backend->applyControl(brake);
        control_event_logs.push_back({
            .time = sim_time.count() / 1000.0,
            .vehicle_id = truth.id,
            .type = "maneuver_slow_down",
            .target_speed = target_speed,
            .decel = maneuver_decel,
            .duration_seconds = maneuver_duration_s,
            .edge_id = "",
            .lane_pos = 0.0,
            .successful = applied
        });
        if (applied) {
            maneuver_events++;
            maneuver_release_at[truth.id] = sim_time + duration;
        }
    }
}

void SimManager::applyScenarioBrakeIfDue() {
    if (!scenario_brake_enabled || scenario_brake_applied || !traffic_backend || sim_time < scenario_brake_time) {
        return;
    }

    VehicleControlCommand command{
        .vehicle_id = scenario_brake_vehicle_id,
        .type = VehicleControlType::SlowDown,
        .target_speed = scenario_brake_target_speed,
        .decel = scenario_brake_decel
    };

    const bool applied = traffic_backend->applyControl(command);
    control_event_logs.push_back({
        .time = sim_time.count() / 1000.0,
        .vehicle_id = scenario_brake_vehicle_id,
        .type = "scenario_slow_down",
        .target_speed = scenario_brake_target_speed,
        .decel = scenario_brake_decel,
        .duration_seconds = 0.0,
        .edge_id = "",
        .lane_pos = 0.0,
        .successful = applied
    });

    scenario_brake_applied = applied;
}

void SimManager::updateSafetyMetrics(const std::vector<VehicleTruth>& truths) {
    if (vehicles.size() < 2) {
        return;
    }
    if (sim_time.count() % trajectory_log_interval.count() != 0) {
        return;
    }

    for (size_t i = 0; i < vehicles.size(); ++i) {
        for (size_t j = i + 1; j < vehicles.size(); ++j) {
            const auto loc_a = vehicles[i]->get_location();
            const auto loc_b = vehicles[j]->get_location();
            const double distance = Helpers::haversine_distance(
                    loc_a.first, loc_a.second,
                    loc_b.first, loc_b.second);

            if (std::isfinite(distance)) {
                min_vehicle_distance_m = std::min(min_vehicle_distance_m, distance);
                if (distance < close_call_threshold_m) {
                    close_call_count++;
                }
            }
        }
    }

    if (!using_sumo || truths.size() < 2) {
        return;
    }

    constexpr double same_lane_gap_limit_m = 40.0;
    const double same_lane_ttc_threshold_s = metric_ttc_threshold_s;
    constexpr double min_same_lane_closing_speed_mps = 0.75;
    const double crossing_horizon_s = metric_tca_threshold_s;
    constexpr double crossing_range_limit_m = 90.0;
    const double crossing_conflict_distance_m = metric_dca_threshold_m;
    constexpr double min_crossing_angle_deg = 35.0;
    constexpr double max_crossing_angle_deg = 145.0;
    const double interval_s = trajectory_log_interval.count() / 1000.0;
    std::set<std::tuple<unsigned int, unsigned int, bool>> hazard_pairs_now;

    auto crossing_angle_deg = [](const VehicleTruth& a, const VehicleTruth& b) {
        const double av = std::hypot(a.vx, a.vy);
        const double bv = std::hypot(b.vx, b.vy);
        if (av < 1e-6 || bv < 1e-6) {
            return 0.0;
        }
        double cos_angle = (a.vx * b.vx + a.vy * b.vy) / (av * bv);
        cos_angle = std::clamp(cos_angle, -1.0, 1.0);
        return std::acos(cos_angle) * 180.0 / M_PI;
    };

    for (size_t i = 0; i < truths.size(); ++i) {
        const auto& a = truths[i];
        if (!a.active) {
            continue;
        }

        for (size_t j = i + 1; j < truths.size(); ++j) {
            const auto& b = truths[j];
            if (!b.active) {
                continue;
            }

            const double dx = b.sim_x - a.sim_x;
            const double dy = b.sim_y - a.sim_y;
            const double distance = std::hypot(dx, dy);
            if (!std::isfinite(distance) || distance <= 1e-6) {
                continue;
            }

            const double dvx = b.vx - a.vx;
            const double dvy = b.vy - a.vy;
            const double range_rate = (dx * dvx + dy * dvy) / distance;
            const double closing_speed = std::max(0.0, -range_rate);
            const double ttc = closing_speed > 1e-6 ? distance / closing_speed : -1.0;

            const double vv = dvx * dvx + dvy * dvy;
            double tca = -1.0;
            double dca = -1.0;
            if (vv > 1e-6) {
                tca = -((dx * dvx + dy * dvy) / vv);
                const double closest_dx = dx + dvx * tca;
                const double closest_dy = dy + dvy * tca;
                dca = std::hypot(closest_dx, closest_dy);
            }

            const bool same_lane = !a.lane_id.empty() && a.lane_id == b.lane_id;
            const double angle = crossing_angle_deg(a, b);
            const bool crossing_geometry =
                    !same_lane &&
                    !a.edge_id.empty() &&
                    !b.edge_id.empty() &&
                    a.edge_id != b.edge_id &&
                    angle >= min_crossing_angle_deg &&
                    angle <= max_crossing_angle_deg;

            bool hazard = distance < close_call_threshold_m;
            std::string relation = same_lane ? "same_lane" : "proximity";
            unsigned int ego_id = a.id > b.id ? a.id : b.id;
            unsigned int other_id = a.id > b.id ? b.id : a.id;

            if (same_lane) {
                const VehicleTruth* follower = nullptr;
                const VehicleTruth* leader = nullptr;
                if (b.lane_pos > a.lane_pos) {
                    follower = &a;
                    leader = &b;
                }
                else if (a.lane_pos > b.lane_pos) {
                    follower = &b;
                    leader = &a;
                }

                if (follower && leader) {
                    const double gap = leader->lane_pos - follower->lane_pos;
                    const double same_lane_closing = follower->speed - leader->speed;
                    const double same_lane_ttc =
                            same_lane_closing > 1e-6 ? gap / same_lane_closing : -1.0;
                    ego_id = follower->id;
                    other_id = leader->id;
                    if (gap > 0.0 &&
                        gap <= same_lane_gap_limit_m &&
                        same_lane_closing >= min_same_lane_closing_speed_mps &&
                        same_lane_ttc >= 0.0 &&
                        same_lane_ttc <= same_lane_ttc_threshold_s) {
                        hazard = true;
                    }
                }
            }
            else if (crossing_geometry) {
                relation = "crossing";
                ego_id = a.id > b.id ? a.id : b.id;
                other_id = a.id > b.id ? b.id : a.id;
                if (distance <= crossing_range_limit_m && tca >= 0.0 && tca <= crossing_horizon_s && dca >= 0.0) {
                    min_crossing_tca_s = std::min(min_crossing_tca_s, tca);
                    min_crossing_dca_m = std::min(min_crossing_dca_m, dca);
                }
                if (distance <= crossing_range_limit_m &&
                    tca >= 0.0 &&
                    tca <= crossing_horizon_s &&
                    dca >= 0.0 &&
                    dca <= crossing_conflict_distance_m) {
                    hazard = true;
                }
            }

            if (ttc > 0.0) {
                min_ttc_s = std::min(min_ttc_s, ttc);
            }
            if (hazard) {
                // Onsets count distinct hazard episodes; exposure accumulates their duration.
                const auto key = std::make_tuple(ego_id, other_id, same_lane);
                hazard_pairs_now.insert(key);
                if (!active_hazard_pairs.contains(key)) {
                    hazard_onsets++;
                }
                critical_exposure_s += interval_s;
                safety_hazard_count++;
                if (same_lane) {
                    safety_same_lane_hazard_count++;
                }
                else if (relation == "crossing") {
                    safety_crossing_hazard_count++;
                }
            }

            if (distance > safety_log_range_m && !hazard) {
                continue;
            }
            safety_event_logs.push_back({
                .time = sim_time.count() / 1000.0,
                .ego_id = ego_id,
                .other_id = other_id,
                .relation = relation,
                .distance_m = distance,
                .ttc_s = ttc,
                .tca_s = tca,
                .dca_m = dca,
                .closing_speed_mps = closing_speed,
                .crossing_angle_deg = angle,
                .same_lane = same_lane,
                .hazard = hazard,
                .communication_available = alert_source == AlertSource::GroundTruth
                                            ? !isSafetyInputJammed(ego_id, sim_time)
                                            : hasFreshBsm(ego_id, other_id)
            });
        }
    }

    active_hazard_pairs = std::move(hazard_pairs_now);
}

bool SimManager::hasFreshBsm(unsigned int receiver_id, unsigned int sender_id) const {
    for (const auto& vehicle : vehicles) {
        if (vehicle->get_id() != receiver_id) {
            continue;
        }
        const auto& neighbors = vehicle->getNeighbors();
        const auto it = neighbors.find(sender_id);
        return it != neighbors.end() && sim_time - it->second.timestamp <= bsm_max_age;
    }
    return false;
}


void SimManager::setSafetyLogRange(double meters) {
    if (!std::isfinite(meters) || meters <= 0.0) {
        throw std::invalid_argument("safety log range must be positive and finite");
    }
    safety_log_range_m = meters;
}

void SimManager::openLogs()
{
    global_logs.open(results_dir / "kf_results.csv",
        "time,vehicle_id,true_x,true_y,est_x,est_y,pos_error,vel_error,traceP,updated,nis",
        [](std::ostream& out, const LogEntry& e) {
            out << e.time << "," << e.vehicle_id << ","
                << e.true_x << "," << e.true_y << ","
                << e.est_x << "," << e.est_y << ","
                << e.pos_error << "," << e.vel_error << ","
                << e.traceP << "," << e.updated_this_step << ","
                << e.nis << "\n";
        });

    measurement_logs.open(results_dir / "measurements.csv",
        "vehicle_id,observe_time,arrival_time,z_x,z_y,R_xx,R_yy,delayed",
        [](std::ostream& out, const MeasurementLogEntry& e) {
            out << e.vehicle_id << ","
                << e.observe_time.count() / 1000.0 << ","
                << e.arrival_time.count() / 1000.0 << ","
                << e.z_x << "," << e.z_y << ","
                << e.r_xx << "," << e.r_yy << ","
                << e.delayed << "\n";
        });

    trajectory_logs.open(results_dir / "trajectories.csv",
        "time,vehicle_id,latitude,longitude,sim_x,sim_y,edge_id,lane_id,lane_index,lane_pos,local_x,local_y,speed,heading,true_vx,true_vy,est_x,est_y,est_vx,est_vy,updated",
        [](std::ostream& out, const TrajectoryLogEntry& e) {
            out << e.time << "," << e.vehicle_id << ","
                << e.latitude << "," << e.longitude << ","
                << e.sim_x << "," << e.sim_y << ","
                << e.edge_id << "," << e.lane_id << ","
                << e.lane_index << "," << e.lane_pos << ","
                << e.local_x << "," << e.local_y << ","
                << e.speed << "," << e.heading << ","
                << e.true_vx << "," << e.true_vy << ","
                << e.est_x << "," << e.est_y << ","
                << e.est_vx << "," << e.est_vy << ","
                << e.updated << "\n";
        });

    control_event_logs.open(results_dir / "control_events.csv",
        "time,vehicle_id,type,target_speed,decel,duration_seconds,edge_id,lane_pos,successful",
        [](std::ostream& out, const ControlEventLogEntry& e) {
            out << e.time << "," << e.vehicle_id << "," << e.type << ","
                << e.target_speed << "," << e.decel << ","
                << e.duration_seconds << "," << e.edge_id << ","
                << e.lane_pos << "," << e.successful << "\n";
        });

    attack_event_logs.open(results_dir / "attack_events.csv",
        "time,type,sender_id,receiver_id,affected,detail",
        [](std::ostream& out, const AttackEventLogEntry& e) {
            out << e.time << "," << e.type << ","
                << e.sender_id << "," << e.receiver_id << ","
                << e.affected << "," << e.detail << "\n";
        });
    if (jamming_attack_enabled) {
        attack_event_logs.stream()
            << jamming_attack_start.count() / 1000.0 << ",jam_v2x_start,0,0,1,jamming attack window starts\n"
            << jamming_attack_end.count() / 1000.0 << ",jam_v2x_end,0,0,1,jamming attack window ends\n";
    }

    safety_event_logs.open(results_dir / "safety_events.csv",
        "time,ego_id,other_id,relation,distance_m,ttc_s,tca_s,dca_m,closing_speed_mps,crossing_angle_deg,same_lane,hazard,communication_available",
        [](std::ostream& out, const SafetyEventLogEntry& e) {
            out << e.time << "," << e.ego_id << "," << e.other_id << ","
                << e.relation << "," << e.distance_m << ","
                << e.ttc_s << "," << e.tca_s << "," << e.dca_m << ","
                << e.closing_speed_mps << "," << e.crossing_angle_deg << ","
                << e.same_lane << "," << e.hazard << ","
                << e.communication_available << "\n";
        });

    alert_logs.open(results_dir / "alert_events.csv",
        "time,ego_id,other_id,kind,event,time_to_conflict_s,dca_m,decel,bsm_age_s",
        [](std::ostream& out, const AlertLogEntry& e) {
            out << e.time << "," << e.ego_id << "," << e.other_id << ","
                << e.kind << "," << e.event << ","
                << e.time_to_conflict_s << "," << e.dca_m << ","
                << e.decel << "," << e.bsm_age_s << "\n";
        });

    emergency_brake_logs.open(results_dir / "emergency_braking.csv",
        "time,vehicle_id,acceleration,threshold",
        [](std::ostream& out, const EmergencyBrakeLogEntry& e) {
            out << e.time << "," << e.vehicle_id << "," << e.acceleration << "," << e.threshold << "\n";
        });

    collision_logs.open(results_dir / "collisions.csv",
        "time,collider_id,victim_id,type,lane,collider_speed,victim_speed",
        [](std::ostream& out, const CollisionLogEntry& e) {
            out << e.time << "," << e.collider_id << "," << e.victim_id << ","
                << e.type << "," << e.lane << ","
                << e.collider_speed << "," << e.victim_speed << "\n";
        });

    nis_event_logs.open(results_dir / "nis_events.csv",
        "time,vehicle_id,nis,pos_error",
        [](std::ostream& out, const NisEventLogEntry& e) {
            out << e.time << "," << e.vehicle_id << "," << e.nis << "," << e.pos_error << "\n";
        });

    if (history_logging) {
        history_logs.open(results_dir / "history_estimates.csv",
            "time,vehicle_id,est_x,est_y,est_vx,est_vy",
            [](std::ostream& out, const HistoryLogEntry& e) {
                out << e.time << "," << e.vehicle_id << "," << e.est_x << "," << e.est_y << ","
                    << e.est_vx << "," << e.est_vy << "\n";
            });
    }

    if (channel) {
        channel->setEventLogging(channel_event_logging);
        if (channel_event_logging) {
            channel->openEventLog(results_dir / "channel_events.csv");
        }
    }
}

void SimManager::setChannelEventLogging(bool enabled) {
    channel_event_logging = enabled;
}

void SimManager::finalizeLogs()
{
    const double pos_rmse = pos_error_stats.rms();
    const double vel_rmse = vel_error_stats.rms();

    std::cout << "Max position error: " << pos_error_stats.maximum() << "\n";

    std::cout << "\n=== Simulation Summary ===\n";
    std::cout << "Samples: " << pos_error_stats.size() << "\n";

    std::cout << "\n--- Position Error ---\n";
    std::cout << "RMSE: " << pos_rmse << " m\n";
    std::cout << "MAE: " << pos_error_stats.mean() << " m\n";
    std::cout << "Median: " << pos_error_stats.quantile(0.5) << " m\n";
    std::cout << "90th pct: " << pos_error_stats.quantile(0.90) << " m\n";
    std::cout << "95th pct: " << pos_error_stats.quantile(0.95) << " m\n";

    std::cout << "\n--- Velocity Error ---\n";
    std::cout << "RMSE: " << vel_rmse << " m/s\n";
    std::cout << "MAE: " << vel_error_stats.mean() << " m/s\n";
    std::cout << "Median: " << vel_error_stats.quantile(0.5) << " m/s\n";
    std::cout << "90th pct: " << vel_error_stats.quantile(0.90) << " m/s\n";
    std::cout << "95th pct: " << vel_error_stats.quantile(0.95) << " m/s\n";

    std::cout << "\n--- Filter Statistics ---\n";
    std::cout << "Avg trace(P): " << trace_stats.mean() << "\n";
    std::cout << "Median trace(P): " << trace_stats.quantile(0.5) << "\n";
    std::cout << "Median NIS: " << nis_stats.quantile(0.5) << "\n";
    std::cout << "Measurement updates: " << nis_stats.size() << "\n";

    if (global_logs.isOpen()) {
        auto& out = global_logs.stream();
        out << "\n# Summary\n";
        out << "# Median_position_error," << pos_error_stats.quantile(0.5) << "\n";
        out << "# 95pct_position_error," << pos_error_stats.quantile(0.95) << "\n";
        out << "# Median_velocity_error," << vel_error_stats.quantile(0.5) << "\n";
        out << "# 95pct_velocity_error," << vel_error_stats.quantile(0.95) << "\n";
    }

    for (auto& vehicle : vehicles) {
        logFinalizedStates(*vehicle, true);
    }
    history_logs.close();
    global_logs.close();
    measurement_logs.close();
    trajectory_logs.close();
    control_event_logs.close();
    attack_event_logs.close();
    safety_event_logs.close();
    nis_event_logs.close();
    alert_logs.close();
    emergency_brake_logs.close();
    collision_logs.close();
    if (channel) {
        channel->closeEventLog();
    }
    std::cout << "Logs written to " << results_dir.string() << "\n";
}







void SimManager::initializeResultsDirectory() {
    namespace fs = std::filesystem;

    auto sanitize = [](const std::string& value) {
        std::string clean;
        clean.reserve(value.size());
        for (unsigned char ch : value) {
            if (std::isalnum(ch) || ch == '-' || ch == '_') {
                clean.push_back(static_cast<char>(ch));
            }
            else if (ch == ' ' || ch == '.' || ch == '/') {
                clean.push_back('_');
            }
        }
        return clean;
    };

    fs::path base_dir = output_root;

    if (!fs::exists(base_dir))
        fs::create_directories(base_dir);

    // Create timestamp string
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);

    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &tt);
#else
    localtime_r(&tt, &tm);
#endif

    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");
    if (!run_name.empty()) {
        std::string clean_name = sanitize(run_name);
        if (!clean_name.empty()) {
            oss << "_" << clean_name;
        }
    }

    fs::path candidate = base_dir / oss.str();
    results_dir = candidate;

    unsigned int suffix = 1;
    while (!fs::create_directory(results_dir)) {
        results_dir = base_dir / (oss.str() + "_" + std::to_string(suffix++));
    }

    std::cout << "Results directory: " << results_dir << std::endl;
}

void SimManager::writeMetadataCSV() const {
    std::ofstream file(results_dir / "metadata.csv");
    auto write_value = [&file](const std::string& key, const auto& value) {
        file << key << "," << value << "\n";
    };

    file << "parameter,value\n";

    write_value("result_dir", results_dir.string());
    write_value("output_root", output_root.string());
    write_value("run_name", run_name);
    write_value("source_type", source_type);
    write_value("source_path", source_path);
    write_value("sumo_gui", sumo_gui_enabled);
    write_value("framework_mode", framework_mode);

    write_value("duration_ms", sim_time.count());
    write_value("timestep_ms", timestep.count());
    write_value("measurement_interval_ms", measurement_interval.count());
    write_value("trajectory_log_interval_ms", trajectory_log_interval.count());
    write_value("state_log_interval_ms", state_log_interval.count());
    write_value("measurement_noise_std", measurement_noise_std);
    write_value("v2x_penetration", v2x_penetration);
    write_value("measurement_drop_rate", measurement_drop_rate);
    write_value("process_noise_q", default_process_noise_q);
    write_value("use_measurement_delay", use_measurement_delay);
    write_value("delay_min_ms", delay_min_ms);
    write_value("delay_max_ms", delay_max_ms);
    write_value("use_timeline_kf", use_timeline_kf);
    write_value("timeline_window_ms", timelineWindow().count());
    write_value("safety_log_range_m", safety_log_range_m);
    write_value("channel_event_logging", channel_event_logging);
    write_value("history_logging", history_logging);
    size_t stale_measurements = departed_stale_measurements;
    for (const auto& vehicle : vehicles) {
        stale_measurements += vehicle->staleMeasurementCount();
    }
    write_value("timeline_stale_measurements", stale_measurements);
    size_t replayed_updates = departed_replayed_updates;
    size_t timeline_peak_entries = departed_timeline_peak_entries;
    for (const auto& vehicle : vehicles) {
        replayed_updates += vehicle->replayedUpdateCount();
        timeline_peak_entries = std::max(timeline_peak_entries, vehicle->timelinePeakEntries());
    }
    write_value("timeline_replayed_updates", replayed_updates);
    write_value("timeline_peak_entries", timeline_peak_entries);
    write_value("timeline_entry_bytes", Vehicle::timelineEntryBytes());
    write_value("timeline_peak_kib_per_vehicle",
                static_cast<double>(timeline_peak_entries * Vehicle::timelineEntryBytes()) / 1024.0);
    write_value("measurement_noise_dist", measurement_noise_dof > 0.0 ? "student_t" : "gaussian");
    write_value("measurement_noise_dof", measurement_noise_dof);
    write_value("maneuver_rate_per_minute", maneuver_rate_per_minute);
    write_value("maneuver_decel", maneuver_decel);
    write_value("maneuver_duration_s", maneuver_duration_s);
    write_value("maneuver_events", maneuver_events);
    write_value("estimator_cpu_s", std::chrono::duration<double>(estimator_time).count());
    write_value("wall_clock_s", std::chrono::duration<double>(std::chrono::steady_clock::now() - run_started_at).count());
    write_value("peak_rss_mb", peakRssMegabytes());
    write_value("filter_method", use_timeline_kf ? "timeline_kf" : "standard_kf");
    write_value("estimator_method", estimator_method_name);
    write_value("particle_count", particle_count);
    write_value("reactive_v2x", reactive_v2x_enabled);
    write_value("reactive_reaction_delay_ms", reactive_reaction_delay.count());
    write_value("alert_source", alert_source == AlertSource::Bsm ? "bsm" : "ground_truth");
    write_value("bsm_max_age_ms", bsm_max_age.count());
    write_value("reaction_model", reaction_model == ReactionModel::Human ? "human" : "fixed");
    write_value("reaction_log_mean", reaction_distribution.log_mean);
    write_value("reaction_log_std", reaction_distribution.log_std);
    write_value("reaction_min_s", reaction_distribution.min_seconds);
    write_value("reaction_max_s", reaction_distribution.max_seconds);
    write_value("driver_age_years", driver_age_years);
    write_value("driver_alcohol", static_cast<int>(driver_alcohol));
    write_value("driver_drowsy", static_cast<int>(driver_drowsiness));
    write_value("driver_phone", static_cast<int>(driver_phone));
    write_value("warning_ignore_chance", warning_ignore_chance);
    write_value("braking_policy", braking_policy == BrakingPolicy::Required ? "required" : "fixed");
    write_value("comfortable_decel", comfortable_decel);
    write_value("alerts_issued", alerts_issued);
    write_value("alerts_ignored", alerts_ignored);
    write_value("alert_brakes", alert_brakes);
    write_value("alert_escalations", alert_escalations);
    write_value("alert_releases", alert_releases);
    write_value("emergency_brake_fraction", emergency_brake_fraction);
    write_value("emergency_brake_events", emergency_brake_events);
    write_value("emergency_braking_vehicles", emergency_braking_vehicles.size());
    write_value("collisions", collision_count);
    write_value("metric_ttc_threshold_s", metric_ttc_threshold_s);
    write_value("metric_tca_threshold_s", metric_tca_threshold_s);
    write_value("metric_dca_threshold_m", metric_dca_threshold_m);
    write_value("hazard_onsets", hazard_onsets);
    write_value("critical_exposure_s", critical_exposure_s);
    write_value("min_crossing_dca_m", std::isfinite(min_crossing_dca_m) ? min_crossing_dca_m : -1.0);
    write_value("min_crossing_tca_s", std::isfinite(min_crossing_tca_s) ? min_crossing_tca_s : -1.0);
    write_value("vehicle_seconds", vehicle_seconds);
    write_value("reactive_same_lane_ttc_threshold_s", reactive_same_lane_ttc_threshold_s);
    write_value("reactive_crossing_tca_horizon_s", reactive_crossing_tca_horizon_s);
    write_value("reactive_crossing_dca_threshold_m", reactive_crossing_dca_threshold_m);
    write_value("reactive_lane_brake_decel", reactive_lane_brake_decel);
    write_value("reactive_crossing_brake_decel", reactive_crossing_brake_decel);
    write_value("scenario_brake_enabled", scenario_brake_enabled);
    if (scenario_brake_enabled) {
        write_value("scenario_brake_vehicle_id", scenario_brake_vehicle_id);
        write_value("scenario_brake_time_ms", scenario_brake_time.count());
        write_value("scenario_brake_target_speed", scenario_brake_target_speed);
        write_value("scenario_brake_decel", scenario_brake_decel);
    }
    write_value("jamming_attack_enabled", jamming_attack_enabled);
    if (jamming_attack_enabled) {
        write_value("jamming_attack_start_ms", jamming_attack_start.count());
        write_value("jamming_attack_end_ms", jamming_attack_end.count());
        write_value("jamming_attack_drop_rate", jamming_attack_drop_rate);
        write_value("jamming_attack_target_vehicle_id", jamming_attack_target_vehicle_id);
        write_value("jamming_attack_seed", jamming_attack_seed);
    }
    write_value("control_requests", control_requests);
    write_value("control_successes", control_successes);
    write_value("set_speed_requests", set_speed_requests);
    write_value("slow_down_requests", slow_down_requests);
    write_value("release_speed_requests", release_speed_requests);
    write_value("move_to_requests", move_to_requests);
    write_value("close_call_threshold_m", close_call_threshold_m);
    write_value("close_call_count", close_call_count);
    write_value("safety_hazard_count", safety_hazard_count);
    write_value("safety_same_lane_hazard_count", safety_same_lane_hazard_count);
    write_value("safety_crossing_hazard_count", safety_crossing_hazard_count);
    write_value("min_vehicle_distance_m",
                std::isfinite(min_vehicle_distance_m) ? min_vehicle_distance_m : -1.0);
    write_value("min_ttc_s", std::isfinite(min_ttc_s) ? min_ttc_s : -1.0);
    if (channel) {
        write_value("channel_model", channel->channelModelName());
        write_value("v2v_messages_queued", channel->queuedMessageCount());
        write_value("v2v_delivery_attempts", channel->deliveryAttemptCount());
        write_value("v2v_delivery_successes", channel->deliverySuccessCount());
        write_value("v2v_delivery_drops", channel->deliveryDropCount());
    }
    if (traffic_backend) {
        for (const auto& [key, value] : traffic_backend->metadata()) {
            write_value(key, value);
        }
    }
    for (const auto& [key, value] : extra_metadata) {
        write_value(key, value);
    }
    if (seed_configured) {
        write_value("seed", rng_seed);
        write_value("measurement_seed", rng_seed);
        write_value("delay_seed", rng_seed + 1);
        write_value("channel_seed", rng_seed + 2);
        write_value("bsm_offset_seed", rng_seed + 3);
        write_value("estimator_seed_base", rng_seed + 1000);
    }

    if (!vehicles.empty()) {
        write_value("vehicle_process_noise_q", vehicles.front()->getProcessNoiseQ());
    }

    write_value("using_sumo", using_sumo);
    write_value("using_uniD", using_uniD);
    write_value("using_deterministic", using_deterministic);

    file.close();
}
