// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_DETERMINISTIC_TRAFFIC_BACKEND_HPP
#define CV_DT_DETERMINISTIC_TRAFFIC_BACKEND_HPP

#include <chrono>
#include <optional>
#include <vector>

#include "TrafficBackend.hpp"

/**
 * @brief Small deterministic traffic backend for repeatable core validation.
 *
 * The scenario is intentionally boring: two vehicles move with fixed initial
 * state in a local tangent plane, converted to lat/lon snapshots for the
 * existing simulation pipeline. Control commands mutate the backend state so
 * correction paths can be tested without SUMO.
 */
class DeterministicTrafficBackend : public TrafficBackend {
public:
    /// Initial state of one vehicle moving in a straight line in the local plane.
    struct VehicleSpec {
        unsigned int id = 0;
        double x = 0.0;        // meters east of the origin
        double y = 0.0;        // meters north of the origin
        double speed = 0.0;    // m/s
        double heading = 0.0;  // degrees clockwise from north
    };

    /// The built-in two-vehicle scenario.
    DeterministicTrafficBackend();

    /// A custom set of straight-line vehicles (e.g., an intersection conflict for tests).
    explicit DeterministicTrafficBackend(const std::vector<VehicleSpec>& specs);

    void advance(std::chrono::milliseconds sim_time) override;
    [[nodiscard]] std::vector<VehicleTruth> currentVehicles() const override;
    [[nodiscard]] BackendCapabilities capabilities() const override;

    bool applyControl(const VehicleControlCommand& command) override;

private:
    struct DeterministicVehicle {
        unsigned int id = 0;
        double x = 0.0;
        double y = 0.0;
        double elevation = 0.0;
        double speed = 0.0;
        double nominal_speed = 0.0;
        double heading = 0.0;
        bool active = true;
        double acceleration = 0.0;
        bool braking = false;
        double brake_target_speed = 0.0;
        double brake_decel = 0.0;
    };

    static constexpr double EARTH_RADIUS = 6378137.0;
    static constexpr double ORIGIN_LAT = 43.172000;
    static constexpr double ORIGIN_LON = -77.596000;

    std::vector<DeterministicVehicle> vehicles;
    std::vector<VehicleTruth> current_truths;
    std::optional<std::chrono::milliseconds> last_time;

    [[nodiscard]] VehicleTruth makeTruth(const DeterministicVehicle& vehicle) const;
    [[nodiscard]] DeterministicVehicle* findVehicle(unsigned int id);
};

#endif // CV_DT_DETERMINISTIC_TRAFFIC_BACKEND_HPP
