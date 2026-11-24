// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_TRAFFIC_BACKEND_HPP
#define CV_DT_TRAFFIC_BACKEND_HPP

#include <chrono>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

/**
 * @brief Plain truth snapshot emitted by a traffic backend.
 *
 * Backends such as SUMO, uniD, and deterministic test fixtures should expose
 * vehicle state through this data-only shape. The digital twin owns Vehicle
 * objects; backends only report or accept corrections to external traffic state.
 */
struct VehicleTruth {
    unsigned int id = 0;

    double latitude = 0.0;
    double longitude = 0.0;
    double elevation = 0.0;

    double sim_x = 0.0;
    double sim_y = 0.0;

    std::string edge_id;
    std::string lane_id;
    int lane_index = -1;
    double lane_pos = 0.0;

    double speed = 0.0;
    double heading = 0.0;

    double vx = 0.0;
    double vy = 0.0;

    /// Longitudinal acceleration (m/s^2); negative while braking
    double acceleration = 0.0;

    /// Maximum physically possible deceleration for this vehicle (m/s^2)
    double emergency_decel = 9.0;

    bool active = true;
};

/**
 * @brief A collision reported by the traffic backend during the last step.
 */
struct CollisionEvent {
    unsigned int collider_id = 0;
    unsigned int victim_id = 0;
    std::string type;
    std::string lane;
    double collider_speed = 0.0;
    double victim_speed = 0.0;
};

enum class VehicleControlType {
    SetSpeed,
    SlowDown,
    ReleaseSpeedControl,
    MoveTo
};

/**
 * @brief Correction/control request from the digital twin to a traffic backend.
 */
struct VehicleControlCommand {
    unsigned int vehicle_id = 0;
    VehicleControlType type = VehicleControlType::SetSpeed;

    double target_speed = -1.0;
    double decel = 0.0;
    double duration_seconds = 0.0;

    std::string edge_id;
    double lane_pos = 0.0;

    std::string log_label;
};

struct BackendCapabilities {
    bool can_set_speed = false;
    bool can_slow_down = false;
    bool can_move_vehicle = false;
    bool can_change_route = false;
    bool is_replay_only = true;
};

/**
 * @brief Bidirectional contract for traffic data and corrections.
 */
class TrafficBackend {
public:
    virtual ~TrafficBackend() = default;

    virtual void advance(std::chrono::milliseconds sim_time) = 0;
    [[nodiscard]] virtual std::vector<VehicleTruth> currentVehicles() const = 0;
    [[nodiscard]] virtual BackendCapabilities capabilities() const = 0;

    virtual bool applyControl(const VehicleControlCommand& command) = 0;

    /**
     * @brief Seed the backend's own random number generation, if it has any.
     *
     * Called by SimManager whenever a run seed is configured. Backends
     * without randomness can ignore it.
     */
    virtual void setSeed(std::uint64_t) {}

    /**
     * @brief Backend-specific key/value pairs recorded in run metadata.
     */
    [[nodiscard]] virtual std::vector<std::pair<std::string, std::string>> metadata() const { return {}; }

    /**
     * @brief Collisions detected during the most recent advance().
     */
    [[nodiscard]] virtual std::vector<CollisionEvent> collisionsThisStep() const { return {}; }
};

#endif // CV_DT_TRAFFIC_BACKEND_HPP
