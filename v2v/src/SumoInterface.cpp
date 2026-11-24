// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <libsumo/libsumo.h>
#include <libsumo/Simulation.h>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <unordered_set>
#include <unordered_map>
#include "Log.h"
#include "SumoInterface.hpp"
#include "Vehicle.hpp"

namespace {

// SUMO speed-mode bit that caps deceleration at the vehicle type's `decel`.
constexpr int SPEED_MODE_REGARD_MAX_DECEL = 1 << 2;

// SUMO's --seed option is a signed 32-bit integer.
constexpr std::uint64_t SUMO_SEED_MODULUS = 2147483647ULL;

} // namespace

SumoInterface::SumoInterface(const std::string& path_to_sumo_config_file,
                             std::shared_ptr<SimManager> sm,
                             bool use_gui) {

    // Validate that the SUMO file requested is actually present
    if(!std::filesystem::exists(path_to_sumo_config_file)) {
        throw std::filesystem::filesystem_error(
                "File does not exist",
                path_to_sumo_config_file,
                std::make_error_code(std::errc::no_such_file_or_directory)
        );
    }

    this->configFilePath = path_to_sumo_config_file;
    this->useGui = use_gui;
    this->simManager = sm;
}

SumoInterface::~SumoInterface() {
    if(started && libsumo::Simulation::isLoaded()) {
        libsumo::Simulation::close();
    }
}

void SumoInterface::setSeed(std::uint64_t seed) {
    if (started) {
        throw std::logic_error("SUMO seed must be set before the simulation starts");
    }
    sumoSeed = static_cast<int>(seed % SUMO_SEED_MODULUS);
}

std::vector<std::pair<std::string, std::string>> SumoInterface::metadata() const {
    return {
        {"sumo_seed", sumoSeed.has_value() ? std::to_string(*sumoSeed) : "sumo_default"},
        {"sumo_car_following_model", carFollowingModel.empty() ? "sumo_default" : carFollowingModel},
        {"sumo_route_file", routeFile.empty() ? "config" : routeFile},
        {"sumo_collision_action", collisionAction.empty() ? "sumo_default" : collisionAction},
        {"sumo_collision_check_junctions", collisionCheckJunctions ? "1" : "0"}
    };
}

void SumoInterface::setCarFollowingModel(const std::string& model) {
    if (started) {
        throw std::logic_error("car-following model must be set before the simulation starts");
    }
    carFollowingModel = model;
}

void SumoInterface::setRouteFile(const std::string& route_file) {
    if (started) {
        throw std::logic_error("route file must be set before the simulation starts");
    }
    if (!route_file.empty()) {
        const auto resolved = std::filesystem::path(configFilePath).parent_path() / route_file;
        if (!std::filesystem::exists(resolved)) {
            throw std::invalid_argument("route file not found: " + resolved.string());
        }
    }
    routeFile = route_file;
}

void SumoInterface::setCollisionAction(const std::string& action) {
    if (started) {
        throw std::logic_error("collision action must be set before the simulation starts");
    }
    if (!action.empty() && action != "none" && action != "warn" && action != "teleport" && action != "remove") {
        throw std::invalid_argument("collision action must be none, warn, teleport, or remove");
    }
    collisionAction = action;
}

void SumoInterface::setCollisionCheckJunctions(bool enabled) {
    if (started) {
        throw std::logic_error("collision junction checks must be set before the simulation starts");
    }
    collisionCheckJunctions = enabled;
}

void SumoInterface::start() {
    if (started) {
        return;
    }

    std::vector<std::string> args = {
        useGui ? "sumo-gui" : "sumo",
        "-c", configFilePath,
        "--step-length", "0.001"
    };
    if (sumoSeed.has_value()) {
        args.emplace_back("--seed");
        args.emplace_back(std::to_string(*sumoSeed));
    }
    if (!carFollowingModel.empty()) {
        args.emplace_back("--default.carfollowmodel");
        args.emplace_back(carFollowingModel);
    }
    if (!routeFile.empty()) {
        // Command-line options override the config file's route-files.
        args.emplace_back("--route-files");
        args.emplace_back((std::filesystem::path(configFilePath).parent_path() / routeFile).string());
    }
    if (!collisionAction.empty()) {
        args.emplace_back("--collision.action");
        args.emplace_back(collisionAction);
    }
    args.emplace_back("--collision.check-junctions");
    args.emplace_back(collisionCheckJunctions ? "true" : "false");

    Logger::logInfo("Starting SUMO simulation...");
    libsumo::Simulation::start(args);
    started = true;
}

void SumoInterface::advance(std::chrono::milliseconds) {
    // SUMO is started lazily so the run seed can be applied regardless of
    // whether it was configured before or after this backend was created.
    start();

    /// First, advance the SUMO simulation by one step
    libsumo::Simulation::step();
    current_truths.clear();

    /// Next, we need a list of all the vehicles in the simulation
    auto sumoVehIDs = libsumo::Vehicle::getIDList();
    presentVehicleIds.clear();
    presentVehicleIds.insert(sumoVehIDs.begin(), sumoVehIDs.end());

    stepCollisions.clear();
    auto vehicleNumber = [](const std::string& sumoId) -> std::optional<unsigned int> {
        if (sumoId.rfind("veh", 0) != 0) {
            return std::nullopt;
        }
        try {
            return static_cast<unsigned int>(std::stoul(sumoId.substr(3)));
        }
        catch (const std::exception&) {
            return std::nullopt;
        }
    };
    for (const auto& collision : libsumo::Simulation::getCollisions()) {
        const auto collider = vehicleNumber(collision.collider);
        const auto victim = vehicleNumber(collision.victim);
        if (!collider || !victim) {
            continue; // e.g. pedestrians
        }
        stepCollisions.push_back({
            .collider_id = *collider,
            .victim_id = *victim,
            .type = collision.type,
            .lane = collision.lane,
            .collider_speed = collision.colliderSpeed,
            .victim_speed = collision.victimSpeed
        });
    }

    for(const auto& v : sumoVehIDs) {

        // The ID format from SUMO is like "veh0" but we only use integers. So,
        // drop the "veh" from the start of the obtained ID.
        auto vID = std::stoi(v.substr(3));
        if (unsafe_speed_mode_vehicle_ids.contains(static_cast<unsigned int>(vID)) &&
            !unsafe_speed_mode_applied.contains(static_cast<unsigned int>(vID))) {
            libsumo::Vehicle::setSpeedMode(v, 0);
            unsafe_speed_mode_applied.insert(static_cast<unsigned int>(vID));
        }

        auto pos = libsumo::Vehicle::getPosition(v, true);
        auto geo = libsumo::Simulation::convertGeo(pos.x, pos.y, false);

        const double speed = libsumo::Vehicle::getSpeed(v);
        const double angle = libsumo::Vehicle::getAngle(v);
        const std::string lane_id = libsumo::Vehicle::getLaneID(v);
        const std::string edge_id = libsumo::Vehicle::getRoadID(v);
        const int lane_index = libsumo::Vehicle::getLaneIndex(v);
        const double lane_pos = libsumo::Vehicle::getLanePosition(v);

        RawTruth raw = getVehicleTruth(vID);
        if (raw.latitude == -1 || raw.longitude == -1) {
            continue;
        }

        VehicleTruth truth;
        truth.id = static_cast<unsigned int>(vID);
        truth.latitude = std::isfinite(raw.latitude) ? raw.latitude : 0.0;
        truth.longitude = std::isfinite(raw.longitude) ? raw.longitude : 0.0;
        truth.elevation = std::isfinite(geo.z) ? geo.z : 0.0;
        truth.sim_x = std::isfinite(pos.x) ? pos.x : 0.0;
        truth.sim_y = std::isfinite(pos.y) ? pos.y : 0.0;
        truth.edge_id = edge_id;
        truth.lane_id = lane_id;
        truth.lane_index = lane_index;
        truth.lane_pos = std::isfinite(lane_pos) ? lane_pos : 0.0;
        truth.speed = std::isfinite(speed) ? speed : 0.0;
        truth.heading = std::isfinite(angle) ? angle : 0.0;
        truth.vx = raw.vx;
        truth.vy = raw.vy;
        truth.acceleration = libsumo::Vehicle::getAcceleration(v);
        auto decel_it = emergencyDecelCache.find(v);
        if (decel_it == emergencyDecelCache.end()) {
            decel_it = emergencyDecelCache.emplace(v, libsumo::Vehicle::getEmergencyDecel(v)).first;
        }
        truth.emergency_decel = decel_it->second;
        truth.active = true;

        current_truths.push_back(truth);
    }

    // Apply any control commands generated by the digital twin
    applyControlCommands();

    // Continue any in-progress braking at its requested deceleration
    applyActiveBraking();
}

std::vector<VehicleTruth> SumoInterface::currentVehicles() const {
    return current_truths;
}

BackendCapabilities SumoInterface::capabilities() const {
    return {
            .can_set_speed = true,
            .can_slow_down = true,
            .can_move_vehicle = true,
            .can_change_route = false,
            .is_replay_only = false
    };
}

bool SumoInterface::applyControl(const VehicleControlCommand& command) {
    switch (command.type) {
        case VehicleControlType::SetSpeed:
            setVehicleSpeed(command.vehicle_id, command.target_speed);
            return true;
        case VehicleControlType::SlowDown:
            startBraking(command.vehicle_id, command.decel, command.target_speed);
            return true;
        case VehicleControlType::ReleaseSpeedControl:
            releaseSpeedControl(command.vehicle_id);
            return true;
        case VehicleControlType::MoveTo: {
            const std::string sumoID = "veh" + std::to_string(command.vehicle_id);
            if (!vehicleExistsInSumo(sumoID)) {
                return false;
            }
            auto& ctrl = pending[sumoID];
            ctrl.doMoveTo = true;
            ctrl.edgeID = command.edge_id;
            ctrl.lanePos = command.lane_pos;
            return true;
        }
    }
    return false;
}

void SumoInterface::addUnsafeVehicle(unsigned int vehicle_id) {
    unsafe_speed_mode_vehicle_ids.insert(vehicle_id);
}

void SumoInterface::setVehicleSpeed(unsigned int vid, double speed)
{
    std::string sumoID = "veh" + std::to_string(vid);
    if(!vehicleExistsInSumo(sumoID)) return;
    pending[sumoID].targetSpeed = speed;
}

void SumoInterface::startBraking(unsigned int vid, double decel, double target_speed) {
    std::string sumoID = "veh" + std::to_string(vid);
    if(!vehicleExistsInSumo(sumoID)) return;

    auto& ctrl = pending[sumoID];
    ctrl.doSlowDown = true;
    ctrl.releaseSpeedControl = false;
    ctrl.targetSpeed = std::max(0.0, target_speed);
    ctrl.decel = decel;
}

void SumoInterface::releaseSpeedControl(unsigned int vid)
{
    std::string sumoID = "veh" + std::to_string(vid);
    if(!vehicleExistsInSumo(sumoID)) return;

    auto& ctrl = pending[sumoID];
    ctrl.doSlowDown = false;
    ctrl.releaseSpeedControl = true;
}

void SumoInterface::applyControlCommands() {

    for (auto &[vehID, ctrl] : pending) {
        if(!vehicleExistsInSumo(vehID)) {
            continue;
        }
        if(ctrl.releaseSpeedControl) {
            auto brake = activeBraking.find(vehID);
            if (brake != activeBraking.end()) {
                libsumo::Vehicle::setSpeedMode(vehID, brake->second.originalSpeedMode);
                activeBraking.erase(brake);
            }
            libsumo::Vehicle::setSpeed(vehID, -1.0);
        }
        if(ctrl.doSlowDown) {
            beginBrakingNow(vehID, ctrl.decel, ctrl.targetSpeed);
        }
        else if(ctrl.targetSpeed >= 0) {
            libsumo::Vehicle::setSpeed(vehID, ctrl.targetSpeed);
        }
        if(ctrl.doMoveTo) {
            libsumo::Vehicle::moveTo(vehID, ctrl.edgeID, ctrl.lanePos);
        }
    }
    pending.clear();

}

void SumoInterface::beginBrakingNow(const std::string& vehID, double requestedDecel, double targetSpeed) {
    if (!std::isfinite(requestedDecel) || requestedDecel <= 0.0) {
        Logger::logWarning("Ignoring braking command with non-positive deceleration for " + vehID);
        return;
    }

    // Braking harder than the vehicle type's emergency deceleration is not
    // physically plausible for that vehicle, so cap it there and say so.
    const double emergencyDecel = libsumo::Vehicle::getEmergencyDecel(vehID);
    double appliedDecel = requestedDecel;
    if (std::isfinite(emergencyDecel) && emergencyDecel > 0.0 && requestedDecel > emergencyDecel) {
        appliedDecel = emergencyDecel;
        std::ostringstream message;
        message << "Requested deceleration " << requestedDecel << " m/s^2 for " << vehID
                << " exceeds its emergencyDecel; capping at " << emergencyDecel << " m/s^2";
        Logger::logWarning(message.str());
    }

    auto existing = activeBraking.find(vehID);
    const int originalSpeedMode = existing != activeBraking.end()
                                  ? existing->second.originalSpeedMode
                                  : libsumo::Vehicle::getSpeedMode(vehID);

    // Allow decelerating beyond the vehicle type's comfortable `decel`; the
    // ramp in applyActiveBraking() enforces the requested rate instead.
    libsumo::Vehicle::setSpeedMode(vehID, originalSpeedMode & ~SPEED_MODE_REGARD_MAX_DECEL);

    activeBraking[vehID] = BrakingControl{
        .targetSpeed = std::max(0.0, targetSpeed),
        .decel = appliedDecel,
        .originalSpeedMode = originalSpeedMode
    };
}

void SumoInterface::applyActiveBraking() {
    if (activeBraking.empty()) {
        return;
    }

    const double dt = libsumo::Simulation::getDeltaT();
    for (auto it = activeBraking.begin(); it != activeBraking.end();) {
        if (!vehicleExistsInSumo(it->first)) {
            it = activeBraking.erase(it);
            continue;
        }

        const double speed = libsumo::Vehicle::getSpeed(it->first);
        const double nextSpeed = speed > it->second.targetSpeed
                                 ? std::max(it->second.targetSpeed, speed - it->second.decel * dt)
                                 : it->second.targetSpeed;
        libsumo::Vehicle::setSpeed(it->first, nextSpeed);
        ++it;
    }
}

RawTruth SumoInterface::getVehicleTruth(int id)
{
    std::string vid = "veh" + std::to_string(id);

    auto pos = libsumo::Vehicle::getPosition(vid); // meters
    constexpr double INVALID = -1073741824.0;

    if (pos.x == INVALID || pos.y == INVALID) {
        RawTruth rt{};
        rt.latitude = -1;
        rt.longitude = -1;
        return rt;
    }

    double sim_time = libsumo::Simulation::getTime(); // seconds

    double vx = 0.0;
    double vy = 0.0;

    if (last_pos_.count(id)) {
        double dt = sim_time - last_time_[id];
        if (dt > 1e-6) {
            vx = (pos.x - last_pos_[id].x) / dt;
            vy = (pos.y - last_pos_[id].y) / dt;
        }
    }

    last_pos_[id] = pos;
    last_time_[id] = sim_time;

    // convert XY → lat/lon if you still need that
    auto lonlat = libsumo::Simulation::convertGeo(pos.x, pos.y, false);

    RawTruth rt{};
    rt.latitude  = std::isfinite(lonlat.y) ? lonlat.y : 0.0;
    rt.longitude = std::isfinite(lonlat.x) ? lonlat.x : 0.0;
    rt.vx = std::isfinite(vx) ? vx : 0.0;
    rt.vy = std::isfinite(vy) ? vy : 0.0;

    return rt;
}

bool SumoInterface::vehicleExistsInSumo(const std::string& vID) const {
    return presentVehicleIds.contains(vID);
}
