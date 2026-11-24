// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include "DeterministicTrafficBackend.hpp"

#include <algorithm>
#include <cmath>

DeterministicTrafficBackend::DeterministicTrafficBackend() {
    vehicles = {
            {
                    .id = 0,
                    .x = 0.0,
                    .y = 0.0,
                    .elevation = 0.0,
                    .speed = 10.0,
                    .nominal_speed = 10.0,
                    .heading = 90.0,
                    .active = true
            },
            {
                    .id = 1,
                    .x = 100.0,
                    .y = -50.0,
                    .elevation = 0.0,
                    .speed = 8.0,
                    .nominal_speed = 8.0,
                    .heading = 0.0,
                    .active = true
            }
    };

    current_truths.reserve(vehicles.size());
}

DeterministicTrafficBackend::DeterministicTrafficBackend(const std::vector<VehicleSpec>& specs) {
    for (const auto& spec : specs) {
        vehicles.push_back({
            .id = spec.id,
            .x = spec.x,
            .y = spec.y,
            .elevation = 0.0,
            .speed = spec.speed,
            .nominal_speed = spec.speed,
            .heading = spec.heading,
            .active = true
        });
    }
    current_truths.reserve(vehicles.size());
}

void DeterministicTrafficBackend::advance(std::chrono::milliseconds sim_time) {
    double dt = 0.0;
    if (last_time.has_value()) {
        dt = (sim_time - *last_time).count() / 1000.0;
    }
    last_time = sim_time;

    for (auto& vehicle : vehicles) {
        if (!vehicle.active) {
            continue;
        }

        const double previous_speed = vehicle.speed;
        if (vehicle.braking && dt > 0.0 && vehicle.speed > vehicle.brake_target_speed) {
            vehicle.speed = std::max(vehicle.brake_target_speed, vehicle.speed - vehicle.brake_decel * dt);
        }
        vehicle.acceleration = dt > 0.0 ? (vehicle.speed - previous_speed) / dt : 0.0;

        const double heading_rad = vehicle.heading * M_PI / 180.0;
        vehicle.x += vehicle.speed * std::sin(heading_rad) * dt;
        vehicle.y += vehicle.speed * std::cos(heading_rad) * dt;
    }

    current_truths.clear();
    for (const auto& vehicle : vehicles) {
        if (vehicle.active) {
            current_truths.push_back(makeTruth(vehicle));
        }
    }
}

std::vector<VehicleTruth> DeterministicTrafficBackend::currentVehicles() const {
    return current_truths;
}

BackendCapabilities DeterministicTrafficBackend::capabilities() const {
    return {
            .can_set_speed = true,
            .can_slow_down = true,
            .can_move_vehicle = true,
            .can_change_route = false,
            .is_replay_only = false
    };
}

bool DeterministicTrafficBackend::applyControl(const VehicleControlCommand& command) {
    auto* vehicle = findVehicle(command.vehicle_id);
    if (vehicle == nullptr) {
        return false;
    }

    switch (command.type) {
        case VehicleControlType::SetSpeed:
            vehicle->braking = false;
            vehicle->speed = std::max(0.0, command.target_speed);
            return true;
        case VehicleControlType::SlowDown:
            // Brake toward the target at the requested deceleration (an
            // unspecified deceleration stops immediately, as before).
            if (command.decel > 0.0) {
                vehicle->braking = true;
                vehicle->brake_target_speed = std::max(0.0, command.target_speed);
                vehicle->brake_decel = command.decel;
            }
            else {
                vehicle->braking = false;
                vehicle->speed = std::max(0.0, command.target_speed);
            }
            return true;
        case VehicleControlType::ReleaseSpeedControl:
            vehicle->braking = false;
            vehicle->speed = vehicle->nominal_speed;
            return true;
        case VehicleControlType::MoveTo:
            vehicle->x = command.lane_pos;
            return true;
    }

    return false;
}

VehicleTruth DeterministicTrafficBackend::makeTruth(const DeterministicVehicle& vehicle) const {
    const double origin_lat_rad = ORIGIN_LAT * M_PI / 180.0;
    const double lat = ORIGIN_LAT + (vehicle.y / EARTH_RADIUS) * 180.0 / M_PI;
    const double lon = ORIGIN_LON + (vehicle.x / (EARTH_RADIUS * std::cos(origin_lat_rad))) * 180.0 / M_PI;

    const double heading_rad = vehicle.heading * M_PI / 180.0;

    VehicleTruth truth;
    truth.id = vehicle.id;
    truth.latitude = lat;
    truth.longitude = lon;
    truth.sim_x = vehicle.x;
    truth.sim_y = vehicle.y;
    truth.elevation = vehicle.elevation;
    truth.speed = vehicle.speed;
    truth.heading = vehicle.heading;
    truth.vx = vehicle.speed * std::sin(heading_rad);
    truth.vy = vehicle.speed * std::cos(heading_rad);
    truth.acceleration = vehicle.acceleration;
    truth.active = vehicle.active;
    return truth;
}

DeterministicTrafficBackend::DeterministicVehicle*
DeterministicTrafficBackend::findVehicle(unsigned int id) {
    auto it = std::find_if(
            vehicles.begin(), vehicles.end(),
            [id](const DeterministicVehicle& vehicle) {
                return vehicle.id == id;
            });

    if (it == vehicles.end()) {
        return nullptr;
    }

    return &(*it);
}
