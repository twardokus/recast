// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <libsumo/libsumo.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "Channel.hpp"
#include "DeterministicTrafficBackend.hpp"
#include "SimManager.hpp"
#include "SumoInterface.hpp"
#include "helpers.hpp"

using Catch::Matchers::WithinAbs;

namespace
{
    std::filesystem::path makeTempDir(const std::string& label)
    {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        auto dir = std::filesystem::temp_directory_path() / ("cvdt_test_" + label + "_" + std::to_string(stamp));
        std::filesystem::create_directories(dir);
        return dir;
    }

    std::shared_ptr<SimManager> makeManager(std::uint64_t seed)
    {
        auto manager = std::make_shared<SimManager>();
        manager->set_channel(std::make_shared<Channel>(manager));
        manager->setSeed(seed);
        return manager;
    }

    // Count data rows in the single measurements.csv written under `root`.
    std::size_t countMeasurements(const std::filesystem::path& root)
    {
        for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
            if (entry.path().filename() == "measurements.csv") {
                std::ifstream file(entry.path());
                std::string line;
                std::size_t rows = 0;
                std::getline(file, line); // header
                while (std::getline(file, line)) {
                    if (!line.empty() && line[0] != '#') {
                        rows++;
                    }
                }
                return rows;
            }
        }
        throw std::runtime_error("measurements.csv not found under " + root.string());
    }

    std::size_t runDeterministicAndCountMeasurements(double penetration, double drop_rate)
    {
        auto manager = makeManager(42);
        manager->setV2XPenetration(penetration);
        manager->setMeasurementDropRate(drop_rate);
        manager->set_traffic_backend(std::make_shared<DeterministicTrafficBackend>());
        manager->set_using_deterministic();

        const auto root = makeTempDir("measurements");
        manager->setOutputRoot(root);
        manager->run(std::chrono::milliseconds(3000));

        const auto count = countMeasurements(root);
        std::filesystem::remove_all(root);
        return count;
    }

    // Run the fixture SUMO scenario for `steps` steps and return final positions by vehicle id.
    std::map<unsigned int, std::pair<double, double>> runSumoPositions(std::uint64_t seed, int steps)
    {
        auto sumo = std::make_shared<SumoInterface>(SUMO_FIXTURE_SCENARIO, std::make_shared<SimManager>());
        sumo->setSeed(seed);
        for (int step = 1; step <= steps; ++step) {
            sumo->advance(std::chrono::milliseconds(step));
        }

        std::map<unsigned int, std::pair<double, double>> positions;
        for (const auto& truth : sumo->currentVehicles()) {
            positions[truth.id] = {truth.sim_x, truth.sim_y};
        }
        return positions;
    }
}

// --- Seeded per-entity draws ------------------------------------------------

TEST_CASE("Keyed uniform draws are deterministic and in the unit interval", "[random]")
{
    for (std::uint64_t key = 0; key < 1000; ++key) {
        const double draw = Helpers::keyed_uniform01(7, key);
        REQUIRE(draw >= 0.0);
        REQUIRE(draw < 1.0);
        REQUIRE(draw == Helpers::keyed_uniform01(7, key));
    }
}

TEST_CASE("V2X equipment matches the penetration rate and varies across seeds", "[random][penetration]")
{
    constexpr unsigned int vehicle_count = 20000;
    constexpr double penetration = 0.5;

    auto seed_a = makeManager(1);
    auto seed_b = makeManager(2);
    seed_a->setV2XPenetration(penetration);
    seed_b->setV2XPenetration(penetration);

    std::size_t equipped_a = 0;
    std::size_t equipped_both = 0;
    for (unsigned int id = 0; id < vehicle_count; ++id) {
        const bool a = seed_a->isVehicleV2XEquipped(id);
        const bool b = seed_b->isVehicleV2XEquipped(id);
        equipped_a += a;
        equipped_both += (a && b);
    }

    // Each vehicle is equipped with probability p ...
    REQUIRE_THAT(static_cast<double>(equipped_a) / vehicle_count, WithinAbs(penetration, 0.02));
    // ... independently across seeds, so the overlap is about p^2 rather than p.
    REQUIRE_THAT(static_cast<double>(equipped_both) / vehicle_count, WithinAbs(penetration * penetration, 0.02));
}

TEST_CASE("V2X equipment is stable for a vehicle within a run", "[random][penetration]")
{
    auto manager = makeManager(3);
    manager->setV2XPenetration(0.3);
    for (unsigned int id = 0; id < 500; ++id) {
        REQUIRE(manager->isVehicleV2XEquipped(id) == manager->isVehicleV2XEquipped(id));
    }
}

// --- Penetration and measurement drops are independent ----------------------

TEST_CASE("Penetration and measurement drop rate are validated independently", "[penetration]")
{
    auto manager = makeManager(1);
    manager->setV2XPenetration(0.25);
    manager->setMeasurementDropRate(0.1);
    REQUIRE(manager->getV2XPenetration() == 0.25);
    REQUIRE(manager->getMeasurementDropRate() == 0.1);

    REQUIRE_THROWS_AS(manager->setV2XPenetration(1.5), std::invalid_argument);
    REQUIRE_THROWS_AS(manager->setMeasurementDropRate(-0.1), std::invalid_argument);
}

TEST_CASE("V2X penetration does not drop position measurements", "[penetration]")
{
    const auto full = runDeterministicAndCountMeasurements(1.0, 0.0);
    const auto partial = runDeterministicAndCountMeasurements(0.25, 0.0);

    REQUIRE(full > 0);
    REQUIRE(partial == full);
}

TEST_CASE("Measurement drop rate drops about that fraction of measurements", "[penetration]")
{
    const auto full = runDeterministicAndCountMeasurements(1.0, 0.0);
    const auto dropped = runDeterministicAndCountMeasurements(1.0, 0.5);

    REQUIRE(dropped < full);
    REQUIRE_THAT(static_cast<double>(dropped) / static_cast<double>(full), WithinAbs(0.5, 0.2));
}

// --- SUMO seeding ------------------------------------------------------------

TEST_CASE("SUMO traffic is reproducible for a seed and varies across seeds", "[sumo][seed]")
{
    constexpr int steps = 20000; // 20 s at 1 ms steps

    const auto first = runSumoPositions(1, steps);
    const auto repeat = runSumoPositions(1, steps);
    const auto other = runSumoPositions(2, steps);

    REQUIRE(!first.empty());
    REQUIRE(first == repeat);
    REQUIRE(first != other);
}

TEST_CASE("The SUMO seed cannot change after the simulation starts", "[sumo][seed]")
{
    SumoInterface sumo(SUMO_FIXTURE_SCENARIO, std::make_shared<SimManager>());
    sumo.setSeed(5);
    sumo.advance(std::chrono::milliseconds(1));
    REQUIRE_THROWS_AS(sumo.setSeed(6), std::logic_error);
}

TEST_CASE("A route file can replace the SUMO config's routes", "[sumo][routes]")
{
    auto count_vehicles = [](const std::string& route_file) {
        SumoInterface sumo(SUMO_FIXTURE_SCENARIO, std::make_shared<SimManager>());
        sumo.setSeed(1);
        sumo.setRouteFile(route_file);
        std::set<unsigned int> seen;
        for (int step = 1; step <= 10000; ++step) {
            sumo.advance(std::chrono::milliseconds(step));
            for (const auto& truth : sumo.currentVehicles()) {
                seen.insert(truth.id);
            }
        }
        return seen;
    };

    const auto config_routes = count_vehicles("");
    const auto single = count_vehicles("single_trip.rou.xml");
    REQUIRE(config_routes.size() > 1);
    REQUIRE(single == std::set<unsigned int>{0});

    SumoInterface sumo(SUMO_FIXTURE_SCENARIO, std::make_shared<SimManager>());
    REQUIRE_THROWS_AS(sumo.setRouteFile("missing.rou.xml"), std::invalid_argument);
}

// --- SUMO braking --------------------------------------------------------------

namespace
{
    struct BrakingResult {
        double measured_decel = 0.0;
        double emergency_decel = 0.0;
        int speed_mode_before = 0;
        int speed_mode_after_release = 0;
    };

    // Brake the fastest leader-free vehicle and measure its average deceleration.
    BrakingResult brakeAndMeasure(double requested_decel)
    {
        SumoInterface sumo(SUMO_FIXTURE_SCENARIO, std::make_shared<SimManager>());
        sumo.setSeed(11);

        int step = 0;
        auto advance = [&]() { sumo.advance(std::chrono::milliseconds(++step)); };

        // Let traffic build up, then pick a fast vehicle with no leader nearby
        // so car-following does not force extra braking during the measurement.
        std::string chosen;
        unsigned int chosen_id = 0;
        while (chosen.empty() && step < 120000) {
            advance();
            if (step % 500 != 0) {
                continue;
            }
            for (const auto& truth : sumo.currentVehicles()) {
                const std::string id = "veh" + std::to_string(truth.id);
                if (truth.speed > 12.0 && libsumo::Vehicle::getLeader(id, 150.0).first.empty()) {
                    chosen = id;
                    chosen_id = truth.id;
                    break;
                }
            }
        }
        REQUIRE(!chosen.empty());

        BrakingResult result;
        result.emergency_decel = libsumo::Vehicle::getEmergencyDecel(chosen);
        result.speed_mode_before = libsumo::Vehicle::getSpeedMode(chosen);

        REQUIRE(sumo.applyControl({
            .vehicle_id = chosen_id,
            .type = VehicleControlType::SlowDown,
            .target_speed = 0.0,
            .decel = requested_decel
        }));
        advance(); // command takes effect on this step

        const double v0 = libsumo::Vehicle::getSpeed(chosen);
        constexpr int window_steps = 500; // 0.5 s
        for (int i = 0; i < window_steps; ++i) {
            advance();
        }
        const double v1 = libsumo::Vehicle::getSpeed(chosen);
        result.measured_decel = (v0 - v1) / (window_steps * libsumo::Simulation::getDeltaT());

        REQUIRE(sumo.applyControl({
            .vehicle_id = chosen_id,
            .type = VehicleControlType::ReleaseSpeedControl
        }));
        advance();
        result.speed_mode_after_release = libsumo::Vehicle::getSpeedMode(chosen);
        return result;
    }
}

TEST_CASE("SUMO braking follows the requested deceleration", "[sumo][braking]")
{
    // 3 m/s^2 is below the vehicle type's comfortable decel; 7 m/s^2 is above
    // it but below emergencyDecel. Both must be honored, not clamped.
    for (const double requested : {3.0, 7.0}) {
        const auto result = brakeAndMeasure(requested);
        INFO("requested decel " << requested);
        REQUIRE_THAT(result.measured_decel, WithinAbs(requested, 0.1));
        REQUIRE(result.speed_mode_after_release == result.speed_mode_before);
    }
}

TEST_CASE("SUMO braking is capped at the vehicle's emergency deceleration", "[sumo][braking]")
{
    const auto result = brakeAndMeasure(50.0);
    REQUIRE(result.emergency_decel > 0.0);
    REQUIRE_THAT(result.measured_decel, WithinAbs(result.emergency_decel, 0.1));
}
