// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <set>
#include <utility>
#include <stdexcept>
#include <string>
#include <vector>

#include "Channel.hpp"
#include "DeterministicTrafficBackend.hpp"
#include "SimManager.hpp"
#include "Vehicle.hpp"

using std::chrono::milliseconds;

namespace
{
    std::shared_ptr<SimManager> makeManager()
    {
        auto manager = std::make_shared<SimManager>();
        manager->set_channel(std::make_shared<Channel>(manager));
        return manager;
    }

    // A vehicle whose estimate starts at a known state at t = 0.
    std::shared_ptr<Vehicle> makeVehicle(const std::shared_ptr<SimManager>& manager,
                                         EstimatorMethod method = EstimatorMethod::Kalman)
    {
        auto vehicle = std::make_shared<Vehicle>(manager, milliseconds(0));
        vehicle->setEstimatorMethod(method);
        vehicle->setProcessNoiseQ(1.0);
        vehicle->setTimelineWindow(milliseconds(20000));
        vehicle->setGroundTruth(GroundTruth{.x = 0.0, .y = 0.0, .vx = 10.0, .vy = 2.0});
        vehicle->initializeStateFromTruth();
        vehicle->resetTimeline(milliseconds(0));
        return vehicle;
    }

    Measurement makeMeasurement(milliseconds t, double x, double y)
    {
        Measurement m;
        m.time = t;
        m.z << x, y;
        m.R = Eigen::Matrix2d::Identity() * 4.0;
        return m;
    }

    // Noisy position measurements of a vehicle that accelerates gently, every 100 ms.
    std::vector<Measurement> makeTrack(std::size_t count, unsigned seed)
    {
        std::mt19937 rng(seed);
        std::normal_distribution<double> noise(0.0, 2.0);
        std::vector<Measurement> track;
        for (std::size_t k = 1; k <= count; ++k) {
            const double t = 0.1 * static_cast<double>(k);
            const double x = 10.0 * t + 0.4 * t * t;
            const double y = 2.0 * t - 0.2 * t * t;
            track.push_back(makeMeasurement(milliseconds(100 * k), x + noise(rng), y + noise(rng)));
        }
        return track;
    }

    void requireStatesMatch(const Vehicle& a, const Vehicle& b, double tolerance)
    {
        INFO("state A: " << a.getState().transpose() << "  state B: " << b.getState().transpose());
        REQUIRE((a.getState() - b.getState()).cwiseAbs().maxCoeff() < tolerance);
        REQUIRE((a.getCovariance() - b.getCovariance()).cwiseAbs().maxCoeff() < tolerance);
    }
}

TEST_CASE("Out-of-order measurements give the same estimate as in-order processing", "[timeline]")
{
    const auto track = makeTrack(80, 1);
    const milliseconds final_time(30000);
    const auto final_measurement = makeMeasurement(final_time, 380.0, -120.0);

    for (unsigned trial = 0; trial < 5; ++trial) {
        auto manager = makeManager();
        auto in_order = makeVehicle(manager);
        auto shuffled = makeVehicle(manager);

        // Reference: every measurement arrives immediately, in time order.
        for (const auto& m : track) {
            in_order->applyMeasurementAtTime(m, m.time);
        }
        in_order->applyMeasurementAtTime(final_measurement, final_time);

        // Same measurements with random delays of 0.05-10 s, applied in arrival order.
        std::mt19937 rng(100 + trial);
        std::uniform_int_distribution<int> delay(50, 10000);
        struct Arrival { Measurement m; milliseconds at; };
        std::vector<Arrival> arrivals;
        for (const auto& m : track) {
            arrivals.push_back({m, m.time + milliseconds(delay(rng))});
        }
        std::stable_sort(arrivals.begin(), arrivals.end(),
                         [](const Arrival& a, const Arrival& b) { return a.at < b.at; });
        for (const auto& arrival : arrivals) {
            shuffled->applyMeasurementAtTime(arrival.m, arrival.at);
        }
        shuffled->applyMeasurementAtTime(final_measurement, final_time);

        INFO("trial " << trial);
        requireStatesMatch(*in_order, *shuffled, 1e-6);
        REQUIRE(shuffled->staleMeasurementCount() == 0);
    }
}

TEST_CASE("A late measurement does not discard measurements applied after its observation time", "[timeline]")
{
    // Regression for the old rollback, which erased later history and never
    // re-applied the measurements it contained.
    auto manager = makeManager();
    auto vehicle = makeVehicle(manager);
    auto reference = makeVehicle(manager);

    const auto early = makeMeasurement(milliseconds(1000), 10.0, 2.0);
    const auto late_a = makeMeasurement(milliseconds(2000), 20.0, 4.0);
    const auto late_b = makeMeasurement(milliseconds(3000), 30.0, 6.0);
    const auto final_measurement = makeMeasurement(milliseconds(5000), 50.0, 10.0);

    vehicle->applyMeasurementAtTime(late_a, milliseconds(2000));
    vehicle->applyMeasurementAtTime(late_b, milliseconds(3000));
    vehicle->applyMeasurementAtTime(early, milliseconds(4000)); // arrives 3 s late
    vehicle->applyMeasurementAtTime(final_measurement, milliseconds(5000));

    for (const auto& m : {early, late_a, late_b, final_measurement}) {
        reference->applyMeasurementAtTime(m, m.time);
    }

    requireStatesMatch(*vehicle, *reference, 1e-9);
    REQUIRE(vehicle->timelineMeasurementCount() == 4);
}

TEST_CASE("Replay work and buffer size are counted", "[timeline][cost]")
{
    auto manager = makeManager();
    auto vehicle = makeVehicle(manager);

    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(2000), 20.0, 4.0), milliseconds(2000));
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(3000), 30.0, 6.0), milliseconds(3000));
    REQUIRE(vehicle->replayedUpdateCount() == 0);   // in-order arrivals replay nothing

    // Observed before both buffered measurements, so both are re-applied.
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(1000), 10.0, 2.0), milliseconds(4000));
    REQUIRE(vehicle->replayedUpdateCount() == 2);
    REQUIRE(vehicle->timelinePeakEntries() == 3);
}

TEST_CASE("The compensated KF matches a standard update when there is no delay", "[estimator][compensated]")
{
    auto manager = makeManager();
    auto compensated = makeVehicle(manager, EstimatorMethod::CompensatedKalman);
    auto standard = makeVehicle(manager, EstimatorMethod::Kalman);
    for (auto* v : {compensated.get(), standard.get()}) {
        v->tick(milliseconds(0));
        v->setMeasurement(makeMeasurement(milliseconds(500), 5.2, 0.9));
        v->tick(milliseconds(500));
    }
    requireStatesMatch(*compensated, *standard, 1e-9);
}

TEST_CASE("The compensated KF stays bounded when every measurement is seconds late", "[estimator][compensated]")
{
    auto manager = makeManager();
    auto vehicle = makeVehicle(manager, EstimatorMethod::CompensatedKalman);
    vehicle->setProcessNoiseQ(49.0);
    vehicle->tick(milliseconds(0));

    // 60 s of measurements every 100 ms, each arriving 5 s after it was taken.
    const auto track = makeTrack(600, 11);
    for (std::size_t k = 0; k + 50 < track.size(); ++k) {
        const auto now = track[k + 50].time;
        vehicle->setMeasurement(track[k]);
        vehicle->tick(now);
    }
    const double t = track[track.size() - 51 + 50].time.count() / 1000.0;
    const double true_x = 10.0 * t + 0.4 * t * t;
    const double true_y = 2.0 * t - 0.2 * t * t;
    INFO("estimate " << vehicle->getState().transpose() << " truth " << true_x << ", " << true_y);
    REQUIRE(std::hypot(vehicle->getState()(0) - true_x, vehicle->getState()(1) - true_y) < 50.0);
}

TEST_CASE("Prediction composes exactly: 1 ms ticks equal one replay jump", "[timeline]")
{
    // The tick path predicts every 1 ms; the replay predicts in one jump.
    // With the continuous white-noise model these must agree.
    auto manager = makeManager();
    auto ticked = makeVehicle(manager);
    auto jumped = makeVehicle(manager);

    const auto m = makeMeasurement(milliseconds(100), 1.2, 0.1);
    ticked->applyMeasurementAtTime(m, milliseconds(100));
    for (int t = 101; t <= 2000; ++t) {
        ticked->tick(milliseconds(t));
    }

    jumped->applyMeasurementAtTime(m, milliseconds(2000)); // same measurement, arrives at 2000 ms

    requireStatesMatch(*ticked, *jumped, 1e-6);
}

TEST_CASE("Measurements older than the timeline window are discarded, not misapplied", "[timeline]")
{
    auto manager = makeManager();
    auto vehicle = makeVehicle(manager);
    vehicle->setTimelineWindow(milliseconds(1000));

    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(5000), 50.0, 10.0), milliseconds(5000));
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(6000), 60.0, 12.0), milliseconds(6000));
    const auto state_before = vehicle->getState();

    // Observed at 1 s but arriving at 7 s: older than the 1 s window allows.
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(1000), 999.0, 999.0), milliseconds(7000));

    REQUIRE(vehicle->staleMeasurementCount() == 1);
    REQUIRE(vehicle->getState() == state_before);
}

TEST_CASE("Timeline replay rejects the particle filter", "[timeline]")
{
    auto manager = makeManager();
    auto vehicle = makeVehicle(manager, EstimatorMethod::ParticleFilter);
    REQUIRE_THROWS_AS(
        vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(100), 1.0, 0.2), milliseconds(100)),
        std::logic_error
    );

    auto run_manager = makeManager();
    run_manager->setEstimatorMethod(EstimatorMethod::ParticleFilter, "particle-filter");
    run_manager->set_experiment_vals(0, 1000, true, true);
    run_manager->set_traffic_backend(std::make_shared<DeterministicTrafficBackend>());
    REQUIRE_THROWS_AS(run_manager->run(milliseconds(100)), std::invalid_argument);
}

namespace
{
    std::vector<std::vector<std::string>> readCsvRows(const std::filesystem::path& path)
    {
        std::ifstream file(path);
        std::string line;
        std::getline(file, line); // header
        std::vector<std::vector<std::string>> rows;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#') {
                continue;
            }
            std::vector<std::string> cells;
            std::size_t start = 0;
            for (std::size_t pos; (pos = line.find(',', start)) != std::string::npos; start = pos + 1) {
                cells.push_back(line.substr(start, pos - start));
            }
            cells.push_back(line.substr(start));
            rows.push_back(std::move(cells));
        }
        return rows;
    }

    // Run the deterministic scenario and return
    // (#distinct vehicle/arrival-step pairs with an applied measurement, #estimator rows flagged updated).
    std::pair<std::size_t, std::size_t> countUpdatedRows(bool delayed, bool timeline)
    {
        constexpr int duration_ms = 5000;
        auto manager = makeManager();
        manager->setSeed(9);
        manager->set_experiment_vals(50, 2000, delayed, timeline);
        manager->set_traffic_backend(std::make_shared<DeterministicTrafficBackend>());
        manager->set_using_deterministic();

        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto root = std::filesystem::temp_directory_path() / ("cvdt_nis_" + std::to_string(stamp));
        manager->setOutputRoot(root);
        manager->run(milliseconds(duration_ms));

        std::set<std::pair<std::string, long>> arrival_steps;
        std::size_t updated = 0;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
            if (entry.path().filename() == "measurements.csv") {
                // vehicle_id, observe_time, arrival_time (seconds), ...
                for (const auto& row : readCsvRows(entry.path())) {
                    const long arrival_ms = std::lround(std::stod(row.at(2)) * 1000.0);
                    if (arrival_ms <= duration_ms) {
                        arrival_steps.insert({row.at(0), arrival_ms});
                    }
                }
            }
            if (entry.path().filename() == "kf_results.csv") {
                // time, vehicle_id, ..., updated (column 10), nis
                for (const auto& row : readCsvRows(entry.path())) {
                    updated += row.at(9) == "1";
                }
            }
        }
        std::filesystem::remove_all(root);
        return {arrival_steps.size(), updated};
    }
}

TEST_CASE("Each step with an applied measurement is flagged as an update exactly once", "[timeline][nis]")
{
    SECTION("arrival-order Kalman filter") {
        const auto [arrival_steps, updated] = countUpdatedRows(false, false);
        REQUIRE(arrival_steps > 0);
        REQUIRE(updated == arrival_steps);
    }
    SECTION("timeline replay with delays") {
        const auto [arrival_steps, updated] = countUpdatedRows(true, true);
        REQUIRE(arrival_steps > 0);
        REQUIRE(updated == arrival_steps);
    }
}

TEST_CASE("Finalized history states reflect late measurements", "[timeline][history]")
{
    auto manager = makeManager();
    auto vehicle = makeVehicle(manager);
    vehicle->setTimelineWindow(milliseconds(5000));
    vehicle->setRecordFinalizedStates(true);

    // The 1 s measurement arrives after the 2 s and 3 s ones.
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(2000), 20.0, 4.0), milliseconds(2000));
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(3000), 30.0, 6.0), milliseconds(3000));
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(1000), 10.0, 2.0), milliseconds(4000));
    REQUIRE(vehicle->takeFinalizedStates().empty());

    // At 7.5 s the 1 s and 2 s entries fall out of the 5 s window and become final.
    vehicle->applyMeasurementAtTime(makeMeasurement(milliseconds(7000), 70.0, 14.0), milliseconds(7500));
    const auto pruned = vehicle->takeFinalizedStates();
    REQUIRE(pruned.size() == 2);
    CHECK(pruned[0].time == milliseconds(1000));
    CHECK(pruned[1].time == milliseconds(2000));

    // Final states match a vehicle that saw every measurement in order.
    auto reference = makeVehicle(manager);
    for (const auto& m : {makeMeasurement(milliseconds(1000), 10.0, 2.0),
                          makeMeasurement(milliseconds(2000), 20.0, 4.0)}) {
        reference->applyMeasurementAtTime(m, m.time);
    }
    CHECK(std::abs(pruned[1].x(0) - reference->getState()(0)) < 1e-9);
    CHECK(std::abs(pruned[1].x(1) - reference->getState()(1)) < 1e-9);

    vehicle->finalizeTimeline();
    const auto rest = vehicle->takeFinalizedStates();
    REQUIRE(rest.size() == 2);
    CHECK(rest[0].time == milliseconds(3000));
    CHECK(rest[1].time == milliseconds(7000));
}
