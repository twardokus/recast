// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Channel.hpp"
#include "ChannelModel.hpp"
#include "DeterministicTrafficBackend.hpp"
#include "SimManager.hpp"
#include "driver_behavior.hpp"

using std::chrono::milliseconds;

namespace
{
    using Spec = DeterministicTrafficBackend::VehicleSpec;

    // Two vehicles on perpendicular roads that reach the origin at the same
    // time (t = 8 s) unless one of them reacts.
    std::vector<Spec> intersectionConflict()
    {
        return {
            {.id = 0, .x = -80.0, .y = 0.0, .speed = 10.0, .heading = 90.0},
            {.id = 1, .x = 0.0, .y = -80.0, .speed = 10.0, .heading = 0.0},
        };
    }

    struct RunResult {
        std::map<std::string, std::string> metadata;
        std::filesystem::path dir;

        double number(const std::string& key) const { return std::stod(metadata.at(key)); }
    };

    struct RunOptions {
        std::vector<Spec> vehicles = intersectionConflict();
        bool reactive = true;
        std::shared_ptr<ChannelModel> channel_model = std::make_shared<IdealChannelModel>();
        ReactionModel reaction_model = ReactionModel::Fixed;
        double penetration = 1.0;
        double ignore_chance = 0.0;
        bool jam_everything = false;
        int duration_ms = 12000;
        std::shared_ptr<TrafficBackend> backend;
        std::vector<unsigned int> non_responsive;
    };

    std::map<std::string, std::string> readMetadata(const std::filesystem::path& file)
    {
        std::map<std::string, std::string> values;
        std::ifstream in(file);
        std::string line;
        std::getline(in, line);
        while (std::getline(in, line)) {
            const auto comma = line.find(',');
            if (comma != std::string::npos) {
                values[line.substr(0, comma)] = line.substr(comma + 1);
            }
        }
        return values;
    }

    RunResult runScenario(const RunOptions& options)
    {
        auto manager = std::make_shared<SimManager>();
        auto channel = std::make_shared<Channel>(manager);
        channel->setChannelModel(options.channel_model);
        manager->set_channel(channel);
        manager->setSeed(21);
        manager->setReactiveV2X(options.reactive);
        manager->setReactionModel(options.reaction_model);
        manager->setV2XPenetration(options.penetration);
        manager->setWarningIgnoreChance(options.ignore_chance);
        for (const auto id : options.non_responsive) {
            manager->addNonResponsiveVehicle(id);
        }
        if (options.jam_everything) {
            manager->configureJammingAttack(milliseconds(0), milliseconds(options.duration_ms + 1000), 1.0, -1, 5);
        }
        manager->set_traffic_backend(options.backend
                                     ? options.backend
                                     : std::make_shared<DeterministicTrafficBackend>(options.vehicles));
        manager->set_using_deterministic();

        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto root = std::filesystem::temp_directory_path() / ("cvdt_alert_" + std::to_string(stamp));
        manager->setOutputRoot(root);
        manager->run(milliseconds(options.duration_ms));

        RunResult result;
        for (const auto& entry : std::filesystem::directory_iterator(root)) {
            result.dir = entry.path();
        }
        result.metadata = readMetadata(result.dir / "metadata.csv");
        return result;
    }
}

// --- Driver reaction model ----------------------------------------------------

TEST_CASE("Seeded drivers draw reproducible, independent reaction times", "[driver]")
{
    using namespace driver_behavior;
    auto delay = [](std::uint64_t seed) {
        driver d(30, alcohol_level::sober, drowsiness::rested, phone_use::none, seed);
        d.notify_warning(0.0);
        return d.get_reaction_delay();
    };

    REQUIRE(delay(1) == delay(1));
    REQUIRE(delay(1) != delay(2));
}

TEST_CASE("The reaction distribution can be configured per driver", "[driver]")
{
    using namespace driver_behavior;
    reaction_distribution fixed_one_second{.log_mean = 0.0, .log_std = 0.0, .min_seconds = 1.0, .max_seconds = 1.0};
    driver d(25, alcohol_level::sober, drowsiness::rested, phone_use::none, 3, fixed_one_second);
    d.notify_warning(10.0);
    REQUIRE(d.get_reaction_delay() == 1.0);
    REQUIRE_FALSE(d.can_brake(10.9));
    REQUIRE(d.can_brake(11.0));

    driver ignorer(25, alcohol_level::sober, drowsiness::rested, phone_use::none, 3, {}, 1.0);
    ignorer.notify_warning(0.0);
    REQUIRE(ignorer.get_state() == driver_state::ignoring);
    REQUIRE_FALSE(ignorer.can_brake(100.0));
}

// --- Alerts come only from received BSMs --------------------------------------------

TEST_CASE("Responsive drivers avoid an intersection conflict using received BSMs", "[alerts]")
{
    const auto non_responsive = runScenario({.reactive = false});
    const auto responsive = runScenario({});

    // Without a response the vehicles meet at the intersection.
    REQUIRE(non_responsive.number("min_vehicle_distance_m") < 2.0);
    REQUIRE(non_responsive.number("alerts_issued") == 0);

    // With V2V alerts, they are warned, brake, and keep their distance.
    REQUIRE(responsive.number("alerts_issued") >= 1);
    REQUIRE(responsive.number("alert_brakes") >= 1);
    REQUIRE(responsive.number("min_vehicle_distance_m") > 10.0);
}

TEST_CASE("Jamming every packet removes the V2V benefit", "[alerts][jamming]")
{
    const auto jammed = runScenario({.jam_everything = true});
    REQUIRE(jammed.number("alerts_issued") == 0);
    REQUIRE(jammed.number("alert_brakes") == 0);
    REQUIRE(jammed.number("min_vehicle_distance_m") < 2.0);
}

TEST_CASE("Vehicles without V2X get no alerts", "[alerts][penetration]")
{
    const auto unequipped = runScenario({.penetration = 0.0});
    REQUIRE(unequipped.number("alerts_issued") == 0);
    REQUIRE(unequipped.number("min_vehicle_distance_m") < 2.0);

    // Unequipped links are not reported as jamming.
    std::ifstream events(unequipped.dir / "channel_events.csv");
    std::string line;
    std::getline(events, line);
    std::size_t rows = 0;
    while (std::getline(events, line)) {
        rows++;
        REQUIRE(line.find(",0,0,") != std::string::npos);        // delivered=0, jammed=0
        REQUIRE(line.find("unequipped") != std::string::npos);
    }
    REQUIRE(rows > 0);
}

TEST_CASE("A non-responsive vehicle never acts on warnings, but others still can", "[alerts]")
{
    const auto result = runScenario({.non_responsive = {1}});
    REQUIRE(result.number("alert_brakes") >= 1);

    std::ifstream events(result.dir / "alert_events.csv");
    std::string line;
    std::getline(events, line);
    while (std::getline(events, line)) {
        // ego_id is the second column; vehicle 1 must never be the warned ego.
        const auto first = line.find(',');
        const auto second = line.find(',', first + 1);
        REQUIRE(line.substr(first + 1, second - first - 1) != "1");
    }
    REQUIRE(result.number("min_vehicle_distance_m") > 10.0);
}

TEST_CASE("Drivers who ignore warnings do not brake", "[alerts][driver]")
{
    const auto ignoring = runScenario({.reaction_model = ReactionModel::Human, .ignore_chance = 1.0});
    REQUIRE(ignoring.number("alerts_ignored") >= 1);
    REQUIRE(ignoring.number("alert_brakes") == 0);
}

TEST_CASE("The human reaction model delays braking after the warning", "[alerts][driver]")
{
    const auto human = runScenario({.reaction_model = ReactionModel::Human});
    REQUIRE(human.number("alert_brakes") >= 1);

    // The first brake follows the first warning by at least the 0.5 s minimum reaction time.
    std::ifstream events(human.dir / "alert_events.csv");
    std::string line;
    std::getline(events, line);
    double warned_at = -1.0;
    double braked_at = -1.0;
    while (std::getline(events, line) && braked_at < 0.0) {
        const double time = std::stod(line.substr(0, line.find(',')));
        if (line.find(",warned,") != std::string::npos && warned_at < 0.0) warned_at = time;
        if (line.find(",brake,") != std::string::npos && warned_at >= 0.0) braked_at = time;
    }
    REQUIRE(warned_at >= 0.0);
    REQUIRE(braked_at - warned_at >= 0.5);
}

// --- Safety metrics ----------------------------------------------------------------

TEST_CASE("Hard braking is counted as emergency braking, gentle braking is not", "[metrics]")
{
    auto run_with_brake = [](double decel) {
        auto manager = std::make_shared<SimManager>();
        manager->set_channel(std::make_shared<Channel>(manager));
        manager->setSeed(4);
        manager->setScenarioBrake(0, milliseconds(1000), 0.0, decel);
        manager->set_traffic_backend(std::make_shared<DeterministicTrafficBackend>());
        manager->set_using_deterministic();
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto root = std::filesystem::temp_directory_path() / ("cvdt_ebrake_" + std::to_string(stamp));
        manager->setOutputRoot(root);
        manager->run(milliseconds(5000));
        for (const auto& entry : std::filesystem::directory_iterator(root)) {
            return readMetadata(entry.path() / "metadata.csv");
        }
        return std::map<std::string, std::string>{};
    };

    // Default threshold: 80% of the 9 m/s^2 emergency deceleration.
    REQUIRE(run_with_brake(9.0).at("emergency_brake_events") == "1");
    REQUIRE(run_with_brake(3.0).at("emergency_brake_events") == "0");
}

namespace
{
    // Reports a collision between vehicles 0 and 1 during two separate windows.
    class CollidingBackend : public DeterministicTrafficBackend {
    public:
        void advance(milliseconds sim_time) override {
            DeterministicTrafficBackend::advance(sim_time);
            now = sim_time;
        }
        std::vector<CollisionEvent> collisionsThisStep() const override {
            const auto t = now.count();
            if ((t >= 1000 && t < 1500) || (t >= 3000 && t < 3100)) {
                return {CollisionEvent{.collider_id = 0, .victim_id = 1, .type = "collision"}};
            }
            return {};
        }
    private:
        milliseconds now{0};
    };
}

TEST_CASE("A collision reported over several steps is counted once", "[metrics]")
{
    const auto result = runScenario({.reactive = false, .duration_ms = 4000,
                                     .backend = std::make_shared<CollidingBackend>()});
    REQUIRE(result.number("collisions") == 2);
}

// --- Estimator stress options ---------------------------------------------------

TEST_CASE("Student-t measurement noise needs more than 2 degrees of freedom", "[estimator][noise]")
{
    SimManager manager;
    REQUIRE_THROWS_AS(manager.setMeasurementNoiseStudentT(2.0), std::invalid_argument);
    REQUIRE_NOTHROW(manager.setMeasurementNoiseStudentT(3.0));
    REQUIRE_NOTHROW(manager.setMeasurementNoiseStudentT(0.0));   // Gaussian
}

TEST_CASE("Random maneuvers brake vehicles and are recorded", "[estimator][maneuver]")
{
    auto run = [](double rate) {
        auto manager = std::make_shared<SimManager>();
        manager->set_channel(std::make_shared<Channel>(manager));
        manager->setSeed(9);
        manager->setMeasurementNoiseStudentT(4.0);
        manager->setRandomManeuvers(rate, 6.0, 1.0);
        manager->set_traffic_backend(std::make_shared<DeterministicTrafficBackend>(intersectionConflict()));
        manager->set_using_deterministic();
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto root = std::filesystem::temp_directory_path() / ("cvdt_maneuver_" + std::to_string(stamp));
        manager->setOutputRoot(root);
        manager->run(milliseconds(6000));
        for (const auto& entry : std::filesystem::directory_iterator(root)) {
            return readMetadata(entry.path() / "metadata.csv");
        }
        return std::map<std::string, std::string>{};
    };

    const auto none = run(0.0);
    const auto frequent = run(30.0);   // ~3 expected events per vehicle in 6 s
    REQUIRE(none.at("maneuver_events") == "0");
    REQUIRE(std::stoi(frequent.at("maneuver_events")) >= 1);
    REQUIRE(frequent.at("measurement_noise_dist") == "student_t");
    REQUIRE(std::stod(frequent.at("estimator_cpu_s")) > 0.0);
    REQUIRE(std::stod(frequent.at("peak_rss_mb")) > 0.0);
}
