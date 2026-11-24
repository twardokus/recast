// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_SUMOINTERFACE_H
#define CV_DT_SUMOINTERFACE_H

#include <chrono>
#include <libsumo/libsumo.h>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "TrafficBackend.hpp"
#include "Vehicle.hpp"

class SimManager;

/**
 * @file SumoInterface.hpp
 * @brief Interface between the simulation framework and the SUMO traffic simulator.
 *
 * This class wraps the libsumo API and exposes a Tickable interface so that
 * the SUMO simulation advances in lockstep with the SimManager.
 *
 * Responsibilities include:
 *  - Advancing the SUMO simulation
 *  - Synchronizing vehicle states with the digital twin
 *  - Applying control commands to SUMO vehicles
 *  - Extracting ground truth state information for use by vehicles and filters
 */

/**
 * @brief Structure describing desired control actions for a SUMO vehicle.
 *
 * These commands are queued and applied to SUMO vehicles during the
 * simulation tick. Fields can be selectively enabled to modify only
 * specific aspects of the vehicle state.
 */
struct DesiredVehicleControl {

    /// Target vehicle speed (m/s). A value < 0 indicates no speed change.
    double targetSpeed = -1;

    /// Whether to brake toward targetSpeed at a fixed deceleration instead of setting speed immediately.
    bool doSlowDown = false;

    /// Requested braking deceleration (m/s^2) when doSlowDown is set.
    double decel = 0.0;

    /// Whether to reposition the vehicle using SUMO's moveTo command.
    bool doMoveTo = false;

    /// Edge ID where the vehicle should be moved (if doMoveTo is true).
    std::string edgeID;

    /// Lane position for moveTo command.
    double lanePos = 0.0;

    /// Whether to release manual speed control back to SUMO.
    bool releaseSpeedControl = false;
};


/**
 * @brief Interface for interacting with the SUMO traffic simulator.
 *
 * The SumoInterface connects the digital twin simulation with SUMO via
 * the libsumo API. It is responsible for advancing the SUMO simulation
 * and synchronizing vehicle state with the SimManager.
 *
 * The interface also allows control commands (e.g., speed changes,
 * repositioning, braking control) to be issued to SUMO vehicles.
 */
class SumoInterface : public TrafficBackend {

public:

    /**
     * @brief Default constructor disabled.
     *
     * A SumoInterface must be associated with a SimManager instance.
     */
    SumoInterface() = delete;

    /**
     * @brief Construct a SUMO interface.
     *
     * Initializes the SUMO simulation using the specified configuration
     * file and associates the interface with a SimManager instance.
     *
     * @param path_to_sumo_config_file Path to the SUMO `.sumocfg` configuration file.
     * @param sm Shared pointer to the SimManager controlling the simulation.
     * @param use_gui If true, launches SUMO with the graphical interface.
     */
    SumoInterface(const std::string& path_to_sumo_config_file,
                  std::shared_ptr<SimManager> sm,
                  bool use_gui = false);

    /**
     * @brief Destructor.
     *
     * Cleans up libsumo resources and terminates the SUMO connection.
     */
    ~SumoInterface() override;

    /**
     * @brief Seed SUMO's random number generation.
     *
     * SUMO is started lazily on the first advance(), so this must be called
     * before then. The value is reduced modulo 2^31-1 to fit SUMO's --seed.
     * Without a seed, SUMO uses its built-in default seed.
     *
     * @throws std::logic_error if the simulation has already started.
     */
    void setSeed(std::uint64_t seed) override;

    /**
     * @brief Run metadata: the seed passed to SUMO.
     */
    [[nodiscard]] std::vector<std::pair<std::string, std::string>> metadata() const override;

    [[nodiscard]] std::vector<CollisionEvent> collisionsThisStep() const override { return stepCollisions; }

    /**
     * @brief Default car-following model for vehicle types that do not set one
     * (SUMO's --default.carfollowmodel, e.g. "Krauss", "IDM", "W99").
     * Empty keeps SUMO's default. Must be set before the simulation starts.
     */
    void setCarFollowingModel(const std::string& model);

    /**
     * @brief Route file to use instead of the one in the SUMO config (SUMO's
     * --route-files), resolved relative to the config file's directory, e.g. a
     * background-density variant from scripts/scale_background_traffic.py.
     * Empty keeps the config's routes. Must be set before the simulation starts.
     */
    void setRouteFile(const std::string& route_file);

    /**
     * @brief SUMO --collision.action (none, warn, teleport, remove). Empty keeps
     * the scenario/SUMO default. Must be set before the simulation starts.
     */
    void setCollisionAction(const std::string& action);

    /**
     * @brief Whether SUMO checks for collisions inside junctions (crossing
     * crashes are only detected with this enabled). Default: true.
     */
    void setCollisionCheckJunctions(bool enabled);

    /**
     * @brief Advance the SUMO simulation by one timestep.
     *
     * Called by the SimManager during each simulation update.
     *
     * Responsibilities include:
     *  - Advancing the SUMO simulation clock
     *  - Updating vehicle state caches
     *  - Applying queued control commands
     *
     * @param sim_time Current simulation time in milliseconds.
     */
    void advance(std::chrono::milliseconds sim_time) override;

    [[nodiscard]] std::vector<VehicleTruth> currentVehicles() const override;

    [[nodiscard]] BackendCapabilities capabilities() const override;

    bool applyControl(const VehicleControlCommand& command) override;

    void addUnsafeVehicle(unsigned int vehicle_id);

    /**
     * @brief Apply queued vehicle control commands.
     *
     * Commands stored in the pending control map are sent to SUMO
     * using the libsumo API. After execution, commands are cleared.
     */
    void applyControlCommands();

    /**
     * @brief Set the target speed of a SUMO vehicle.
     *
     * This command is stored and applied during the next simulation tick.
     *
     * @param vid Vehicle identifier.
     * @param speed Desired vehicle speed (m/s).
     */
    void setVehicleSpeed(unsigned int vid, double speed);

    /**
     * @brief Brake a vehicle toward a target speed at a fixed deceleration.
     *
     * Applied during the next simulation tick. The speed is then reduced by
     * decel * dt every step until target_speed is reached, and held there
     * until releaseSpeedControl() is called. The deceleration is capped at the
     * vehicle type's emergencyDecel.
     *
     * @param vid Vehicle identifier.
     * @param decel Deceleration to apply (m/s^2).
     * @param target_speed Speed to brake to and hold (m/s).
     */
    void startBraking(unsigned int vid, double decel, double target_speed = 0.0);

    /**
     * @brief Return a vehicle's speed control to SUMO's car-following model.
     *
     * @param vid Vehicle identifier.
     */
    void releaseSpeedControl(unsigned int vid);

    /**
     * @brief Retrieve ground truth state for a vehicle.
     *
     * Extracts the current state of a vehicle from SUMO and converts
     * it into the simulation's RawTruth representation.
     *
     * @param id Vehicle identifier.
     * @return RawTruth structure containing position, velocity, etc.
     */
    RawTruth getVehicleTruth(int id);

    /**
     * @brief Cache storing last known SUMO vehicle positions.
     *
     * Used to compute velocity estimates between simulation steps.
     */
    std::unordered_map<int, libsumo::TraCIPosition> last_pos_;

    /**
     * @brief Cache storing last update time for each vehicle.
     */
    std::unordered_map<int, double> last_time_;

    [[nodiscard]] bool vehicleExistsInSumo(const std::string& vID) const;

private:

    /// Path to the SUMO configuration file (.sumocfg)
    std::string configFilePath;

    /// Whether to launch sumo-gui instead of sumo
    bool useGui = false;

    /// Whether libsumo has been started
    bool started = false;

    /// Seed passed to SUMO; unset means SUMO's default seed
    std::optional<int> sumoSeed;

    std::string carFollowingModel;
    std::string routeFile;
    std::string collisionAction;
    bool collisionCheckJunctions = true;

    /// Collisions reported during the last step
    std::vector<CollisionEvent> stepCollisions;

    /// Emergency deceleration per vehicle, queried once when it first appears
    std::unordered_map<std::string, double> emergencyDecelCache;

    /// SUMO vehicle IDs present after the most recent step
    std::unordered_set<std::string> presentVehicleIds;

    /// A vehicle currently braking under digital-twin control.
    struct BrakingControl {
        double targetSpeed = 0.0;
        double decel = 0.0;
        int originalSpeedMode = 31;
    };

    /// Vehicles currently braking, keyed by SUMO vehicle ID
    std::unordered_map<std::string, BrakingControl> activeBraking;

    /// Start libsumo with the configured scenario and seed (idempotent).
    void start();

    /// Register a braking command for immediate effect.
    void beginBrakingNow(const std::string& vehID, double requestedDecel, double targetSpeed);

    /// Advance every active braking ramp by one simulation step.
    void applyActiveBraking();

    /// Associated simulation manager
    std::shared_ptr<SimManager> simManager = nullptr;

    /**
     * @brief Pending vehicle control commands.
     *
     * Maps vehicle identifiers to control instructions that will
     * be applied during the next simulation step.
     */
    std::unordered_map<std::string, DesiredVehicleControl> pending;

    std::unordered_set<unsigned int> unsafe_speed_mode_vehicle_ids;
    std::unordered_set<unsigned int> unsafe_speed_mode_applied;

    /**
     * @brief Cache storing most recent ground truth data for vehicles.
     *
     * This avoids repeated SUMO API queries within the same simulation step.
     */
    std::unordered_map<uint32_t, GroundTruth> vehicle_truth_cache;

    std::vector<VehicleTruth> current_truths;
};

#endif //CV_DT_SUMOINTERFACE_H
