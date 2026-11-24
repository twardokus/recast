// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_SIMMANAGER_HPP
#define CV_DT_SIMMANAGER_HPP

#include <chrono>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <tuple>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "Tickable.hpp"
#include "Channel.hpp"
#include "CsvLog.hpp"
#include "TrafficBackend.hpp"
#include "Vehicle.hpp"
#include "driver_behavior.hpp"
#include "wisp_dt_bridge.hpp"

// Include macOS / POSIX networking libraries for sockets
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

class Vehicle;
class Channel;

/**
 * @brief Structure representing a delayed measurement.
 *
 * Used when simulating delayed sensor or communication measurements.
 * A measurement generated at one simulation time may be delivered
 * to the vehicle later to emulate network or processing latency.
 */
struct DelayedMeasurement
{
    /// Vehicle associated with the measurement
    std::shared_ptr<Vehicle> vehicle;

    /// Measurement data
    Measurement meas;

    /// Simulation time when the measurement should arrive
    std::chrono::milliseconds arrival_time;
};

struct MeasurementLogEntry
{
    unsigned int vehicle_id = 0;
    std::chrono::milliseconds observe_time{0};
    std::chrono::milliseconds arrival_time{0};
    double z_x = 0.0;
    double z_y = 0.0;
    double r_xx = 0.0;
    double r_yy = 0.0;
    bool delayed = false;
};

struct TrajectoryLogEntry
{
    double time = 0.0;
    unsigned int vehicle_id = 0;
    double latitude = 0.0;
    double longitude = 0.0;
    double sim_x = 0.0;
    double sim_y = 0.0;
    std::string edge_id;
    std::string lane_id;
    int lane_index = -1;
    double lane_pos = 0.0;
    double local_x = 0.0;
    double local_y = 0.0;
    double speed = 0.0;
    double heading = 0.0;
    double true_vx = 0.0;
    double true_vy = 0.0;
    double est_x = 0.0;
    double est_y = 0.0;
    double est_vx = 0.0;
    double est_vy = 0.0;
    bool updated = false;
};

struct ControlEventLogEntry
{
    double time = 0.0;
    unsigned int vehicle_id = 0;
    std::string type;
    double target_speed = -1.0;
    double decel = 0.0;
    double duration_seconds = 0.0;
    std::string edge_id;
    double lane_pos = 0.0;
    bool successful = false;
};

struct AttackEventLogEntry
{
    double time = 0.0;
    std::string type;
    unsigned int sender_id = 0;
    unsigned int receiver_id = 0;
    bool affected = false;
    std::string detail;
};

/**
 * @brief One applied position measurement and its normalized innovation squared.
 */
struct NisEventLogEntry
{
    double time = 0.0;
    unsigned int vehicle_id = 0;
    double nis = 0.0;
    double pos_error = 0.0;
};

/// One reconstructed-history state: a timeline posterior after it left the window.
struct HistoryLogEntry
{
    double time = 0.0;
    unsigned int vehicle_id = 0;
    double est_x = 0.0;
    double est_y = 0.0;
    double est_vx = 0.0;
    double est_vy = 0.0;
};

/// Where responsive drivers get their information about other vehicles.
enum class AlertSource {
    /// Simulator ground truth with lane topology (legacy oracle; ignores the channel)
    GroundTruth,
    /// Only the BSMs a vehicle has actually received (default)
    Bsm
};

/// How long a warned driver takes to start braking.
enum class ReactionModel {
    /// Constant delay (--reactive-reaction-delay)
    Fixed,
    /// Sampled per warning from driver_behavior.hpp
    Human
};

/// How hard a responding driver brakes.
enum class BrakingPolicy {
    /// Constant deceleration per threat type (--reactive-lane-decel / --reactive-crossing-decel)
    Fixed,
    /// Deceleration needed to avoid the conflict, bounded by comfortable and emergency limits
    Required
};

struct AlertLogEntry
{
    double time = 0.0;
    unsigned int ego_id = 0;
    unsigned int other_id = 0;
    std::string kind;   // forward or crossing
    std::string event;  // warned, ignored, brake, escalate, release
    double time_to_conflict_s = -1.0;
    double dca_m = -1.0;
    double decel = 0.0;
    double bsm_age_s = -1.0;
};

struct EmergencyBrakeLogEntry
{
    double time = 0.0;
    unsigned int vehicle_id = 0;
    double acceleration = 0.0;
    double threshold = 0.0;
};

struct CollisionLogEntry
{
    double time = 0.0;
    unsigned int collider_id = 0;
    unsigned int victim_id = 0;
    std::string type;
    std::string lane;
    double collider_speed = 0.0;
    double victim_speed = 0.0;
};

struct SafetyEventLogEntry
{
    double time = 0.0;
    unsigned int ego_id = 0;
    unsigned int other_id = 0;
    std::string relation;
    double distance_m = 0.0;
    double ttc_s = -1.0;
    double tca_s = -1.0;
    double dca_m = -1.0;
    double closing_speed_mps = 0.0;
    double crossing_angle_deg = 0.0;
    bool same_lane = false;
    bool hazard = false;
    bool communication_available = true;
};

/**
 * @brief Central controller for the digital twin simulation.
 *
 * The SimManager is responsible for:
 *
 * - Maintaining simulation time
 * - Managing vehicles and simulation components
 * - Running the main simulation loop
 * - Handling communication channels
 * - Interfacing with external simulators (SUMO, uniD)
 * - Managing Unity visualization connections
 * - Logging and experiment result generation
 * - Managing measurement noise, delays, and Kalman filter experiments
 *
 * All components that require periodic updates implement the
 * `Tickable` interface and are driven by the SimManager.
 */
class SimManager : public std::enable_shared_from_this<SimManager> {

public:

    /**
     * @brief Default constructor.
     *
     * Initializes simulation time, delay parameters, and disables
     * optional subsystems such as Unity networking.
     */
    SimManager();

    /**
     * @brief Construct a SimManager configured for Unity networking.
     *
     * @param server_address Address of the Unity server.
     * @param server_port_number TCP port used for the connection.
     */
    SimManager(std::string server_address, const int server_port_number);

    /**
     * @brief configure experimental parameters
     *
     * @param _delay_min_ms Minimum measurement delay
     * @param _delay_max_ms Maximum measurement delay
     * @param _use_measurement_delay Toggle use of delayed measurements
     * @param _use_timeline_kf Toggle timeline-correct KF approach
     */
    void set_experiment_vals(unsigned int _delay_min_ms,
                             unsigned int _delay_max_ms,
                             bool _use_measurement_delay,
                             bool _use_timeline_kf);

    /**
     * @brief Helper for constructors to initialize universal values
     */
    void initialize_common_values();

    /**
     * @brief Destructor.
     */
    ~SimManager() = default;

    /**
     * @brief Add a vehicle to the simulation.
     *
     * @param v Shared pointer to the vehicle instance.
     */
    void add_vehicle(std::shared_ptr<Vehicle> v);

    void set_traffic_backend(std::shared_ptr<TrafficBackend> backend);

    /**
     * @brief Run the simulation.
     *
     * Executes the main simulation loop for the specified duration.
     *
     * @param duration Simulation duration in milliseconds.
     */
    void run(std::chrono::milliseconds duration);

    /**
     * @brief Assign a communication channel to the simulation.
     *
     * @param ch Shared pointer to the Channel instance.
     */
    void set_channel(std::shared_ptr<Channel> ch);

    /**
     * @brief Retrieve the channel instance.
     *
     * @return Shared pointer to the communication channel.
     */
    std::shared_ptr<Channel> get_channel();

    /**
     * @brief Retrieve a list of all vehicles.
     */
    [[nodiscard]] std::vector<std::shared_ptr<Vehicle>> getVehicles() const;

    /**
     * @brief Get the current simulation time.
     *
     * @return Simulation time in milliseconds.
     */
    [[nodiscard]] std::chrono::milliseconds get_sim_time() const;

    /**
     * @brief Enable verbose logging.
     *
     * Generates detailed log output (may produce very large log files).
     */
    void enableVerboseLogging();

    /**
     * @brief Check whether verbose logging is enabled.
     *
     * @return True if verbose logging is enabled.
     */
    bool verbose() const;

    /**
     * @brief Configure the simulation to use SUMO.
     */
    void set_using_sumo();

    /**
     * @brief Configure the simulation to use the uniD dataset.
     */
    void set_using_uniD();

    void set_using_deterministic();

    /**
     * @brief Get a mutable reference to the vehicle container.
     */
    std::vector<std::shared_ptr<Vehicle>>& get_vehicles_ref();

    bool requestTrafficControl(const VehicleControlCommand& command);

    /**
     * @brief Check whether Unity visualization is enabled.
     */
    bool get_using_unity() { return this->using_unity; }

    /**
     * @brief Finalize simulation logs.
     */
    void finalizeLogs();

    /**
     * @brief Open the streaming CSV logs in the results directory.
     *
     * Rows are written as they are produced so memory use does not grow
     * with run length or with the number of vehicle pairs.
     */
    void openLogs();

    /**
     * @brief Only vehicle pairs within this distance (or flagged as hazards) are
     * written to safety_events.csv. Aggregate safety metrics still use all pairs.
     */
    void setSafetyLogRange(double meters);

    /**
     * @brief Enable or disable channel_events.csv (one row per link per BSM).
     *
     * The file grows with vehicles^2; aggregate delivery counts are always
     * written to metadata.csv regardless.
     */
    void setChannelEventLogging(bool enabled);

    /**
     * @brief Enable history_estimates.csv: the final timeline posterior at each
     * measurement time (timeline KF only), for scoring the reconstructed history.
     */
    void setHistoryLogging(bool enabled);

    /**
     * @brief Initialize the experiment results directory.
     */
    void initializeResultsDirectory();

    /**
     * @brief Get the path of the results directory.
     */
    std::filesystem::path getResultsDir() const { return results_dir; }

    /**
     * @brief Write experiment metadata to CSV.
     */
    void writeMetadataCSV() const;

    /**
     * @brief Flag controlling the timeline Kalman filter experiment.
     */
    bool use_timeline_kf = true;

    /**
     * @brief Enable or disable timeline Kalman filtering.
     */
    void setUseTimelineKF(bool val) { use_timeline_kf = val; }

    /**
     * @brief Enable reactive V2X vehicle behavior.
     *
     * When enabled, vehicles may change their motion in response to
     * received V2X messages (e.g., slowing down when another vehicle
     * is nearby). This is primarily used to demonstrate digital-twin
     * responsiveness versus deterministic replay.
     */
    void enableReactiveV2X();

    void setReactiveV2X(bool enabled);

    /**
     * @brief Check whether reactive V2X behavior is enabled.
     */
    bool reactiveV2XEnabled() const;

    bool useLegacyVehicleReactiveV2X() const;

    /**
     * @brief Emit a one-shot visualization that a vehicle is entering a stop/yield state.
     */
    void emitStoppingVisualization(unsigned int vehicle_id, double duration_seconds = 3.0);

    /**
     * @brief configure whether to use Unity
     *
     * @param _using_unity  Toggle connection with Unity engine
     * @param server_address Server address (defaults to 127.0.0.1)
     * @param server_port_number Server port (defaults to 6000
     */
    void set_using_unity(bool _using_unity,
                         std::string server_address = "127.0.0.1",
                         const int server_port_number = 6001);

    void setSeed(uint64_t seed);

    [[nodiscard]] std::chrono::milliseconds nextInitialBsmOffset();

    void setMeasurementNoiseStd(double stddev_meters);

    /**
     * @brief Draw position measurement noise from a Gaussian (dof <= 0) or a
     * Student-t with @p dof > 2 degrees of freedom, scaled to the same standard
     * deviation. The filter's R stays sigma^2 I either way, so Student-t noise
     * tests heavier-tailed errors than the filter assumes.
     */
    void setMeasurementNoiseStudentT(double dof);

    /**
     * @brief Random sudden braking: each vehicle starts a maneuver as a Poisson
     * process with @p rate_per_minute, braking at @p decel for @p duration_s
     * (or until stopped), then releasing speed control. Rate 0 disables.
     * Intended for estimator stress tests; maneuvers bypass the V2V response logic.
     */
    void setRandomManeuvers(double rate_per_minute, double decel, double duration_s);

    /// Override the measurement timeline window (default: max delay plus 1 s).
    void setTimelineWindowOverride(std::chrono::milliseconds window);

    /**
     * @brief Set the fraction of vehicles equipped with V2X.
     *
     * Equipment is drawn once per vehicle from the run seed, so the equipped
     * set is stable within a run and independent across seeds.
     *
     * @param penetration Fraction in [0, 1].
     */
    void setV2XPenetration(double penetration);

    [[nodiscard]] double getV2XPenetration() const { return v2x_penetration; }

    /**
     * @brief Set the probability that each position measurement is dropped.
     *
     * Independent of V2X penetration.
     *
     * @param drop_rate Probability in [0, 1].
     */
    void setMeasurementDropRate(double drop_rate);

    [[nodiscard]] double getMeasurementDropRate() const { return measurement_drop_rate; }

    void setMeasurementInterval(std::chrono::milliseconds interval);

    void setTrajectoryLogInterval(std::chrono::milliseconds interval);

    void setStateLogInterval(std::chrono::milliseconds interval);

    void setProcessNoiseQ(double q);

    void setReactiveReactionDelay(std::chrono::milliseconds delay);

    void setReactiveSameLaneTTCThreshold(double threshold_seconds);

    void setReactiveCrossingTCAHorizon(double horizon_seconds);

    void setReactiveCrossingDCAThreshold(double threshold_meters);

    void setReactiveLaneBrakeDecel(double decel_mps2);

    void setReactiveCrossingBrakeDecel(double decel_mps2);

    // ---- V2V alert pipeline (used when reactive V2X is enabled) ----

    void setAlertSource(AlertSource source) { alert_source = source; }

    /// BSMs older than this are ignored by responding drivers.
    void setBsmMaxAge(std::chrono::milliseconds age);

    void setReactionModel(ReactionModel model) { reaction_model = model; }

    /// Base reaction-time distribution for the Human reaction model.
    void setReactionDistribution(const driver_behavior::reaction_distribution& distribution);

    /// Driver attributes for the Human reaction model (applied to every driver).
    void setDriverProfile(int age_years,
                          driver_behavior::alcohol_level alcohol,
                          driver_behavior::drowsiness drowsy,
                          driver_behavior::phone_use phone);

    /// Probability that a driver does not act on a warning (Human reaction model).
    void setWarningIgnoreChance(double chance);

    void setBrakingPolicy(BrakingPolicy policy) { braking_policy = policy; }

    /// This vehicle's driver never acts on V2V warnings (e.g., an inattentive right-of-way violator).
    void addNonResponsiveVehicle(unsigned int vehicle_id) { non_responsive_vehicles.insert(vehicle_id); }

    /// Minimum deceleration used by the Required braking policy (m/s^2).
    void setComfortableDecel(double decel_mps2);

    // ---- Safety metrics ----

    /// Braking counts as emergency braking above this fraction of the vehicle's emergencyDecel.
    void setEmergencyBrakeFraction(double fraction);

    /// Thresholds defining hazards/critical exposure in safety metrics (not driver behavior).
    void setSafetyMetricThresholds(double ttc_s, double tca_s, double dca_m);

    /// Record an extra key/value pair in metadata.csv (e.g., model parameters set by the driver).
    void addMetadata(const std::string& key, const std::string& value);

    void setOutputRoot(std::filesystem::path root);

    void setRunName(std::string name);

    void setScenarioMetadata(std::string source_type,
                             std::string source_path,
                             bool sumo_gui_enabled = false);

    void setFrameworkMode(std::string mode);

    void setEstimatorMethod(EstimatorMethod method, std::string method_name);

    void setParticleCount(size_t count);

    void setScenarioBrake(unsigned int vehicle_id,
                          std::chrono::milliseconds brake_time,
                          double target_speed,
                          double decel);

    void configureJammingAttack(std::chrono::milliseconds start_time,
                                std::chrono::milliseconds end_time,
                                double drop_rate,
                                int target_vehicle_id,
                                uint64_t seed);

    bool shouldJamV2XMessage(unsigned int sender_id,
                             unsigned int receiver_id,
                             std::chrono::milliseconds time);

    bool isSafetyInputJammed(unsigned int vehicle_id,
                             std::chrono::milliseconds time) const;

    [[nodiscard]] bool isVehicleV2XEquipped(unsigned int vehicle_id) const;

    /// Measurement timeline window given to each vehicle (max delay plus margin).
    [[nodiscard]] std::chrono::milliseconds timelineWindow() const;

private:

    /// Simulation timestep
    std::chrono::milliseconds timestep;

    /// Current simulation time
    std::chrono::milliseconds sim_time;

    /// All vehicles participating in the simulation
    std::vector<std::shared_ptr<Vehicle>> vehicles;

    /// Active traffic backend (SUMO, uniD, or deterministic source)
    std::shared_ptr<TrafficBackend> traffic_backend;

    /// Communication channel for message passing
    std::shared_ptr<Channel> channel;

    /// Flags indicating active subsystems
    bool using_unity = false;
    bool using_sumo = false;
    bool using_uniD = false;
    bool using_deterministic = false;

    /// Verbose logging flag
    bool verbose_logging = false;

    /// Enable reactive V2X vehicle behavior
    bool reactive_v2x_enabled = false;
    std::chrono::milliseconds reactive_reaction_delay{0};
    double reactive_same_lane_ttc_threshold_s = 4.0;
    double reactive_crossing_tca_horizon_s = 4.0;
    double reactive_crossing_dca_threshold_m = 20.0;
    double reactive_lane_brake_decel = 8.0;
    double reactive_crossing_brake_decel = 9.0;

    std::unordered_map<unsigned int, std::chrono::milliseconds> lane_avoidance_hold_until;
    std::unordered_set<unsigned int> lane_avoiding_vehicles;
    std::unordered_map<unsigned int, std::chrono::milliseconds> lane_threat_first_seen;
    std::unordered_map<unsigned int, std::chrono::milliseconds> crossing_avoidance_hold_until;
    std::unordered_set<unsigned int> crossing_avoiding_vehicles;
    std::unordered_map<unsigned int, std::chrono::milliseconds> crossing_threat_first_seen;

    std::string framework_mode{"custom"};
    EstimatorMethod estimator_method = EstimatorMethod::Kalman;
    std::string estimator_method_name{"kf"};
    size_t particle_count = 200;

    /// Simulation logs, streamed to CSV files in the results directory
    CsvLog<LogEntry> global_logs;
    CsvLog<MeasurementLogEntry> measurement_logs;
    CsvLog<TrajectoryLogEntry> trajectory_logs;
    CsvLog<ControlEventLogEntry> control_event_logs;
    CsvLog<AttackEventLogEntry> attack_event_logs;
    CsvLog<SafetyEventLogEntry> safety_event_logs;
    CsvLog<NisEventLogEntry> nis_event_logs;
    CsvLog<HistoryLogEntry> history_logs;

    bool channel_event_logging = true;
    bool history_logging = false;

    /// Write a vehicle's finalized timeline states to history_estimates.csv.
    void logFinalizedStates(Vehicle& vehicle, bool finalize_all);

    /// Running estimator statistics for the end-of-run summary
    StreamingStats pos_error_stats;
    StreamingStats vel_error_stats;
    StreamingStats trace_stats;
    StreamingStats nis_stats;

    /// Pairs farther apart than this are not written to safety_events.csv
    double safety_log_range_m = 100.0;

    // ---- Kalman Filter Experiment Settings ----

    /// Measurement generation interval
    std::chrono::milliseconds measurement_interval{100};

    /// Last measurement generation time
    std::chrono::milliseconds last_measurement_time{0};

    /// Behavior/map trajectory logging interval
    std::chrono::milliseconds trajectory_log_interval{100};

    /// Estimator/error logging interval
    std::chrono::milliseconds state_log_interval{1};

    /// Standard deviation of measurement noise (meters)
    double measurement_noise_std{2.0};

    /// Fraction of vehicles equipped with V2X
    double v2x_penetration{1.0};

    /// Probability that an individual position measurement is dropped
    double measurement_drop_rate{0.0};

    /// Timeline-discarded measurements from vehicles that have left the simulation
    size_t departed_stale_measurements = 0;
    /// Timeline replay work and buffer size from vehicles that have left the simulation
    size_t departed_replayed_updates = 0;
    size_t departed_timeline_peak_entries = 0;

    /// Student-t degrees of freedom for measurement noise; <= 0 means Gaussian
    double measurement_noise_dof{0.0};

    double maneuver_rate_per_minute{0.0};
    double maneuver_decel{6.0};
    double maneuver_duration_s{2.0};
    size_t maneuver_events = 0;
    /// Vehicles currently in a maneuver, and when each releases
    std::unordered_map<unsigned int, std::chrono::milliseconds> maneuver_release_at;
    std::mt19937 maneuver_gen{std::random_device{}()};
    void applyRandomManeuvers(const std::vector<VehicleTruth>& truths);

    std::optional<std::chrono::milliseconds> timeline_window_override;

    /// Time spent in estimator ticks and measurement application
    std::chrono::nanoseconds estimator_time{0};
    /// Wall-clock time of run()
    std::chrono::steady_clock::time_point run_started_at{};

    double default_process_noise_q{49.0};

    std::filesystem::path output_root{"results"};
    std::string run_name;
    std::string source_type{"unset"};
    std::string source_path;
    bool sumo_gui_enabled = false;

    bool scenario_brake_enabled = false;
    bool scenario_brake_applied = false;
    unsigned int scenario_brake_vehicle_id = 0;
    std::chrono::milliseconds scenario_brake_time{0};
    double scenario_brake_target_speed = 0.0;
    double scenario_brake_decel = 6.0;

    bool jamming_attack_enabled = false;
    std::chrono::milliseconds jamming_attack_start{0};
    std::chrono::milliseconds jamming_attack_end{0};
    double jamming_attack_drop_rate = 0.0;
    int jamming_attack_target_vehicle_id = -1;
    uint64_t jamming_attack_seed = 0;
    std::mt19937 jamming_attack_rng{std::random_device{}()};

    size_t control_requests = 0;
    size_t control_successes = 0;
    size_t set_speed_requests = 0;
    size_t slow_down_requests = 0;
    size_t release_speed_requests = 0;
    size_t move_to_requests = 0;

    double min_vehicle_distance_m = std::numeric_limits<double>::infinity();
    double min_ttc_s = std::numeric_limits<double>::infinity();
    size_t close_call_count = 0;
    size_t safety_hazard_count = 0;
    size_t safety_same_lane_hazard_count = 0;
    size_t safety_crossing_hazard_count = 0;
    double close_call_threshold_m = 30.0;

    // Alert pipeline configuration
    AlertSource alert_source = AlertSource::Bsm;
    std::chrono::milliseconds bsm_max_age{300};
    ReactionModel reaction_model = ReactionModel::Human;
    driver_behavior::reaction_distribution reaction_distribution{};
    int driver_age_years = 30;
    driver_behavior::alcohol_level driver_alcohol = driver_behavior::alcohol_level::sober;
    driver_behavior::drowsiness driver_drowsiness = driver_behavior::drowsiness::rested;
    driver_behavior::phone_use driver_phone = driver_behavior::phone_use::none;
    double warning_ignore_chance = 0.0;
    std::unordered_set<unsigned int> non_responsive_vehicles;
    BrakingPolicy braking_policy = BrakingPolicy::Required;
    double comfortable_decel = 3.4;
    std::chrono::milliseconds alert_hold{3000};
    std::chrono::milliseconds alert_clear_time{1000};

    // Alert pipeline counters
    size_t alerts_issued = 0;
    size_t alerts_ignored = 0;
    size_t alert_brakes = 0;
    size_t alert_escalations = 0;
    size_t alert_releases = 0;

    // Safety metric configuration and state
    double emergency_brake_fraction = 0.8;
    double metric_ttc_threshold_s = 4.0;
    double metric_tca_threshold_s = 4.0;
    double metric_dca_threshold_m = 8.0;
    size_t emergency_brake_events = 0;
    std::unordered_set<unsigned int> emergency_braking_now;
    std::unordered_set<unsigned int> emergency_braking_vehicles;
    size_t collision_count = 0;
    std::set<std::pair<unsigned int, unsigned int>> colliding_pairs;
    size_t hazard_onsets = 0;
    std::set<std::tuple<unsigned int, unsigned int, bool>> active_hazard_pairs;
    double critical_exposure_s = 0.0;
    double min_crossing_dca_m = std::numeric_limits<double>::infinity();
    double min_crossing_tca_s = std::numeric_limits<double>::infinity();
    double vehicle_seconds = 0.0;

    std::vector<std::pair<std::string, std::string>> extra_metadata;

    CsvLog<AlertLogEntry> alert_logs;
    CsvLog<EmergencyBrakeLogEntry> emergency_brake_logs;
    CsvLog<CollisionLogEntry> collision_logs;

    bool seed_configured = false;
    uint64_t rng_seed = 0;
    std::mt19937 measurement_gen{std::random_device{}()};
    std::mt19937 bsm_offset_gen{std::random_device{}()};

    /**
     * @brief Construct a measurement from ground truth state.
     */
    Measurement buildMeasurement(const GroundTruth& gt);

    void logMeasurement(unsigned int vehicle_id,
                        const Measurement& measurement,
                        std::chrono::milliseconds arrival_time,
                        bool delayed);

    void syncVehiclesFromTruths(const std::vector<VehicleTruth>& truths);

    void updateSafetyMetrics(const std::vector<VehicleTruth>& truths);

    void updateLaneAwareReactiveSafety(const std::vector<VehicleTruth>& truths);

    /// A potential conflict seen by a responding driver.
    struct AlertThreat {
        unsigned int other_id = 0;
        bool forward = false;          // same direction ahead (rear-end risk) vs crossing
        double time_to_conflict_s = 0; // TTC for forward, TCA for crossing
        double dca_m = -1.0;
        double required_decel = 0.0;
        double target_speed = 0.0;
        double bsm_age_s = 0.0;
    };

    /// Per-vehicle driver state in the alert pipeline.
    struct AlertState {
        std::optional<driver_behavior::driver> driver;
        bool warned = false;
        bool ignoring = false;
        bool braking = false;
        std::chrono::milliseconds warned_at{0};
        std::chrono::milliseconds last_threat{0};
        std::chrono::milliseconds hold_until{0};
        double commanded_decel = 0.0;
    };

    std::unordered_map<unsigned int, AlertState> alert_states;

    std::optional<AlertThreat> detectBsmThreat(const VehicleTruth& ego, const Vehicle& ego_vehicle) const;
    void updateV2XAlerts(const std::vector<VehicleTruth>& truths);

    /// Whether a crossing vehicle near and ahead of a stopped ego should go first.
    [[nodiscard]] bool crossingVehicleHasPriority(const VehicleTruth& ego, const Vehicle& ego_vehicle) const;

    /// Whether the receiver holds a BSM from the sender no older than bsm_max_age.
    [[nodiscard]] bool hasFreshBsm(unsigned int receiver_id, unsigned int sender_id) const;
    void updateEmergencyBraking(const std::vector<VehicleTruth>& truths);
    void updateCollisions();
    void logAlert(unsigned int ego_id, const AlertThreat& threat,
                  const std::string& event, double decel);

    void updateCrossingReactiveSafety(const std::vector<VehicleTruth>& truths);

    void applyScenarioBrakeIfDue();

    /**
     * @brief Log a vehicle state entry.
     */
    void logVehicleState(const std::shared_ptr<Vehicle>& v,
                         const GroundTruth& gt);

    /// Record NIS if the vehicle applied a measurement this step.
    void logNisEvent(const std::shared_ptr<Vehicle>& v,
                     const GroundTruth& gt);

    void logTrajectoryState(const std::shared_ptr<Vehicle>& v,
                            const VehicleTruth& truth,
                            const GroundTruth& gt);


    /// Directory where experiment results are written
    std::filesystem::path results_dir;


    /// Measurement delay configuration
    bool use_measurement_delay = false;
    int delay_min_ms = 0;
    int delay_max_ms = 0;

    /// Queue storing delayed measurements
    std::vector<DelayedMeasurement> delayed_queue;

    /// Random delay generator
    std::default_random_engine delay_gen{std::random_device{}()};
    std::uniform_int_distribution<int> delay_dist;

    /// Geographic origin reference
    double lat0 = 0.0;
    double lon0 = 0.0;
    bool origin_initialized = false;

    /// Earth radius constant (meters)
    static constexpr double EARTH_RADIUS = 6378137.0;

    /**
     * @brief Convert latitude/longitude to local Cartesian coordinates.
     *
     * Uses a simple equirectangular approximation relative to
     * a reference origin.
     */
    void latLonToXY(double lat, double lon,
                    double lat0, double lon0,
                    double& x, double& y) const
    {
        double dlat = (lat - lat0) * M_PI / 180.0;
        double dlon = (lon - lon0) * M_PI / 180.0;

        double lat0_rad = lat0 * M_PI / 180.0;

        x = EARTH_RADIUS * dlon * std::cos(lat0_rad);
        y = EARTH_RADIUS * dlat;
    }

    /// Pointer to bridge for Unity visualization
    std::unique_ptr<wisp::dt::bridge> dt;
};

#endif //CV_DT_SIMMANAGER_HPP
