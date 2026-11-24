// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef VEHICLE_H
#define VEHICLE_H

#include <atomic>
#include <openssl/evp.h>
#include <memory>
#include <vector>
#include <unordered_map>
#include <deque>
#include <random>

#include "SafeQueue.hpp"
#include "Tickable.hpp"
#include "V2XMessage.hpp"
#include "V2XSecurity.hpp"

#include <Eigen/Eigen>

class Channel;
class SimManager;

/**
 * @file Vehicle.hpp
 * @brief Representation of a connected vehicle within the digital twin simulation.
 *
 * The Vehicle class models an individual connected vehicle participating in
 * the simulation environment. Vehicles can:
 *
 * - Transmit and receive V2X messages
 * - Maintain neighbor awareness
 * - Run a Kalman filter state estimator
 * - Store state history for delayed measurement handling
 * - Interact with communication channels
 *
 * Vehicles are managed by SimManager and updated at every simulation step
 * via the Tickable interface.
 */


/**
 * @brief Information about a neighboring vehicle.
 *
 * Stored when messages from nearby vehicles are received.
 */
struct NeighborInfo {

    double latitude;
    double longitude;
    double elevation;
    double speed;
    double heading;

    /// Timestamp of last received update
    std::chrono::milliseconds timestamp;
};


/**
 * @brief Entry for simulation logging.
 *
 * Stores ground truth, state estimates, and error metrics
 * for later analysis or CSV export.
 */
struct LogEntry {

    double time;
    std::string vehicle_id;

    // Ground truth state
    double true_x, true_y, true_vx, true_vy;

    // Estimated state
    double est_x, est_y, est_vx, est_vy;

    // Estimation error metrics
    double pos_error;
    double vel_error;

    /// Trace of covariance matrix (confidence indicator)
    double traceP;

    /// Whether the filter was updated during this timestep
    bool updated_this_step;

    /// Normalized Innovation Squared (NIS) consistency metric
    double nis;
};


/**
 * @brief Raw geographic truth data from external simulator or dataset.
 */
struct RawTruth {

    double latitude;
    double longitude;

    double vx;
    double vy;
};


/**
 * @brief Cartesian ground truth state used internally by filters.
 */
struct GroundTruth {

    double x;
    double y;

    double vx;
    double vy;
};


/**
 * @brief Measurement used by the vehicle state estimator.
 *
 * Represents a noisy observation of vehicle position.
 */
struct Measurement {

    /// Timestamp of measurement
    std::chrono::milliseconds time;

    /// Measurement vector
    Eigen::Vector2d z;

    /// Measurement noise covariance
    Eigen::Matrix2d R;
};

enum class EstimatorMethod {
    Kalman,
    OOSMKalman,
    CompensatedKalman,
    DeadReckoning,
    MeasurementOnly,
    ParticleFilter
};

#include <Eigen/Dense>
#include <cmath>

inline constexpr double EARTH_RADIUS = 6371000.0; // meters

inline Eigen::Vector2d latLonToXY(
        double lat, double lon,
        double refLat, double refLon)
{
    double dLat = (lat - refLat) * M_PI / 180.0;
    double dLon = (lon - refLon) * M_PI / 180.0;

    double refLatRad = refLat * M_PI / 180.0;

    double x = dLon * EARTH_RADIUS * std::cos(refLatRad);
    double y = dLat * EARTH_RADIUS;

    return Eigen::Vector2d(x, y);
}

inline Eigen::Vector2d velocityFromHeading(double speed, double headingDeg)
{
    double h = headingDeg * M_PI / 180.0;

    return Eigen::Vector2d(
            speed * std::sin(h),  // east
            speed * std::cos(h)   // north
    );
}

/**
 * @brief Representation of a connected vehicle.
 *
 * Vehicles perform multiple responsibilities in the simulation:
 *
 * - Broadcast and receive V2X messages
 * - Maintain neighbor information
 * - Perform local state estimation via Kalman filtering
 * - Handle delayed measurements through timeline replay
 * - Maintain historical state snapshots
 *
 * Each vehicle is updated during simulation ticks by the SimManager.
 */
class Vehicle : public Tickable, public std::enable_shared_from_this<Vehicle> {

public:

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * Default constructor disabled.
     */
    Vehicle() = delete;

    /**
     * @brief Construct a vehicle associated with a simulation manager.
     *
     * @param sm Shared pointer to the controlling SimManager.
     */
    Vehicle(std::shared_ptr<SimManager> sm);

    Vehicle(std::shared_ptr<SimManager> sm,
            std::chrono::milliseconds initial_bsm_tx_time);

    /**
     * @brief Construct a fully configured vehicle instance.
     *
     * @param ch Communication channel
     * @param tx_interval BSM transmission interval
     * @param last_tx_time Last BSM transmission time
     * @param latitude Initial latitude
     * @param longitude Initial longitude
     * @param elevation Initial elevation
     * @param speed Initial vehicle speed
     * @param heading Initial vehicle heading
     */
    Vehicle(std::shared_ptr<Channel> ch,
            std::chrono::milliseconds tx_interval,
            std::chrono::milliseconds last_tx_time,
            double latitude,
            double longitude,
            double elevation,
            double speed,
            double heading);

    /**
     * Destructor.
     */
    ~Vehicle() override = default;

    /**
     * Initialize vehicle parameters.
     */
    void initialize();

    /**
     * Advance vehicle simulation state.
     *
     * Called every simulation step by the SimManager.
     *
     * @param now Current simulation time.
     */
    void tick(std::chrono::milliseconds now) override;

    /**
     * Sign a message using the vehicle's private key.
     *
     * @param message Data to sign
     * @param signature Output signature buffer
     */
    void sign_message(std::vector<unsigned char>& message,
                      std::vector<unsigned char> &signature);

    /**
     * Verify a message signature.
     *
     * @param message Message data
     * @param signature Signature bytes
     * @param verification_key Public key used for verification
     * @return true if signature is valid
     */
    static bool verify_message(std::vector<unsigned char>& message,
                               std::vector<unsigned char>& signature,
                               EVP_PKEY *verification_key);

    /**
     * Export the vehicle's public key.
     *
     * @param key_bytes Output buffer containing serialized key
     */
    void get_public_key(std::vector<unsigned char> &key_bytes) const;

    /**
     * Convert serialized bytes into an OpenSSL public key.
     */
    static void public_key_from_bytes(
            std::vector<unsigned char> &key_bytes,
            std::unique_ptr<EVP_PKEY, V2XSecurity::OpenSSLFree> &public_key);

    /**
     * Receive a message delivered by the communication channel.
     */
    void receive_message(std::shared_ptr<V2XMessage> v);

    /**
     * Assign a communication channel to the vehicle.
     */
    void set_channel(std::shared_ptr<Channel> ch);

    /**
     * Get the vehicle identifier.
     */
    unsigned int get_id() const;

    /**
     * Update vehicle geographic position.
     */
    void updateLocation(double newLatitude,
                        double newLongitude,
                        double newElevation);

    /**
     * Update vehicle simulator-local Cartesian position.
     *
     * For SUMO-backed runs this is the native SUMO network coordinate frame.
     * Channel-map models use this frame for spatial lookup so they can remain
     * consistent with OSM/SUMO-derived Sionna scenes.
     */
    void updateSimPosition(double newSimX,
                           double newSimY);

    /**
     * Update vehicle motion state.
     */
    void updateMotion(double newSpeed,
                      double newHeading);

    void setLatitude(double newLatitude);
    void setLongitude(double newLongitude);
    void setElevation(double newElevation);
    void setSpeed(double newSpeed);
    void setHeading(double newHeading);
    void set_id(unsigned int newId);

    /**
     * Get geographic location.
     */
    std::pair<double, double> get_location();

    /**
     * Get simulator-local Cartesian position.
     */
    std::pair<double, double> get_sim_position() const;

    /**
     * Get current vehicle speed.
     */
    double get_speed();

    /**
     * Get vehicle heading.
     */
    double get_heading();

    /**
     * Compare two vehicles.
     */
    bool equals(std::shared_ptr<Vehicle> v) const;

    void setGroundTruth(const GroundTruth& gt);
    void setMeasurement(const Measurement& m);
    void initializeStateFromTruth();

    Eigen::Vector4d getState() const;
    Eigen::Matrix4d getCovariance() const;
    bool wasUpdatedThisStep() const;

    double getNIS() const { return last_nis; }

    double getProcessNoiseQ() const { return process_noise_q; }

    size_t neighborCount() const { return neighbors.size(); }

    /// Latest verified BSM contents received from each neighbor, keyed by sender ID.
    [[nodiscard]] const std::unordered_map<uint32_t, NeighborInfo>& getNeighbors() const { return neighbors; }

    /**
     * @brief Start a fresh measurement timeline from the current state.
     *
     * Records the current estimate as the timeline's base checkpoint at time
     * @p t and discards any buffered measurements. Call after (re)initializing
     * the state estimate.
     */
    void resetTimeline(std::chrono::milliseconds t);

    /**
     * @brief Apply a (possibly delayed or out-of-order) measurement at its observation time.
     *
     * Implements causal state repair (CTC-KFF Algorithm 1): the measurement is
     * inserted into a buffer ordered by observation time, the filter rolls back
     * to the posterior just before it, and every buffered measurement from that
     * point on is re-applied in time order before predicting forward to @p now.
     * The result is independent of the order in which measurements arrive.
     *
     * NIS is recorded once, for the newly arrived measurement only.
     * Measurements older than the timeline window cannot be placed exactly and
     * are discarded (see staleMeasurementCount()).
     *
     * Not supported for the particle filter (its replay is not deterministic).
     *
     * @throws std::logic_error if the estimator is a particle filter.
     */
    void applyMeasurementAtTime(const Measurement& m,
                                std::chrono::milliseconds now);

    /**
     * @brief How far back the timeline keeps measurements for re-application.
     *
     * Should be at least the maximum measurement delay.
     */
    void setTimelineWindow(std::chrono::milliseconds window);

    /// Number of measurements currently buffered for re-application.
    [[nodiscard]] size_t timelineMeasurementCount() const { return timeline.size(); }

    /// Number of measurements discarded because they predated the timeline window.
    [[nodiscard]] size_t staleMeasurementCount() const { return stale_measurement_count; }

    /// Measurement updates re-applied during timeline replays (excluding the new measurement).
    [[nodiscard]] size_t replayedUpdateCount() const { return replayed_update_count; }

    /// Largest number of measurements buffered at once.
    [[nodiscard]] size_t timelinePeakEntries() const { return timeline_peak_entries; }

    /// Bytes held per buffered measurement (measurement plus stored posterior).
    [[nodiscard]] static constexpr size_t timelineEntryBytes() { return sizeof(TimelineEntry); }

    /// A timeline posterior that late measurements can no longer revise.
    struct FinalizedState {
        std::chrono::milliseconds time{0};
        Eigen::Vector4d x = Eigen::Vector4d::Zero();
    };
    using FinalizedStates = std::vector<FinalizedState, Eigen::aligned_allocator<FinalizedState>>;

    /**
     * @brief Record each buffered posterior once it leaves the timeline window.
     *
     * The recorded states are the reconstructed history: the estimate at each
     * measurement time after every measurement observed up to then, including
     * late arrivals, has been applied.
     */
    void setRecordFinalizedStates(bool enabled) { record_finalized_states = enabled; }

    /// Treat every buffered posterior as final (end of run or vehicle departure).
    void finalizeTimeline();

    /// Return and clear the finalized states recorded so far.
    FinalizedStates takeFinalizedStates();

    void setProcessNoiseQ(double q) { process_noise_q = q; }

    void setEstimatorMethod(EstimatorMethod method) { estimator_method = method; }
    [[nodiscard]] EstimatorMethod getEstimatorMethod() const { return estimator_method; }
    void setEstimatorSeed(uint32_t seed);
    void setParticleCount(size_t count);

    bool isStateInitialized() const;

    void clearHistory();

    void markUninitialized() { state_initialized = false; }

    void resetFilterTiming();

    /**
     * Debug function to detect inconsistent timeline states.
     */
    void tripwire(const char* where,
                  std::chrono::milliseconds t) const;

private:

    /// Vehicle cryptographic keypair
    std::unique_ptr<EVP_PKEY, V2XSecurity::OpenSSLFree> pkey = nullptr;

    /// Queue storing received messages
    SafeQueue<std::shared_ptr<V2XMessage>> received_message_queue;

    /// Communication channel
    std::shared_ptr<Channel> channel;

    /// Simulation manager
    std::shared_ptr<SimManager> myManager;

    /// BSM transmission interval
    std::chrono::milliseconds bsm_tx_interval;

    /// Time of last BSM transmission
    std::chrono::milliseconds last_bsm_tx_time;

    /// Enable/disable V2V communication
    bool v2v_enabled = true;

    /// Global vehicle ID generator
    static std::atomic<int> next_id;

    /// Vehicle identifier
    unsigned int id;

    /// Vehicle geographic state
    double latitude;
    double longitude;
    double elevation;
    double sim_x = 0.0;
    double sim_y = 0.0;
    double speed;
    double heading;

    /// Neighbor vehicle information
    std::unordered_map<uint32_t, NeighborInfo> neighbors;

    // -------- Kalman Filter --------

    Eigen::Vector4d x_hat = Eigen::Vector4d::Zero();
    Eigen::Matrix4d P;

    std::chrono::milliseconds last_update_time;

    GroundTruth truth;

    bool has_measurement;
    Measurement meas;

    bool updated_this_step;

    double last_nis = 0.0;

    void predict(double dt);
    void update(const Measurement& m);
    void updateOOSMApprox(const Measurement& m);
    void updateCompensated(const Measurement& m);
    void updateMeasurementOnly(const Measurement& m);
    void initializeParticlesFromState();
    void predictParticles(double dt);
    void updateParticles(const Measurement& m);
    void syncStateFromParticles();

    double accumulated_dt = 0.0;
    bool tick_time_initialized = false;
    std::chrono::milliseconds last_tick_time{0};

    /// Continuous white-noise acceleration spectral density (m^2/s^3)
    double process_noise_q = 1;
    EstimatorMethod estimator_method = EstimatorMethod::Kalman;
    size_t particle_count = 200;
    bool particles_initialized = false;
    std::mt19937 estimator_rng{std::random_device{}()};
    std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>> particles;
    std::vector<double> particle_weights;

    /**
     * Filter state at a point on the measurement timeline.
     */
    struct FilterState {
        std::chrono::milliseconds time{0};
        Eigen::Vector4d x = Eigen::Vector4d::Zero();
        Eigen::Matrix4d P = Eigen::Matrix4d::Identity();
        std::chrono::milliseconds last_update_time{0};
    };

    /**
     * A buffered measurement and the filter posterior just after applying it.
     */
    struct TimelineEntry {
        Measurement measurement;
        FilterState posterior;
    };

    /// State before the oldest buffered measurement
    FilterState timeline_base;
    bool timeline_base_valid = false;

    /// Buffered measurements ordered by observation time (ties keep arrival order)
    std::vector<TimelineEntry, Eigen::aligned_allocator<TimelineEntry>> timeline;

    std::chrono::milliseconds timeline_window{11000};
    size_t stale_measurement_count = 0;
    size_t replayed_update_count = 0;
    size_t timeline_peak_entries = 0;
    bool record_finalized_states = false;
    FinalizedStates finalized_states;

    FilterState captureFilterState(std::chrono::milliseconds t) const;
    void restoreFilterState(const FilterState& state);
    void pruneTimeline(std::chrono::milliseconds now);
    void advanceEstimator(std::chrono::milliseconds now);

    bool timeline_updated_this_step = false;
    bool isAvoidingCollision = false;
    std::chrono::milliseconds collisionAvoidanceHoldUntil{0};
    bool state_initialized = false;

    bool willCollide(const NeighborInfo& n) const;

};

inline std::atomic<int> Vehicle::next_id{0};

#endif
