// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DIGITAL_TWIN_UNID_HPP
#define CV_DIGITAL_TWIN_UNID_HPP

#include "TrafficBackend.hpp"

#include <map>
#include <memory>

class SimManager;

/**
 * @file uniD.hpp
 * @brief Interface for replaying the uniD traffic dataset within the simulation.
 *
 * This component allows the digital twin framework to replay real-world
 * vehicle trajectory data from the uniD dataset. Each simulation tick
 * advances the dataset playback and updates the corresponding vehicles
 * in the simulation environment.
 */

/**
 * @brief Structure representing vehicle state for a single dataset frame.
 *
 * StepData stores the state of a single tracked object at a specific
 * time step within the uniD dataset.
 */
struct StepData {

    /// Unique identifier for the tracked vehicle
    int trackID;

    /// Vehicle center position (x coordinate)
    double xCenter;

    /// Vehicle center position (y coordinate)
    double yCenter;

    /// Vehicle heading (radians or degrees depending on dataset format)
    double heading;

    /// Vehicle width
    double width;

    /// Vehicle length
    double length;

    /// Velocity components in x/y coordinate system
    double xVelocity;
    double yVelocity;

    /// Acceleration components in x/y coordinate system
    double xAcceleration;
    double yAcceleration;

    /// Velocity components in longitudinal/lateral frame
    double lonVelocity;
    double latVelocity;

    /// Acceleration components in longitudinal/lateral frame
    double lonAcceleration;
    double latAcceleration;

    /// Indicates whether the vehicle exists in this frame
    bool active;

    /**
     * @brief Default constructor initializing all fields to zero.
     */
    StepData() {
        xCenter = 0;
        yCenter = 0;
        heading = 0;
        width = 0;
        length = 0;
        xVelocity = 0;
        yVelocity = 0;
        xAcceleration = 0;
        yAcceleration = 0;
        lonVelocity = 0;
        latVelocity = 0;
        lonAcceleration = 0;
        latAcceleration = 0;
        active = false;
    }

};


/**
 * @brief Interface for the uniD dataset playback system.
 *
 * The uniDInterface allows the simulation to replay recorded vehicle
 * trajectories from the uniD dataset. Each call to tick() advances the
 * dataset frame and updates vehicles within the simulation accordingly.
 *
 * Responsibilities include:
 * - Loading and preprocessing dataset files
 * - Storing frame-by-frame trajectory information
 * - Updating vehicle positions and states during simulation playback
 */
class uniDInterface : public TrafficBackend {

public:

    /**
     * @brief Default constructor disabled.
     *
     * A valid dataset path and SimManager reference are required.
     */
    uniDInterface() = delete;

    /**
     * @brief Construct a uniD dataset interface.
     *
     * @param path_to_unid Root directory containing the uniD dataset.
     * @param sm Shared pointer to the SimManager controlling the simulation.
     */
    explicit uniDInterface(std::string& path_to_unid,
                           std::shared_ptr<SimManager> sm);

    /**
     * @brief Preprocess the dataset.
     *
     * Reads dataset files, parses metadata, and converts trajectory data
     * into the internal StepData format used during simulation playback.
     */
    void preprocess_dataset();

    /**
     * @brief Destructor.
     */
    ~uniDInterface() override;

    /**
     * @brief Advance the dataset playback by one simulation step.
     *
     * This function is called by SimManager during each simulation tick.
     * It updates vehicle states according to the dataset frame corresponding
     * to the current simulation time.
     *
     * @param sim_time Current simulation time in milliseconds.
     */
    void advance(std::chrono::milliseconds sim_time) override;

    [[nodiscard]] std::vector<VehicleTruth> currentVehicles() const override;

    [[nodiscard]] BackendCapabilities capabilities() const override;

    bool applyControl(const VehicleControlCommand& command) override;

private:

    /// Reference to the simulation manager
    std::shared_ptr<SimManager> simManager = nullptr;

    /// Root path of the uniD dataset
    std::string uniD_path_root;

    /// Metadata associated with the dataset (frame rate, coordinate system, etc.)
    std::map<std::string, double> metadata;

    /**
     * @brief Trajectory storage structure.
     *
     * A vector of frames where each frame contains a vector of vehicle tracks.
     *
     * Example:
     * tracks.at(frame_index).at(vehicle_index)
     *
     * returns the StepData corresponding to a specific vehicle at a
     * specific dataset frame.
     */
    std::vector<std::vector<std::shared_ptr<StepData>>> tracks;

    std::vector<VehicleTruth> current_truths;

};

#endif //CV_DIGITAL_TWIN_UNID_HPP
