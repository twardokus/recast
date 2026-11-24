// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_TICKABLE_HPP
#define CV_DT_TICKABLE_HPP

#include <chrono>

/**
 * @file Tickable.hpp
 * @brief Interface for simulation components that advance with simulation time.
 *
 * The Tickable interface defines a common update function (`tick`) that is
 * called by the SimManager at each simulation step. Classes implementing
 * this interface participate in the simulation loop and update their
 * internal state based on the current simulation time.
 *
 * Typical examples of Tickable components include:
 *  - Traffic simulator interfaces (e.g., SUMO)
 *  - Dataset playback interfaces
 *  - Communication channels
 *  - Vehicle controllers or estimators
 *
 * This abstraction allows the SimManager to manage heterogeneous
 * simulation components using a uniform update mechanism.
 */
class Tickable {

public:

    /**
     * @brief Advance the component by one simulation step.
     *
     * This function is called by the SimManager during the simulation
     * loop. Implementations should update internal state based on the
     * provided simulation time.
     *
     * @param sim_time Current simulation time in milliseconds.
     */
    virtual void tick(std::chrono::milliseconds sim_time) = 0;

    /**
     * @brief Virtual destructor.
     *
     * Ensures proper cleanup when deleting derived classes through
     * a Tickable pointer.
     */
    virtual ~Tickable() = default;
};

#endif //CV_DT_TICKABLE_HPP