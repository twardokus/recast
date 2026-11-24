// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_CHANNEL_HPP
#define CV_DT_CHANNEL_HPP

#include <filesystem>
#include <map>
#include <memory>
#include <queue>
#include <random>
#include <string>
#include <utility>

#include "ChannelModel.hpp"
#include "CsvLog.hpp"
#include "SafeQueue.hpp"
#include "V2XMessage.hpp"

class SimManager;
class Vehicle;

/**
 * @brief Structure representing a message waiting to be delivered.
 *
 * This structure binds a V2X message with the vehicle that transmitted it.
 * It is placed into the Channel's internal queue until the simulation step
 * processes message delivery.
 *
 * The sender reference is required so the channel can:
 *  - Determine which vehicles are eligible receivers
 *  - Avoid delivering a message back to the sender
 *  - Evaluate communication conditions such as range or connectivity
 */
struct QueuedMessage {
    /// The V2X message being transmitted
    std::shared_ptr<V2XMessage> message;

    /// The vehicle that transmitted the message
    std::shared_ptr<Vehicle> sender;
};

/**
 * @brief Represents the outcome of a communication attempt between two vehicles.
 *
 * A CommResult records whether a message transmission between a specific
 * sender and receiver succeeded or failed. These results are stored by
 * simulation timestep and can be used for debugging, analytics, or
 * visualization in external clients such as Unity.
 */
struct CommResult {

    /**
     * Pair representing the sender and receiver involved in the transmission.
     * first  -> sender vehicle
     * second -> receiver vehicle
     */
    std::pair<std::shared_ptr<Vehicle>, std::shared_ptr<Vehicle>> sender_and_receiver;

    /// True if the communication succeeded, false otherwise
    bool successful;

    /**
     * @brief Construct a communication result.
     *
     * @param _sender_and_receiver Pair containing sender and receiver vehicles.
     * @param _successful True if the message was successfully delivered.
     */
    CommResult(std::pair<std::shared_ptr<Vehicle>, std::shared_ptr<Vehicle>> _sender_and_receiver,
               bool _successful) {
        successful = _successful;
        sender_and_receiver = std::move(_sender_and_receiver);
    }
};

struct ChannelEventLogEntry {
    double time = 0.0;
    unsigned int sender_id = 0;
    unsigned int receiver_id = 0;
    bool delivered = false;
    bool jammed = false;
    double distance_m = 0.0;
    double path_gain_db = 0.0;
    double rss_dbm = 0.0;
    double sinr_db = 0.0;
    double packet_success_probability = 0.0;
    std::string channel_model;
    std::string detail;
};

/**
 * @brief Communication channel responsible for message delivery between vehicles.
 *
 * The Channel simulates V2X message transmission within the simulation.
 * Vehicles transmit messages into the channel, which are then queued and
 * delivered during the simulation update cycle.
 *
 * Responsibilities include:
 *  - Queueing outgoing messages
 *  - Determining which vehicles receive each message
 *  - Recording the success or failure of each communication attempt
 *  - Providing transmission results for visualization or analysis
 *
 * Delivery decisions may depend on simulation state such as vehicle positions,
 * communication range, or other connectivity constraints managed by the
 * SimManager.
 */
class Channel {

public:

    /**
     * @brief Deleted default constructor.
     *
     * A Channel must be associated with a SimManager, therefore
     * default construction is not allowed.
     */
    Channel() = delete;

    /**
     * @brief Construct a communication channel associated with a simulation manager.
     *
     * The simulation manager provides access to vehicles and other simulation
     * state required to determine message delivery.
     *
     * @param sm Shared pointer to the simulation manager controlling the simulation.
     */
    explicit Channel(std::shared_ptr<SimManager> sm);

    void setSeed(uint32_t seed);

    void setChannelModel(std::shared_ptr<ChannelModel> model);

    [[nodiscard]] std::string channelModelName() const;

    [[nodiscard]] size_t queuedMessageCount() const { return messages_queued; }
    [[nodiscard]] size_t deliveryAttemptCount() const { return delivery_attempts; }
    [[nodiscard]] size_t deliverySuccessCount() const { return delivery_successes; }
    [[nodiscard]] size_t deliveryDropCount() const { return delivery_drops; }

    /**
     * @brief Stream per-link channel events to a CSV file.
     *
     * Events logged before this call are buffered and written when it opens.
     */
    void openEventLog(const std::filesystem::path& path);

    /// Close the channel event log.
    void closeEventLog();

    /// When disabled, per-link events are neither written nor buffered.
    void setEventLogging(bool enabled) { event_logging = enabled; }

    /**
     * @brief Queue a message for transmission.
     *
     * Called when a vehicle transmits a V2X message. The message is placed
     * into the channel's internal queue and will be processed during the
     * next call to deliver_messages().
     *
     * @param msg Shared pointer to the message being transmitted.
     * @param v Shared pointer to the vehicle sending the message.
     */
    void queue_message(std::shared_ptr<V2XMessage> msg, std::shared_ptr<Vehicle> v);

    /**
     * @brief Deliver all queued messages.
     *
     * Processes every message currently in the queue and determines which
     * vehicles receive them. Communication outcomes are recorded for the
     * provided simulation timestamp.
     *
     * @param sim_time Current simulation time step.
     */
    void deliver_messages(std::chrono::milliseconds sim_time);

    /**
     * @brief Retrieve communication results for a specific simulation time.
     *
     * Returns the list of communication attempts (successful or failed)
     * that occurred during the specified simulation timestep.
     *
     * This data is typically used for visualization or debugging of
     * vehicle communication behavior.
     *
     * Only the most recent delivery step is retained; earlier steps return
     * an empty list.
     *
     * @param sim_time Simulation timestamp for which results are requested.
     * @return Reference to a vector containing communication results.
     */
    std::vector<CommResult>& get_connections_by_time(std::chrono::milliseconds sim_time);

private:

    /**
     * @brief Reference to the simulation manager.
     *
     * Provides access to simulation-wide state such as vehicle lists
     * and environment information required to determine connectivity.
     */
    std::shared_ptr<SimManager> simManager;

    /**
     * @brief Cached list of vehicles participating in the simulation.
     *
     * Used during message delivery to determine which vehicles are
     * potential receivers for transmitted messages.
     */
    std::vector<std::shared_ptr<Vehicle>> vehicles;

    /**
     * @brief Thread-safe queue storing messages awaiting delivery.
     *
     * Vehicles push messages into this queue when transmitting.
     * The channel consumes and processes them during the delivery phase.
     */
    SafeQueue<QueuedMessage> messages;

    std::shared_ptr<ChannelModel> channel_model;

    size_t messages_queued = 0;
    size_t delivery_attempts = 0;
    size_t delivery_successes = 0;
    size_t delivery_drops = 0;

    CsvLog<ChannelEventLogEntry> channel_event_logs;
    bool event_logging = true;

    /**
     * @brief Communication results from the most recent delivery step.
     *
     * Only one step is kept: holding every step would grow without bound
     * and keep departed vehicles alive through their shared pointers.
     */
    std::chrono::milliseconds connections_time{-1};
    std::vector<CommResult> current_connections;
};

#endif //CV_DT_CHANNEL_HPP
