// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_V2XMESSAGE_HPP
#define CV_DT_V2XMESSAGE_HPP

#include <vector>
#include <cstdint>
#include <string>

/**
 * @file V2XMessage.hpp
 * @brief Abstract base class representing a generic V2X message.
 *
 * This interface defines the common functionality required by all
 * V2X message types used in the simulation. Concrete message types
 * (e.g., SecureBSM) inherit from this class and implement the required
 * serialization and deserialization behavior.
 *
 * Messages are typically transmitted through the Channel component
 * and exchanged between Vehicle instances within the simulation.
 */
class V2XMessage {

public:

    /**
     * @brief Serialize the message into a byte buffer.
     *
     * Derived classes must implement this method to convert their
     * internal message fields into a byte representation suitable
     * for transmission or storage.
     *
     * @param buffer Output buffer where the serialized message
     *               will be written.
     */
    virtual void serialize(std::vector<uint8_t> &buffer) = 0;

    /**
     * @brief Deserialize a byte buffer into a message.
     *
     * Derived classes must implement this method to reconstruct
     * the message from a serialized byte representation.
     *
     * @param buffer Buffer containing the serialized message.
     */
    virtual void deserialize(const std::vector<uint8_t> &buffer) = 0;

    /**
     * @brief Generate a human-readable representation of the message.
     *
     * This function is typically used for debugging, logging,
     * or visualization purposes.
     *
     * @return A string describing the contents of the message.
     */
    virtual std::string to_string() = 0;

    /**
     * @brief Virtual destructor.
     *
     * Ensures proper cleanup when deleting derived message
     * objects through a V2XMessage pointer.
     */
    virtual ~V2XMessage() = default;
};

#endif //CV_DT_V2XMESSAGE_HPP