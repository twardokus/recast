// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

//
// Created by Geoff Twardokus on 7/22/25.
//

#ifndef CV_DT_SECUREBSM_HPP
#define CV_DT_SECUREBSM_HPP

#include "V2XMessage.hpp"
#include <chrono>

/**
 * @file SecureBSM.hpp
 * @brief Representation of a cryptographically secured Basic Safety Message (BSM).
 *
 * This class extends V2XMessage to represent a Basic Safety Message that
 * includes cryptographic authentication information such as a digital
 * signature and verification key.
 *
 * Typical usage workflow:
 *
 * 1. Construct the message with the full constructor.
 * 2. Call create_tbs_vector() to obtain the serialized data that must be signed.
 * 3. Generate a signature using an external cryptographic library.
 * 4. Add the signature and verification key using set_signature() and
 *    set_verification_key().
 * 5. Call serialize() to obtain the full message including signature
 *    and verification key for transmission.
 */
class SecureBSM : public V2XMessage {

public:

    /**
     * @brief Default constructor.
     */
    SecureBSM() = default;

    /**
     * @brief Construct a fully initialized SecureBSM.
     *
     * @param _id Sender vehicle identifier.
     * @param _latitude Geographic latitude of the sender.
     * @param _longitude Geographic longitude of the sender.
     * @param _elevation Elevation of the sender in meters.
     * @param _heading Vehicle heading in degrees.
     * @param _speed Vehicle speed (units determined by simulation).
     * @param _send_time Simulation time at which the message was transmitted.
     */
    SecureBSM(uint16_t _id, double _latitude, double _longitude,
              double _elevation, double _heading, double _speed,
              std::chrono::milliseconds _send_time);

    /**
     * @brief Destructor.
     */
    ~SecureBSM() = default;

    /**
     * @brief Serialize the full message.
     *
     * Serializes all message fields including the signature and
     * verification key into a byte buffer suitable for transmission.
     *
     * @param buffer Output buffer where the serialized message will be stored.
     */
    void serialize(std::vector<uint8_t> &buffer) override;

    /**
     * @brief Create the "to-be-signed" (TBS) data vector.
     *
     * Serializes only the message fields that must be included in the
     * digital signature. The resulting vector should be passed to a
     * cryptographic signing function.
     *
     * The signature and verification key fields are intentionally
     * excluded from this serialization.
     *
     * @param tbsData Output vector containing the serialized TBS data.
     */
    void create_tbs_vector(std::vector<unsigned char> &tbsData);

    /**
     * @brief Deserialize a serialized message.
     *
     * Reconstructs the SecureBSM object from a serialized byte buffer,
     * restoring all message fields including signature and verification key.
     *
     * @param buffer Buffer containing the serialized message.
     */
    void deserialize(const std::vector<uint8_t> &buffer) override;

    /**
     * @brief Generate a human-readable string representation of the message.
     *
     * @return String describing the message contents.
     */
    std::string to_string() override;

    /**
     * @brief Set the signature field.
     *
     * This replaces any existing signature currently stored in the message.
     *
     * @warning Existing signature data will be cleared and overwritten.
     *
     * @param sig Digital signature generated for the message.
     */
    void set_signature(std::vector<unsigned char> sig);

    /**
     * @brief Set the verification key field.
     *
     * This replaces any existing verification key currently stored
     * in the message.
     *
     * @warning Existing key data will be cleared and overwritten.
     *
     * @param key Public verification key associated with the signature.
     */
    void set_verification_key(std::vector<unsigned char> key);

    /**
     * @brief Equality comparison operator.
     *
     * Compares two SecureBSM instances to determine whether all
     * corresponding fields are equal.
     *
     * @param other Message instance to compare against.
     * @return True if the messages are identical, otherwise false.
     */
    bool operator==(const SecureBSM& other) const;

    /**
     * @brief Get a reference to the stored signature.
     *
     * @return Reference to the signature vector.
     */
    std::vector<unsigned char>& get_signature() {
        return this->signature;
    }

    /**
     * @brief Get a reference to the stored verification key.
     *
     * @return Reference to the verification key vector.
     */
    std::vector<unsigned char>& get_key() {
        return this->verification_key;
    }

    /**
     * @brief Get the latitude.
     */
    double getLatitude() const {
        return latitude;
    }

    /**
     * @brief Get the longitude.
     */
    double getLongitude() const {
        return longitude;
    }

    /**
     * @brief Get the elevation.
     */
    double getElevation() const {
        return elevation;
    }

    /**
     * @brief Get the vehicle heading.
     */
    double getHeading() const {
        return heading;
    }

    /**
     * @brief Get the vehicle speed.
     */
    double getSpeed() const {
        return speed;
    }

    /**
     * @brief Get the simulation send time.
     */
    std::chrono::milliseconds getSendTime() const {
        return send_time;
    }

    /**
     * @brief Get the sender identifier.
     */
    uint16_t getID() const {
        return sender_id;
    }

private:

    /**
     * @brief Identifier of the sending vehicle.
     */
    uint16_t sender_id;

    /**
     * @brief Latitude of the sender location.
     */
    double latitude;

    /**
     * @brief Longitude of the sender location.
     */
    double longitude;

    /**
     * @brief Elevation of the sender location.
     */
    double elevation;

    /**
     * @brief Vehicle heading (direction of travel).
     */
    double heading;

    /**
     * @brief Vehicle speed.
     */
    double speed;

    /**
     * @brief Simulation time when the message was sent.
     */
    std::chrono::milliseconds send_time;

    /**
     * @brief Digital signature of the message.
     *
     * This signature is generated over the data produced by
     * create_tbs_vector().
     */
    std::vector<unsigned char> signature;

    /**
     * @brief Public verification key used to validate the signature.
     */
    std::vector<unsigned char> verification_key;

};

#endif //CV_DT_SECUREBSM_HPP