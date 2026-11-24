// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include "SecureBSM.hpp"

#include <cstring>
#include <sstream>

SecureBSM::SecureBSM(uint16_t _id, double _latitude, double _longitude, double _elevation, double _heading, double _speed,
                     std::chrono::milliseconds _send_time) {

    sender_id = _id;
    latitude = _latitude;
    longitude = _longitude;
    elevation = _elevation;
    speed = _speed;
    heading = _heading;
    this->send_time = _send_time;
}

void SecureBSM::serialize(std::vector<uint8_t> &buffer) {

    uint8_t id_bytes[sizeof(uint16_t)];
    uint8_t latitude_bytes[sizeof(double)];
    uint8_t longitude_bytes[sizeof(double)];
    uint8_t elevation_bytes[sizeof(double)];
    uint8_t heading_bytes[sizeof(double)];
    uint8_t speed_bytes[sizeof(double)];
    uint8_t send_time_bytes[sizeof(std::chrono::milliseconds)];

    memset(id_bytes, 0, sizeof(uint16_t));
    memset(latitude_bytes, 0, sizeof(double));
    memset(longitude_bytes, 0, sizeof(double));
    memset(elevation_bytes, 0, sizeof(double));
    memset(heading_bytes, 0, sizeof(double));
    memset(speed_bytes, 0, sizeof(double));
    memset(send_time_bytes, 0, sizeof(std::chrono::milliseconds));

    memcpy(id_bytes, &this->sender_id, sizeof(uint16_t));
    memcpy(latitude_bytes, &this->latitude, sizeof(double));
    memcpy(longitude_bytes, &this->longitude, sizeof(double));
    memcpy(elevation_bytes, &this->elevation, sizeof(double));
    memcpy(heading_bytes, &this->heading, sizeof(double));
    memcpy(speed_bytes, &this->speed, sizeof(double));
    memcpy(send_time_bytes, &this->send_time, sizeof(std::chrono::milliseconds));

    for(uint8_t id_byte : id_bytes) {
        buffer.push_back(id_byte);
    }
    for(uint8_t latitude_byte : latitude_bytes) {
        buffer.push_back(latitude_byte);
    }
    for(uint8_t longitude_byte : longitude_bytes) {
        buffer.push_back(longitude_byte);
    }
    for(uint8_t elevation_byte : elevation_bytes) {
        buffer.push_back(elevation_byte);
    }
    for(uint8_t heading_byte : heading_bytes) {
        buffer.push_back(heading_byte);
    }
    for(uint8_t speed_byte : speed_bytes) {
        buffer.push_back(speed_byte);
    }
    for(uint8_t send_time_byte : send_time_bytes) {
        buffer.push_back(send_time_byte);
    }

    size_t sig_len = signature.size();
    uint8_t sig_len_bytes[sizeof(size_t)];
    memset(sig_len_bytes, 0, sizeof(size_t));
    memcpy(sig_len_bytes, &sig_len, sizeof(sizeof(size_t)));
    for(uint8_t sig_len_byte : sig_len_bytes) {
        buffer.push_back(sig_len_byte);
    }
    buffer.insert(buffer.end(), signature.begin(), signature.end());

    size_t key_len = verification_key.size();
    uint8_t key_len_bytes[sizeof(size_t)];
    memset(key_len_bytes, 0, sizeof(size_t));
    memcpy(key_len_bytes, &key_len, sizeof(key_len));
    for(uint8_t key_len_byte : key_len_bytes) {
        buffer.push_back(key_len_byte);
    }
    buffer.insert(buffer.end(), verification_key.begin(), verification_key.end());
}

void SecureBSM::create_tbs_vector(std::vector<unsigned char> &tbsData) {
    uint8_t id_bytes[sizeof(uint16_t)];
    uint8_t latitude_bytes[sizeof(double)];
    uint8_t longitude_bytes[sizeof(double)];
    uint8_t elevation_bytes[sizeof(double)];
    uint8_t heading_bytes[sizeof(double)];
    uint8_t speed_bytes[sizeof(double)];
    uint8_t send_time_bytes[sizeof(std::chrono::milliseconds)];

    memset(id_bytes, 0, sizeof(uint16_t));
    memset(latitude_bytes, 0, sizeof(double));
    memset(longitude_bytes, 0, sizeof(double));
    memset(elevation_bytes, 0, sizeof(double));
    memset(heading_bytes, 0, sizeof(double));
    memset(speed_bytes, 0, sizeof(double));
    memset(send_time_bytes, 0, sizeof(std::chrono::milliseconds));

    memcpy(id_bytes, &this->sender_id, sizeof(uint16_t));
    memcpy(latitude_bytes, &this->latitude, sizeof(double));
    memcpy(longitude_bytes, &this->longitude, sizeof(double));
    memcpy(elevation_bytes, &this->elevation, sizeof(double));
    memcpy(heading_bytes, &this->heading, sizeof(double));
    memcpy(speed_bytes, &this->speed, sizeof(double));
    memcpy(send_time_bytes, &this->send_time, sizeof(std::chrono::milliseconds));

    for(uint8_t id_byte : id_bytes) {
        tbsData.push_back(id_byte);
    }
    for(uint8_t latitude_byte : latitude_bytes) {
        tbsData.push_back(latitude_byte);
    }
    for(uint8_t longitude_byte : longitude_bytes) {
        tbsData.push_back(longitude_byte);
    }
    for(uint8_t elevation_byte : elevation_bytes) {
        tbsData.push_back(elevation_byte);
    }
    for(uint8_t heading_byte : heading_bytes) {
        tbsData.push_back(heading_byte);
    }
    for(uint8_t speed_byte : speed_bytes) {
        tbsData.push_back(speed_byte);
    }
    for(uint8_t send_time_byte : send_time_bytes) {
        tbsData.push_back(send_time_byte);
    }
}

void SecureBSM::deserialize(const std::vector<uint8_t> &buffer) {

    int offset = 0;

    memcpy(&this->sender_id, buffer.data() + offset, sizeof(uint16_t));
    offset += sizeof(uint16_t);

    memcpy(&this->latitude, buffer.data() + offset, sizeof(double));
    offset += sizeof(double);

    memcpy(&this->longitude, buffer.data() + offset, sizeof(double));
    offset += sizeof(double);

    memcpy(&this->elevation, buffer.data() + offset, sizeof(double));
    offset += sizeof(double);

    memcpy(&this->heading, buffer.data() + offset, sizeof(double));
    offset += sizeof(double);

    memcpy(&this->speed, buffer.data() + offset, sizeof(double));
    offset += sizeof(double);

    memcpy(&this->send_time, buffer.data() + offset, sizeof(std::chrono::milliseconds));
    offset += sizeof(std::chrono::milliseconds);

    size_t sig_len = 0;
    memcpy(&sig_len, buffer.data() + offset, sizeof(sig_len));
    offset += sizeof(sig_len);

    this->signature.clear();
    signature.insert(signature.begin(), buffer.data() + offset, buffer.data() + offset + sig_len);
    offset += sig_len;

    size_t key_len = 0;
    memcpy(&key_len, buffer.data() + offset, sizeof(key_len));
    offset += sizeof(key_len);

    this->verification_key.clear();
    verification_key.insert(verification_key.begin(), buffer.data() + offset, buffer.data() + offset + key_len);

}

void SecureBSM::set_signature(std::vector<unsigned char> sig) {
    this->signature.clear();
    this->signature.insert(signature.begin(), sig.begin(), sig.end());
}

void SecureBSM::set_verification_key(std::vector<unsigned char> key) {
    this->verification_key.clear();
    this->verification_key.insert(verification_key.begin(), key.begin(), key.end());
}

std::string SecureBSM::to_string() {
    std::ostringstream oss;
    oss << "sender_id=" << sender_id
        << ", latitude=" << latitude
        << ", longitude=" << longitude
        << ", elevation=" << elevation
        << ", heading=" << heading
        << ", speed=" << speed;
    return oss.str();
}

bool SecureBSM::operator==(const SecureBSM& other) const {
    if(this->sender_id != other.sender_id)
        return false;
    if(this->latitude != other.latitude)
        return false;
    if(this->longitude != other.longitude)
        return false;
    if(this->elevation != other.elevation)
        return false;
    if(this->heading != other.heading)
        return false;
    if(this->speed != other.speed)
        return false;
    if(this->send_time != other.send_time)
        return false;
    if(this->signature != other.signature)
        return false;
    if(this->verification_key != other.verification_key)
        return false;

    return true;
}
