// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include "helpers.hpp"

#include <cmath>

constexpr double EARTH_RADIUS_M = 6371000.0; // meters

double Helpers::haversine_distance(double lat1_deg, double lon1_deg,
                                   double lat2_deg, double lon2_deg) {
    // Convert degrees to radians
    auto deg2rad = [](double deg) {
        return deg * M_PI / 180.0;
    };

    double lat1 = deg2rad(lat1_deg);
    double lon1 = deg2rad(lon1_deg);
    double lat2 = deg2rad(lat2_deg);
    double lon2 = deg2rad(lon2_deg);

    double dlat = lat2 - lat1;
    double dlon = lon2 - lon1;

    double a = std::sin(dlat / 2) * std::sin(dlat / 2) +
               std::cos(lat1) * std::cos(lat2) *
               std::sin(dlon / 2) * std::sin(dlon / 2);

    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));

    return EARTH_RADIUS_M * c; // distance in meters
}

std::vector<unsigned char> Helpers::get_random_byte_vector(size_t num_bytes) {
    std::vector<unsigned char> bytes;
    bytes.reserve(num_bytes);

    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<uint8_t> dis(0, 255);

    for (size_t i = 0; i < num_bytes; i++) {
        bytes.emplace_back(dis(gen));
    }

    return bytes;
}
std::uint64_t Helpers::splitmix64(std::uint64_t value) {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31);
}

double Helpers::keyed_uniform01(std::uint64_t seed, std::uint64_t key) {
    const std::uint64_t mixed = splitmix64(splitmix64(seed) ^ key);
    // Keep the top 53 bits: the full precision of a double mantissa.
    return static_cast<double>(mixed >> 11) * 0x1.0p-53;
}
