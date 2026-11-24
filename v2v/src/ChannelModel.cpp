// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include "ChannelModel.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace {

constexpr double PI = 3.14159265358979323846;
constexpr double LIGHT_SPEED = 3e8;

double deg2rad(double deg) {
    return deg * PI / 180.0;
}

double haversineDistance(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) {
    double lat1 = deg2rad(lat1_deg);
    double lon1 = deg2rad(lon1_deg);
    double lat2 = deg2rad(lat2_deg);
    double lon2 = deg2rad(lon2_deg);
    double dlat = lat2 - lat1;
    double dlon = lon2 - lon1;

    double a = std::sin(dlat / 2) * std::sin(dlat / 2) +
               std::cos(lat1) * std::cos(lat2) * std::sin(dlon / 2) * std::sin(dlon / 2);
    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));
    return 6371000.0 * c;
}

double freeSpacePathLoss(double distance_m, double frequency_Hz) {
    double lambda = LIGHT_SPEED / frequency_Hz;
    return 20.0 * std::log10(4.0 * PI * distance_m / lambda);
}

double rayleighSample(std::mt19937& gen, double sigma) {
    std::normal_distribution<> dist(0.0, sigma);
    double x = dist(gen);
    double y = dist(gen);
    return std::sqrt(x * x + y * y);
}

std::vector<std::string> splitCsvLine(const std::string& line) {
    std::vector<std::string> out;
    std::string cell;
    std::istringstream ss(line);
    while (std::getline(ss, cell, ',')) {
        out.push_back(cell);
    }
    return out;
}

std::string trim(std::string value) {
    auto not_space = [](unsigned char c) { return !std::isspace(c); };
    value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
    value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());
    return value;
}

bool parseBool(const std::string& value) {
    const std::string clean = trim(value);
    return clean == "1" || clean == "true" || clean == "TRUE" || clean == "yes" || clean == "YES";
}

double parseDoubleOrNaN(const std::unordered_map<std::string, size_t>& columns,
                        const std::vector<std::string>& cells,
                        const std::string& name) {
    auto it = columns.find(name);
    if (it == columns.end() || it->second >= cells.size() || trim(cells[it->second]).empty()) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const std::string clean = trim(cells[it->second]);
    if (clean == "nan" || clean == "NaN" || clean == "NAN") {
        return std::numeric_limits<double>::quiet_NaN();
    }
    if (clean == "inf" || clean == "+inf" || clean == "INF" || clean == "+INF") {
        return std::numeric_limits<double>::infinity();
    }
    if (clean == "-inf" || clean == "-INF") {
        return -std::numeric_limits<double>::infinity();
    }
    return std::stod(clean);
}

std::string metadataValue(const std::string& comment_line) {
    const auto eq = comment_line.find('=');
    if (eq == std::string::npos) {
        return "";
    }
    return trim(comment_line.substr(eq + 1));
}

int parseIntCell(const std::unordered_map<std::string, size_t>& columns,
                 const std::vector<std::string>& cells,
                 const std::string& name) {
    auto it = columns.find(name);
    if (it == columns.end() || it->second >= cells.size()) {
        throw std::runtime_error("spatial channel map row missing column: " + name);
    }
    return std::stoi(trim(cells[it->second]));
}

} // namespace

void StochasticChannelModel::setSeed(uint32_t seed) {
    fading_rng.seed(seed);
}

LinkResult StochasticChannelModel::evaluateLink(const ChannelEndpoint& sender,
                                                const ChannelEndpoint& receiver,
                                                std::chrono::milliseconds) {
    const double txPower_dBm = params.tx_power_dbm;
    const double frequency_Hz = params.frequency_hz;
    const double rxSensitivity_dBm = params.rx_sensitivity_dbm;
    const double pathLossExponent = params.path_loss_exponent;
    constexpr double referenceDistance_m = 1.0;
    // Per-component scale 1/sqrt(2) gives unit mean power (E[|h|^2] = 1), so
    // fading does not bias the average received power.
    constexpr double rayleighScale = 0.70710678118654752;

    double distance = haversineDistance(sender.latitude, sender.longitude,
                                        receiver.latitude, receiver.longitude);
    if (distance < referenceDistance_m) {
        distance = referenceDistance_m;
    }

    double pl_d0 = freeSpacePathLoss(referenceDistance_m, frequency_Hz);
    double path_loss_db = pl_d0 + 10.0 * pathLossExponent * std::log10(distance / referenceDistance_m);
    double fading_db = 0.0;
    if (params.rayleigh_fading) {
        double fading_factor = rayleighSample(fading_rng, rayleighScale);
        fading_db = 20.0 * std::log10(std::max(fading_factor, 1e-12));
    }
    double rx_power_dbm = txPower_dBm - path_loss_db + fading_db;

    LinkResult result;
    result.delivered = rx_power_dbm >= rxSensitivity_dBm;
    result.distance_m = distance;
    result.path_gain_db = -path_loss_db + fading_db;
    result.rss_dbm = rx_power_dbm;
    result.packet_success_probability = result.delivered ? 1.0 : 0.0;
    result.model = name();
    return result;
}

LinkResult IdealChannelModel::evaluateLink(const ChannelEndpoint& sender,
                                           const ChannelEndpoint& receiver,
                                           std::chrono::milliseconds) {
    LinkResult result;
    result.delivered = true;
    result.distance_m = haversineDistance(sender.latitude, sender.longitude,
                                          receiver.latitude, receiver.longitude);
    result.packet_success_probability = 1.0;
    result.model = name();
    return result;
}

ReplayChannelModel::ReplayChannelModel(const std::string& csv_path)
        : source_path(csv_path) {
    std::ifstream file(csv_path);
    if (!file) {
        throw std::runtime_error("could not open replay channel CSV: " + csv_path);
    }

    std::string header;
    if (!std::getline(file, header)) {
        throw std::runtime_error("empty replay channel CSV: " + csv_path);
    }

    std::unordered_map<std::string, size_t> columns;
    auto header_cells = splitCsvLine(header);
    for (size_t i = 0; i < header_cells.size(); ++i) {
        columns[trim(header_cells[i])] = i;
    }

    for (const auto& required : {"time", "sender_id", "receiver_id", "delivered"}) {
        if (!columns.contains(required)) {
            throw std::runtime_error("replay channel CSV missing required column: " + std::string(required));
        }
    }

    std::string line;
    while (std::getline(file, line)) {
        if (trim(line).empty() || line.starts_with("#")) {
            continue;
        }
        auto cells = splitCsvLine(line);
        auto cell = [&](const std::string& name) -> std::string {
            const auto it = columns.find(name);
            if (it == columns.end() || it->second >= cells.size()) {
                return "";
            }
            return trim(cells[it->second]);
        };

        const int64_t time_ms = static_cast<int64_t>(std::llround(std::stod(cell("time")) * 1000.0));
        PairKey key{
            .sender_id = static_cast<unsigned int>(std::stoul(cell("sender_id"))),
            .receiver_id = static_cast<unsigned int>(std::stoul(cell("receiver_id")))
        };

        LinkResult result;
        result.delivered = parseBool(cell("delivered"));
        result.distance_m = parseDoubleOrNaN(columns, cells, "distance_m");
        result.path_gain_db = parseDoubleOrNaN(columns, cells, "path_gain_db");
        result.rss_dbm = parseDoubleOrNaN(columns, cells, "rss_dbm");
        result.sinr_db = parseDoubleOrNaN(columns, cells, "sinr_db");
        result.packet_success_probability = parseDoubleOrNaN(columns, cells, "packet_success_probability");
        result.model = name();
        result.detail = "replay";
        rows_by_pair[key].push_back({
            .time_ms = time_ms,
            .result = result
        });
    }

    for (auto& [_, series] : rows_by_pair) {
        std::sort(series.begin(), series.end(), [](const TimedResult& a, const TimedResult& b) {
            return a.time_ms < b.time_ms;
        });
    }
}

LinkResult ReplayChannelModel::evaluateLink(const ChannelEndpoint& sender,
                                            const ChannelEndpoint& receiver,
                                            std::chrono::milliseconds sim_time) {
    PairKey key{
        .sender_id = sender.id,
        .receiver_id = receiver.id
    };

    auto it = rows_by_pair.find(key);
    if (it != rows_by_pair.end()) {
        const auto& series = it->second;
        auto upper = std::upper_bound(
            series.begin(),
            series.end(),
            sim_time.count(),
            [](int64_t time_ms, const TimedResult& entry) {
                return time_ms < entry.time_ms;
            });
        if (upper != series.begin()) {
            --upper;
            LinkResult result = upper->result;
            result.model = name();
            result.detail = "replay_sample_time_ms=" + std::to_string(upper->time_ms);
            return result;
        }
    }

    LinkResult result;
    result.delivered = false;
    result.distance_m = haversineDistance(sender.latitude, sender.longitude,
                                          receiver.latitude, receiver.longitude);
    result.packet_success_probability = 0.0;
    result.model = name();
    result.detail = "missing_replay_row";
    return result;
}

size_t SpatialReplayChannelModel::CellPairKeyHash::operator()(const CellPairKey& key) const {
    size_t seed = 0;
    auto combine = [&seed](int value) {
        const size_t hashed = std::hash<int>{}(value);
        seed ^= hashed + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2);
    };
    combine(key.sender_cell_x);
    combine(key.sender_cell_y);
    combine(key.receiver_cell_x);
    combine(key.receiver_cell_y);
    return seed;
}

SpatialReplayChannelModel::SpatialReplayChannelModel(const std::string& csv_path)
        : source_path(csv_path) {
    std::ifstream file(csv_path);
    if (!file) {
        throw std::runtime_error("could not open spatial channel map CSV: " + csv_path);
    }

    std::string header;
    while (std::getline(file, header)) {
        const std::string clean = trim(header);
        if (clean.empty()) {
            continue;
        }
        if (clean.starts_with("#")) {
            const std::string key = trim(clean.substr(1, clean.find('=') == std::string::npos
                                                         ? std::string::npos
                                                         : clean.find('=') - 1));
            if (key == "cell_size_m") {
                cell_size_m = std::stod(metadataValue(clean));
            }
            continue;
        }
        break;
    }

    if (trim(header).empty()) {
        throw std::runtime_error("empty spatial channel map CSV: " + csv_path);
    }
    if (!std::isfinite(cell_size_m) || cell_size_m <= 0.0) {
        throw std::runtime_error("spatial channel map cell_size_m must be positive");
    }

    std::unordered_map<std::string, size_t> columns;
    auto header_cells = splitCsvLine(header);
    for (size_t i = 0; i < header_cells.size(); ++i) {
        columns[trim(header_cells[i])] = i;
    }

    for (const auto& required : {
            "sender_cell_x",
            "sender_cell_y",
            "receiver_cell_x",
            "receiver_cell_y",
            "delivered"}) {
        if (!columns.contains(required)) {
            throw std::runtime_error("spatial channel map CSV missing required column: " + std::string(required));
        }
    }

    std::string line;
    while (std::getline(file, line)) {
        if (trim(line).empty() || line.starts_with("#")) {
            continue;
        }
        auto cells = splitCsvLine(line);
        auto cell = [&](const std::string& name) -> std::string {
            const auto it = columns.find(name);
            if (it == columns.end() || it->second >= cells.size()) {
                return "";
            }
            return trim(cells[it->second]);
        };

        CellPairKey key{
            .sender_cell_x = parseIntCell(columns, cells, "sender_cell_x"),
            .sender_cell_y = parseIntCell(columns, cells, "sender_cell_y"),
            .receiver_cell_x = parseIntCell(columns, cells, "receiver_cell_x"),
            .receiver_cell_y = parseIntCell(columns, cells, "receiver_cell_y")
        };

        LinkResult result;
        result.delivered = parseBool(cell("delivered"));
        result.distance_m = parseDoubleOrNaN(columns, cells, "distance_m");
        result.path_gain_db = parseDoubleOrNaN(columns, cells, "path_gain_db");
        result.rss_dbm = parseDoubleOrNaN(columns, cells, "rss_dbm");
        result.sinr_db = parseDoubleOrNaN(columns, cells, "sinr_db");
        result.packet_success_probability = parseDoubleOrNaN(columns, cells, "packet_success_probability");
        result.model = name();
        result.detail = "spatial_cell";
        rows_by_cell_pair[key] = result;
    }
}

int SpatialReplayChannelModel::coordinateToCell(double value) const {
    return static_cast<int>(std::llround(value / cell_size_m));
}

LinkResult SpatialReplayChannelModel::missingResult(const ChannelEndpoint& sender,
                                                    const ChannelEndpoint& receiver,
                                                    const std::string& detail) const {
    LinkResult result;
    result.delivered = false;
    const double dx = receiver.sim_x - sender.sim_x;
    const double dy = receiver.sim_y - sender.sim_y;
    if (std::isfinite(dx) && std::isfinite(dy)) {
        result.distance_m = std::hypot(dx, dy);
    }
    else {
        result.distance_m = haversineDistance(sender.latitude, sender.longitude,
                                              receiver.latitude, receiver.longitude);
    }
    result.packet_success_probability = 0.0;
    result.model = name();
    result.detail = detail;
    return result;
}

LinkResult SpatialReplayChannelModel::evaluateLink(const ChannelEndpoint& sender,
                                                   const ChannelEndpoint& receiver,
                                                   std::chrono::milliseconds) {
    if (!std::isfinite(sender.sim_x) || !std::isfinite(sender.sim_y) ||
        !std::isfinite(receiver.sim_x) || !std::isfinite(receiver.sim_y)) {
        return missingResult(sender, receiver, "missing_runtime_sim_coordinates");
    }

    const CellPairKey key{
        .sender_cell_x = coordinateToCell(sender.sim_x),
        .sender_cell_y = coordinateToCell(sender.sim_y),
        .receiver_cell_x = coordinateToCell(receiver.sim_x),
        .receiver_cell_y = coordinateToCell(receiver.sim_y)
    };

    auto it = rows_by_cell_pair.find(key);
    if (it == rows_by_cell_pair.end()) {
        return missingResult(sender, receiver, "missing_spatial_cell");
    }

    LinkResult result = it->second;
    result.model = name();
    result.detail = "cell_size_m=" + std::to_string(cell_size_m) +
                    ";sender_cell=(" + std::to_string(key.sender_cell_x) + ":" + std::to_string(key.sender_cell_y) +
                    ");receiver_cell=(" + std::to_string(key.receiver_cell_x) + ":" + std::to_string(key.receiver_cell_y) + ")";
    return result;
}
