// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_CHANNELMODEL_HPP
#define CV_DT_CHANNELMODEL_HPP

#include <chrono>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <unordered_map>

struct ChannelEndpoint {
    unsigned int id = 0;
    double latitude = 0.0;
    double longitude = 0.0;
    double sim_x = 0.0;
    double sim_y = 0.0;
    double speed = 0.0;
    double heading = 0.0;
};

struct LinkResult {
    bool delivered = false;
    double distance_m = std::numeric_limits<double>::quiet_NaN();
    double path_gain_db = std::numeric_limits<double>::quiet_NaN();
    double rss_dbm = std::numeric_limits<double>::quiet_NaN();
    double sinr_db = std::numeric_limits<double>::quiet_NaN();
    double packet_success_probability = std::numeric_limits<double>::quiet_NaN();
    std::string model = "unknown";
    std::string detail;
};

class ChannelModel {
public:
    virtual ~ChannelModel() = default;

    virtual LinkResult evaluateLink(const ChannelEndpoint& sender,
                                    const ChannelEndpoint& receiver,
                                    std::chrono::milliseconds sim_time) = 0;

    [[nodiscard]] virtual std::string name() const = 0;

    virtual void setSeed(uint32_t) {}
};

/**
 * @brief Log-distance path loss with Rayleigh fading and a receive-sensitivity threshold.
 */
class StochasticChannelModel final : public ChannelModel {
public:
    struct Parameters {
        double tx_power_dbm = 23.0;
        double rx_sensitivity_dbm = -90.0;
        double path_loss_exponent = 3.5;
        double frequency_hz = 5.92e9;
        bool rayleigh_fading = true;
    };

    StochasticChannelModel() = default;
    explicit StochasticChannelModel(const Parameters& parameters) : params(parameters) {}

    void setSeed(uint32_t seed) override;

    LinkResult evaluateLink(const ChannelEndpoint& sender,
                            const ChannelEndpoint& receiver,
                            std::chrono::milliseconds sim_time) override;

    [[nodiscard]] std::string name() const override { return "stochastic"; }

    [[nodiscard]] const Parameters& parameters() const { return params; }

private:
    Parameters params;
    std::mt19937 fading_rng{std::random_device{}()};
};

/**
 * @brief Every packet is delivered (perfect communication), for ablations.
 */
class IdealChannelModel final : public ChannelModel {
public:
    LinkResult evaluateLink(const ChannelEndpoint& sender,
                            const ChannelEndpoint& receiver,
                            std::chrono::milliseconds sim_time) override;

    [[nodiscard]] std::string name() const override { return "ideal"; }
};

class ReplayChannelModel final : public ChannelModel {
public:
    explicit ReplayChannelModel(const std::string& csv_path);

    LinkResult evaluateLink(const ChannelEndpoint& sender,
                            const ChannelEndpoint& receiver,
                            std::chrono::milliseconds sim_time) override;

    [[nodiscard]] std::string name() const override { return "replay"; }

    [[nodiscard]] const std::string& sourcePath() const { return source_path; }

private:
    struct PairKey {
        unsigned int sender_id = 0;
        unsigned int receiver_id = 0;

        bool operator<(const PairKey& other) const {
            if (sender_id != other.sender_id) return sender_id < other.sender_id;
            return receiver_id < other.receiver_id;
        }
    };

    struct TimedResult {
        int64_t time_ms = 0;
        LinkResult result;
    };


    std::string source_path;
    std::map<PairKey, std::vector<TimedResult>> rows_by_pair;
};

class SpatialReplayChannelModel final : public ChannelModel {
public:
    explicit SpatialReplayChannelModel(const std::string& csv_path);

    LinkResult evaluateLink(const ChannelEndpoint& sender,
                            const ChannelEndpoint& receiver,
                            std::chrono::milliseconds sim_time) override;

    [[nodiscard]] std::string name() const override { return "spatial-replay"; }

    [[nodiscard]] const std::string& sourcePath() const { return source_path; }
    [[nodiscard]] double cellSizeMeters() const { return cell_size_m; }

private:
    struct CellPairKey {
        int sender_cell_x = 0;
        int sender_cell_y = 0;
        int receiver_cell_x = 0;
        int receiver_cell_y = 0;

        bool operator==(const CellPairKey& other) const {
            return sender_cell_x == other.sender_cell_x &&
                   sender_cell_y == other.sender_cell_y &&
                   receiver_cell_x == other.receiver_cell_x &&
                   receiver_cell_y == other.receiver_cell_y;
        }
    };

    struct CellPairKeyHash {
        size_t operator()(const CellPairKey& key) const;
    };

    int coordinateToCell(double value) const;
    LinkResult missingResult(const ChannelEndpoint& sender,
                             const ChannelEndpoint& receiver,
                             const std::string& detail) const;

    std::string source_path;
    double cell_size_m = 5.0;
    std::unordered_map<CellPairKey, LinkResult, CellPairKeyHash> rows_by_cell_pair;
};

#endif // CV_DT_CHANNELMODEL_HPP
