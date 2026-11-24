// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef CV_DT_CSV_LOG_HPP
#define CV_DT_CSV_LOG_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <ostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

/**
 * @brief Append-only CSV log that streams rows to disk.
 *
 * Simulation logs can grow with (vehicles^2 x steps), so rows are written as
 * they are produced instead of being held in memory until the end of a run.
 * Rows pushed before open() are buffered and written when the file opens.
 *
 * @tparam Entry Row type; open() supplies the header and a row formatter.
 */
template <typename Entry>
class CsvLog {
public:
    using RowWriter = std::function<void(std::ostream&, const Entry&)>;

    /**
     * @brief Open the output file, write the header, and flush buffered rows.
     */
    void open(const std::filesystem::path& path, const std::string& header, RowWriter writer) {
        close();
        file.open(path, std::ios::out | std::ios::trunc);
        if (!file.is_open()) {
            throw std::runtime_error("could not open log file: " + path.string());
        }
        file_path = path;
        row_writer = std::move(writer);
        file << header << "\n";
        for (const auto& entry : pending) {
            row_writer(file, entry);
        }
        pending.clear();
        pending.shrink_to_fit();
    }

    /**
     * @brief Append a row (written immediately if the log is open).
     */
    void push_back(const Entry& entry) {
        rows++;
        if (file.is_open()) {
            row_writer(file, entry);
        }
        else {
            pending.push_back(entry);
        }
    }

    /**
     * @brief Stream for trailing content such as summary comments. Requires open().
     */
    std::ostream& stream() {
        if (!file.is_open()) {
            throw std::logic_error("log is not open");
        }
        return file;
    }

    void close() {
        if (file.is_open()) {
            file.close();
        }
    }

    [[nodiscard]] bool isOpen() const { return file.is_open(); }
    [[nodiscard]] std::size_t size() const { return rows; }
    [[nodiscard]] const std::filesystem::path& path() const { return file_path; }

private:
    std::ofstream file;
    std::filesystem::path file_path;
    RowWriter row_writer;
    std::vector<Entry> pending;
    std::size_t rows = 0;
};

/**
 * @brief Streaming summary statistics with approximate quantiles.
 *
 * Tracks count, mean, mean of squares, and max exactly. Quantiles use
 * logarithmic bins with ~0.1% relative precision, so memory depends on the
 * range of values rather than on how many are added.
 */
class StreamingStats {
public:
    void add(double value) {
        if (!std::isfinite(value)) {
            return;
        }
        count++;
        sum += value;
        sum_sq += value * value;
        max = std::max(max, value);
        if (value <= MIN_POSITIVE) {
            nonpositive++;
        }
        else {
            bins[binFor(value)]++;
        }
    }

    [[nodiscard]] std::uint64_t size() const { return count; }
    [[nodiscard]] double mean() const { return count ? sum / static_cast<double>(count) : 0.0; }
    [[nodiscard]] double rms() const { return count ? std::sqrt(sum_sq / static_cast<double>(count)) : 0.0; }
    [[nodiscard]] double maximum() const { return count ? max : 0.0; }

    /**
     * @brief Approximate quantile q in [0, 1] (value at index q * (n - 1)).
     */
    [[nodiscard]] double quantile(double q) const {
        if (count == 0) {
            return 0.0;
        }
        const auto target = static_cast<std::uint64_t>(q * static_cast<double>(count - 1));
        if (target < nonpositive) {
            return 0.0;
        }
        std::uint64_t seen = nonpositive;
        for (const auto& [bin, n] : bins) {
            seen += n;
            if (seen > target) {
                return valueFor(bin);
            }
        }
        return max;
    }

private:
    static constexpr double MIN_POSITIVE = 1e-12;
    static constexpr double LOG_STEP = 0.001; // ~0.1% relative bin width

    static std::int64_t binFor(double value) {
        return static_cast<std::int64_t>(std::floor(std::log(value) / LOG_STEP));
    }
    static double valueFor(std::int64_t bin) {
        return std::exp((static_cast<double>(bin) + 0.5) * LOG_STEP);
    }

    std::uint64_t count = 0;
    std::uint64_t nonpositive = 0;
    double sum = 0.0;
    double sum_sq = 0.0;
    double max = -std::numeric_limits<double>::infinity();
    std::map<std::int64_t, std::uint64_t> bins;
};

#endif // CV_DT_CSV_LOG_HPP
