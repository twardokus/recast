// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

//
// Created by Geoff Twardokus on 6/30/26.
//


#ifndef CV_DIGITAL_TWIN_UTILITIES_HPP
#define CV_DIGITAL_TWIN_UTILITIES_HPP


#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>

namespace Utilities {
    inline std::string currentDateTimeString() {
        const auto now = std::chrono::system_clock::now();
        const std::time_t now_time = std::chrono::system_clock::to_time_t(now);

        std::tm local_tm{};

#if defined(_WIN32)
        localtime_s(&local_tm, &now_time);
#else
        localtime_r(&now_time, &local_tm);
#endif

        std::ostringstream oss;
        oss << std::put_time(&local_tm, "%Y%m%d_%H%M%S");
        return oss.str();
    }
}
#endif //CV_DIGITAL_TWIN_UTILITIES_HPP
