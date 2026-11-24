// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include "uniD.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <unordered_set>
#include <algorithm>
#include <memory>
#include <vector>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include "Vehicle.hpp"
#include "SimManager.hpp"
#include "Log.h"

#include <cmath>

// Converts local Cartesian coordinates (xCenter, yCenter) + offsets into
// WGS84 geographic coordinates (longitude, latitude) for UTM Zone 32N.
// Inputs:  xCenter, yCenter, xOffset, yOffset  (all meters, double)
// Outputs: xGeo = longitude (degrees), yGeo = latitude (degrees)
void localToWGS84(double xCenter, double yCenter,
                  double xOffset, double yOffset,
                  double &xGeo, double &yGeo)
{
    // Step 1: Compute UTM coordinates
    double easting  = xCenter + xOffset;
    double northing = yCenter + yOffset;

    // Step 2: Define WGS84 ellipsoid constants
    constexpr double a = 6378137.0;           // semi-major axis (meters)
    constexpr double f = 1.0 / 298.257223563; // flattening
    constexpr double k0 = 0.9996;             // scale factor
    const double e = std::sqrt(f * (2 - f));  // eccentricity (runtime constant)
    const double e1sq = e * e / (1 - e * e);

    // Step 3: Zone 32N parameters
    constexpr int zone = 32;
    constexpr double lon0 = (zone - 1) * 6 - 180 + 3; // central meridian
    constexpr double lon0_rad = lon0 * M_PI / 180.0;

    // Step 4: Remove false easting and northing (northing untouched in N hemisphere)
    double x = easting - 500000.0;
    double y = northing;

    // Step 5: Compute the footprint latitude
    double M = y / k0;
    double mu = M / (a * (1 - std::pow(e, 2) / 4.0 - 3 * std::pow(e, 4) / 64.0 - 5 * std::pow(e, 6) / 256.0));

    double e1 = (1.0 - std::sqrt(1.0 - e * e)) / (1.0 + std::sqrt(1.0 - e * e));

    double J1 = (3.0 * e1 / 2.0 - 27.0 * std::pow(e1, 3) / 32.0);
    double J2 = (21.0 * std::pow(e1, 2) / 16.0 - 55.0 * std::pow(e1, 4) / 32.0);
    double J3 = (151.0 * std::pow(e1, 3) / 96.0);
    double J4 = (1097.0 * std::pow(e1, 4) / 512.0);

    double fp = mu + J1 * std::sin(2.0 * mu)
                + J2 * std::sin(4.0 * mu)
                + J3 * std::sin(6.0 * mu)
                + J4 * std::sin(8.0 * mu);

    // Step 6: Compute latitude and longitude
    double sin_fp = std::sin(fp);
    double cos_fp = std::cos(fp);
    double tan_fp = std::tan(fp);

    double C1 = e1sq * cos_fp * cos_fp;
    double T1 = tan_fp * tan_fp;
    double R1 = a * (1 - e * e) / std::pow(1 - e * e * sin_fp * sin_fp, 1.5);
    double N1 = a / std::sqrt(1 - e * e * sin_fp * sin_fp);
    double D = x / (N1 * k0);

    // Latitude (radians)
    double Q1 = N1 * tan_fp / R1;
    double Q2 = (D * D / 2.0);
    double Q3 = (5.0 + 3.0 * T1 + 10.0 * C1 - 4.0 * C1 * C1 - 9.0 * e1sq) * std::pow(D, 4) / 24.0;
    double Q4 = (61.0 + 90.0 * T1 + 298.0 * C1 + 45.0 * T1 * T1 - 252.0 * e1sq - 3.0 * C1 * C1) * std::pow(D, 6) / 720.0;
    double lat_rad = fp - Q1 * (Q2 - Q3 + Q4);

    // Longitude (radians)
    double Q5 = D;
    double Q6 = (1.0 + 2.0 * T1 + C1) * std::pow(D, 3) / 6.0;
    double Q7 = (5.0 - 2.0 * C1 + 28.0 * T1 - 3.0 * C1 * C1 + 8.0 * e1sq + 24.0 * T1 * T1) * std::pow(D, 5) / 120.0;
    double lon_rad = lon0_rad + (Q5 - Q6 + Q7) / cos_fp;

    // Step 7: Convert to degrees
    yGeo = lat_rad * 180.0 / M_PI;
    xGeo = lon_rad * 180.0 / M_PI;
}

uniDInterface::uniDInterface(std::string& path_to_unid,
                             std::shared_ptr<SimManager> sm) {

    std::string data_dir = path_to_unid;
    data_dir.append("/data");
    if(!std::filesystem::is_directory(data_dir)) {
        throw std::runtime_error("No data directory found in " + path_to_unid +
                                 "\nAre you sure --highD parameter was correct?");
    }
    this->uniD_path_root = path_to_unid;

    preprocess_dataset();

    this->simManager = sm;

}

uniDInterface::~uniDInterface() {

}

void uniDInterface::preprocess_dataset() {

    std::string meta_file_path = this->uniD_path_root + "/data/00_recordingMeta.csv";
    std::string data_file_path = this->uniD_path_root + "/data/00_tracks.csv";

    std::ifstream meta_file(meta_file_path);

    if(!meta_file.is_open()) {
        throw std::runtime_error("Failed to open the metadata file");
    }

    std::string header_row;
    getline(meta_file, header_row);
    std::stringstream ss_headers(header_row);

    std::vector<std::string> headers;
    std::string header_cell;
    while(getline(ss_headers, header_cell, ',')) {
        headers.push_back(header_cell);
    }

    std::string data_row;
    getline(meta_file, data_row);
    std::stringstream ss_data(data_row);

    std::vector<double> data;
    std::string data_cell;
    while(getline(ss_data, data_cell, ',')) {
        double value;
        try {
            value = std::stod(data_cell);
            data.push_back(value);
        }
        catch(std::invalid_argument &e) {
            // This can happen because data, e.g. the day of week, is a string that can't be directly
            // converted into a double

            const std::string error_message = "Invalid weekday value or other string found while pre-processing uniD";
            if(data_cell == "monday" ||
               data_cell == "tuesday" ||
               data_cell == "wednesday" ||
               data_cell == "thursday" ||
               data_cell == "friday" ||
               data_cell == "saturday" ||
               data_cell == "sunday")  {

                switch(data_cell.at(0)) {
                    case 'm':
                        // Monday
                        value = 0;
                        break;
                    case 't':
                        // Tuesday or Thursday
                        switch(data_cell.at(1)) {
                            case 'u':
                                value = 1;
                                break;
                            case 'h':
                                value = 3;
                                break;
                            default:
                                throw std::runtime_error(error_message);
                        }
                        break;
                    case 'w':
                        // Wednesday
                        value = 2;
                        break;
                    case 'f':
                        // Friday
                        value = 4;
                        break;
                    case 's':
                        // Saturday or Sunday
                        switch(data_cell.at(1)) {
                            case 'a':
                                value = 5;
                                break;
                            case 'u':
                                value = 6;
                                break;
                            default:
                                throw std::runtime_error(error_message);
                        }
                        break;
                    default:
                        throw std::runtime_error(error_message);
                }
            }
            else {
                throw std::runtime_error(error_message);
            }
            data.push_back(value);
        }

    }
    meta_file.close();

    if(headers.size() != data.size()) {
        throw std::runtime_error("Read different number of headers than values - preprocessing error");
    }

    for(std::size_t i = 0; i < headers.size(); i++) {
        metadata.insert({headers.at(i), data.at(i)});
    }

    // we're going by time, so we should store vehicles present at each time step with their info

    // trackID indicates the vehicle
    // frame indicates time, with frame rate (Hz) given in the metadata file
    //  -> we have it, then, in metadata['frameRate']

    // duration is given, assuming seconds as SI unit
    const double duration_milliseconds = metadata["duration"] * 1000;

    // TODO: properly interpolate between points when frames are not 1ms apart

    tracks.reserve(static_cast<unsigned long>(duration_milliseconds));
    for(size_t i = 0; i < static_cast<size_t>(duration_milliseconds); i ++) {
        if(i % 100 == 0) {
            std::ostringstream oss;
            oss << "Preallocating frame " << i << " of " << duration_milliseconds << ": "
                << std::fixed << std::setprecision(2)
                << (static_cast<double>(i) / duration_milliseconds) * 100.0 << "%\n";
            std::cout << oss.str();
        }
        tracks.emplace_back();
        for(size_t j = 0; j < static_cast<size_t>(metadata["numTracks"]); j++) {
            tracks.at(i).push_back(std::make_shared<StepData>());
        }
    }

    std::ifstream data_file(data_file_path);
    if(!data_file.is_open()) {
        throw std::runtime_error("Failed to open the data path for uniD");
    }

    std::string data_headers;
    getline(data_file, data_headers);
    std::vector<std::string> data_header_fields;
    std::stringstream ss_data_headers(data_headers);
    std::string next_header;
    while(getline(ss_data_headers, next_header, ',')) {
        data_header_fields.push_back(next_header);
    }

    std::string record;
    while(getline(data_file, record)) {
        std::replace(record.begin(), record.end(), ',', ' ');
        std::stringstream ss_record(record);

        std::shared_ptr<StepData> s = std::make_shared<StepData>();
        uint16_t recordingId, frame, trackLifetime;
        ss_record >> recordingId;
        ss_record >> s->trackID;
        ss_record >> frame;
        ss_record >> trackLifetime;
        ss_record >> s->xCenter;
        ss_record >> s->yCenter;
        ss_record >> s->heading;
        ss_record >> s->width;
        ss_record >> s->length;
        ss_record >> s->xVelocity;
        ss_record >> s->yVelocity;
        ss_record >> s->xAcceleration;
        ss_record >> s->yAcceleration;
        ss_record >> s->lonVelocity;
        ss_record >> s->latVelocity;
        ss_record >> s->lonAcceleration;
        ss_record >> s->latAcceleration;
        s->active = true;
        tracks.at(frame).at(s->trackID) = s;
    }

    // Now we need to reduce this to only vehicle tracks.
    // We can identify vehicles by the width and length being non-zero
    for(auto& t : tracks) {

        t.erase(
                std::remove_if(
                        t.begin(),
                        t.end(),
                        [](std::shared_ptr<StepData> s) {return s->width == 0 || s->length == 0;} // condition
                ),
                t.end()
        );
    }

    for (auto& t : tracks) {
        // This means somehow we think there are more vehicles than were present in the trace
        if(t.size() > metadata["numVehicles"])
            throw std::runtime_error("We have a problem, Scotty!");
    }

}

void uniDInterface::advance(std::chrono::milliseconds sim_time) {

    // TODO: deal with the frame/time scaling issue (tracks are indexed by
    // frame at metadata["frameRate"], but sim_time advances in milliseconds)

    current_truths.clear();

    if (sim_time.count() < 0 ||
        static_cast<size_t>(sim_time.count()) >= tracks.size()) {
        return;
    }

    std::vector<int> present_vehicles;
    for(auto& step : tracks.at(sim_time.count())) {
        present_vehicles.push_back(step->trackID);
    }

    for(size_t i = 0; i < present_vehicles.size(); i++) {
        auto vID = present_vehicles.at(i);
    // Go over all the possible vehicle tracks
        std::shared_ptr<StepData> s = tracks.at(sim_time.count()).at(i);
        if(s->active) {
            double lon, lat;
            localToWGS84(s->xCenter, s->yCenter, metadata["xUtmOrigin"], metadata["yUtmOrigin"], lon, lat);

            VehicleTruth truth;
            truth.id = static_cast<unsigned int>(vID);
            truth.latitude = lat;
            truth.longitude = lon;
            truth.elevation = 0.0;
            truth.vx = s->xVelocity;
            truth.vy = s->yVelocity;
            truth.speed = std::sqrt(pow(s->xVelocity, 2) + pow(s->yVelocity, 2));
            truth.heading = s->heading;
            truth.active = true;

            current_truths.push_back(truth);

        }

    }


}

std::vector<VehicleTruth> uniDInterface::currentVehicles() const {
    return current_truths;
}

BackendCapabilities uniDInterface::capabilities() const {
    return {
            .can_set_speed = false,
            .can_slow_down = false,
            .can_move_vehicle = false,
            .can_change_route = false,
            .is_replay_only = true
    };
}

bool uniDInterface::applyControl(const VehicleControlCommand& command) {
    (void)command;
    return false;
}
