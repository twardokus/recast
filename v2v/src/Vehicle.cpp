// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <stdexcept>
#include <iostream>
#include <openssl/x509.h>
#include <limits>
#include <random>
#include <sstream>
#include <unordered_map>
#include <utility>

#include "Channel.hpp"
#include "Log.h"
#include "V2XSecurity.hpp"
#include "Vehicle.hpp"
#include "SimManager.hpp"
#include "SecureBSM.hpp"
#include "helpers.hpp"


static void printState(const char* tag,
                       unsigned id,
                       std::chrono::milliseconds now,
                       const Eigen::Vector4d& x)
{
    std::cout << "[" << tag << "] veh=" << id
              << " t=" << now.count()/1000.0
              << " x=" << x(0) << " y=" << x(1)
              << " vx=" << x(2) << " vy=" << x(3)
              << "\n";
}

// Vehicle constructor
Vehicle::Vehicle(std::shared_ptr<SimManager> sm)
        : Vehicle(std::move(sm), std::chrono::milliseconds(0)) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<uint8_t> dis(0, 100);
    last_bsm_tx_time = std::chrono::milliseconds(dis(gen));
}

Vehicle::Vehicle(std::shared_ptr<SimManager> sm,
                 std::chrono::milliseconds initial_bsm_tx_time) {
    bsm_tx_interval = std::chrono::milliseconds(100);
    last_bsm_tx_time = initial_bsm_tx_time;

    myManager = std::move(sm);

    if (!myManager || !myManager->get_channel()) {
        Logger::logFatal("SimManager must have a valid channel assigned before adding vehicles");
        throw std::runtime_error("SimManager initialization error: missing channel");
    }

    set_channel(myManager->get_channel());
    latitude = longitude = elevation = speed = heading = 0;
    initialize();
}

void Vehicle::predict(double dt)
{
    // State transition
    Eigen::Matrix4d F;
    F << 1, 0, dt, 0,
            0, 1, 0, dt,
            0, 0, 1, 0,
            0, 0, 0, 1;

    // Process noise: continuous white-noise acceleration with spectral
    // density process_noise_q (m^2/s^3). Unlike a piecewise-constant
    // discretization, this composes exactly: predicting over dt1 then dt2
    // equals predicting over dt1 + dt2, so the 1 ms tick path and the
    // timeline replay (which jumps between measurement times) agree.
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;

    Eigen::Matrix4d Q;
    Q << dt3/3, 0,      dt2/2, 0,
            0,      dt3/3, 0,      dt2/2,
            dt2/2,  0,      dt,     0,
            0,      dt2/2,  0,      dt;

    Q *= process_noise_q;

    // Predict
    x_hat = F * x_hat;
    P = F * P * F.transpose() + Q;

    static bool printed = false;
    if (!printed && this->id == 0) {
        std::cout << "[KF] q=" << process_noise_q
                  << " dt=" << dt
                  << " Q00=" << (dt*dt*dt/3.0)*process_noise_q
                  << std::endl;
        printed = true;
    }
    if (std::abs(x_hat(0)) > 1e5 || std::abs(x_hat(1)) > 1e5) {
        printState("AFTER_PREDICT", id, last_tick_time, x_hat);
        std::cout << "    dt=" << dt << "\n";
        throw std::runtime_error("estimator state exceeded 100 km from the origin");
    }

}

void Vehicle::update(const Measurement& m)
{
    Eigen::Matrix<double, 2, 4> H;
    H << 1,0,0,0,
            0,1,0,0;

    // Innovation
    Eigen::Vector2d y = m.z - H * x_hat;

    // Innovation covariance
    Eigen::Matrix2d S = H * P * H.transpose() + m.R;

    // ---- NIS (uses PRIOR state/covariance) ----
    last_nis = y.transpose() * S.inverse() * y;

    // Kalman gain
    Eigen::Matrix<double, 4, 2> K = P * H.transpose() * S.inverse();

    // State update
    x_hat = x_hat + K * y;

    // Covariance update
    Eigen::Matrix4d I = Eigen::Matrix4d::Identity();
    P = (I - K * H) * P;

    if (std::abs(x_hat(0)) > 1e5 || std::abs(x_hat(1)) > 1e5) {
        printState("AFTER_UPDATE", id, m.time, x_hat);
        std::cout << "    meas z=(" << m.z(0) << "," << m.z(1) << ")\n";
        throw std::runtime_error("estimator state exceeded 100 km from the origin");
    }
    tripwire("UPDATE", m.time);
}

void Vehicle::updateOOSMApprox(const Measurement& m)
{
    Measurement compensated = m;
    const double delay_dt = std::max(0.0, (last_tick_time - m.time).count() / 1000.0);
    compensated.time = last_tick_time;
    compensated.z(0) += x_hat(2) * delay_dt;
    compensated.z(1) += x_hat(3) * delay_dt;
    update(compensated);
}

void Vehicle::updateCompensated(const Measurement& m)
{
    // Updates the current state with a late measurement without revising the
    // history: the measurement is modeled against the current state mapped
    // back to the observation time, z = H F(-d) x_now + v, and R is inflated
    // by the position process noise accumulated over the delay d. Ignoring the
    // correlation between that noise and the current state is the
    // approximation that full replay avoids.
    const double d = std::max(0.0, (last_tick_time - m.time).count() / 1000.0);
    Eigen::Matrix<double, 2, 4> H;
    H << 1, 0, -d,  0,
         0, 1,  0, -d;
    const Eigen::Matrix2d R = m.R + Eigen::Matrix2d::Identity() * (process_noise_q * d * d * d / 3.0);

    const Eigen::Vector2d y = m.z - H * x_hat;
    const Eigen::Matrix2d S = H * P * H.transpose() + R;
    last_nis = y.transpose() * S.inverse() * y;

    const Eigen::Matrix<double, 4, 2> K = P * H.transpose() * S.inverse();
    x_hat = x_hat + K * y;
    P = (Eigen::Matrix4d::Identity() - K * H) * P;
    tripwire("UPDATE_COMPENSATED", m.time);
}

void Vehicle::updateMeasurementOnly(const Measurement& m)
{
    Eigen::Matrix<double, 2, 4> H;
    H << 1,0,0,0,
            0,1,0,0;

    Eigen::Vector2d y = m.z - H * x_hat;
    Eigen::Matrix2d S = H * P * H.transpose() + m.R;
    last_nis = y.transpose() * S.inverse() * y;

    double dt = (m.time - last_update_time).count() / 1000.0;
    if (dt > 1e-9) {
        x_hat(2) = (m.z(0) - x_hat(0)) / dt;
        x_hat(3) = (m.z(1) - x_hat(1)) / dt;
    }

    x_hat(0) = m.z(0);
    x_hat(1) = m.z(1);

    P.setIdentity();
    P(0,0) = m.R(0,0);
    P(1,1) = m.R(1,1);
    P(2,2) = 100;
    P(3,3) = 100;

    tripwire("UPDATE_MEASUREMENT_ONLY", m.time);
}

void Vehicle::setEstimatorSeed(uint32_t seed)
{
    estimator_rng.seed(seed);
    particles_initialized = false;
}

void Vehicle::setParticleCount(size_t count)
{
    particle_count = std::max<size_t>(10, count);
    particles_initialized = false;
}

void Vehicle::initializeParticlesFromState()
{
    particles.clear();
    particle_weights.clear();
    particles.reserve(particle_count);
    particle_weights.assign(particle_count, 1.0 / static_cast<double>(particle_count));

    std::normal_distribution<double> pos_noise(0.0, 2.0);
    std::normal_distribution<double> vel_noise(0.0, 1.0);

    for (size_t i = 0; i < particle_count; ++i) {
        Eigen::Vector4d p = x_hat;
        p(0) += pos_noise(estimator_rng);
        p(1) += pos_noise(estimator_rng);
        p(2) += vel_noise(estimator_rng);
        p(3) += vel_noise(estimator_rng);
        particles.push_back(p);
    }

    particles_initialized = true;
    syncStateFromParticles();
}

void Vehicle::predictParticles(double dt)
{
    if (!particles_initialized) {
        initializeParticlesFromState();
    }

    // Sample per-axis (position, velocity) noise from the same continuous
    // white-noise acceleration covariance used by predict():
    //   q * [dt^3/3, dt^2/2; dt^2/2, dt],
    // via its Cholesky factor [sqrt(dt^3/3), 0; sqrt(3 dt)/2, sqrt(dt)/2].
    const double q_std = std::sqrt(std::max(0.0, process_noise_q));
    const double l11 = std::sqrt(dt * dt * dt / 3.0);
    const double l21 = std::sqrt(3.0 * dt) / 2.0;
    const double l22 = std::sqrt(dt) / 2.0;
    std::normal_distribution<double> standard_normal(0.0, 1.0);

    for (auto& p : particles) {
        const double zx1 = standard_normal(estimator_rng);
        const double zx2 = standard_normal(estimator_rng);
        const double zy1 = standard_normal(estimator_rng);
        const double zy2 = standard_normal(estimator_rng);
        p(0) += p(2) * dt + q_std * l11 * zx1;
        p(1) += p(3) * dt + q_std * l11 * zy1;
        p(2) += q_std * (l21 * zx1 + l22 * zx2);
        p(3) += q_std * (l21 * zy1 + l22 * zy2);
    }

    syncStateFromParticles();
}

void Vehicle::updateParticles(const Measurement& m)
{
    if (!particles_initialized) {
        initializeParticlesFromState();
    }

    const double r00 = std::max(1e-9, m.R(0,0));
    const double r11 = std::max(1e-9, m.R(1,1));
    double weight_sum = 0.0;

    for (size_t i = 0; i < particles.size(); ++i) {
        const double dx = m.z(0) - particles[i](0);
        const double dy = m.z(1) - particles[i](1);
        const double exponent = -0.5 * ((dx * dx) / r00 + (dy * dy) / r11);
        particle_weights[i] = std::max(1e-300, std::exp(exponent));
        weight_sum += particle_weights[i];
    }

    if (weight_sum <= 0.0 || !std::isfinite(weight_sum)) {
        std::fill(particle_weights.begin(), particle_weights.end(),
                  1.0 / static_cast<double>(particle_weights.size()));
    }
    else {
        for (auto& w : particle_weights) {
            w /= weight_sum;
        }
    }

    Eigen::Matrix<double, 2, 4> H;
    H << 1,0,0,0,
            0,1,0,0;
    Eigen::Vector2d y = m.z - H * x_hat;
    Eigen::Matrix2d S = H * P * H.transpose() + m.R;
    last_nis = y.transpose() * S.inverse() * y;

    std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>> resampled;
    resampled.reserve(particles.size());

    std::uniform_real_distribution<double> offset_dist(
            0.0, 1.0 / static_cast<double>(particles.size()));
    double u = offset_dist(estimator_rng);
    double c = particle_weights[0];
    size_t i = 0;
    for (size_t m_idx = 0; m_idx < particles.size(); ++m_idx) {
        const double threshold = u + static_cast<double>(m_idx) / static_cast<double>(particles.size());
        while (threshold > c && i + 1 < particles.size()) {
            i++;
            c += particle_weights[i];
        }
        resampled.push_back(particles[i]);
    }

    particles = std::move(resampled);
    std::fill(particle_weights.begin(), particle_weights.end(),
              1.0 / static_cast<double>(particle_weights.size()));

    syncStateFromParticles();
    tripwire("UPDATE_PARTICLES", m.time);
}

void Vehicle::syncStateFromParticles()
{
    if (particles.empty()) {
        return;
    }

    x_hat.setZero();
    for (size_t i = 0; i < particles.size(); ++i) {
        const double w = (i < particle_weights.size()) ? particle_weights[i]
                                                       : 1.0 / static_cast<double>(particles.size());
        x_hat += w * particles[i];
    }

    P.setZero();
    for (size_t i = 0; i < particles.size(); ++i) {
        const double w = (i < particle_weights.size()) ? particle_weights[i]
                                                       : 1.0 / static_cast<double>(particles.size());
        const Eigen::Vector4d d = particles[i] - x_hat;
        P += w * (d * d.transpose());
    }
}

void Vehicle::setMeasurement(const Measurement& m)
{
    meas = m;
    has_measurement = true;
}

void Vehicle::initializeStateFromTruth()
{
    x_hat << truth.x, truth.y, truth.vx, truth.vy;
    state_initialized = true;
    particles_initialized = false;
    if (estimator_method == EstimatorMethod::ParticleFilter) {
        initializeParticlesFromState();
    }
    tripwire("INIT_FROM_TRUTH", std::chrono::milliseconds(0));
}

void Vehicle::setGroundTruth(const GroundTruth& gt)
{
    truth = gt;
}

void Vehicle::advanceEstimator(std::chrono::milliseconds now) {

    // applyMeasurementAtTime() already brought the estimate to 'now' this
    // step; keep its updated flag so this step's NIS is logged exactly once.
    if (timeline_updated_this_step)
    {
        timeline_updated_this_step = false;
        return;
    }

    updated_this_step = false;

    // --- Compute elapsed time since last tick ---
    if (!tick_time_initialized) {
        last_tick_time = now;
        tick_time_initialized = true;
        tripwire("TICK_INIT", now);
        return;
    }

    if (now <= last_tick_time)
        return;

    double dt = (now - last_tick_time).count() / 1000.0;
    last_tick_time = now;

    if (estimator_method == EstimatorMethod::ParticleFilter) {
        predictParticles(dt);
    }
    else if (estimator_method != EstimatorMethod::MeasurementOnly)
        predict(dt);

    // Measurement arrives
    if (has_measurement)
    {
        if (estimator_method == EstimatorMethod::Kalman) {
            update(meas);
            updated_this_step = true;
        }
        else if (estimator_method == EstimatorMethod::OOSMKalman) {
            updateOOSMApprox(meas);
            updated_this_step = true;
        }
        else if (estimator_method == EstimatorMethod::CompensatedKalman) {
            updateCompensated(meas);
            updated_this_step = true;
        }
        else if (estimator_method == EstimatorMethod::MeasurementOnly) {
            updateMeasurementOnly(meas);
            updated_this_step = true;
        }
        else if (estimator_method == EstimatorMethod::ParticleFilter) {
            updateParticles(meas);
            updated_this_step = true;
        }

        if (updated_this_step) {
            last_update_time = now;
        }
        has_measurement = false;
    }

    accumulated_dt = 0.0;
    tripwire("TICK", now);
}

void Vehicle::tick(std::chrono::milliseconds now) {

    /// Kalman Filtering/State Preservation
    advanceEstimator(now);

    /// Process any received messages

    std::shared_ptr<V2XMessage> rx_ptr;

    while(received_message_queue.try_dequeue(rx_ptr)) {

        if(auto secure_msg_ptr = std::dynamic_pointer_cast<SecureBSM>(rx_ptr)) {

            // Don't receive our own messages
            if(secure_msg_ptr->getID() == this->id)
                continue;

            if(myManager->verbose()) {
                Logger::logInfo("Vehicle " + std::to_string(this->id) + " received a SecureBSM");
            }

            std::vector<uint8_t> data_to_verify;
            secure_msg_ptr->create_tbs_vector(data_to_verify);

            std::unique_ptr<EVP_PKEY, V2XSecurity::OpenSSLFree> verify_key;
            std::vector<uint8_t> key_bytes;
            key_bytes = secure_msg_ptr->get_key();
            Vehicle::public_key_from_bytes(key_bytes, verify_key);
            bool result = Vehicle::verify_message(data_to_verify, secure_msg_ptr->get_signature(), verify_key.get());

            if(!result) {
                if(myManager->verbose())
                    Logger::logInfo("\tMessage verification failed, discarding!");
                continue;
            }

            if(myManager->verbose()) {
                Logger::logInfo("\tVerification successful");
                Logger::logInfo("\tContents: " + secure_msg_ptr->to_string());
            }

            /// Update neighbors based on received message
            uint32_t sender = secure_msg_ptr->getID();

            NeighborInfo info;
            info.latitude   = secure_msg_ptr->getLatitude();
            info.longitude  = secure_msg_ptr->getLongitude();
            info.elevation  = secure_msg_ptr->getElevation();
            info.speed      = secure_msg_ptr->getSpeed();
            info.heading    = secure_msg_ptr->getHeading();
            info.timestamp  = secure_msg_ptr->getSendTime();

            neighbors[sender] = info;

        }
        else {
            if(myManager->verbose()) {
                Logger::logInfo("Vehicle " + std::to_string(this->id) + " received a message of unknown type - discarding.");
            }
        }
    }
    // --------------------------------------------------
    // V2X responsiveness: simple collision‑avoidance demo
    // Only active when the simulation manager enables it
    // --------------------------------------------------
    if (myManager && myManager->useLegacyVehicleReactiveV2X())
    {
        constexpr auto avoidanceHold = std::chrono::milliseconds(3000);

        bool threat = false;

        for (const auto& [nid, n] : neighbors) {
            // Break symmetric "both cars brake" behavior by having the
            // higher-ID vehicle yield when a conflict is predicted.
            if (id > nid && willCollide(n)) {
                threat = true;
                break;
            }
        }

        if (threat) {
            collisionAvoidanceHoldUntil = now + avoidanceHold;
        }

        if (threat || now < collisionAvoidanceHoldUntil) {
            if (!isAvoidingCollision) {
                myManager->emitStoppingVisualization(id, 3.0);
            }
            myManager->requestTrafficControl({
                    .vehicle_id = id,
                    .type = VehicleControlType::SlowDown,
                    .target_speed = 0.0,
                    .decel = 12.0
            });
            isAvoidingCollision = true;
        }
        else if (isAvoidingCollision) {
            myManager->requestTrafficControl({
                    .vehicle_id = id,
                    .type = VehicleControlType::ReleaseSpeedControl
            });
            isAvoidingCollision = false;
        }
    }

    // Send a message if it's time to do that
    if(now - last_bsm_tx_time > bsm_tx_interval) {
        if(myManager->verbose()) {
            std::ostringstream oss;
            oss << "Vehicle " << this->id << " transmitting BSM at " << now.count() << "ms";
            Logger::logInfo(oss.str());
        }
        std::shared_ptr<SecureBSM> msg = std::make_shared<SecureBSM>(this->id, this->latitude, this->longitude,
                                                                     this->elevation, this->heading, this->speed, now);
        std::vector<uint8_t> tbsData;
        msg->create_tbs_vector(tbsData);
        std::vector<uint8_t> signature;
        sign_message(tbsData, signature);
        msg->set_signature(signature);
        std::vector<uint8_t> signing_key;
        get_public_key(signing_key);
        msg->set_verification_key(signing_key);

        std::vector<uint8_t> serialized_secure_msg;
        msg->serialize(serialized_secure_msg);

        this->channel->queue_message(msg, shared_from_this());
        last_bsm_tx_time = now;
    }

}

void Vehicle::initialize() {
    V2XSecurity::create_ec_keypair(this->pkey);
    this->id = next_id;
    next_id++;
    Logger::logInfo("Initialized vehicle " + std::to_string(this->id));

    x_hat.setZero();

    P = Eigen::Matrix4d::Identity();
    P(0,0) = 100;
    P(1,1) = 100;
    P(2,2) = 100;
    P(3,3) = 100;

    has_measurement = false;
    updated_this_step = false;
    last_update_time = std::chrono::milliseconds(0);

    last_tick_time = std::chrono::milliseconds(0);
}

void Vehicle::sign_message(std::vector<unsigned char>& message, std::vector<unsigned char> &signature) {
    if(message.empty()) {
       throw std::invalid_argument("Cannot sign an empty message");
    }

    size_t signature_length = EVP_PKEY_size(this->pkey.get());

    std::unique_ptr<unsigned char, V2XSecurity::OpenSSLFree> sig_ptr(
        static_cast<unsigned char *>(OPENSSL_malloc(signature_length)
    ));

    size_t message_length = message.size();
    V2XSecurity::sign_data(this->pkey.get(),
                            sig_ptr.get(),
                            signature_length,
                            message.data(),
                            message_length);


    for(size_t i = 0; i < signature_length; i++) {
        signature.emplace_back(sig_ptr.get()[i]);
    }

}

bool Vehicle::verify_message(std::vector<unsigned char>& message,
                             std::vector<unsigned char>& signature,
                             EVP_PKEY *verification_key) {

    if(message.empty() || signature.empty()) {
        errno = EINVAL;
        perror("Message verification failure (empty message or signature)");
        return false;
    }

    return 1 == V2XSecurity::verify_data(verification_key,
                                          message.data(),
                                          message.size(),
                                          signature.data(),
                                          signature.size());

}

void Vehicle::get_public_key(std::vector<unsigned char> &key_bytes) const {

    unsigned char* buffer = nullptr;
    const int length = i2d_PUBKEY(this->pkey.get(), &buffer);

    if(length <= 0) {
        OPENSSL_free(buffer);
        throw std::runtime_error("Failed to extract public key - fatal.");
    }

    for(int i = 0; i < length; i++) {
        key_bytes.emplace_back(buffer[i]);
    }
    OPENSSL_free(buffer);
}

void Vehicle::public_key_from_bytes(std::vector<unsigned char> &key_bytes,
                                    std::unique_ptr<EVP_PKEY, V2XSecurity::OpenSSLFree> &public_key) {

    if(public_key)
        return;

    EVP_PKEY* key_ptr = EVP_PKEY_new(); //= public_key.get();
    size_t buffer_length = key_bytes.size();

    const unsigned char* buffer = reinterpret_cast<unsigned char*>(key_bytes.data());
    const unsigned char **buffer_ptr = &buffer;
    d2i_PUBKEY(&key_ptr, buffer_ptr, buffer_length);
    public_key.reset(key_ptr);
}

void Vehicle::receive_message(std::shared_ptr<V2XMessage> v) {
    received_message_queue.enqueue(v);
}

void Vehicle::set_channel(std::shared_ptr<Channel> ch) {
    this->channel = ch;
}

unsigned int Vehicle::get_id() const {
    return this->id;
}

void Vehicle::setLatitude(const double newLatitude) {
    this->latitude = newLatitude;
}

void Vehicle::setLongitude(const double newLongitude) {
    this->longitude = newLongitude;
}

void Vehicle::setElevation(const double newElevation) {
    this->elevation = newElevation;
}

void Vehicle::setSpeed(const double newSpeed) {
    this->speed = newSpeed;
}

void Vehicle::setHeading(const double newHeading) {
    this->heading = newHeading;
}

void Vehicle::set_id(const unsigned int newId) {
    this->id = newId;

    int expected = next_id.load();
    while (expected <= static_cast<int>(newId) &&
           !next_id.compare_exchange_weak(expected, static_cast<int>(newId) + 1)) {
    }
}

void Vehicle::updateLocation(const double newLatitude, const double newLongitude, const double newElevation) {
    setLatitude(newLatitude);
    setLongitude(newLongitude);
    setElevation(newElevation);
}

void Vehicle::updateSimPosition(const double newSimX, const double newSimY) {
    sim_x = newSimX;
    sim_y = newSimY;
}

void Vehicle::updateMotion(const double newSpeed, const double newHeading) {
    setSpeed(newSpeed);
    setHeading(newHeading);
}

std::pair<double, double> Vehicle::get_location() {
    return {latitude, longitude};
}

std::pair<double, double> Vehicle::get_sim_position() const {
    return {sim_x, sim_y};
}

double Vehicle::get_speed() {
    return speed;
}

double Vehicle::get_heading() {
    return heading;
}

bool Vehicle::equals(std::shared_ptr<Vehicle> v) const {
    return this->get_id() == v->get_id();
}

Eigen::Vector4d Vehicle::getState() const
{
    return x_hat;
}

Eigen::Matrix4d Vehicle::getCovariance() const
{
    return P;
}

bool Vehicle::wasUpdatedThisStep() const
{
    return updated_this_step;
}

Vehicle::FilterState Vehicle::captureFilterState(std::chrono::milliseconds t) const
{
    FilterState state;
    state.time = t;
    state.x = x_hat;
    state.P = P;
    state.last_update_time = last_update_time;
    return state;
}

void Vehicle::restoreFilterState(const FilterState& state)
{
    x_hat = state.x;
    P = state.P;
    last_update_time = state.last_update_time;
}

void Vehicle::resetTimeline(std::chrono::milliseconds t)
{
    timeline.clear();
    timeline_base = captureFilterState(t);
    timeline_base_valid = true;
}

void Vehicle::setTimelineWindow(std::chrono::milliseconds window)
{
    if (window.count() <= 0) {
        throw std::invalid_argument("timeline window must be positive");
    }
    timeline_window = window;
}

void Vehicle::pruneTimeline(std::chrono::milliseconds now)
{
    // Measurements observed before the window can no longer be revised by a
    // late arrival; fold them into the base checkpoint.
    const auto horizon = now - timeline_window;
    auto keep = std::find_if(timeline.begin(), timeline.end(),
                             [horizon](const TimelineEntry& entry) {
                                 return entry.measurement.time >= horizon;
                             });
    if (keep != timeline.begin()) {
        if (record_finalized_states) {
            for (auto it = timeline.begin(); it != keep; ++it) {
                finalized_states.push_back({it->posterior.time, it->posterior.x});
            }
        }
        timeline_base = std::prev(keep)->posterior;
        timeline.erase(timeline.begin(), keep);
    }
}

void Vehicle::finalizeTimeline()
{
    if (record_finalized_states) {
        for (const auto& entry : timeline) {
            finalized_states.push_back({entry.posterior.time, entry.posterior.x});
        }
    }
    if (!timeline.empty()) {
        timeline_base = timeline.back().posterior;
        timeline.clear();
    }
}

Vehicle::FinalizedStates Vehicle::takeFinalizedStates()
{
    FinalizedStates out;
    out.swap(finalized_states);
    return out;
}

void Vehicle::applyMeasurementAtTime(
        const Measurement& m,
        std::chrono::milliseconds now)
{
    if (estimator_method == EstimatorMethod::DeadReckoning) {
        updated_this_step = false;
        return;
    }
    if (estimator_method == EstimatorMethod::ParticleFilter) {
        throw std::logic_error("timeline measurement replay is not supported for the particle filter");
    }

    if (!timeline_base_valid) {
        resetTimeline(last_tick_time);
    }
    pruneTimeline(now);

    if (m.time < timeline_base.time) {
        // Older than anything we can revise exactly; applying it at the wrong
        // point in time would corrupt the history, so drop it.
        if (stale_measurement_count == 0) {
            Logger::logWarning("Vehicle " + std::to_string(id) +
                               " discarded a measurement older than its timeline window;"
                               " increase the window to cover the maximum delay");
        }
        stale_measurement_count++;
        return;
    }

    // Insert after any buffered measurement with the same observation time,
    // so equal-time measurements are applied in arrival order.
    auto insert_at = std::upper_bound(
            timeline.begin(), timeline.end(), m.time,
            [](std::chrono::milliseconds t, const TimelineEntry& entry) {
                return t < entry.measurement.time;
            });
    const auto first_index = static_cast<size_t>(std::distance(timeline.begin(), insert_at));
    FilterState state = first_index == 0 ? timeline_base : timeline[first_index - 1].posterior;
    timeline.insert(insert_at, TimelineEntry{m, FilterState{}});
    timeline_peak_entries = std::max(timeline_peak_entries, timeline.size());
    replayed_update_count += timeline.size() - first_index - 1;

    // Roll back to the posterior just before the new measurement, then
    // re-apply it and every later buffered measurement in time order.
    double new_measurement_nis = 0.0;
    for (size_t i = first_index; i < timeline.size(); ++i) {
        const Measurement& measurement = timeline[i].measurement;
        restoreFilterState(state);

        const double dt = (measurement.time - state.time).count() / 1000.0;
        if (dt > 0.0 && estimator_method != EstimatorMethod::MeasurementOnly) {
            predict(dt);
        }

        if (estimator_method == EstimatorMethod::MeasurementOnly) {
            updateMeasurementOnly(measurement);
        }
        else {
            update(measurement);
        }
        last_update_time = measurement.time;

        if (i == first_index) {
            new_measurement_nis = last_nis;
        }

        state = captureFilterState(measurement.time);
        timeline[i].posterior = state;
    }

    // Reproject from the latest posterior to the present.
    restoreFilterState(state);
    const double dt_to_now = (now - state.time).count() / 1000.0;
    if (dt_to_now > 0.0 && estimator_method != EstimatorMethod::MeasurementOnly) {
        predict(dt_to_now);
    }

    // NIS is reported once, for the measurement that just arrived.
    last_nis = new_measurement_nis;

    last_tick_time = now;
    tick_time_initialized = true;
    accumulated_dt = 0.0;

    timeline_updated_this_step = true;
    updated_this_step = true;
    tripwire("TIMELINE_REPLAY", now);
}

bool Vehicle::isStateInitialized() const {
    return state_initialized;
}

void Vehicle::clearHistory()
{
    timeline.clear();
    timeline_base_valid = false;
}



void Vehicle::resetFilterTiming() {
    last_tick_time = std::chrono::milliseconds(0);
    tick_time_initialized = false;
    accumulated_dt = 0.0;
    timeline_updated_this_step = false;
    updated_this_step = false;
    has_measurement = false;
    particles_initialized = false;
    particles.clear();
    particle_weights.clear();
}

void Vehicle::tripwire(const char* where, std::chrono::milliseconds t) const
{
    if (std::abs(x_hat(0)) > 1e5 || std::abs(x_hat(1)) > 1e5) {
        std::ostringstream message;
        message << "estimator diverged at " << where << ": veh=" << id
                << " t=" << t.count()/1000.0
                << " x=" << x_hat(0) << " y=" << x_hat(1)
                << " vx=" << x_hat(2) << " vy=" << x_hat(3);
        throw std::runtime_error(message.str());
    }
}

bool Vehicle::willCollide(const NeighborInfo& n) const
{
    constexpr double SAFETY_DISTANCE = 30.0;   // meters
    constexpr double TIME_HORIZON    = 10.0;  // seconds
    constexpr double EARTH_RADIUS    = 6371000.0;

    auto latLonToXY = [&](double lat, double lon)
    {
        double dLat = (lat - latitude) * M_PI / 180.0;
        double dLon = (lon - longitude) * M_PI / 180.0;

        double refLatRad = latitude * M_PI / 180.0;

        double x = dLon * EARTH_RADIUS * std::cos(refLatRad);
        double y = dLat * EARTH_RADIUS;

        return Eigen::Vector2d(x, y);
    };

    auto velocityFromHeading = [](double speed, double headingDeg)
    {
        double h = headingDeg * M_PI / 180.0;

        return Eigen::Vector2d(
                speed * std::sin(h),  // east
                speed * std::cos(h)   // north
        );
    };

    Eigen::Vector2d p_self = Eigen::Vector2d::Zero();
    Eigen::Vector2d p_other = latLonToXY(n.latitude, n.longitude);

    double currentDistance = p_other.norm();

    Eigen::Vector2d v_self  = velocityFromHeading(speed, heading);
    Eigen::Vector2d v_other = velocityFromHeading(n.speed, n.heading);

    Eigen::Vector2d r = p_other - p_self;
    Eigen::Vector2d v = v_other - v_self;

    double v2 = v.squaredNorm();

    if (v2 < 1e-6)
        return false;

    if (r.dot(v) >= 0)
        return false;

    double tCPA = -r.dot(v) / v2;

    if (tCPA < 0.0 || tCPA > TIME_HORIZON)
        return false;

    Eigen::Vector2d closest = r + v * tCPA;
    double distCPA = closest.norm();

    bool collision = distCPA < SAFETY_DISTANCE;

    if (collision && myManager && myManager->verbose())
    {
        std::cout << "\n---- COLLISION PREDICTED ----\n";

        std::cout << "Self:     lat=" << latitude
                  << " lon=" << longitude
                  << " speed=" << speed
                  << " heading=" << heading << "\n";

        std::cout << "Neighbor: lat=" << n.latitude
                  << " lon=" << n.longitude
                  << " speed=" << n.speed
                  << " heading=" << n.heading << "\n";

        std::cout << "Current separation: " << currentDistance << " m\n";

        std::cout << "Relative position: (" << r.x() << ", " << r.y() << ")\n";
        std::cout << "Relative velocity: (" << v.x() << ", " << v.y() << ")\n";

        std::cout << "Time to closest approach: " << tCPA << " s\n";
        std::cout << "Predicted distance at CPA: " << distCPA << " m\n";
        std::cout << "Safety threshold: " << SAFETY_DISTANCE << " m\n";
    }

    return collision;
}
