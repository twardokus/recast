// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#include "Channel.hpp"

#include <cmath>
#include <fstream>
#include <random>
#include <utility>
#include <map>

#include "Vehicle.hpp"
#include "SimManager.hpp"
#include "V2XMessage.hpp"

namespace {

ChannelEndpoint endpointFromVehicle(const std::shared_ptr<Vehicle>& vehicle) {
    auto location = vehicle->get_location();
    auto sim_position = vehicle->get_sim_position();
    return {
        .id = vehicle->get_id(),
        .latitude = location.first,
        .longitude = location.second,
        .sim_x = sim_position.first,
        .sim_y = sim_position.second,
        .speed = vehicle->get_speed(),
        .heading = vehicle->get_heading()
    };
}

} // namespace

Channel::Channel(std::shared_ptr<SimManager> sm) {
    this->simManager = sm;
    this->channel_model = std::make_shared<StochasticChannelModel>();
}

void Channel::setSeed(uint32_t seed) {
    if (channel_model) {
        channel_model->setSeed(seed);
    }
}

void Channel::setChannelModel(std::shared_ptr<ChannelModel> model) {
    if (!model) {
        channel_model = std::make_shared<StochasticChannelModel>();
        return;
    }
    channel_model = std::move(model);
}

std::string Channel::channelModelName() const {
    if (!channel_model) {
        return "none";
    }
    return channel_model->name();
}

void Channel::queue_message(std::shared_ptr<V2XMessage> msg, std::shared_ptr<Vehicle> v) {
    messages_queued++;
    messages.enqueue(QueuedMessage{std::move(msg), std::move(v)});
}

void Channel::deliver_messages(const std::chrono::milliseconds sim_time) {

    if (connections_time != sim_time) {
        connections_time = sim_time;
        current_connections.clear();
    }

    QueuedMessage m_ptr;
    while(this->messages.try_dequeue(m_ptr)) {
        for (const auto &v: simManager->getVehicles()) {

            // Don't deliver to ourselves
            if(v->equals(m_ptr.sender))
                continue;

            delivery_attempts++;
            auto sender = endpointFromVehicle(m_ptr.sender);
            auto receiver = endpointFromVehicle(v);

            // Vehicles without V2X neither transmit nor receive; this is not a
            // channel outcome, so skip the channel model and do not call it jamming.
            const bool equipped = simManager->isVehicleV2XEquipped(sender.id) &&
                                  simManager->isVehicleV2XEquipped(receiver.id);
            LinkResult link;
            if (equipped && channel_model) {
                link = channel_model->evaluateLink(sender, receiver, sim_time);
            }
            else if (!equipped) {
                link.detail = "unequipped";
            }
            const bool jammed = equipped &&
                                simManager->shouldJamV2XMessage(m_ptr.sender->get_id(), v->get_id(), sim_time);
            bool delivered = equipped && link.delivered && !jammed;

            if (jammed) {
                delivery_drops++;
                auto c = CommResult(std::pair<std::shared_ptr<Vehicle>, std::shared_ptr<Vehicle>>(v,m_ptr.sender), false);
                current_connections.push_back(c);
            }
            else if(delivered) {
                delivery_successes++;
                v->receive_message(m_ptr.message);
                auto c = CommResult(std::pair<std::shared_ptr<Vehicle>, std::shared_ptr<Vehicle>>(v,m_ptr.sender), true);
                current_connections.push_back(c);
            }
            else {
                delivery_drops++;
                auto c = CommResult(std::pair<std::shared_ptr<Vehicle>, std::shared_ptr<Vehicle>>(v,m_ptr.sender), false);
                current_connections.push_back(c);
            }

            if (event_logging) channel_event_logs.push_back({
                .time = sim_time.count() / 1000.0,
                .sender_id = sender.id,
                .receiver_id = receiver.id,
                .delivered = delivered,
                .jammed = jammed,
                .distance_m = link.distance_m,
                .path_gain_db = link.path_gain_db,
                .rss_dbm = link.rss_dbm,
                .sinr_db = link.sinr_db,
                .packet_success_probability = link.packet_success_probability,
                .channel_model = link.model,
                .detail = link.detail
            });
        }
    }
}

std::vector<CommResult>& Channel::get_connections_by_time(std::chrono::milliseconds sim_time) {
    static std::vector<CommResult> none;
    if (sim_time != connections_time) {
        none.clear();
        return none;
    }
    return current_connections;
}

void Channel::openEventLog(const std::filesystem::path& path) {
    channel_event_logs.open(path,
        "time,sender_id,receiver_id,delivered,jammed,distance_m,path_gain_db,rss_dbm,sinr_db,packet_success_probability,channel_model,detail",
        [](std::ostream& out, const ChannelEventLogEntry& e) {
            out << e.time << ","
                << e.sender_id << ","
                << e.receiver_id << ","
                << e.delivered << ","
                << e.jammed << ","
                << e.distance_m << ","
                << e.path_gain_db << ","
                << e.rss_dbm << ","
                << e.sinr_db << ","
                << e.packet_success_probability << ","
                << e.channel_model << ","
                << e.detail << "\n";
        });
}

void Channel::closeEventLog() {
    channel_event_logs.close();
}
