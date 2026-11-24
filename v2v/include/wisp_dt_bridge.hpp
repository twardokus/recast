// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari
//
// wisp_dt_bridge.hpp
//
// WISP Lab, Rochester Institute of Technology (RIT)
//
// Licensed under the MIT License.
// Full license text is included at the end of this file.
//
// Overview
//
//	wisp_dt_bridge.hpp provides a small C++ bridge that streams simulation state to a
//	Unity digital twin. The simulation updates "agents" (vehicles, people,
//	objects, etc.) and may emit one-shot "visualizations" (events such as
//	highlights, annotations, or connections). On each bridge step, the current
//	agent state and any queued visualizations are encoded into a JSON message and
//	transmitted to the Unity digital twin.
//
// Usage
//
//	This file is designed to be used as a single-header library.
//
//	Include the header directly; no implementation macro is required:
//
//		# include "wisp_dt_bridge.hpp"
//
// Connection Model
//
//	The bridge uses both TCP and WebSocket networking to support the Unity digital
//	twin connection:
//
//		- A local TCP server is created by the bridge.
//		- A local WebSocket server is created by a Node.js relay process.
//		- cloudflared is used to create a tunnel for the WebSocket server.
//
//	The bridge exposes the tunnel hostname through bridge::get_tunnel().
//
// Data Model
//
//	The bridge transmits two categories of data:
//
//		1) Agents (persistent entities)
//
//			Agents represent vehicles, objects, people, etc. An agent is keyed by
//			its name (string). The simulation updates agent fields by calling the
//			update_* functions below.
//
//			If an agent is not updated between transmissions, it will be removed.
//			To keep an agent alive, call at least one update_* function for that
//			agent before the next transmitted frame.
//
//		2) Visualizations (one-shot events)
//
//			Visualizations are created by calling visualize_* functions below.
//			Visualizations are transmitted once and then cleared automatically
//			after a successful send.
//
// JSON String Requirements
//
//	String fields are transmitted as JSON strings. These strings must not contain:
//
//		- Double quote characters: "
//		- Backslashes: \
//		- Control characters (ASCII 0x00 through 0x1F), including newlines
//
//	This applies to agent names, agent types, attribute strings, visualization
//	type/source/target strings, and visualization parameter keys.
//
// Thread Safety
//
//	The bridge is single-threaded. All calls to bridge::step(), update_agent_*(),
//	and visualize_*() must be made from the same thread.
//
// Public API
//
//	Class: wisp::dt::bridge
//
//		Construction
//
//			bridge(
//				double update_interval,
//				const std::string& tcp_host,
//				const std::string& tcp_port,
//				const std::string& ws_host,
//				const std::string& ws_port,
//				const std::string& origin,
//				const std::string& token,
//				const std::string& cloudflared_path = "",
//				const std::string& node_path = "");
//
//				update_interval (double)
//					Minimum time (seconds) between simulation update iterations
//					enforced by step().
//
//				tcp_host / tcp_port (string)
//					Local TCP host and port used by the bridge's TCP server.
//
//				ws_host / ws_port (string)
//					Local WebSocket host and port used by the relay server.
//
//				origin (string)
//					Allowed origin for the WebSocket server.
//
//				token (string)
//					Authentication token required by the WebSocket server.
//
//				cloudflared_path (string)
//					Path to the directory containing the cloudflared executable.
//					When empty (the default), the executable is located on PATH,
//					falling back to common package-manager install locations.
//
//				node_path (string)
//					Path to the directory containing the node executable.
//					When empty (the default), the executable is located on PATH,
//					falling back to common package-manager install locations.
//
//		State
//
//			bool is_active() const
//				Returns true if the bridge is successfully initialized and
//				connected.
//
//			std::string get_tunnel() const
//				Returns the cloudflared tunnel hostname for the WebSocket server.
//
//		Agent Updates
//
//			Agents are keyed by name (string). Each function below will:
//
//				- Create the agent if it does not exist.
//				- Update the specified field.
//				- Mark the agent as active for the current transmission cycle.
//
//			update_agent_type(name, type)
//				Create or update the agent's type.
//
//				name (string)
//					Agent key / identifier.
//
//				type (string)
//					Application-defined agent type (e.g. "vehicle").
//
//			update_agent_latitude(name, latitude)
//				Create or update the agent's latitude.
//
//				name (string)
//					Agent key / identifier.
//
//				latitude (double)
//					WGS84 latitude in degrees.
//
//			update_agent_longitude(name, longitude)
//				Create or update the agent's longitude.
//
//				name (string)
//					Agent key / identifier.
//
//				longitude (double)
//					WGS84 longitude in degrees.
//
//			update_agent_speed(name, speed)
//				Create or update the agent's speed.
//
//				name (string)
//					Agent key / identifier.
//
//				speed (double)
//					Speed in meters per second.
//
//			update_agent_angle(name, angle)
//				Create or update the agent's heading angle.
//
//				name (string)
//					Agent key / identifier.
//
//				angle (double)
//					Heading angle in degrees.
//
//			update_agent_attributes(name, attributes)
//				Create or replace the agent's attribute tag list.
//
//				name (string)
//					Agent key / identifier.
//
//				attributes (array of string)
//					Optional list of attribute tags for the agent.
//
//		Visualization Creation
//
//			Visualizations are queued and sent once. After a successful
//			transmission, the queue is cleared.
//
//			visualize(duration, parameters)
//				Queue a visualization that is not tied to a specific agent.
//
//				duration (double)
//					Visualization lifetime in seconds.
//
//				parameters (map of string -> double)
//					Numeric parameters interpreted by the Unity digital twin.
//
//			visualize_agent(source, duration, parameters)
//				Queue a visualization associated with a single agent.
//
//				source (string)
//					Agent name the visualization is associated with.
//
//				duration (double)
//					Visualization lifetime in seconds.
//
//				parameters (map of string -> double)
//					Numeric parameters interpreted by the Unity digital twin.
//
//			visualize_agent_connection(source, target, duration, parameters)
//				Queue a visualization that connects two agents.
//
//				source (string)
//					Source agent name.
//
//				target (string)
//					Target agent name.
//
//				duration (double)
//					Visualization lifetime in seconds.
//
//				parameters (map of string -> double)
//					Numeric parameters interpreted by the Unity digital twin.
//
//		Stepping / Transmission
//
//			bool step()
//
//				step() performs the bridge update loop. When it is time to
//				transmit, it:
//
//					- Removes agents that were not updated since the last
//					  transmitted frame.
//					- Encodes current agents plus any queued visualizations into
//					  JSON.
//					- Transmits the JSON to the Unity digital twin.
//					- Clears the visualization queue after a successful send.
//					- Enforces update_interval timing.
//
//				step() returns false if transmission fails (or the bridge is not
//				active).
//
// JSON Message Format
//
//	Each transmitted message is a single JSON object containing:
//
//	"agents" : [
//		{
//			"name" : string,
//			"type" : string,
//			"latitude" : double,
//			"longitude" : double,
//			"speed" : double,
//			"angle" : double,
//			"attributes" : [ string, ... ]
//		},
//		...
//	],
//	"visualizations" : [
//		{
//			"type" : string,
//			"source" : string,
//			"target" : string,
//			"duration" : double,
//			"parameters" : { string : double, ... }
//		},
//		...
//	]
//
#ifndef WISP_DT_BRIDGE_HPP
#define WISP_DT_BRIDGE_HPP

# include <algorithm>
# include <cctype>
# include <chrono>
# include <cstdint>
# include <cstdio>
# include <cstdlib>
# include <filesystem>
# include <fstream>
# include <iomanip>
# include <iterator>
# include <sstream>
# include <string>
# include <thread>
# include <unordered_map>
# include <vector>
# if defined __APPLE__ || defined __linux__
#	include <arpa/inet.h>
#	include <signal.h>
#	include <sys/socket.h>
#	include <sys/types.h>
#	include <unistd.h>
# endif

# include <iostream>

namespace wisp::dt::detail {
	inline std::string execute(const std::string& command) {
#		if defined __APPLE__
		std::string string = std::string();
		FILE* file = popen(command.c_str(), "r");
		if (file) {
			char buffer[4096] = {0};
			while (fgets(buffer, sizeof(buffer), file)) {
				string += buffer;
			}
			static_cast<void>(pclose(file));
			while (!string.empty() && string.back() == '\n') {
				string.pop_back();
			}
		}
		return string;
#		else
		static_cast<void>(command);
		return std::string();
#		endif
	}
	inline bool validate(const std::string& process) {
		if (process.empty()) {
			return false;
		}
		for (unsigned char character : process) {
			if (!std::isdigit(character)) {
				return false;
			}
		}
#		if defined __APPLE__
		pid_t identifier = static_cast<pid_t>(
			std::stol(process)
		);
		if (kill(identifier, 0) == 0) {
			return true;
		}
#		endif
		return false;
	}
	inline void terminate(const std::string& process) {
#		if defined __APPLE__
		pid_t identifier = static_cast<pid_t>(
			std::stol(process)
		);
		static_cast<void>(kill(identifier, SIGTERM));
		for (int index = 0; index < 30; index += 1) {
			if (kill(identifier, 0) != 0) {
				return;
			}
			std::this_thread::sleep_for(
				std::chrono::milliseconds(100)
			);
		}
		static_cast<void>(kill(identifier, SIGKILL));
#		else
		static_cast<void>(process);
#		endif
	}
	inline bool validate(const std::string& ws_host, const std::string& ws_port) {
#		if defined __APPLE__
		std::string tunnel_process_command = std::string();
		tunnel_process_command += "{ pgrep -f \"cloudflared.*tunnel.*--url http://";
		tunnel_process_command += ws_host + ":" + ws_port;
		tunnel_process_command += "\" | head -n 1; } 2>&1";
		std::string tunnel_process = execute(
			tunnel_process_command
		);
		if (validate(tunnel_process)) {
			std::string socket_command = std::string();
			socket_command += "{ lsof -nP -a -p ";
			socket_command += tunnel_process;
			socket_command += " -iTCP -sTCP:LISTEN | awk 'NR==2{print $(NF-1)}'; } 2>&1";
			std::string socket = execute(socket_command);
			std::string ready_command = std::string();
			ready_command += "{ curl -fsS http://";
			ready_command += socket;
			ready_command += "/ready; } 2>&1";
			std::string ready = execute(ready_command);
			bool status = std::string::npos != ready.find("\"status\":200");
			bool connections = std::string::npos == ready.find("\"readyConnections\":0");
			if (status && connections) {
				return true;
			}
			terminate(tunnel_process);
		}
#		else
		static_cast<void>(ws_host);
		static_cast<void>(ws_port);
#		endif
		return false;
	}
	inline std::string quote(const std::string& value) {
		std::string quoted = "'";
		for (char character : value) {
			if (character == '\'') {
				quoted += "'\\''";
			}
			else {
				quoted += character;
			}
		}
		quoted += "'";
		return quoted;
	}

	inline std::string locate(const std::string& directory, const std::string& name) {
		if (!directory.empty()) {
			std::filesystem::path path = std::filesystem::path(directory) / name;
			return quote(path.string());
		}
		std::string found = execute("{ command -v " + name + "; } 2>/dev/null");
		if (!found.empty()) {
			return quote(found);
		}
		const char* home = std::getenv("HOME");
		std::vector<std::filesystem::path> candidates = {
			"/opt/homebrew/bin", "/usr/local/bin", "/usr/bin"
		};
		if (home) {
			candidates.emplace_back(std::filesystem::path(home) / ".local" / "bin");
		}
		for (const auto& candidate : candidates) {
			std::error_code error;
			if (std::filesystem::exists(candidate / name, error)) {
				return quote((candidate / name).string());
			}
		}
		return name;
	}
	inline std::string cloudflared(const std::string& ws_host, const std::string& ws_port,
		const std::string& cloudflared_path) {
#		if defined __APPLE__
		if (!validate(ws_host, ws_port)) {
			std::string cloudflared_command = std::string();
			cloudflared_command += "{ ";
			cloudflared_command += locate(cloudflared_path, "cloudflared");
			cloudflared_command += " tunnel --url http://";
			cloudflared_command += ws_host + ":" + ws_port;
			cloudflared_command += " >/dev/null 2>&1 & } 2>&1";
			std::string cloudflared = execute(
				cloudflared_command
			);
			if (!cloudflared.empty()) {
				return std::string();
			}
		}
		for (int index = 0; index < 10; index += 1) {
			std::string tunnel_process_command = std::string();
			tunnel_process_command += "{ pgrep -f \"cloudflared.*tunnel.*--url http://";
			tunnel_process_command += ws_host + ":" + ws_port;
			tunnel_process_command += "\" | head -n 1; } 2>&1";
			std::string tunnel_process = execute(
				tunnel_process_command
			);
			if (validate(tunnel_process)) {
				std::string socket_command = std::string();
				socket_command += "{ lsof -nP -a -p ";
				socket_command += tunnel_process;
				socket_command += " -iTCP -sTCP:LISTEN | awk 'NR==2{print $(NF-1)}'; } 2>&1";
				std::string socket = execute(socket_command);
				std::string metrics_command = std::string();
				metrics_command += "{ curl -fsS http://";
				metrics_command += socket;
				metrics_command += "/metrics; } 2>&1";
				std::string metrics = execute(metrics_command);
				std::string string = "userHostname=\"";
				std::size_t position = metrics.find("userHostname=\"");
				if (position != std::string::npos) {
					position += string.size();
					std::size_t end = metrics.find("\"", position);
					if (end != std::string::npos && end > position) {
						return metrics.substr(position, end - position);
					}
				}
			}
			std::this_thread::sleep_for(
				std::chrono::seconds(1)
			);
		}
#		else
		static_cast<void>(ws_host);
		static_cast<void>(ws_port);
		static_cast<void>(cloudflared_path);
#		endif
		return std::string();
	}
	inline std::string generate(
		const std::string& tcp_host, const std::string& tcp_port,
		const std::string& ws_host, const std::string& ws_port,
		const std::string& origin, const std::string& token) {
		return std::string(R"JS(// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari
// Run node wisp_dt_bridge.js; the constants below select the TCP and WebSocket endpoints.

const http = require('http');
const net = require('net');
const WebSocket = require('ws');

)JS")
			+ "const TCP_HOST = '" + tcp_host + "';\n"
			+ "const TCP_PORT = " + tcp_port + ";\n"
			+ "const WS_HOST = '" + ws_host + "';\n"
			+ "const WS_PORT = " + ws_port + ";\n"
			+ "const ALLOW_ORIGIN = '" + origin + "';\n"
			+ "const AUTH_TOKEN = '" + token + "';\n"
			+ R"JS(const HEARTBEAT_MS = 30000;

function fail(error) {
    try {
        process.stderr.write(error && error.stack ? `${error.stack}\n` : `${String(error)}\n`);
    } catch {}
    process.exit(1);
}

const server = http.createServer((request, response) => {
    response.writeHead(200, { 'content-type': 'text/plain' });
    response.end(request.url === '/health' ? 'ok' : 'bridge up');
});
server.on('error', fail);
server.listen(WS_PORT, WS_HOST);

const sockets = new WebSocket.Server({
    server,
    perMessageDeflate: false,
    maxPayload: 1024 * 1024
});
sockets.on('error', fail);

function isAllowedOrigin(request) {
    const origin = (request.headers.origin || '').toLowerCase();
    return !origin || origin === ALLOW_ORIGIN.toLowerCase();
}

sockets.on('connection', (socket, request) => {
    if (!isAllowedOrigin(request)) {
        try { socket.close(1008, 'bad origin'); } catch {}
        return;
    }

    let url;
    try {
        url = new URL(request.url || '/', 'ws://x');
    } catch {
        try { socket.close(1008, 'bad url'); } catch {}
        return;
    }
    const queryToken = url.searchParams.get('token');
    const headerToken = request.headers['x-auth-token'];
    if (queryToken !== AUTH_TOKEN && headerToken !== AUTH_TOKEN) {
        try { socket.close(1008, 'unauthorized'); } catch {}
        return;
    }

    socket.isAlive = true;
    socket.on('pong', () => { socket.isAlive = true; });
    socket.on('error', () => {});
});

setInterval(() => {
    for (const socket of sockets.clients) {
        if (socket.isAlive === false) {
            try { socket.terminate(); } catch {}
            continue;
        }
        socket.isAlive = false;
        try { socket.ping(); } catch {}
    }
}, HEARTBEAT_MS);

let tcp = null;
let reconnectTimer = null;
let partial = '';

function connectTcp() {
    tcp = new net.Socket();
    tcp.setKeepAlive(true);
    tcp.setNoDelay(true);
    tcp.on('data', chunk => {
        partial += chunk.toString('utf8');
        const lines = partial.split('\n');
        partial = lines.pop() || '';
        for (const line of lines) {
            const message = line.trim();
            if (!message) continue;
            const data = Buffer.from(message, 'utf8');
            for (const socket of sockets.clients) {
                if (socket.readyState === WebSocket.OPEN) {
                    try { socket.send(data); } catch {}
                }
            }
        }
    });
    tcp.on('close', scheduleReconnect);
    tcp.on('error', () => {
        try { tcp.destroy(); } catch {}
        scheduleReconnect();
    });
    tcp.connect(TCP_PORT, TCP_HOST);
}

function scheduleReconnect() {
    if (reconnectTimer) return;
    try { tcp?.destroy(); } catch {}
    tcp = null;
    partial = '';
    reconnectTimer = setTimeout(() => {
        reconnectTimer = null;
        connectTcp();
    }, 1000);
}

function shutdown() {
    try { tcp?.destroy(); } catch {}
    for (const socket of sockets.clients) {
        try { socket.close(1001, 'server shutdown'); } catch {}
    }
    try { server.close(() => process.exit(0)); } catch { process.exit(0); }
}

connectTcp();
process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
process.on('uncaughtException', fail);
process.on('unhandledRejection', fail);
)JS";
	}
	inline bool create(
		const std::string& tcp_host, const std::string& tcp_port,
		const std::string& ws_host, const std::string& ws_port,
		const std::string& origin, const std::string& token) {
		const std::string string = generate(
			tcp_host, tcp_port, ws_host, ws_port, origin, token
		);

		std::filesystem::path path = std::filesystem::current_path() / "wisp_dt_bridge.js";
		std::ofstream stream = std::ofstream(path, std::ios::binary | std::ios::trunc);
		if (!stream.is_open()) {
			return false;
		}
		stream.write(string.data(), static_cast<std::streamsize>(string.size()));
		if (!stream.good()) {
			return false;
		}
		stream.close();
		return stream.good();
	}
	inline bool node(
		const std::string& tcp_host, const std::string& tcp_port,
		const std::string& ws_host, const std::string& ws_port,
		const std::string& origin, const std::string& token,
		const std::string& node_path) {
#		if defined __APPLE__
		if (!create(tcp_host, tcp_port, ws_host, ws_port, origin, token)) {
			return false;
		}
		std::string process_command = std::string();
		process_command += "{ pgrep -f \"node.*wisp_dt_bridge.js\" | head -n 1; } 2>&1";
		std::string process = execute(process_command);
		if (validate(process)) {
			std::string health_command = std::string();
			health_command += "{ curl -fsS http://";
			health_command += ws_host + ":" + ws_port;
			health_command += "/health; } 2>&1";
			std::string health = execute(health_command);
			if (health.find("ok") != std::string::npos) {
				return true;
			}
			terminate(process);
		}
		std::string node_command = std::string();
		node_command += "{ ";
		node_command += locate(node_path, "node");
		node_command += " wisp_dt_bridge.js >/dev/null 2>&1 & } 2>&1";

		static_cast<void>(execute(node_command));
		for (int index = 0; index < 10; index += 1) {
			process = execute(process_command);
			if (validate(process)) {
				std::string health_command = std::string();
				health_command += "{ curl -fsS http://";
				health_command += ws_host + ":" + ws_port;
				health_command += "/health; } 2>&1";

				std::string health = execute(health_command);

				if (health.find("ok") != std::string::npos) {

					return true;
				}
			}
			std::this_thread::sleep_for(std::chrono::seconds(1));
		}
#		else
		static_cast<void>(tcp_host);
		static_cast<void>(tcp_port);
		static_cast<void>(ws_host);
		static_cast<void>(ws_port);
		static_cast<void>(origin);
		static_cast<void>(token);
		static_cast<void>(node_path);
#		endif
		return false;
	}
	struct agent final {
		bool active = false;
		std::string name = std::string();
		std::string type = std::string();
		double latitude = 0.0;
		double longitude = 0.0;
		double speed = 0.0;
		double angle = 0.0;
		std::vector<std::string> attributes = std::vector<std::string>();
	};
	struct visualization final {
		std::string type = std::string();
		std::string source = std::string();
		std::string target = std::string();
		double duration = 0.0;
		std::unordered_map<std::string, double> parameters = (
			std::unordered_map<std::string, double>()
		);
	};
}
namespace wisp::dt {
	class bridge final {
		double update_interval = 0.0;
		std::string tunnel = std::string();
		int server_socket_file_descriptor = -1;
		int unity_client_socket_file_descriptor = -1;
		std::chrono::steady_clock::time_point transmit_timestamp = (
			std::chrono::steady_clock::time_point()
		);
		std::chrono::steady_clock::time_point update_timestamp = (
			std::chrono::steady_clock::time_point()
		);
		std::unordered_map<std::string, detail::agent> agents = (
			std::unordered_map<std::string, detail::agent>()
		);
		std::vector<detail::visualization> visualizations = (
			std::vector<detail::visualization>()
		);
	public:
		bridge(
			double update_interval,
			const std::string& tcp_host, const std::string& tcp_port,
			const std::string& ws_host, const std::string& ws_port,
			const std::string& origin, const std::string& token,
			const std::string& cloudflared_path = "",
			const std::string& node_path = "") {
			this->update_interval = update_interval;
			if (!detail::node(tcp_host, tcp_port, ws_host, ws_port, origin, token, node_path)) {
				return;
			}

			this->tunnel = detail::cloudflared(ws_host, ws_port, cloudflared_path);
			if (this->tunnel.empty()) {
				return;
			}

			this->server_socket_file_descriptor = socket(AF_INET, SOCK_STREAM, 0);
			if (this->server_socket_file_descriptor < 0) {
				this->server_socket_file_descriptor = -1;
				return;
			}
			int socket_option_value = 1;
			static_cast<void>(setsockopt(
				this->server_socket_file_descriptor, SOL_SOCKET, SO_REUSEADDR,
				&socket_option_value, sizeof(socket_option_value)
			));
			sockaddr_in server_socket_address {};
			server_socket_address.sin_family = AF_INET;
			server_socket_address.sin_addr.s_addr = inet_addr(tcp_host.c_str());
			server_socket_address.sin_port = htons(static_cast<uint16_t>(std::stoi(tcp_port)));
			const int binding_result = bind(
				this->server_socket_file_descriptor,
				reinterpret_cast<sockaddr*>(&server_socket_address),
				sizeof(server_socket_address)
			);
			if (binding_result < 0) {
				close(this->server_socket_file_descriptor);
				this->server_socket_file_descriptor = -1;
				return;
			}
			const int listening_result = listen(this->server_socket_file_descriptor, 1);
			if (listening_result < 0) {
				close(this->server_socket_file_descriptor);
				this->server_socket_file_descriptor = -1;
				return;
			}
			sockaddr_in unity_client_address {};
			socklen_t unity_client_address_length = sizeof(unity_client_address);
			this->unity_client_socket_file_descriptor = accept(
				this->server_socket_file_descriptor,
				reinterpret_cast<sockaddr*>(&unity_client_address),
				&unity_client_address_length
			);
			if (this->unity_client_socket_file_descriptor < 0) {
				this->unity_client_socket_file_descriptor = -1;
				close(this->server_socket_file_descriptor);
				this->server_socket_file_descriptor = -1;
				return;
			}
#			if defined __APPLE__
			int nosigpipe = 1;
			static_cast<void>(setsockopt(
				this->unity_client_socket_file_descriptor,
				SOL_SOCKET, SO_NOSIGPIPE, &nosigpipe, sizeof(nosigpipe)
			));
#			endif
		}
		bool is_active() const {
			if (this->tunnel.empty()) {
				return false;
			}
			if (this->server_socket_file_descriptor == -1) {
				return false;
			}
			if (this->unity_client_socket_file_descriptor == -1) {
				return false;
			}
			return true;
		}
		std::string get_tunnel() const {
			return this->tunnel;
		}
		void update_agent_type(const std::string& name, const std::string& type) {
			std::unordered_map<std::string, detail::agent>::iterator iterator = (
				this->agents.find(name)
			);
			if (iterator == this->agents.end()) {
				detail::agent target = detail::agent();
				target.active = true;
				target.name = name;
				target.type = type;
				static_cast<void>(this->agents.emplace(name, target));
			} else {
				iterator->second.active = true;
				iterator->second.type = type;
			}
		}
		void update_agent_latitude(const std::string& name, double latitude) {
			std::unordered_map<std::string, detail::agent>::iterator iterator = (
				this->agents.find(name)
			);
			if (iterator == this->agents.end()) {
				detail::agent target = detail::agent();
				target.active = true;
				target.name = name;
				target.latitude = latitude;
				static_cast<void>(this->agents.emplace(name, target));
			} else {
				iterator->second.active = true;
				iterator->second.latitude = latitude;
			}
		}
		void update_agent_longitude(const std::string& name, double longitude) {
			std::unordered_map<std::string, detail::agent>::iterator iterator = (
				this->agents.find(name)
			);
			if (iterator == this->agents.end()) {
				detail::agent target = detail::agent();
				target.active = true;
				target.name = name;
				target.longitude = longitude;
				static_cast<void>(this->agents.emplace(name, target));
			} else {
				iterator->second.active = true;
				iterator->second.longitude = longitude;
			}
		}
		void update_agent_speed(const std::string& name, double speed) {
			std::unordered_map<std::string, detail::agent>::iterator iterator = (
				this->agents.find(name)
			);
			if (iterator == this->agents.end()) {
				detail::agent target = detail::agent();
				target.active = true;
				target.name = name;
				target.speed = speed;
				static_cast<void>(this->agents.emplace(name, target));
			} else {
				iterator->second.active = true;
				iterator->second.speed = speed;
			}
		}
		void update_agent_angle(const std::string& name, double angle) {
			std::unordered_map<std::string, detail::agent>::iterator iterator = (
				this->agents.find(name)
			);
			if (iterator == this->agents.end()) {
				detail::agent target = detail::agent();
				target.active = true;
				target.name = name;
				target.angle = angle;
				static_cast<void>(this->agents.emplace(name, target));
			} else {
				iterator->second.active = true;
				iterator->second.angle = angle;
			}
		}
		void update_agent_attributes(const std::string& name, const std::vector<std::string>& attributes) {
			std::unordered_map<std::string, detail::agent>::iterator iterator = (
				this->agents.find(name)
			);
			if (iterator == this->agents.end()) {
				detail::agent target = detail::agent();
				target.active = true;
				target.name = name;
				target.attributes = attributes;
				static_cast<void>(this->agents.emplace(name, target));
			} else {
				iterator->second.active = true;
				iterator->second.attributes = attributes;
			}
		}
		void visualize(double duration, const std::unordered_map<std::string, double>& parameters) {
			detail::visualization target = detail::visualization();
			target.type = "null";
			target.source = std::string();
			target.target = std::string();
			target.duration = duration;
			target.parameters = parameters;
			this->visualizations.push_back(target);
		}
		void visualize_agent(const std::string& source,
			double duration,	const std::unordered_map<std::string, double>& parameters) {
			detail::visualization target = detail::visualization();
			target.type = "agent";
			target.source = source;
			target.target = std::string();
			target.duration = duration;
			target.parameters = parameters;
			this->visualizations.push_back(target);
		}
		void visualize_agent_connection(const std::string& source, const std::string& target,
			double duration, const std::unordered_map<std::string, double>& parameters) {
			detail::visualization visualization_target = detail::visualization();
			visualization_target.type = "agents";
			visualization_target.source = source;
			visualization_target.target = target;
			visualization_target.duration = duration;
			visualization_target.parameters = parameters;
			this->visualizations.push_back(visualization_target);
		}
		bool transmit(const std::string& message) const {
			if (!this->is_active()) {
				return false;
			}
			if (message.empty()) {
				return true;
			}
#			if defined __APPLE__
			const char* data = message.data();
			std::size_t length = message.size();
			while (length > 0) {
#				if defined MSG_NOSIGNAL
				int flags = MSG_NOSIGNAL;
#				else
				int flags = 0;
#				endif
				ssize_t size = send(
					this->unity_client_socket_file_descriptor, data, length, flags
				);
				if (size <= 0) {
					return false;
				}
				data += static_cast<std::size_t>(size);
				length -= static_cast<std::size_t>(size);
			}
			return true;
#			else
			static_cast<void>(message);
			return false;
#			endif
		}
		bool step() {
			std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
			bool transmit_condition = true;
			if (this->transmit_timestamp != std::chrono::steady_clock::time_point()) {
				std::chrono::duration<double> interval = now - this->transmit_timestamp;
				if (interval.count() < 1.0 / 30.0) {
					transmit_condition = false;
				}
			}
			if (transmit_condition) {
				this->transmit_timestamp = std::chrono::steady_clock::now();
				std::unordered_map<std::string, detail::agent>::iterator iterator = (
					this->agents.begin()
				);
				while (iterator != this->agents.end()) {
					if (!iterator->second.active) {
						iterator = this->agents.erase(iterator);
					} else {
						iterator = std::next(iterator, 1);
					}
				}
				iterator = this->agents.begin();
				while (iterator != this->agents.end()) {
					iterator->second.active = false;
					iterator = std::next(iterator, 1);
				}
				std::stringstream stream = std::stringstream();
				stream << "{" << std::endl;
				stream << "\t" << "\"" << "agents" << "\"" << " : " << "[" << std::endl;
				iterator = this->agents.begin();
				bool first_agent = true;
				while (iterator != this->agents.end()) {
					const detail::agent& target = iterator->second;
					if (!first_agent) {
						stream << "\t\t" << "}" << "," << std::endl;
					}
					first_agent = false;
					stream << "\t\t" << "{" << std::endl;
					stream << "\t\t\t" << "\"" << "name" << "\"" << " : ";
					stream << "\"" << target.name << "\"" << "," << std::endl;
					stream << "\t\t\t" << "\"" << "type" << "\"" << " : ";
					stream << "\"" << target.type << "\"" << "," << std::endl;
					stream << "\t\t\t" << "\"" << "latitude" << "\"" << " : ";
					stream << std::fixed << std::setprecision(8) << target.latitude << "," << std::endl;
					stream << "\t\t\t" << "\"" << "longitude" << "\"" << " : ";
					stream << std::fixed << std::setprecision(8) << target.longitude << "," << std::endl;
					stream << "\t\t\t" << "\"" << "speed" << "\"" << " : ";
					stream << std::fixed << std::setprecision(2) << target.speed << "," << std::endl;
					stream << "\t\t\t" << "\"" << "angle" << "\"" << " : ";
					stream << std::fixed << std::setprecision(2) << target.angle << "," << std::endl;
					stream << "\t\t\t" << "\"" << "attributes" << "\"" << " : " << "[" << std::endl;
					for (std::size_t index = 0; index < target.attributes.size(); index += 1) {
						stream << "\t\t\t\t" << "\"" << target.attributes[index] << "\"";
						if (index + 1 < target.attributes.size()) {
							stream << "," << std::endl;
						} else {
							stream << std::endl;
						}
					}
					stream << "\t\t\t" << "]" << std::endl;
					iterator = std::next(iterator, 1);
				}
				if (!first_agent) {
					stream << "\t\t" << "}" << std::endl;
				}
				stream << "\t" << "]," << std::endl;
				stream << "\t" << "\"" << "visualizations" << "\"" << " : " << "[" << std::endl;
				bool first_visualization = true;
				for (std::size_t index = 0; index < this->visualizations.size(); index += 1) {
					const detail::visualization& target = this->visualizations[index];
					if (!first_visualization) {
						stream << "\t\t" << "}" << "," << std::endl;
					}
					first_visualization = false;
					stream << "\t\t" << "{" << std::endl;
					stream << "\t\t\t" << "\"" << "type" << "\"" << " : ";
					stream << "\"" << target.type << "\"" << "," << std::endl;
					stream << "\t\t\t" << "\"" << "source" << "\"" << " : ";
					stream << "\"" << target.source << "\"" << "," << std::endl;
					stream << "\t\t\t" << "\"" << "target" << "\"" << " : ";
					stream << "\"" << target.target << "\"" << "," << std::endl;
					stream << "\t\t\t" << "\"" << "duration" << "\"" << " : ";
					stream << std::fixed << std::setprecision(2) << target.duration << "," << std::endl;
					stream << "\t\t\t" << "\"" << "parameters" << "\"" << " : " << "{" << std::endl;
					bool first_parameter = true;
					for (std::unordered_map<std::string, double>::const_iterator iterator = target.parameters.begin();
						iterator != target.parameters.end(); iterator = std::next(iterator, 1)) {
						if (!first_parameter) {
							stream << "," << std::endl;
						}
						first_parameter = false;
						stream << "\t\t\t\t" << "\"" << iterator->first << "\"" << " : ";
						stream << std::fixed << std::setprecision(6) << iterator->second;
					}
					if (!target.parameters.empty()) {
						stream << std::endl;
					}
					stream << "\t\t\t" << "}" << std::endl;
				}
				if (!first_visualization) {
					stream << "\t\t" << "}" << std::endl;
				}
				stream << "\t" << "]" << std::endl;
				stream << "}" << std::endl;
				std::string message = stream.str();
				message.erase(std::remove(message.begin(), message.end(), '\n'), message.end());
				message.push_back('\n');
				if (!this->transmit(message)) {
					return false;
				}
				this->visualizations.clear();
			}
			now = std::chrono::steady_clock::now();
			if (this->update_timestamp != std::chrono::steady_clock::time_point()) {
				std::chrono::duration<double> interval = now - this->update_timestamp;
				if (interval.count() < this->update_interval) {
					std::chrono::duration<double> duration = std::chrono::duration<double>(
						this->update_interval - interval.count()
					);
					std::this_thread::sleep_for(duration);
				}
			}
			this->update_timestamp = std::chrono::steady_clock::now();
			return true;
		}
		~bridge() {
			if (this->unity_client_socket_file_descriptor != -1) {
				close(this->unity_client_socket_file_descriptor);
				this->unity_client_socket_file_descriptor = -1;
			}
			if (this->server_socket_file_descriptor != -1) {
				close(this->server_socket_file_descriptor);
				this->server_socket_file_descriptor = -1;
			}
		}
	};
}

#endif

// MIT License
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
