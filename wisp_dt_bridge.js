// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari
// Run node wisp_dt_bridge.js; the constants below select the TCP and WebSocket endpoints.

const http = require('http');
const net = require('net');
const WebSocket = require('ws');

const TCP_HOST = '127.0.0.1';
const TCP_PORT = 6001;
const WS_HOST = '127.0.0.1';
const WS_PORT = 6002;
const ALLOW_ORIGIN = 'https://dl6822.github.io';
const AUTH_TOKEN = 'digital-twin';
const HEARTBEAT_MS = 30000;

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
