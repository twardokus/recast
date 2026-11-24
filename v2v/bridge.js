// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari
// brew install cloudflared
// cloudflared tunnel --url http://127.0.0.1:6001
// node bridge.js

const http = require('http');
const net = require('net');
const WebSocket = require('ws');

const TCP_HOST = '127.0.0.1';
const TCP_PORT = 6000;
const WS_HOST = '127.0.0.1';
const WS_PORT = 6001;
const ALLOW_ORIGIN = '<redacted>';
const AUTH_TOKEN = 'digital-twin';

const server = http.createServer((req, res) => {
    if (req.url === '/health') {
        res.writeHead(200, { 'content-type': 'text/plain' });
        res.end('ok');
        return;
    }
    res.writeHead(200, { 'content-type': 'text/plain' });
    res.end('bridge up');
});

server.on('upgrade', req => {
    console.log('HTTP upgrade request:', {
        url: req.url,
        origin: req.headers.origin,
        host: req.headers.host
    });
});

server.listen(WS_PORT, WS_HOST, () => {
    console.log(`HTTP/WS: listening on http://${WS_HOST}:${WS_PORT}`);
});

const wss = new WebSocket.Server({
    server,
    perMessageDeflate: false,
    maxPayload: 1 * 1024 * 1024
});

function isAllowedOrigin(req) {
    const o = (req.headers.origin || '').toLowerCase();
    if (!o) return true;
    return o === ALLOW_ORIGIN.toLowerCase();
}

wss.on('connection', (ws, req) => {
    console.log('WS handshake:', {
        origin: req.headers.origin,
        url: req.url,
        host: req.headers.host
    });

    if (!isAllowedOrigin(req)) {
        console.warn('WS rejected: bad origin', req.headers.origin);
        ws.close(1008, 'bad origin');
        return;
    }

    const url = new URL((req.url || '/'), 'ws://x');
    const qpToken = url.searchParams.get('token');
    const headerToken = req.headers['x-auth-token'];
    const tokenOk = (qpToken && qpToken === AUTH_TOKEN) || (headerToken && headerToken === AUTH_TOKEN);
    if (!tokenOk) {
        console.warn('WS rejected: bad/missing token', { qpToken, headerToken: !!headerToken });
        ws.close(1008, 'unauthorized');
        return;
    }

    ws.isAlive = true;
    ws.on('pong', () => (ws.isAlive = true));
    ws.on('message', m => { console.log('WS recv from client:', m.toString()); });
    ws.on('error', e => console.error('WS client error:', e?.message || e));
    ws.on('close', (code, reason) => { console.log('WS client closed:', code, reason?.toString() || ''); });

    console.log('WS: client connected. total=', wss.clients.size);
});

const HEARTBEAT_MS = 30000;

setInterval(() => {
    for (const ws of wss.clients) {
        if (ws.isAlive === false) {
            ws.terminate();
            continue;
        }
        ws.isAlive = false;
        try { ws.ping(); } catch {}
    }
}, HEARTBEAT_MS);

let tcp = null;
let reconnectTimer = null;
let partial = '';

function connectTcp() {
    tcp = new net.Socket();
    tcp.setKeepAlive(true);
    tcp.setNoDelay(true);

    tcp.on('connect', () => {
        console.log(`TCP: connected → ${TCP_HOST}:${TCP_PORT}`);
    });

    tcp.on('data', chunk => {
        partial += chunk.toString('utf8');
        const lines = partial.split('\n');
        partial = lines.pop() || '';
        for (const line of lines) {
            const msg = line.trim();
            if (!msg) continue;
            console.log('TCP>', msg);
            const data = Buffer.from(msg, 'utf8');
            let sent = 0;
            for (const client of wss.clients) {
                if (client.readyState === WebSocket.OPEN) {
                    try { client.send(data); sent++; } catch {}
                }
            }
            console.log(`WS broadcast to ${sent} clients`);
        }
    });

    tcp.on('close', hadErr => {
        console.warn(`TCP: closed${hadErr ? ' (error)' : ''}`);
        scheduleReconnect();
    });

    tcp.on('error', err => {
        console.warn(`TCP: error: ${err.code || ''} ${err.message}`);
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
    console.warn('TCP: reconnecting in 1000 ms...');
    reconnectTimer = setTimeout(() => {
        reconnectTimer = null;
        connectTcp();
    }, 1000);
}

connectTcp();

function shutdown() {
    console.log('Shutting down...');
    try { tcp?.destroy(); } catch {}
    for (const ws of wss.clients) {
        try { ws.close(1001, 'server shutdown'); } catch {}
    }
    try { server.close(() => process.exit(0)); } catch { process.exit(0); }
}

process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
process.on('uncaughtException', err => {
    console.error('Uncaught:', err);
    shutdown();
});
