// gps-proxy: the server for the GPS tracker and the home air quality monitor.
// Decodes uploads into D1 and hands out remote commands. The tracker's SIM800L
// can't do modern TLS, so it talks to this Worker over plain HTTP.
//
// Only the requests the firmware makes are allowed:
//   POST  /uplink                                              store a batch
//   GET   /rest/v1/commands?device_id=eq.X&status=eq.pending   poll commands
//   PATCH /rest/v1/commands?id=eq.X                            acknowledge one
//   POST  /rest/v1/sensor_data                                 air monitor reading
//   GET   /health
//
// The /rest/v1 paths and eq. filters are the Supabase ones the firmware
// already uses, so devices don't need re-flashing.
//
// Every body is a plain string: Workers then send Content-Length. The
// firmware's HTTP reader can't decode chunked responses.

// The binary frame carries a hash of DEVICE_ID, not the ID itself.
// Unknown hashes are stored as hex, so nothing is dropped.
const KNOWN_DEVICES = ['GPS-001'];
const DEVICE_BY_HASH = new Map(KNOWN_DEVICES.map((id) => [fnv1a(id), id]));

const BIN_FW_VERSION = '1.1.0'; // the binary frame has no version field
const HEADER_LEN = 11;
const PACKET_LEN = 20;
const MAX_BODY_BYTES = 64 * 1024;
const MAX_PACKETS = 255;
const MIN_TS = 1577836800; // 2020-01-01; anything older is an unset clock

class BadRequest extends Error {}

export default {
  async fetch(request, env) {
    const url = new URL(request.url);
    try {
      if (url.pathname === '/health') return text('ok');
      if (url.pathname === '/uplink' && request.method === 'POST') {
        return await handleUplink(request, env);
      }
      if (url.pathname === '/rest/v1/commands') {
        if (request.method === 'GET') return await pollCommands(url, env);
        if (request.method === 'PATCH') return await ackCommand(request, url, env);
      }
      if (url.pathname === '/rest/v1/sensor_data' && request.method === 'POST') {
        return await storeReading(request, env);
      }
      return text('Not found', 404);
    } catch (e) {
      if (e instanceof BadRequest) return text(`BAD REQUEST: ${e.message}`, 400);
      console.error(e);
      return text('SERVER ERROR', 500);
    }
  },
};

// ─── Uploads ────────────────────────────────────────────────────
async function handleUplink(request, env) {
  if (Number(request.headers.get('content-length')) > MAX_BODY_BYTES) {
    return text('TOO LARGE', 413);
  }
  const body = await request.arrayBuffer();
  if (body.byteLength > MAX_BODY_BYTES) return text('TOO LARGE', 413);

  const type = (request.headers.get('content-type') || '').toLowerCase();
  const batch = type.includes('application/octet-stream')
    ? decodeBinary(body)
    : decodeJson(body);
  if (batch.packets.length > MAX_PACKETS) throw new BadRequest('too many packets');

  const rows = batch.packets.filter(isPlausible);
  if (!rows.length) return text('OK (0)');

  const insert = env.DB.prepare(
    `INSERT OR IGNORE INTO locations
       (device_id, ts, latitude, longitude, altitude_m, speed_kmh, course,
        satellites, hdop, gsm_signal, battery_v, fw_version)
     VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)`,
  );
  await env.DB.batch(rows.map((p) => insert.bind(
    batch.deviceId, p.ts, p.lat, p.lon, num(p.alt), num(p.speed), num(p.course),
    num(p.sats), num(p.hdop), num(p.gsm), num(p.batt), batch.fwVersion,
  )));
  return text(`OK (${rows.length})`);
}

// One bad fix shouldn't cost the rest of the batch.
function isPlausible(p) {
  return Number.isInteger(p.ts) && p.ts >= MIN_TS && p.ts <= Date.now() / 1000 + 86400
    && Number.isFinite(p.lat) && Math.abs(p.lat) <= 90
    && Number.isFinite(p.lon) && Math.abs(p.lon) <= 180
    && !(p.lat === 0 && p.lon === 0);
}

// Little-endian. Header (11 B): 'G' | version=1 | device_hash u32 |
// buf_count u32 | n u8. Packet layout: see buildBatchBinary in
// src/server_comm.cpp.
function decodeBinary(body) {
  const dv = new DataView(body);
  if (dv.byteLength < HEADER_LEN) throw new BadRequest('header truncated');
  if (dv.getUint8(0) !== 0x47) throw new BadRequest('bad magic');
  if (dv.getUint8(1) !== 0x01) throw new BadRequest('unknown version');

  const hash = dv.getUint32(2, true);
  const n = dv.getUint8(10);
  if (dv.byteLength < HEADER_LEN + n * PACKET_LEN) throw new BadRequest('body truncated');

  const packets = [];
  for (let i = 0; i < n; i++) {
    const o = HEADER_LEN + i * PACKET_LEN;
    packets.push({
      ts: dv.getUint32(o, true),
      lat: dv.getInt32(o + 4, true) / 1e7,
      lon: dv.getInt32(o + 8, true) / 1e7,
      alt: dv.getInt16(o + 12, true),
      speed: dv.getUint8(o + 14) / 2,
      course: (dv.getUint8(o + 15) * 2) % 360,
      sats: dv.getUint8(o + 16),
      hdop: dv.getUint8(o + 17) / 10,
      gsm: dv.getUint8(o + 18),
      batt: (300 + dv.getUint8(o + 19)) / 100,
    });
  }
  return {
    deviceId: DEVICE_BY_HASH.get(hash) || `0x${hash.toString(16).padStart(8, '0')}`,
    fwVersion: BIN_FW_VERSION,
    packets,
  };
}

// Accepts the v1.1 short-key format ("p") and the v1.0 verbose one ("packets").
function decodeJson(body) {
  let j;
  try {
    j = JSON.parse(new TextDecoder().decode(body));
  } catch {
    throw new BadRequest('invalid JSON');
  }

  if (Array.isArray(j?.p)) {
    return {
      deviceId: deviceName(j.d),
      fwVersion: String(j.f || BIN_FW_VERSION).slice(0, 32),
      packets: j.p.filter(Array.isArray).map(
        ([ts, lat, lon, alt, speed, course, sats, hdop, gsm, batt]) =>
          ({ ts, lat, lon, alt, speed, course, sats, hdop, gsm, batt }),
      ),
    };
  }
  if (Array.isArray(j?.packets)) {
    return {
      deviceId: deviceName(j.device_id),
      fwVersion: String(j.fw_ver || BIN_FW_VERSION).slice(0, 32),
      packets: j.packets.filter((p) => p && typeof p === 'object').map((p) => ({
        ts: p.ts, lat: p.lat, lon: p.lon, alt: p.alt_m, speed: p.speed_kmh,
        course: p.course, sats: p.sats, hdop: p.hdop, gsm: p.gsm_signal, batt: p.batt_v,
      })),
    };
  }
  throw new BadRequest('no "p" or "packets" array');
}

// ─── Commands ───────────────────────────────────────────────────
async function pollCommands(url, env) {
  const deviceId = eqFilter(url, 'device_id');
  if (!deviceId || eqFilter(url, 'status') !== 'pending') {
    throw new BadRequest('device_id and status=eq.pending are required');
  }
  const { results } = await env.DB.prepare(
    `SELECT id, command, params FROM commands
      WHERE device_id = ? AND status = 'pending'
      ORDER BY created_at LIMIT 5`,
  ).bind(deviceId).all();
  return new Response(JSON.stringify(results), {
    headers: { 'content-type': 'application/json', 'cache-control': 'no-store' },
  });
}

async function ackCommand(request, url, env) {
  const id = eqFilter(url, 'id');
  if (!id) throw new BadRequest('id is required');
  const body = await request.json().catch(() => null);
  if (body?.status !== 'executed' && body?.status !== 'failed') {
    throw new BadRequest('status must be executed or failed');
  }
  await env.DB.prepare(
    `UPDATE commands SET status = ?, updated_at = unixepoch()
      WHERE id = ? AND status = 'pending'`,
  ).bind(body.status, id).run();
  return text('OK');
}

// ─── Air quality monitor ────────────────────────────────────────
const READING_FIELDS = ['temp', 'humidity', 'aqi', 'aqi_us', 'tvoc', 'co2', 'heat_index'];

async function storeReading(request, env) {
  if (!keyMatches(request.headers.get('apikey'), env.SENSOR_KEY)) return text('UNAUTHORIZED', 401);
  if (Number(request.headers.get('content-length')) > 2048) return text('TOO LARGE', 413);
  const body = await request.json().catch(() => null);
  const values = READING_FIELDS.map((f) => num(body?.[f]));
  if (values.every((v) => v === null)) throw new BadRequest('no readings');
  await env.DB.prepare(
    `INSERT INTO sensor_data (${READING_FIELDS.join(', ')}) VALUES (?, ?, ?, ?, ?, ?, ?)`,
  ).bind(...values).run();
  return text('OK', 201);
}

// Fails closed when the secret isn't set.
function keyMatches(given, expected) {
  if (!given || !expected || given.length !== expected.length) return false;
  let diff = 0;
  for (let i = 0; i < expected.length; i++) diff |= given.charCodeAt(i) ^ expected.charCodeAt(i);
  return diff === 0;
}

// ─── Helpers ────────────────────────────────────────────────────
function eqFilter(url, name) {
  const v = url.searchParams.get(name);
  return v?.startsWith('eq.') ? v.slice(3) : null;
}

function deviceName(v) {
  if (typeof v !== 'string' || !v) throw new BadRequest('missing device id');
  return v.slice(0, 64);
}

function num(v) {
  return Number.isFinite(v) ? v : null;
}

function text(body, status = 200) {
  return new Response(body, { status, headers: { 'content-type': 'text/plain' } });
}

function fnv1a(s) {
  let h = 2166136261;
  for (const b of new TextEncoder().encode(s)) h = Math.imul(h ^ b, 16777619) >>> 0;
  return h;
}
