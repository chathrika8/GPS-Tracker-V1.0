import test, { before, after, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import { readdirSync, readFileSync } from 'node:fs';
import { getPlatformProxy } from 'wrangler';
import worker from '../src/index.js';

const root = new URL('..', import.meta.url);
const NOW = Math.floor(Date.now() / 1000);
let platform, db;

before(async () => {
  platform = await getPlatformProxy({ configPath: new URL('wrangler.jsonc', root).pathname, persist: false });
  db = platform.env.DB;
  const sql = readdirSync(new URL('migrations', root)).sort()
    .map((f) => readFileSync(new URL(`migrations/${f}`, root), 'utf8')).join('\n')
    .replace(/--.*$/gm, '');
  for (const s of sql.split(';')) if (s.trim()) await db.prepare(s).run();
});
after(() => platform.dispose());
beforeEach(() => db.batch([db.prepare('DELETE FROM locations'), db.prepare('DELETE FROM commands'), db.prepare('DELETE FROM sensor_data')]));

const call = (path, init) => worker.fetch(new Request(`http://api.test${path}`, init), platform.env);
const rows = async () => (await db.prepare('SELECT * FROM locations ORDER BY ts').all()).results;

// Mirrors buildBatchBinary() in src/server_comm.cpp.
function frame(packets, hash = 0xe2875a91) {
  const b = Buffer.alloc(11 + packets.length * 20);
  b.write('G'); b[1] = 1; b.writeUInt32LE(hash, 2); b.writeUInt32LE(7, 6); b[10] = packets.length;
  packets.forEach((p, i) => {
    const o = 11 + i * 20;
    b.writeUInt32LE(p.ts, o);
    b.writeInt32LE(Math.trunc(p.lat * 1e7), o + 4);
    b.writeInt32LE(Math.trunc(p.lon * 1e7), o + 8);
    b.writeInt16LE(12, o + 12);
    b[o + 14] = 85; b[o + 15] = 45; b[o + 16] = 9; b[o + 17] = 11; b[o + 18] = 74; b[o + 19] = 92;
  });
  return b;
}
const upload = (body, type = 'application/octet-stream') =>
  call('/uplink', { method: 'POST', body, headers: { 'content-type': type } });

test('binary upload is decoded and stored', async () => {
  const r = await upload(frame([{ ts: NOW - 1, lat: 6.9271, lon: 79.8612 }, { ts: NOW, lat: -6.5, lon: -79.5 }]));
  assert.equal(await r.text(), 'OK (2)');
  const [a, b] = await rows();
  assert.equal(a.device_id, 'GPS-001');
  assert.ok(Math.abs(a.latitude - 6.9271) < 1e-6);
  assert.deepEqual(
    [a.altitude_m, a.speed_kmh, a.course, a.satellites, a.hdop, a.gsm_signal, a.battery_v],
    [12, 42.5, 90, 9, 1.1, 74, 3.92],
  );
  assert.equal(b.longitude, -79.5);
});

test('unknown device hash is kept as hex', async () => {
  await upload(frame([{ ts: NOW, lat: 1, lon: 1 }], 0xabc));
  assert.equal((await rows())[0].device_id, '0x00000abc');
});

test('both JSON formats are accepted', async () => {
  await upload(JSON.stringify({ d: 'GPS-001', f: '1.1.0', b: 1, p: [[NOW, 6.9, 79.8, 10, 5.5, 90, 8, 1.2, 70, 3.9]] }), 'application/json');
  await upload(JSON.stringify({ device_id: 'GPS-001', fw_ver: '1.0.0', packets: [{ ts: NOW + 1, lat: 6.9, lon: 79.8, batt_v: 3.8 }] }), 'application/json');
  const r = await rows();
  assert.deepEqual(r.map((x) => [x.fw_version, x.battery_v]), [['1.1.0', 3.9], ['1.0.0', 3.8]]);
});

test('re-sent batch does not duplicate', async () => {
  const f = frame([{ ts: NOW, lat: 1, lon: 1 }]);
  await upload(f); await upload(f);
  assert.equal((await rows()).length, 1);
});

test('implausible fixes are skipped, the rest kept', async () => {
  const r = await upload(frame([{ ts: 0, lat: 1, lon: 1 }, { ts: NOW, lat: 0, lon: 0 }, { ts: NOW, lat: 95, lon: 1 }, { ts: NOW, lat: 2, lon: 2 }]));
  assert.equal(await r.text(), 'OK (1)');
});

test('malformed uploads get 400, not 500', async () => {
  const bad = [
    [Buffer.from('G')], [Buffer.alloc(40)], [frame([{ ts: NOW, lat: 1, lon: 1 }]).subarray(0, 20)],
    ['nope', 'application/json'], ['null', 'application/json'], ['{"p":[[1]]}', 'application/json'],
  ];
  for (const [b, t] of bad) assert.equal((await upload(b, t)).status, 400);
  assert.equal((await upload(Buffer.alloc(70000))).status, 413);
});

test('command poll and acknowledge, as the firmware does it', async () => {
  await db.prepare("INSERT INTO commands (device_id, command, params) VALUES ('GPS-001','set_schedule','{\"enabled\":true}'), ('OTHER','reboot','')").run();
  const poll = '/rest/v1/commands?device_id=eq.GPS-001&status=eq.pending';
  const r = await call(poll);
  const list = await r.json();
  assert.equal(list.length, 1);
  assert.equal(list[0].params, '{"enabled":true}');
  const ack = await call(`/rest/v1/commands?id=eq.${list[0].id}`, { method: 'PATCH', body: '{"status":"executed"}' });
  assert.equal(ack.status, 200);
  assert.deepEqual(await (await call(poll)).json(), []);
});

test('everything the old pass-through exposed is closed', async () => {
  await upload(frame([{ ts: NOW, lat: 1, lon: 1 }]));
  for (const p of ['/rest/v1/locations?select=*', '/locations', '/uplink', '/']) {
    assert.equal((await call(p)).status, 404, p);
  }
  assert.equal((await call('/rest/v1/commands')).status, 400);
  assert.equal((await call('/rest/v1/commands', { method: 'POST', body: '{}' })).status, 404);
  assert.equal((await call('/rest/v1/commands?id=eq.x', { method: 'PATCH', body: '{"status":"pending"}' })).status, 400);
  assert.equal((await call('/health')).status, 200);
});

test('air monitor readings need the key', async () => {
  // Same body and headers as syncToSupabase() in the air monitor firmware.
  const post = (key, body, env = { ...platform.env, SENSOR_KEY: 'k'.repeat(32) }) =>
    worker.fetch(new Request('https://api.test/rest/v1/sensor_data', {
      method: 'POST', body: JSON.stringify(body),
      headers: { 'content-type': 'application/json', apikey: key, prefer: 'return=minimal' },
    }), env);
  const reading = { temp: 29.4, humidity: 71.2, aqi: 2, aqi_us: 48, tvoc: 120, co2: 640, heat_index: 34.1 };

  assert.equal((await post('wrong', reading)).status, 401);
  assert.equal((await post('k'.repeat(32), reading, platform.env)).status, 401); // secret not set
  assert.equal((await post('k'.repeat(32), {})).status, 400);
  assert.equal((await post('k'.repeat(32), reading)).status, 201);
  assert.equal((await post('k'.repeat(32), { temp: 29.5, humidity: null })).status, 201);

  const { results } = await db.prepare('SELECT * FROM sensor_data ORDER BY id').all();
  assert.equal(results.length, 2);
  assert.ok(Math.abs(results[0].ts - Date.now() / 1000) < 5);
  assert.deepEqual([results[0].temp, results[0].co2, results[1].humidity], [29.4, 640, null]);
});
