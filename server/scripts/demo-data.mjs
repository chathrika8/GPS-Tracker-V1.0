// Writes SQL for a month of made-up data: drives around Colombo for GPS-001
// and air monitor readings. Nothing here comes from a real device.
//
//   node scripts/demo-data.mjs out.sql [days]
//
// Every demo row has a negative id (and fw_version 'demo' for fixes). The
// dashboard labels those rows "Demo data", and they can be removed with:
//
//   DELETE FROM locations WHERE id < 0;
//   DELETE FROM sensor_data WHERE id < 0;
import fs from 'node:fs';

const [out, daysArg] = process.argv.slice(2);
if (!out) throw new Error('usage: node scripts/demo-data.mjs out.sql [days]');
const DAYS = Number(daysArg) || 30;
const DEVICE = 'GPS-001';
const TZ = 19800; // Sri Lanka, UTC+5:30
const NOW = Math.floor(Date.now() / 1000) - 60;
const MIDNIGHT = Math.floor((NOW + TZ) / 86400) * 86400 - TZ;

// Public landmarks only: nobody's home or office.
const PLACES = {
  base: [79.9190, 6.9041],       // Diyatha Uyana park, Battaramulla
  fort: [79.8437, 6.9331],       // Colombo Fort
  townhall: [79.8636, 6.9154],   // Town Hall / Viharamahadevi Park
  independence: [79.8677, 6.9067],
  galleface: [79.8456, 6.9238],
  bambalapitiya: [79.8556, 6.8937],
  nugegoda: [79.8897, 6.8722],
  mountlavinia: [79.8655, 6.8389],
  zoo: [79.8741, 6.8570],
  kelaniya: [79.9197, 6.9531],
  lotustower: [79.8590, 6.9272],
  bellanwila: [79.8930, 6.8463],
  borella: [79.8779, 6.9147],
};

let seed = 20261229;
const rnd = () => { // mulberry32: the same month every run
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};
const between = (a, b) => a + rnd() * (b - a);
const gauss = () => (rnd() + rnd() + rnd() + rnd() - 2) * 1.0;
const pick = (list) => list[Math.floor(rnd() * list.length)];
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));

// ─── Roads ──────────────────────────────────────────────────────
const routes = new Map();
async function route(from, to) {
  const key = `${from}>${to}`;
  if (!routes.has(key)) {
    const url = `https://router.project-osrm.org/route/v1/driving/${PLACES[from]};${PLACES[to]}`
      + '?overview=full&geometries=geojson&annotations=duration,distance';
    const r = await (await fetch(url)).json();
    if (r.code !== 'Ok') throw new Error(`${key}: ${r.code}`);
    const leg = r.routes[0].legs[0].annotation;
    routes.set(key, { coords: r.routes[0].geometry.coordinates, dist: leg.distance, time: leg.duration });
    await new Promise((done) => setTimeout(done, 400)); // free public service
  }
  return routes.get(key);
}

// ─── Drives ─────────────────────────────────────────────────────
const fixes = [];
const battery = { v: 4.05 };

function addFix(t, [lon, lat], speed, course) {
  if (t > NOW) return;
  const moving = speed > 0;
  battery.v = clamp(battery.v + (moving ? 0.00035 : -0.0005), 3.62, 4.18);
  const jitter = moving ? 0.00002 : 0.000006;
  fixes.push([
    t, +(lat + gauss() * jitter).toFixed(6), +(lon + gauss() * jitter).toFixed(6),
    Math.round(8 + 4 * Math.sin(lon * 900) + gauss() * 2), +speed.toFixed(1), Math.round(course) % 360,
    Math.round(clamp(9.5 + gauss() * 2, 6, 13)), +clamp(1.1 + Math.abs(gauss()) * 0.5, 0.7, 2.6).toFixed(1),
    Math.round(clamp(68 + 14 * Math.sin(lat * 1200) + gauss() * 8, 25, 96)), +battery.v.toFixed(2),
  ]);
}

const bearing = ([lon1, lat1], [lon2, lat2]) =>
  (Math.atan2((lon2 - lon1) * Math.cos(lat1 * Math.PI / 180), lat2 - lat1) * 180 / Math.PI + 360) % 360;

// Share of free-flow speed at this time of day.
function traffic(t, weekend) {
  const h = (((t + TZ) % 86400) / 3600);
  const peak = (at, width) => Math.exp(-(((h - at) / width) ** 2));
  return clamp(0.86 - (weekend ? 0.18 : 0.42) * peak(8.2, 1.1) - (weekend ? 0.25 : 0.45) * peak(17.8, 1.4) - 0.12 * peak(13, 1.2), 0.32, 0.95);
}

// Drives a route, one fix every 5 s. Returns the arrival time.
async function drive(from, to, start, weekend) {
  const { coords, dist, time } = await route(from, to);
  let t = start, i = 0, along = 0, speed = 0, noise = 0, course = 0;
  let nextLight = between(350, 900);
  while (i < dist.length) {
    // OSRM's speeds are close to the limit; cap them for city roads.
    const limit = clamp((dist[i] / Math.max(time[i], 0.1)) * 3.6, 14, 68);
    noise = noise * 0.85 + gauss() * 0.12;
    const target = clamp(limit * traffic(t, weekend) * (1 + noise), 6, 72);
    speed += clamp(target - speed, -18, 11); // km/h per 5 s
    let step = (speed / 3.6) * 5;
    nextLight -= step;
    while (i < dist.length && step >= dist[i] - along) { step -= dist[i] - along; along = 0; i++; }
    along += i < dist.length ? step : 0;
    const a = coords[Math.min(i, coords.length - 1)], b = coords[Math.min(i + 1, coords.length - 1)];
    const f = i < dist.length ? along / Math.max(dist[i], 0.01) : 0;
    if (a !== b) course = bearing(a, b);
    const at = [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
    addFix(t, at, Math.max(speed, 3), course);
    t += 5;
    if (nextLight <= 0) {
      nextLight = between(450, 1500);
      if (rnd() < 0.6) {
        for (const end = t + between(15, weekend ? 50 : 85); t < end; t += 5) addFix(t, at, 0, course);
        speed = 4;
      }
    }
  }
  return t;
}

function park(place, from, to) {
  for (let t = from; t < to; t += 120) addFix(t, PLACES[place], 0, 0);
}

for (let d = DAYS; d >= 0; d--) {
  const day = MIDNIGHT - d * 86400;
  const dow = new Date((day + TZ) * 1000).getUTCDay();
  const weekend = dow === 0 || dow === 6;
  const at = (h, spread = 0.25) => Math.round(day + (h + gauss() * spread) * 3600);
  const plan = []; // [leave at, destination]
  if (!weekend && rnd() > 0.06) {
    plan.push([at(7.6), 'fort']);
    if (rnd() < 0.25) plan.push([at(12.4), pick(['galleface', 'townhall', 'lotustower'])], [at(13.5), 'fort']);
    const errand = rnd() < 0.45 ? pick(['bambalapitiya', 'nugegoda', 'borella', 'independence']) : null;
    if (errand) plan.push([at(17.3), errand], [at(19.2), 'base']);
    else plan.push([at(17.6), 'base']);
  } else {
    plan.push([at(9.3, 0.6), pick(['independence', 'zoo', 'bellanwila', 'kelaniya', 'townhall'])]);
    plan.push([at(12.2), pick(['nugegoda', 'bambalapitiya', 'lotustower'])]);
    if (rnd() < 0.7) plan.push([at(16.2), pick(['galleface', 'mountlavinia'])]);
    plan.push([at(19.0, 0.4), 'base']);
  }
  let place = 'base', t = day;
  for (const [leave, next] of plan) {
    if (next === place) continue;
    const go = Math.max(leave, t + 900);
    if (go > NOW) break;
    park(place, t, go);
    t = await drive(place, next, go, weekend);
    place = next;
  }
  park(place, t, day + 86400);
}

// ─── Air monitor, one reading a minute ──────────────────────────
// Formulas from the firmware (AirQualityMonitor_home_c3/src/main.cpp).
function heatIndex(c, h) {
  const T = c * 1.8 + 32;
  let hi = 0.5 * (T + 61 + (T - 68) * 1.2 + h * 0.094);
  if (hi > 79) {
    hi = -42.379 + 2.04901523 * T + 10.14333127 * h - 0.22475541 * T * h - 0.00683783 * T * T
      - 0.05481717 * h * h + 0.00122874 * T * T * h + 0.00085282 * T * h * h - 0.00000199 * T * T * h * h;
  }
  return ((hi - 32) * 5) / 9;
}
const usAqi = (v) => (v <= 50 ? v : v <= 150 ? 51 + Math.trunc(((v - 51) * 49) / 99) : v <= 500 ? 101 + Math.trunc(((v - 151) * 49) / 349) : 300);
const ubaAqi = (v) => (v <= 65 ? 1 : v <= 220 ? 2 : v <= 650 ? 3 : v <= 2200 ? 4 : 5);

const readings = [];
let co2 = 520, tvoc = 60, weather = 0, drift = 0, meal = 0;
for (let t = MIDNIGHT - DAYS * 86400; t <= NOW; t += 60) {
  const h = ((t + TZ) % 86400) / 3600;
  const weekend = [0, 6].includes(new Date((t + TZ) * 1000).getUTCDay());
  weather = weather * 0.9995 + gauss() * 0.035; // slow: hot spells and rainy days
  drift = drift * 0.97 + gauss() * 0.05;
  const sun = Math.max(0, Math.sin(((h - 7.5) / 12.5) * Math.PI));
  const temp = 26.9 + 3.6 * sun + clamp(weather, -1.4, 1.4) + drift * 0.4;
  const hum = clamp(79 - 13 * sun - clamp(weather, -1.4, 1.4) * 4 + drift * 1.5, 48, 94);

  // People home in the evening and overnight; windows open in the morning.
  const people = h < 6 ? 1 : h < 7.6 ? 0.8 : h < 18 ? (weekend ? 0.55 : 0.12) : 0.95;
  const airing = h >= 6 && h < 9 ? 0.03 : h < 6 || h > 22.5 ? 0.007 : 0.014;
  co2 += (400 + people * (h < 6 || h > 22.5 ? 850 : 480) - co2) * airing + gauss() * 5;

  // Cooking pushes VOCs up quickly; they clear over an hour or so.
  for (const [start, p] of [[6.5, 0.8], [12.3, weekend ? 0.8 : 0.1], [18.9, 0.85]]) {
    if (Math.abs(h - start) < 0.009 && rnd() < p) meal = between(18, 40);
  }
  if (meal > 0) { tvoc += between(6, 15); meal--; }
  tvoc += (38 + people * 55 - tvoc) * 0.022 + gauss() * 2.2;

  const v = Math.round(clamp(tvoc, 0, 2500));
  readings.push([t, +temp.toFixed(2), +hum.toFixed(2), ubaAqi(v), usAqi(v), v, Math.round(clamp(co2, 400, 3000)), +heatIndex(temp, hum).toFixed(2)]);
}

// ─── SQL, one statement a line ──────────────────────────────────
const lines = [];
function insert(table, columns, rows, tail = '') {
  let id = -rows.length; // oldest first, so newer rows have higher ids
  for (let i = 0; i < rows.length; i += 900) {
    const values = rows.slice(i, i + 900).map((r) => `(${id++},${r.join(',')}${tail})`).join(',');
    lines.push(`INSERT OR IGNORE INTO ${table} (id,${columns}) VALUES ${values};`);
  }
}
insert('locations', 'ts,latitude,longitude,altitude_m,speed_kmh,course,satellites,hdop,gsm_signal,battery_v,device_id,fw_version', fixes, `,'${DEVICE}','demo'`);
insert('sensor_data', 'ts,temp,humidity,aqi,aqi_us,tvoc,co2,heat_index', readings);
fs.writeFileSync(out, lines.join('\n') + '\n');
console.log(`${fixes.length} fixes, ${readings.length} readings, ${routes.size} routes, ${lines.length} statements`);
