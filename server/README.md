# gps-proxy: device server

A Cloudflare Worker backed by a D1 database (`gps-tracker`). It receives data
from the GPS tracker and the home air quality monitor. The dashboard at
iot.chathrika.com reads the same database. It replaces the
old Worker that forwarded to Supabase.

| Request | Purpose |
|---|---|
| `POST /uplink` | Store a batch of fixes (binary, short-key JSON or v1.0 JSON) |
| `GET /rest/v1/commands?device_id=eq.X&status=eq.pending` | Device polls for commands |
| `PATCH /rest/v1/commands?id=eq.X` | Device acknowledges a command |
| `POST /rest/v1/sensor_data` | Store an air monitor reading; needs the key below |
| `GET /health` | Returns `ok` |

Everything else is a 404. The `/rest/v1` paths look like Supabase's because
flashed devices already use them.

The tracker has no TLS, so its requests are not authenticated. Someone who
knows a device ID could upload fake fixes or read its pending commands. They
can't read locations or create commands through this Worker.

## Deploy

With Git (Workers & Pages → `gps-proxy` → Settings → Builds → connect this repo):

- Root directory: `server`
- Deploy command: `npx wrangler deploy`

Or from a computer:

```sh
cd server
npm install
npx wrangler login
npm run deploy
```

It answers at two addresses:

| Address | For |
|---|---|
| `gps-proxy.chathrika8.workers.dev` | The tracker. Plain HTTP works here, and it doesn't depend on a domain. |
| `https://api.iot.chathrika.com` | Devices that can do HTTPS. Plain HTTP is redirected, which the tracker can't follow. |

Check it:

```sh
curl http://gps-proxy.chathrika8.workers.dev/health              # ok
curl -i http://gps-proxy.chathrika8.workers.dev/rest/v1/locations # 404
```

To undo a deploy: `gps-proxy` → Deployments → roll back.

## Database

The schema is in `migrations/` and is already applied to the live database.
After adding a migration, run `npm run migrate`.

Send a command from D1 → `gps-tracker` → Console:

```sql
INSERT INTO commands (device_id, command, params)
VALUES ('GPS-001', 'set_schedule',
        '{"enabled":true,"timezone":"+05:30","windows":[{"start":"08:00","end":"18:00"}]}');
```

Commands: `reboot`, `wifi_on`, `wifi_off`, `force_ota`, `set_schedule`,
`set_schedule_off`, `sleep`.

### Demo data

`scripts/demo-data.mjs` writes a month of made-up drives around Colombo and air
readings, ending now. The routes come from the public OSRM server.

```sh
node scripts/demo-data.mjs demo.sql
npx wrangler d1 execute gps-tracker --remote --file demo.sql
```

Demo rows have negative ids, so they never mix with real ones. Remove them
before loading a new set:

```sh
npx wrangler d1 execute gps-tracker --remote --command "DELETE FROM locations WHERE id < 0; DELETE FROM sensor_data WHERE id < 0"
```

## Add a device

Add its `DEVICE_ID` to `KNOWN_DEVICES` in `src/index.js`. Until then its
binary uploads are stored under a hex ID.

## Air quality monitor

In `secrets.h` of AirQualityMonitor_home_c3, set these and re-flash:

```cpp
const char* supabaseUrl = "https://api.iot.chathrika.com/rest/v1/sensor_data";
const char* anonKey = "<SENSOR_KEY>";
```

The key is the Worker secret `SENSOR_KEY`. To change it:
`npx wrangler secret put SENSOR_KEY`.

## Test

```sh
npm test
```
