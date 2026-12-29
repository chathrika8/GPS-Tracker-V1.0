-- One row per GPS fix. ts is UTC epoch seconds, as sent by the device.
CREATE TABLE IF NOT EXISTS locations (
  id          INTEGER PRIMARY KEY,
  device_id   TEXT    NOT NULL,
  ts          INTEGER NOT NULL,
  latitude    REAL    NOT NULL,
  longitude   REAL    NOT NULL,
  altitude_m  REAL,
  speed_kmh   REAL,
  course      REAL,
  satellites  INTEGER,
  hdop        REAL,
  gsm_signal  INTEGER,
  battery_v   REAL,
  fw_version  TEXT,
  created_at  INTEGER NOT NULL DEFAULT (unixepoch())
);

-- Serves "latest fix" and "history between A and B", and makes a re-sent
-- batch a no-op instead of a duplicate.
CREATE UNIQUE INDEX IF NOT EXISTS locations_device_ts ON locations (device_id, ts);

-- Remote commands, polled by the device after each upload.
CREATE TABLE IF NOT EXISTS commands (
  id          TEXT    PRIMARY KEY DEFAULT (lower(hex(randomblob(16)))),
  device_id   TEXT    NOT NULL,
  command     TEXT    NOT NULL,
  params      TEXT    NOT NULL DEFAULT '',
  status      TEXT    NOT NULL DEFAULT 'pending'
              CHECK (status IN ('pending', 'executed', 'failed')),
  created_at  INTEGER NOT NULL DEFAULT (unixepoch()),
  updated_at  INTEGER NOT NULL DEFAULT (unixepoch())
);

CREATE INDEX IF NOT EXISTS commands_pending
  ON commands (device_id, created_at) WHERE status = 'pending';
