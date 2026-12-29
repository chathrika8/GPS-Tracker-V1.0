-- Readings from the home air quality monitor, one every 5 seconds.
CREATE TABLE sensor_data (
  id         INTEGER PRIMARY KEY,
  ts         INTEGER NOT NULL DEFAULT (unixepoch()),
  temp       REAL,
  humidity   REAL,
  aqi        INTEGER,
  aqi_us     INTEGER,
  tvoc       INTEGER,
  co2        INTEGER,
  heat_index REAL
);
CREATE INDEX sensor_data_ts ON sensor_data (ts);
