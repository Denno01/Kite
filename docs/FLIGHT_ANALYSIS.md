# Flight analysis (sandbox)

## Flight recorder (no replay)

Every interactive sandbox simulation session automatically creates a unique UTC-named directory
under `flightlogs/` in its working directory. Resetting the simulation or exiting normally finalizes
the previous archive, drains the queue and exports the data. Screenshot and headless validation
runs retain their existing behavior. The SQLite database is readable while the simulation runs
(WAL); CSV and JSON Lines exports are produced on normal close. There is no replay.

- `flight.sqlite`: schema version 1, append-only `records` ordered by id; indexed by flight, kind and simulation time.
- `telemetry.csv/.jsonl`: 25 Hz by default, truth and estimated NED position, velocity, attitude,
  reference and active target, motor commands, gimbal, battery voltage/current/charge/energy,
  wind, mode, failsafe flags, camera/estimator telemetry, tracker sample, shot/segment status
  and cumulative simulated radio drops. CSV includes common scalar columns plus the full structured JSON.
- `decisions.csv/.jsonl`: exact delivered request, verdict, source, sequence, rejection reason,
  constraints, mode before/after, and post-envelope objective (not the later controller reference).
- `events.csv/.jsonl`: FBW events including mode changes and failsafes.
- `session.csv/.jsonl`: seed, scene, record rate, perception mode, initial battery/airframe, wind and limits.
- `missions.csv/.jsonl`: fitted mission launch attempts and the advisory energy estimate at that moment.
- `summary.json`: per-flight sample spans, peak altitude, observed battery use and dropped count.

`flight_id=0` is the pre-arm portion; each subsequent rising arm edge increments the id.
Disarmed samples after a flight retain that id until the next arming, so the summary's
sample span is **not** airborne duration. Simulation time resets with a new session.
NED vector fields are arrays [north, east, down] in metres (velocity in m/s); angles in radians
unless named otherwise; quaternion order is [w,x,y,z]. Battery fraction is in 0–1.
Nonfinite request components are encoded as strings, not normalized into valid commands.

Example SQLite queries:

```sql
SELECT time_s, altitude_m, battery_fraction, voltage_v FROM telemetry
WHERE flight_id=1 ORDER BY time_s;
SELECT time_s, sequence, constraints, reject_reason, payload_json FROM decisions
WHERE flight_id=1 AND verdict <> 'Accepted' ORDER BY id;
SELECT * FROM metadata;
```

The simulator thread only attempts to enqueue snapshots in an 8192-entry bounded queue.
On overload it drops records rather than delaying flight; the inspector reports the count.
A single worker serializes, commits batches and exports. On normal close files are flushed;
abrupt process termination may lose queued/uncommitted samples, and exports may be absent.
SQLite metadata marks completion only after a successful export with zero dropped records.
Disk/serialization errors are nonfatal to flight; check the inspector, console, and metadata.
Archives contain local mission and tracking data; manage their retention manually. No video or
raw inference frames are stored. No automatic upload or replay exists.

## Mission feasibility

The map planner displays a live estimate (refreshed about once per second): distance,
mission time, recovery time, estimated battery use, current charge, low-battery reserve and
wind budget. The launch action rechecks existing preflight geometry and analyzes the fitted plan
again. A predicted reserve deficit stops the automatic mission launch; this does not disable
manual flight, takeoff/landing controls, return-home or pilot override.

The budget includes takeoff when grounded, fitted route timing (including stops), segment
transitions, trigger maximum duration, transit climbs and a backup return-and-landing allowance
even for Hold/Land plans. It uses the simulator's battery and airframe power model, a low
loaded voltage, a 20% energy margin, and the larger of measured wind and mean plus two gust
standard deviations. A known endpoint uses the existing horizontal path planner for recovery.
Unknown endpoints use a radius allowance; unlimited shots and moving-target segments are
indeterminate and cannot be certified. Their known time/energy is only a partial budget.
The model is deliberately conservative, not a calibrated energy prediction: headwind is
assumed for power, vertical/route power is approximate, weather/voltage sag and terrain are
not forecast; a valid return path at one altitude does not guarantee recovery.

This is simulator-only planning guidance, not a substitute for existing geometric,
authority, battery, regulatory or failsafe protections.

## AI Decision Inspector

In the flight view press **I** to toggle the latest delivered FBW decisions. Filter by
all/accepted/modified/rejected/events and by AI/operator source. Each decision has a local correlation
id plus original source and sequence; actual requested and constrained NED targets are shown
with rejection/constraint reasons and the mode transition. Rejected requests never display
a previous accepted target as their own. Commands and camera requests show their verdict,
not a claim that the subsequent maneuver or camera response has completed. Events are
FBW events; source filtering applies only to decisions.

The live feed is bounded to 512 decisions (latest first); the persistent archive retains
all successfully written decisions. It does not expose LLM chain-of-thought or invent reasons.
Packets lost upstream of the FBW do not have a verdict; simulated radio drop totals appear
in telemetry rather than fabricated decisions. The viewer is observational and does not
grant authority or change the launch state machine.
