using System.Globalization;
using System.Text.Json;
using System.Text.Json.Serialization;
using System.Threading.Channels;
using Microsoft.Data.Sqlite;
using Kite.Core.Math;

namespace Kite.Testbed.Recording;

/// <summary>Session archive. The simulation thread only queues snapshots; one worker owns SQLite and exports.</summary>
public sealed class FlightArchive : IDisposable
{
    private sealed record Entry(int Flight, double Time, string Kind, object Payload);
    private readonly Channel<Entry> _queue;
    private readonly Task _worker;
    private long _dropped;
    private string? _error;
    private int _closed;
    public string DirectoryPath { get; }
    public long Dropped => Interlocked.Read(ref _dropped);
    public string? Error => Volatile.Read(ref _error);
    private static readonly JsonSerializerOptions Json = new()
    {
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        IncludeFields = true,
        Converters = { new JsonStringEnumConverter(), new VectorWriter<Vec3>(v => [v.X, v.Y, v.Z]),
            new VectorWriter<Vec2>(v => [v.X, v.Y]), new VectorWriter<Quat>(q => [q.W, q.X, q.Y, q.Z]) }
    };

    // Archive-only converters: malformed numeric requests must remain inspectable without relaxing wire validation.
    private sealed class VectorWriter<T>(Func<T, double[]> components) : JsonConverter<T>
    {
        public override T Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options) =>
            throw new NotSupportedException("Archive is write-only.");
        public override void Write(Utf8JsonWriter writer, T value, JsonSerializerOptions options)
        {
            writer.WriteStartArray();
            foreach (var n in components(value))
                if (double.IsFinite(n)) writer.WriteNumberValue(n);
                else writer.WriteStringValue(n.ToString(CultureInfo.InvariantCulture));
            writer.WriteEndArray();
        }
    }

    public FlightArchive(string directory, int capacity = 8192)
    {
        DirectoryPath = directory;
        _queue = Channel.CreateBounded<Entry>(new BoundedChannelOptions(capacity)
        { SingleReader = true, FullMode = BoundedChannelFullMode.Wait });
        _worker = Task.Run(Write);
    }

    internal void Record(int flight, double time, string kind, object payload)
    {
        if (!_queue.Writer.TryWrite(new(flight, time, kind, payload))) Interlocked.Increment(ref _dropped);
    }

    private async Task Write()
    {
        try
        {
            Directory.CreateDirectory(DirectoryPath);
            using var db = new SqliteConnection(new SqliteConnectionStringBuilder
            { DataSource = Path.Combine(DirectoryPath, "flight.sqlite"), Pooling = false }.ToString());
            db.Open();
            using (var schema = db.CreateCommand())
            {
                schema.CommandText = """
                    PRAGMA journal_mode=WAL;
                    CREATE TABLE metadata(key TEXT PRIMARY KEY, value TEXT NOT NULL);
                    INSERT INTO metadata VALUES ('schema_version','1'), ('complete','false'), ('dropped','unknown');
                    CREATE TABLE records(id INTEGER PRIMARY KEY, flight_id INTEGER NOT NULL, time_s REAL NOT NULL,
                        kind TEXT NOT NULL, payload_json TEXT NOT NULL);
                    CREATE INDEX by_flight ON records(flight_id,kind,time_s);
                    CREATE VIEW telemetry AS SELECT id,flight_id,time_s,
                      json_extract(payload_json,'$.Mode') AS mode,
                      json_extract(payload_json,'$.Armed') AS armed,
                      json_extract(payload_json,'$.Truth.Position[0]') AS north_m,
                      json_extract(payload_json,'$.Truth.Position[1]') AS east_m,
                      -json_extract(payload_json,'$.Truth.Position[2]') AS altitude_m,
                      json_extract(payload_json,'$.Truth.Velocity[0]') AS vn_mps,
                      json_extract(payload_json,'$.Truth.Velocity[1]') AS ve_mps,
                      json_extract(payload_json,'$.Truth.Velocity[2]') AS vd_mps,
                      json_extract(payload_json,'$.BatteryRemaining') AS battery_fraction,
                      json_extract(payload_json,'$.BatteryVoltage') AS voltage_v,
                      json_extract(payload_json,'$.Failsafes') AS failsafes,
                      json_extract(payload_json,'$.BatteryCurrentA') AS battery_current_a,
                      json_extract(payload_json,'$.ConsumedWh') AS consumed_wh,
                      json_extract(payload_json,'$.Gimbal.PitchRad') AS gimbal_pitch_rad,
                      json_extract(payload_json,'$.Gimbal.YawRelRad') AS gimbal_yaw_rad,
                      json_extract(payload_json,'$.Track.Confidence') AS track_confidence,
                      json_extract(payload_json,'$.Mission') AS mission,
                      json_extract(payload_json,'$.Segment') AS segment,
                      json_extract(payload_json,'$.ShotStatus') AS shot_status,
                      json_extract(payload_json,'$.UplinkDropped') AS uplink_dropped,
                      json_extract(payload_json,'$.DownlinkDropped') AS downlink_dropped,
                      json_extract(payload_json,'$.Estimate.Position[0]') AS est_n,
                      json_extract(payload_json,'$.Estimate.Position[1]') AS est_e,
                      json_extract(payload_json,'$.Estimate.Position[2]') AS est_d,
                      json_extract(payload_json,'$.Estimate.Velocity[0]') AS est_v_n,
                      json_extract(payload_json,'$.Estimate.Velocity[1]') AS est_v_e,
                      json_extract(payload_json,'$.Estimate.Velocity[2]') AS est_v_d,
                      json_extract(payload_json,'$.ReferencePosition[0]') AS ref_n,
                      json_extract(payload_json,'$.ReferencePosition[1]') AS ref_e,
                      json_extract(payload_json,'$.ReferencePosition[2]') AS ref_d,
                      json_extract(payload_json,'$.ReferenceVelocity[0]') AS ref_v_n,
                      json_extract(payload_json,'$.ReferenceVelocity[1]') AS ref_v_e,
                      json_extract(payload_json,'$.ReferenceVelocity[2]') AS ref_v_d,
                      json_extract(payload_json,'$.ActiveTarget[0]') AS target_n,
                      json_extract(payload_json,'$.ActiveTarget[1]') AS target_e,
                      json_extract(payload_json,'$.ActiveTarget[2]') AS target_d,
                      json_extract(payload_json,'$.Wind[0]') AS wind_n,
                      json_extract(payload_json,'$.Wind[1]') AS wind_e,
                      json_extract(payload_json,'$.Wind[2]') AS wind_d,
                      json_extract(payload_json,'$.Truth.Euler[0]') AS truth_roll_rad,
                      json_extract(payload_json,'$.Truth.Euler[1]') AS truth_pitch_rad,
                      json_extract(payload_json,'$.Truth.Euler[2]') AS truth_yaw_rad,
                      json_extract(payload_json,'$.Estimate.Euler[0]') AS est_roll_rad,
                      json_extract(payload_json,'$.Estimate.Euler[1]') AS est_pitch_rad,
                      json_extract(payload_json,'$.Estimate.Euler[2]') AS est_yaw_rad,
                      json_extract(payload_json,'$.Motors.M0') AS motor_0,
                      json_extract(payload_json,'$.Motors.M1') AS motor_1,
                      json_extract(payload_json,'$.Motors.M2') AS motor_2,
                      json_extract(payload_json,'$.Motors.M3') AS motor_3,
                      payload_json FROM records WHERE kind='telemetry';
                    CREATE VIEW decisions AS SELECT id,flight_id,time_s,
                      json_extract(payload_json,'$.Verdict.Source') AS source,
                      json_extract(payload_json,'$.Verdict.Sequence') AS sequence,
                      json_extract(payload_json,'$.MessageType') AS message_type,
                      json_extract(payload_json,'$.Verdict.Kind') AS verdict,
                      json_extract(payload_json,'$.Verdict.Constraints') AS constraints,
                      json_extract(payload_json,'$.Verdict.Reject') AS reject_reason,
                      json_extract(payload_json,'$.Verdict.Detail') AS detail,
                      payload_json FROM records WHERE kind='decision';
                    CREATE VIEW events AS SELECT * FROM records WHERE kind='event';
                    CREATE VIEW missions AS SELECT * FROM records WHERE kind='mission';
                    CREATE VIEW session AS SELECT * FROM records WHERE kind='session';
                    """;
                schema.ExecuteNonQuery();
            }
            using var insert = db.CreateCommand();
            insert.CommandText = "INSERT INTO records(flight_id,time_s,kind,payload_json) VALUES ($f,$t,$k,$p)";
            var f = insert.Parameters.Add("$f", SqliteType.Integer);
            var t = insert.Parameters.Add("$t", SqliteType.Real);
            var k = insert.Parameters.Add("$k", SqliteType.Text);
            var p = insert.Parameters.Add("$p", SqliteType.Text);
            while (await _queue.Reader.WaitToReadAsync())
            {
                await Task.Delay(50);
                using var tx = db.BeginTransaction();
                insert.Transaction = tx;
                for (int i = 0; i < 512 && _queue.Reader.TryRead(out var entry); i++)
                {
                    string payload;
                    try { payload = JsonSerializer.Serialize(entry.Payload, Json); }
                    catch (Exception ex) when (ex is JsonException or ArgumentException or NotSupportedException)
                    {
                        // A malformed incoming request can contain nonfinite vector components; preserve the
                        // error marker without stopping the archive or flight computer.
                        payload = JsonSerializer.Serialize(new { serializationError = ex.Message, recordType = entry.Payload.GetType().Name });
                        Interlocked.Increment(ref _dropped);
                    }
                    f.Value = entry.Flight; t.Value = entry.Time; k.Value = entry.Kind; p.Value = payload;
                    insert.ExecuteNonQuery();
                }
                tx.Commit();
            }
            insert.Transaction = null;
            Export(db, "telemetry");
            Export(db, "decisions");
            Export(db, "events");
            Export(db, "missions");
            Export(db, "session");
            using var metadata = db.CreateCommand();
            metadata.CommandText = "UPDATE metadata SET value=$complete WHERE key='complete'; UPDATE metadata SET value=$dropped WHERE key='dropped'";
            metadata.Parameters.AddWithValue("$complete", Dropped == 0 ? "true" : "false");
            metadata.Parameters.AddWithValue("$dropped", Dropped.ToString(CultureInfo.InvariantCulture));
            using var summary = db.CreateCommand();
            summary.CommandText = """
                SELECT flight_id, min(time_s), max(time_s), count(*), max(altitude_m),
                    min(battery_fraction), max(battery_fraction)-min(battery_fraction)
                FROM telemetry GROUP BY flight_id ORDER BY flight_id
                """;
            using var r = summary.ExecuteReader();
            var flights = new List<object>();
            while (r.Read()) flights.Add(new { flightId = r.GetInt32(0), startS = r.GetDouble(1), endS = r.GetDouble(2),
                samples = r.GetInt64(3), maxAltitudeM = r.IsDBNull(4) ? (double?)null : r.GetDouble(4),
                minBatteryFraction = r.IsDBNull(5) ? (double?)null : r.GetDouble(5),
                batteryUsedFraction = r.IsDBNull(6) ? (double?)null : r.GetDouble(6) });
            File.WriteAllText(Path.Combine(DirectoryPath, "summary.json"),
                JsonSerializer.Serialize(new { complete = Dropped == 0, dropped = Dropped, flights }, Json));
            r.Close();
            metadata.ExecuteNonQuery();
        }
        catch (Exception ex)
        {
            Volatile.Write(ref _error, ex.Message);
            _queue.Writer.TryComplete();
        }
    }

    private void Export(SqliteConnection db, string view)
    {
        using var cmd = db.CreateCommand();
        cmd.CommandText = $"SELECT * FROM {view} ORDER BY id";
        using var r = cmd.ExecuteReader();
        using var csv = new StreamWriter(Path.Combine(DirectoryPath, view + ".csv"));
        using var json = new StreamWriter(Path.Combine(DirectoryPath, view + ".jsonl"));
        csv.WriteLine(string.Join(",", Enumerable.Range(0, r.FieldCount).Select(r.GetName)));
        int payload = r.GetOrdinal("payload_json");
        while (r.Read())
        {
            csv.WriteLine(string.Join(",", Enumerable.Range(0, r.FieldCount).Select(i =>
                Quote(r.IsDBNull(i) ? "" : Convert.ToString(r.GetValue(i), CultureInfo.InvariantCulture) ?? ""))));
            json.WriteLine($"{{\"id\":{r.GetInt64(0)},\"flight_id\":{r.GetInt32(1)},\"time_s\":{r.GetDouble(2).ToString("R", CultureInfo.InvariantCulture)},\"payload\":{r.GetString(payload)}}}");
        }
    }

    private static string Quote(string value) => "\"" + value.Replace("\"", "\"\"") + "\"";

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _closed, 1) != 0) return;
        _queue.Writer.TryComplete();
        _worker.GetAwaiter().GetResult();
    }
}
