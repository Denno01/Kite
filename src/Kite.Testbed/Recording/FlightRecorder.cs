using System.Globalization;
using System.Text;
using System.Text.Json;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.Testbed.Recording;

/// <summary>One row of the flight log: truth vs estimate vs reference, mode and actuators.</summary>
public readonly record struct FlightLogRow(
    double Time,
    VehicleState Truth,
    VehicleState Estimate,
    Vec3 ReferencePosition,
    Vec3 ReferenceVelocity,
    Vec3? ActiveTarget,
    FlightMode Mode,
    bool Armed,
    FailsafeFlags Failsafes,
    MotorOutputs Motors,
    GimbalState Gimbal,
    double BatteryRemaining,
    double BatteryVoltage,
    Vec3 Wind)
{
    public double BatteryCurrentA { get; init; }
    public double ConsumedWh { get; init; }
    public Telemetry? FbwTelemetry { get; init; }
    public SubjectTrack? Track { get; init; }
    public string? Mission { get; init; }
    public int? Segment { get; init; }
    public string? ShotStatus { get; init; }
    public long UplinkDropped { get; init; }
    public long DownlinkDropped { get; init; }
}

/// <summary>
/// In-memory flight data recorder. Keeps every sampled row plus all events and verdicts so a run can be analysed,
/// exported to CSV/JSONL (for plotting, e.g. with Python/pandas or PlotJuggler) and attached to the validation report.
/// </summary>
public sealed class FlightRecorder
{
    private readonly List<FlightLogRow> _rows = new();
    private readonly List<FlightEvent> _events = new();
    private readonly List<ObjectiveVerdict> _verdicts = new();

    private readonly Queue<DecisionRecord> _decisions = new();
    private long _decisionId;
    private bool _armed;
    private int _flight;
    public FlightArchive? Archive { get; set; }
    public IReadOnlyCollection<DecisionRecord> RecentDecisions => _decisions;

    public void ObserveArmed(bool armed)
    {
        if (armed && !_armed) _flight++;
        _armed = armed;
    }

    public void AddSession(SimulationHost host) =>
        Archive?.Record(0, host.Time, "session", new { host.Config.Seed, Scene = host.Scene.Title,
            host.Config.RecordRateHz, host.Config.Perception, host.World.Config.Airframe, host.World.Config.Battery,
            host.World.Wind, host.FlightControlConfig.Limits });

    public void AddMission(double time, Kite.Shots.ShotPlan plan, FeasibilityReport report) =>
        Archive?.Record(_flight, time, "mission", new { Plan = plan, Feasibility = report });

    public void AddDecision(object request, ObjectiveVerdict verdict, FlightMode before, FlightMode after,
        Kite.FlightControl.Supervisor.ConstrainedTarget? applied = null)
    {
        Add(verdict);
        var decision = new DecisionRecord(++_decisionId, request.GetType().Name, request, verdict, before, after, applied);
        if (_decisions.Count >= 512) _decisions.Dequeue();
        _decisions.Enqueue(decision);
        Archive?.Record(_flight, verdict.Time, "decision", decision);
    }

    public IReadOnlyList<FlightLogRow> Rows => _rows;
    public IReadOnlyList<FlightEvent> Events => _events;
    public IReadOnlyList<ObjectiveVerdict> Verdicts => _verdicts;

    /// <summary>Maximum number of rows kept (oldest dropped). Default ~2 h at 25 Hz.</summary>
    public int Capacity { get; init; } = 180_000;

    public void Add(in FlightLogRow row)
    {
        if (_rows.Count >= Capacity) _rows.RemoveRange(0, _rows.Count / 10);
        _rows.Add(row);
        Archive?.Record(_flight, row.Time, "telemetry", row);
    }

    public void Add(in FlightEvent e) { _events.Add(e); Archive?.Record(_flight, e.Time, "event", e); }
    public void Add(in ObjectiveVerdict v) => _verdicts.Add(v);

    public void Clear()
    {
        _rows.Clear();
        _events.Clear();
        _verdicts.Clear();
        _decisions.Clear();
    }

    /// <summary>Writes the time series as CSV (invariant culture, one header line).</summary>
    public void WriteCsv(string path)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        using var w = new StreamWriter(path, false, new UTF8Encoding(false));
        w.WriteLine("t,mode,armed,failsafes," +
                    "n,e,d,vn,ve,vd,roll_deg,pitch_deg,yaw_deg," +
                    "est_n,est_e,est_d,est_vn,est_ve,est_vd,est_roll_deg,est_pitch_deg,est_yaw_deg," +
                    "ref_n,ref_e,ref_d,ref_vn,ref_ve,ref_vd,tgt_n,tgt_e,tgt_d," +
                    "m0,m1,m2,m3,gimbal_pitch_deg,gimbal_yaw_deg,battery,voltage,wind_n,wind_e,wind_d");
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder(512);
        foreach (var r in _rows)
        {
            sb.Clear();
            var te = r.Truth.Euler * MathUtil.Rad2Deg;
            var ee = r.Estimate.Euler * MathUtil.Rad2Deg;
            void F(double v) { sb.Append(v.ToString("G6", ci)).Append(','); }
            void V(Vec3 v) { F(v.X); F(v.Y); F(v.Z); }
            F(r.Time);
            sb.Append(r.Mode).Append(',').Append(r.Armed ? 1 : 0).Append(',').Append(((int)r.Failsafes).ToString(ci)).Append(',');
            V(r.Truth.Position); V(r.Truth.Velocity); V(te);
            V(r.Estimate.Position); V(r.Estimate.Velocity); V(ee);
            V(r.ReferencePosition); V(r.ReferenceVelocity);
            if (r.ActiveTarget is Vec3 t) V(t); else sb.Append(",,,");
            F(r.Motors.M0); F(r.Motors.M1); F(r.Motors.M2); F(r.Motors.M3);
            F(r.Gimbal.PitchRad * MathUtil.Rad2Deg); F(r.Gimbal.YawRelRad * MathUtil.Rad2Deg);
            F(r.BatteryRemaining); F(r.BatteryVoltage);
            F(r.Wind.X); F(r.Wind.Y);
            sb.Append(r.Wind.Z.ToString("G6", ci));
            w.WriteLine(sb.ToString());
        }
    }

    /// <summary>Writes events and verdicts as JSON lines.</summary>
    public void WriteEventsJsonl(string path)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        using var w = new StreamWriter(path, false, new UTF8Encoding(false));
        var opts = new JsonSerializerOptions { WriteIndented = false };
        foreach (var e in _events) w.WriteLine(JsonSerializer.Serialize(new { kind = "event", e.Time, e.Severity, e.Category, e.Message }, opts));
        foreach (var v in _verdicts) w.WriteLine(JsonSerializer.Serialize(new { kind = "verdict", v.Time, v.Source, v.Sequence, v.Kind, v.Constraints, v.Reject, v.Detail }, opts));
    }
}
