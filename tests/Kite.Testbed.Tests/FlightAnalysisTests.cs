using System.Text.Json;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed.Recording;
using Microsoft.Data.Sqlite;

namespace Kite.Testbed.Tests;

public sealed class FlightAnalysisTests
{
    [Fact]
    public void SQLiteArchiveExportsActualRequestsAndTelemetryIncludingMalformedVectors()
    {
        string directory = Path.Combine(Path.GetTempPath(), "kite-analysis-" + Guid.NewGuid());
        try
        {
            var h = new SimulationHost(new HostConfig { Uplink = new() { LossProbability = 0 } });
            using (var archive = new FlightArchive(directory))
            {
                h.Recorder.Archive = archive;
                h.Recorder.AddSession(h);
                h.Advance(3);
                h.Laptop.SendObjective(new MotionObjective { Position = new Vec3(10, 0, -10) });
                h.Advance(.5);
                var decision = Assert.Single(h.Recorder.RecentDecisions, d => d.MessageType == nameof(ObjectiveMessage));
                Assert.Equal(VerdictKind.Rejected, decision.Verdict.Kind);
                Assert.Null(decision.AppliedTarget);
                Assert.IsType<ObjectiveMessage>(decision.Request);
                h.Pilot.ArmSwitch = true;
                h.Advance(.5);
                Assert.True(h.Fbw.Armed);
                h.Laptop.SendObjective(new MotionObjective { Position = new Vec3(double.NaN, 0, -10) });
                h.Advance(.5);
                h.Recorder.AddMission(h.Time, ShotLibrary.Follow("red-car"),
                    MissionFeasibility.Analyze(h, ShotLibrary.Follow("red-car")));
                Assert.Null(archive.Error);
            }
            using var db = new SqliteConnection($"Data Source={Path.Combine(directory, "flight.sqlite")};Pooling=False");
            db.Open();
            using var query = db.CreateCommand();
            long Count(string sql) { query.CommandText = sql; return Convert.ToInt64(query.ExecuteScalar()); }
            Assert.True(Count("SELECT count(*) FROM telemetry WHERE flight_id=0") > 0);
            Assert.True(Count("SELECT count(*) FROM telemetry WHERE flight_id=1") > 0);
            Assert.True(Count("SELECT count(*) FROM telemetry WHERE json_type(payload_json,'$.Motors.M0') IS NOT NULL") > 0);
            Assert.True(Count("SELECT count(*) FROM decisions WHERE verdict='Rejected' AND source='Ai'") >= 2);
            Assert.Equal(1L, Count("SELECT count(*) FROM decisions WHERE json_extract(payload_json,'$.Request.Objective.Position[0]')='NaN'"));
            Assert.Equal(1L, Count("SELECT count(*) FROM metadata WHERE key='complete' AND value='true'"));
            Assert.Equal(1L, Count("SELECT count(*) FROM missions"));
            foreach (var name in new[] { "telemetry", "decisions", "events", "missions", "session" })
            {
                Assert.True(File.Exists(Path.Combine(directory, name + ".csv")));
                foreach (var line in File.ReadLines(Path.Combine(directory, name + ".jsonl")))
                    using (JsonDocument.Parse(line)) { }
            }
            using var summary = JsonDocument.Parse(File.ReadAllText(Path.Combine(directory, "summary.json")));
            Assert.True(summary.RootElement.GetProperty("complete").GetBoolean());
        }
        finally { if (Directory.Exists(directory)) Directory.Delete(directory, true); }
    }

    [Fact]
    public void DeliveredObjectiveRecordsAppliedTargetAndRejectedRequestDoesNotReuseIt()
    {
        var h = new SimulationHost(new HostConfig { Uplink = new() { LossProbability = 0 } });
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        h.Advance(.5);
        h.Laptop.SendCommand(CommandType.Takeoff, 12);
        Assert.True(h.RunUntil(x => x.Airborne && x.Fbw.Mode == FlightMode.Hold, 30));
        h.Pilot.ModeSwitch = RcModeSwitch.Shot;
        h.Advance(.5);
        h.Laptop.SendCommand(CommandType.StartShot);
        h.Advance(.5);
        Assert.Equal(FlightMode.Shot, h.Fbw.Mode);
        h.Laptop.SendObjective(new MotionObjective { Position = new Vec3(0, 0, -12) });
        h.Advance(.15);
        var accepted = h.Recorder.RecentDecisions.Last(d => d.MessageType == nameof(ObjectiveMessage));
        Assert.Equal(VerdictKind.Accepted, accepted.Verdict.Kind);
        Assert.NotNull(accepted.AppliedTarget);
        h.Laptop.SendObjective(new MotionObjective { Position = new Vec3(0, 0, -500) });
        h.Advance(.15);
        var clipped = h.Recorder.RecentDecisions.Last(d => d.MessageType == nameof(ObjectiveMessage));
        Assert.Equal(VerdictKind.Modified, clipped.Verdict.Kind);
        Assert.NotNull(clipped.AppliedTarget);
        Assert.NotEqual(-500, clipped.AppliedTarget!.Position.Z);
        h.Laptop.SendObjective(new MotionObjective { Position = new Vec3(double.NaN, 0, 0) });
        h.Advance(.15);
        var rejected = h.Recorder.RecentDecisions.Last(d => d.MessageType == nameof(ObjectiveMessage));
        Assert.Equal(VerdictKind.Rejected, rejected.Verdict.Kind);
        Assert.Null(rejected.AppliedTarget);
        Assert.True(rejected.Id > clipped.Id);
    }

    [Fact]
    public void FeasibilityUsesBatteryWindReserveAndFlagsUnlimitedSegments()
    {
        var h = new SimulationHost();
        h.Advance(1);
        var plan = new ShotPlan { EndAction = PlanEndAction.ReturnHome, Segments = [
            new() { Preset = ShotPreset.Route, Waypoints = [new() { North = 20, HeightM = 12, SpeedMps = 3 }] }] };
        var calm = MissionFeasibility.Analyze(h, plan);
        Assert.Equal(FeasibilityStatus.EstimatedFeasible, calm.Status);
        Assert.True(calm.RecoverySeconds > 0 && calm.RequiredFraction > 0);
        h.World.SetWind(WindSpec.From(5, 250, 0));
        h.Advance(.5);
        var windy = MissionFeasibility.Analyze(h, plan);
        Assert.True(windy.RequiredFraction > calm.RequiredFraction);
        h.World.ForceBatteryRemaining(.15);
        Assert.Equal(FeasibilityStatus.InsufficientBattery, MissionFeasibility.Analyze(h, plan).Status);
        h.World.ForceBatteryRemaining(1);
        Assert.Equal(FeasibilityStatus.Indeterminate, MissionFeasibility.Analyze(h, ShotLibrary.Follow("red-car")).Status);
    }

    [Fact]
    public void UnwritableArchiveDoesNotStopSimulation()
    {
        string file = Path.GetTempFileName();
        try
        {
            var h = new SimulationHost();
            using var archive = new FlightArchive(file);
            h.Recorder.Archive = archive;
            h.Advance(.5);
            archive.Dispose();
            Assert.NotNull(archive.Error);
            Assert.NotEmpty(h.Recorder.Rows);
        }
        finally { File.Delete(file); }
    }
}
