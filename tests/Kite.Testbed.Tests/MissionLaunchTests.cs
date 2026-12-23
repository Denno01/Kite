using Kite.Core.Messages;
using Kite.Sandbox;
using Kite.Shots;

namespace Kite.Testbed.Tests;

public sealed class MissionLaunchTests
{
    private static MissionLaunch Plan(SimulationHost h)
    {
        var check = MissionFlight.Preflight(h, ShotLibrary.Follow("red-car"));
        Assert.DoesNotContain(check.Issues, i => i.Level == RouteIssueLevel.Error);
        return new MissionLaunch(h, check.Plan, MissionFlight.TakeoffHeight(check.Plan));
    }

    private static string Run(SimulationHost h, MissionLaunch launch, int fps = 60)
    {
        double deadline = h.Time + 30;
        while (h.Time < deadline)
        {
            if (launch.Update() is string result) return result;
            h.Advance(1.0 / fps);
        }
        throw new TimeoutException(launch.Status);
    }

    [Theory]
    [InlineData(30, 0)]
    [InlineData(60, 3)]
    [InlineData(144, 3)]
    [InlineData(240, 3)]
    public void GroundLaunchRaisesArmSwitchOnceThenTakesOffAndStartsPlan(int fps, int start)
    {
        var h = new SimulationHost();
        h.Advance(start);
        var launch = Plan(h);
        Assert.StartsWith("Mission started", Run(h, launch, fps));
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Shot, 3));
        Assert.True(h.Airborne && h.Pilot.ArmSwitch);
        Assert.Single(h.Recorder.Events, e => e.Message.StartsWith("ARMED by"));
        Assert.DoesNotContain(h.Recorder.Events, e => e.Message.StartsWith("DISARMED"));
        Assert.Single(h.Recorder.Events, e => e.Message.Contains("Takeoff accepted"));
    }

    [Fact]
    public void RelaunchAfterAutoDisarmWaitsForLowFrameOnSlowRadio()
    {
        var h = new SimulationHost(new HostConfig { RcLink = new() { LatencyS = .25, LossProbability = 0 } });
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        Assert.True(h.RunUntil(x => x.Fbw.Armed, 1));
        Assert.True(h.RunUntil(x => !x.Fbw.Armed, 12));
        Assert.True(h.Pilot.ArmSwitch);
        Assert.StartsWith("Mission started", Run(h, Plan(h), 144));
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Shot, 3));
    }

    [Fact]
    public void DashboardTakeoffThenAirborneLaunchDoesNotTakeOffTwice()
    {
        var h = new SimulationHost();
        h.Advance(3);
        Assert.StartsWith("Take-off complete", Run(h, new MissionLaunch(h, null, 12), 144));
        Assert.Equal(FlightMode.Hold, h.Fbw.Mode);
        Assert.True(h.Airborne);
        Assert.StartsWith("Mission started", Run(h, Plan(h)));
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Shot, 3));
        Assert.Single(h.Recorder.Events, e => e.Message.Contains("Takeoff accepted"));
    }

    [Fact]
    public void DroppedTakeoffRetriesWhileArmed()
    {
        var h = new SimulationHost();
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        h.Advance(.5);
        var launch = Plan(h);
        h.Uplink.Cut = true;
        double deadline = h.Time + 1;
        while (h.Time < deadline)
        {
            long dropped = h.Uplink.Dropped;
            Assert.Null(launch.Update());
            if (h.Uplink.Dropped > dropped) break;
            h.Advance(.016);
        }
        Assert.True(h.Time < deadline, "Expected the first takeoff request to be dropped");
        h.Advance(.3);
        h.Uplink.Cut = false;
        Assert.StartsWith("Mission started", Run(h, launch));
        Assert.True(h.Airborne);

        Assert.Single(h.Recorder.Events, e => e.Message.Contains("Takeoff accepted"));
    }

    [Fact]
    public void DisarmingCancelsAPendingTakeoff()
    {
        var h = new SimulationHost();
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        h.Advance(.5);
        var launch = Plan(h);
        h.Uplink.Cut = true;
        Assert.Null(launch.Update());
        h.Pilot.ArmSwitch = false;
        h.Advance(.3);
        Assert.Contains("disarmed", launch.Update());
        Assert.False(h.Pilot.ArmSwitch);
    }

    [Fact]
    public void CancellationWithdrawsAnUnconfirmedArmRequest()
    {
        var h = new SimulationHost();
        h.Advance(3);
        var launch = Plan(h);
        while (!h.Pilot.ArmSwitch && h.Time < 4)
        {
            h.Advance(.005);
            Assert.Null(launch.Update());
        }
        Assert.True(h.Pilot.ArmSwitch);
        launch.Cancel();
        h.Advance(1);
        Assert.False(h.Pilot.ArmSwitch || h.Fbw.Armed);
        Assert.Null(h.Laptop.Shot);
    }

    [Fact]
    public void PrearmFailureTimesOutWithoutArming()
    {
        var h = new SimulationHost();
        h.Pilot.LinkCut = true;
        Assert.Contains("RC link", Run(h, Plan(h)));
        Assert.False(h.Pilot.ArmSwitch || h.Fbw.Armed);
        Assert.Null(h.Laptop.Shot);
    }

    [Fact]
    public void ManualArmAlreadyInTransitIsNotPulsedLowByLaunch()
    {
        var h = new SimulationHost(new HostConfig { RcLink = new() { LatencyS = .25, JitterS = 0, LossProbability = 0 } });
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        h.Advance(.05); // the RC frame has been sent but has not arrived
        Assert.False(h.Fbw.Armed);
        var launch = Plan(h);
        Assert.Null(launch.Update());
        Assert.True(h.Pilot.ArmSwitch);
        Assert.StartsWith("Mission started", Run(h, launch, 144));
        Assert.Single(h.Recorder.Events, e => e.Message.StartsWith("ARMED by"));
        Assert.DoesNotContain(h.Recorder.Events, e => e.Message.StartsWith("DISARMED"));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void TakeoffWaitsForArmedTelemetryThenHoldBeforeShot(bool flyPlan)
    {
        var h = new SimulationHost(new HostConfig
        {
            Downlink = new() { LatencyS = .45, JitterS = 0, LossProbability = 0 },
            Uplink = new() { LossProbability = 0 }
        });
        h.Advance(37.5);
        var launch = flyPlan ? Plan(h) : new MissionLaunch(h, null, 12);
        double? confirmed = null;
        bool sawHold = false;
        string? result = null;
        for (int i = 0; i < 2000 && result == null; i++)
        {
            if (h.Laptop.LastTelemetry is { Armed: true, Mode: FlightMode.Idle, Landed: true })
                confirmed ??= h.Time;
            if (h.Airborne && h.Fbw.Mode == FlightMode.Hold) sawHold = true;
            if (!sawHold) Assert.Null(h.Laptop.Shot);
            result = launch.Update();
            h.Advance(.016);
            if (confirmed is null) Assert.Equal(FlightMode.Idle, h.Fbw.Mode);
        }
        Assert.StartsWith(flyPlan ? "Mission started" : "Take-off complete", result);
        Assert.NotNull(confirmed);
        Assert.True(sawHold);
        Assert.Equal(flyPlan, h.Laptop.Shot is not null);
        var arm = Assert.Single(h.Recorder.Events, e => e.Message.StartsWith("ARMED by"));
        var sent = Assert.Single(h.Recorder.RecentDecisions.Select(d => d.Request).OfType<CommandMessage>(),
            c => c.Command.Type == CommandType.Takeoff);
        Assert.True(arm.Time < confirmed && confirmed <= sent.Header.SentTime);
        Assert.DoesNotContain(h.Recorder.Events, e => e.Message.StartsWith("DISARMED"));
    }

    [Fact]
    public void MissingArmConfirmationStopsWithoutTakeoffOrRearming()
    {
        var h = new SimulationHost();
        h.Advance(3);
        h.Downlink.Cut = true;
        var launch = Plan(h);
        Assert.Contains("confirmation", Run(h, launch));
        launch.Cancel();
        h.Advance(11);
        Assert.True(h.World.OnGround && !h.Fbw.Armed);
        Assert.Single(h.Recorder.Events, e => e.Message.StartsWith("ARMED by"));
        Assert.DoesNotContain(h.Recorder.RecentDecisions, d => d.Request is CommandMessage { Command.Type: CommandType.Takeoff });
    }

    [Fact]
    public void CancellingQueuedTakeoffPreservesPilotArmAndOtherMessages()
    {
        var h = new SimulationHost(new HostConfig { Uplink = new() { LatencyS = .12, JitterS = 0, LossProbability = 0 } });
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        h.Advance(.5);
        var launch = Plan(h);
        long sent = h.Uplink.Sent;
        for (int i = 0; i < 60; i++)
        {
            sent = h.Uplink.Sent;
            Assert.Null(launch.Update());
            if (h.Uplink.Sent > sent) break;
            h.Advance(.016);
        }
        Assert.True(h.Uplink.Sent > sent);
        h.Advance(.016);
        launch.Cancel();
        h.Laptop.StopShot();
        h.Advance(4);
        Assert.True(h.World.OnGround && h.Fbw.Armed && h.Pilot.ArmSwitch);
        Assert.Equal(1, h.Uplink.Cancelled);
        Assert.DoesNotContain(h.Recorder.RecentDecisions, d => d.Request is CommandMessage { Command.Type: CommandType.Takeoff });
        Assert.Contains(h.Recorder.RecentDecisions, d => d.Request is CommandMessage { Command.Type: CommandType.StopShot });
    }

    [Fact]
    public void HeadlessMissionDoesNotAttemptTakeoffIfArmingIsBlocked()
    {
        var scene = Kite.Simulation.WorldScene.CreateDefault();
        scene.SuggestedSite = scene.SuggestedSite with
        {
            Geofence = scene.SuggestedSite.Geofence with { MaxAltitudeAgl = 1 }
        };
        var progress = new List<string>();
        var report = MissionFlight.Fly(scene, ShotLibrary.Follow("red-car"), progress: progress.Add);
        Assert.False(report.Started);
        Assert.DoesNotContain("taking off", progress);
        Assert.Contains(report.Events, e => e.Contains("Take-off withheld"));
        Assert.Equal(FlightMode.Idle, report.FinalMode);
    }
}
