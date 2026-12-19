using Kite.Core.Geo;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.FlightControl.Supervisor;
using Kite.Link;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed.Safety;
using Kite.Testbed.Scenarios;

namespace Kite.Testbed.Tests;

public class SafetyRegressionTests
{
    private static SimulationHost Flying(double height = 12, SiteConfig? site = null)
    {
        var scene = WorldScene.CreateDefault();
        var config = SimulationHost.DefaultFlightControl(scene);
        var h = new SimulationHost(new HostConfig
        {
            Scene = scene,
            FlightControl = site is null ? config : config with { Site = site },
        });
        h.Advance(2.5);
        h.Pilot.ArmSwitch = true;
        h.Advance(0.5);
        h.Laptop.SendCommand(CommandType.Takeoff, height);
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Hold && x.Airborne, 40));
        h.Advance(1);
        return h;
    }

    private static ObjectiveVerdict Command(SimulationHost h, CommandType type, MessageSource source) =>
        h.Fbw.OnCommand(new CommandMessage(new MessageHeader(source, h.Laptop.NextSequence(source), h.Time, 1),
            new VehicleCommand(type)), h.Time);

    [Fact]
    public void KillInhibitsEveryOutputAndReleaseRequiresFreshArmEdge()
    {
        var h = new SimulationHost();
        h.Advance(2.5);
        h.Pilot.KillSwitch = true;
        h.Advance(0.2);
        h.Pilot.ArmSwitch = true;
        bool everArmed = false;
        h.AfterFbwStep += x => everArmed |= x.ArmedOutput || x.MotorCommands[0] != 0;
        h.Advance(0.3);
        h.Pilot.KillSwitch = false;
        h.Advance(0.3);
        Assert.False(everArmed);
        h.Pilot.ArmSwitch = false;
        h.Advance(0.2);
        h.Pilot.ArmSwitch = true;
        h.Advance(0.2);
        Assert.True(h.Fbw.Armed);
        h.Pilot.KillSwitch = true;
        Assert.True(h.RunUntil(x => x.LastRcFrameSeen.KillSwitch, 0.1));
        Assert.False(h.ArmedOutput);
        Assert.Equal(MotorOutputs.Off, h.MotorCommands);
    }

    [Fact]
    public void ManualLaunchRequiresNeutralArmingThenPositiveThrottle()
    {
        var h = new SimulationHost();
        h.Advance(2.5);
        h.Pilot.ModeSwitch = RcModeSwitch.Manual;
        h.Pilot.Throttle = 0.8;
        h.Pilot.ArmSwitch = true;
        h.Advance(0.4);
        Assert.False(h.Fbw.Armed);
        h.Pilot.ArmSwitch = false;
        h.Pilot.CenterSticks();
        h.Advance(0.4);
        h.Pilot.ArmSwitch = true;
        h.Advance(0.4);
        Assert.True(h.Fbw.Armed);
        h.Pilot.Throttle = 0.8;
        h.Advance(3);
        Assert.True(h.Airborne);
        Assert.Equal(FlightMode.Manual, h.Fbw.Mode);
    }

    [Fact]
    public void ManualAndPilotLandingRejectLaptopModeChanges()
    {
        var h = Flying();
        h.Pilot.ModeSwitch = RcModeSwitch.Manual;
        h.Advance(0.4);
        foreach (var source in Enum.GetValues<MessageSource>())
        foreach (var command in new[] { CommandType.Land, CommandType.Hold, CommandType.ReturnHome, CommandType.TrafficAvoid })
            Assert.Equal(RejectReason.NotAuthorized, Command(h, command, source).Reject);
        Assert.Equal(FlightMode.Manual, h.Fbw.Mode);
        h.Pilot.ReturnSwitch = true;
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Land, 10));
        foreach (var source in Enum.GetValues<MessageSource>())
            Assert.Equal(RejectReason.NotAuthorized, Command(h, CommandType.TrafficAvoid, source).Reject);
        Assert.Equal(FlightMode.Land, h.Fbw.Mode);
    }

    [Fact]
    public void LowBatteryReturnCannotBePausedByLaptop()
    {
        var h = Flying();
        h.Pilot.Pitch = 0.8;
        h.Advance(6);
        h.Pilot.CenterSticks();
        h.Advance(3);
        h.World.ForceBatteryRemaining(0.19);
        h.Advance(2.3);
        Assert.Equal(FlightMode.ReturnHome, h.Fbw.Mode);
        foreach (var source in Enum.GetValues<MessageSource>())
            Assert.Equal(RejectReason.NotAuthorized, Command(h, CommandType.Hold, source).Reject);
        Assert.True(h.RunUntil(x => !x.Fbw.Armed && x.World.OnGround, 90));
        Assert.False(h.World.Crashed);
    }

    [Fact]
    public void LocalCeilingAppliesToTakeoffManualClimbAndIndependentMonitor()
    {
        var site = new SiteConfig { Geofence = new Geofence { MaxAltitudeAgl = 10 } };
        var h = Flying(25, site);
        h.Pilot.Throttle = 1;
        h.Advance(6);
        Assert.InRange(h.Safety.Stats.MaxAltitudeAgl, 4, 10);
        Assert.True(h.Fbw.Envelope.BreachFlags(new Vec3(0, 0, -11)).HasFlag(FailsafeFlags.AltitudeCeilingBreach));
        var monitor = new SafetyMonitor(OperationalLimits.Default, site);
        monitor.Sample(0, VehicleState.AtRest(0, new Vec3(0, 0, -11), 0), FlightMode.Hold, true, false, null, []);
        Assert.Contains(monitor.Violations, v => v.RuleId == SafetyMonitor.Ceiling.Id);
    }

    [Fact]
    public void VelocityDescentStopsAboveFloorAndBystandersExpireWithoutFurtherObjectives()
    {
        var h = Flying();
        h.Pilot.ModeSwitch = RcModeSwitch.Shot;
        h.Advance(0.3);
        Assert.Equal(VerdictKind.Accepted, Command(h, CommandType.StartShot, MessageSource.Operator).Kind);
        for (uint seq = 1; seq <= 180; seq++)
        {
            var objective = new MotionObjective { Velocity = new Vec3(0, 0, 2), Bystanders = [new Vec3(45, 0, 0)] };
            var verdict = h.Fbw.OnObjective(new ObjectiveMessage(new MessageHeader(MessageSource.Ai, seq, h.Time, 0.5), objective), h.Time);
            Assert.NotEqual(VerdictKind.Rejected, verdict.Kind);
            h.Advance(0.05);
            Assert.True(h.World.Truth.AltitudeAgl >= h.FlightControlConfig.Limits.MinShotAltitudeAgl);
        }
        Assert.Equal(FlightMode.Shot, h.Fbw.Mode);
        Assert.True(h.World.Truth.AltitudeAgl < 5);
        Assert.True(h.Fbw.Envelope.ActiveBystanderZones > 0);
        h.Pilot.ModeSwitch = RcModeSwitch.Hold;
        h.Advance(2.5);
        Assert.Equal(0, h.Fbw.Envelope.ActiveBystanderZones);
    }

    [Fact]
    public void BlockedCorridorFailsInBothDirections()
    {
        var site = new SiteConfig { Geofence = new Geofence
        {
            KeepIn = Polygon2.Rectangle(-100, -15, 100, 15),
            NoFlyZones = [new NoFlyZone { Name = "wall", Centre = new Vec2(40, 0), Radius = 20 }],
        }};
        var env = new EnvelopeProtection(OperationalLimits.Default, site);
        Assert.Empty(PathPlanner.Plan(new Vec2(80, 0), Vec2.Zero, 20, env));
        var issues = RoutePlanning.Check([new Waypoint { North = 80, HeightM = 20 }], null,
            site, OperationalLimits.Default, new Vec3(0, 0, -20));
        Assert.Contains(issues, i => i.Waypoint == 0 && i.IsLeg && i.Level == RouteIssueLevel.Error);
    }

    [Theory]
    [InlineData("{}")]
    [InlineData("{\"segments\":[null]}")]
    [InlineData("{\"segments\":[{\"preset\":\"route\",\"waypoints\":[null]}]}")]
    public void MissingPlanElementsProduceValidationErrors(string json)
    {
        var plan = ShotPlanJson.Deserialize(json);
        Assert.NotEmpty(ShotPlanJson.Validate(plan));
        Assert.Contains(MissionFlight.Preflight(new SimulationHost(), plan).Issues, i => i.Level == RouteIssueLevel.Error);
    }

    [Fact]
    public void UplinkRoleIsBoundToKey()
    {
        var ai = new LinkSecurity(new byte[32]);
        var op = new LinkSecurity(Enumerable.Repeat((byte)1, 32).ToArray());
        var m = new CommandMessage(new MessageHeader(MessageSource.Operator, 1, 0, 1), new VehicleCommand(CommandType.Land));
        Assert.False(WireCodec.TryDecodeUplink(WireCodec.Encode(m), null, null, out _, out _));
        Assert.False(WireCodec.TryDecodeUplink(WireCodec.Encode(m, ai), ai, op, out _, out _));
        Assert.True(WireCodec.TryDecodeUplink(WireCodec.Encode(m, op), ai, op, out _, out _));
        Assert.Throws<ArgumentException>(() => new UdpLink(0, null, null, () => 0, bindAddress: System.Net.IPAddress.Any));
    }

    [Fact]
    public void RandomizationPropagatesToSensorStreams()
    {
        var cfg = MonteCarlo.Randomise(new HostConfig { Seed = 1003 }, 1003);
        Assert.Equal(1003, new SimulationHost(cfg).World.Config.Seed);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void LostEndActionRetriesUnlessPilotTakesOver(bool takeover)
    {
        var h = Flying();
        h.Pilot.ModeSwitch = RcModeSwitch.Shot;
        h.Advance(0.3);
        h.Laptop.StartShot(new ShotPlan
        {
            Segments = [new ShotSegment { Preset = ShotPreset.Hold, DurationS = 1 }],
            EndAction = PlanEndAction.Land,
        });
        Assert.True(h.RunUntil(x => !x.Laptop.StartPending, 2));
        h.Advance(0.8);
        h.Uplink.Cut = true;
        Assert.True(h.RunUntil(x => x.Laptop.EndActionPending, 0.4));
        h.Uplink.Cut = false;
        if (takeover) h.Pilot.ModeSwitch = RcModeSwitch.Manual;
        h.Advance(1.5);
        Assert.False(h.Laptop.EndActionPending);
        Assert.Equal(takeover ? FlightMode.Manual : FlightMode.Land, h.Fbw.Mode);
        Assert.Equal(takeover, h.Laptop.EndActionError != null);
    }

    [Fact]
    public void PreflightChecksRouteFromPreviousEndpoint()
    {
        var scene = WorldScene.CreateDefault();
        var site = new SiteConfig { Geofence = new Geofence
        {
            NoFlyZones = [new NoFlyZone { Name = "wall", Centre = new Vec2(30, 30), Radius = 10 }],
        }};
        var h = new SimulationHost(new HostConfig { Scene = scene, FlightControl = SimulationHost.DefaultFlightControl(scene) with { Site = site } });
        var plan = new ShotPlan
        {
            Segments = [
                new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { North = 60 }] },
                new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { East = 60 }] },
            ],
        };
        Assert.Contains(MissionFlight.Preflight(h, plan).Issues, issue => issue.Level == RouteIssueLevel.Error &&
            issue.Message.Contains("segment 2") && issue.Message.Contains("wall"));
    }

    [Theory]
    [InlineData("S18", 7)]
    [InlineData("S38", 2)]
    [InlineData("S39", 3)]
    [InlineData("S39", 5)]
    [InlineData("S39", 8)]
    [InlineData("S53", 5)]
    [InlineData("S55", 7)]
    [InlineData("S55", 9)]
    [InlineData("S58", 9)]
    [InlineData("S60", 3)]
    [InlineData("S61", 7)]
    [InlineData("S63", 10)]
    public void ReviewReplays(string scenario, int seed)
    {
        var result = ScenarioRunner.Run(ScenarioLibrary.Find(scenario)!, seed);
        Assert.True(result.Passed, result.Error ?? string.Join(", ", result.Checks.Where(c => !c.Passed).Select(c => c.Name)
            .Concat(result.Violations.Select(v => v.Detail))));
    }
}
