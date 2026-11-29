using System.Net;
using System.Text;
using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.Link;
using Kite.Shots;

namespace Kite.Shots.Tests;

public class WireTests
{
    private static readonly LinkSecurity Key = LinkSecurity.FromHex("00112233445566778899aabbccddeeff");

    [Fact]
    public void Objective_RoundTripsWithMac()
    {
        var o = new MotionObjective
        {
            Position = new Vec3(10, -5, -20), Velocity = new Vec3(1, 2, 0),
            Heading = HeadingTarget.Towards(new Vec3(3, 4, 0)), Gimbal = GimbalTarget.Aim(new Vec3(3, 4, -1), 0.33, 0),
            SpeedLimit = 6, Bystanders = [new Vec3(50, 50, 0)],
        };
        var bytes = WireCodec.Encode(new ObjectiveMessage(new MessageHeader(MessageSource.Ai, 7, 1.5, 0.5), o), Key);
        Assert.True(WireCodec.TryDecode(bytes, Key, out var m, out var err), err);
        var back = m!.Objective!;
        Assert.Equal(7u, back.Header.Sequence);
        Assert.Equal(MessageSource.Ai, back.Header.Source);
        Assert.Equal(o.Position, back.Objective.Position);
        Assert.Equal(HeadingMode.LookAt, back.Objective.Heading.Mode);
        Assert.Equal(0.33, back.Objective.Gimbal!.FrameOffsetX);
        Assert.Single(back.Objective.Bystanders!);
    }

    [Fact]
    public void TamperedDatagram_IsRejected()
    {
        var bytes = WireCodec.Encode(new CommandMessage(new MessageHeader(MessageSource.Operator, 1, 0, 1), new VehicleCommand(CommandType.Land)), Key);
        var text = Encoding.UTF8.GetString(bytes).Replace("\"land\"", "\"hold\"");
        Assert.False(WireCodec.TryDecode(Encoding.UTF8.GetBytes(text), Key, out _, out var err));
        Assert.Contains("MAC", err);
        Assert.False(WireCodec.TryDecode(bytes, LinkSecurity.FromHex("ffeeddccbbaa99887766554433221100"), out _, out _));
    }

    [Fact]
    public void DownlinkMessages_RoundTrip()
    {
        var tel = new Telemetry { Time = 3, Mode = FlightMode.Shot, Armed = true, Position = new Vec3(1, 2, -3), Failsafes = FailsafeFlags.LaptopLinkLost | FailsafeFlags.BatteryLow };
        Assert.True(WireCodec.TryDecode(WireCodec.EncodeTelemetry(tel, 1, 3), null, out var m, out var err), err);
        Assert.Equal(FlightMode.Shot, m!.Telemetry!.Mode);
        Assert.Equal(tel.Failsafes, m.Telemetry.Failsafes);
        var v = new ObjectiveVerdict(1, MessageSource.Ai, 9, VerdictKind.Modified, ConstraintFlags.AltitudeCeiling | ConstraintFlags.NoFlyZone, RejectReason.None, null);
        Assert.True(WireCodec.TryDecode(WireCodec.EncodeVerdict(v, 2, 1), null, out m, out err), err);
        Assert.Equal(v, m!.Verdict);
        var e = new FlightEvent(2, EventSeverity.Critical, "mode", "x");
        Assert.True(WireCodec.TryDecode(WireCodec.EncodeEvent(e, 3, 2), null, out m, out err), err);
        Assert.Equal(e, m!.Event);
    }

    [Theory]
    [InlineData("")]
    [InlineData("not json")]
    [InlineData("{\"v\":2,\"type\":\"heartbeat\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{}}")]
    [InlineData("{\"v\":1,\"type\":\"objective\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{\"position\":[NaN,0,0]}}")]
    [InlineData("{\"v\":1,\"type\":\"objective\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{\"position\":[1,2]}}")]
    [InlineData("{\"v\":1,\"type\":\"objective\",\"src\":\"martian\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{}}")]
    [InlineData("{\"v\":1,\"type\":\"launch\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{}}")]
    public void Garbage_IsRejected(string text)
    {
        Assert.False(WireCodec.TryDecode(Encoding.UTF8.GetBytes(text), null, out _, out _));
    }

    [Fact]
    public void Oversized_IsRejected()
    {
        Assert.False(WireCodec.TryDecode(new byte[WireCodec.MaxDatagramBytes + 1], null, out _, out _));
    }

    [Fact]
    public void Udp_LoopbackDelivers()
    {
        using var a = new UdpLink(0, null, Key, () => 0);
        using var b = new UdpLink(0, new IPEndPoint(IPAddress.Loopback, a.LocalPort), Key, () => 0);
        b.Send(WireCodec.Encode(new HeartbeatMessage(new MessageHeader(MessageSource.Operator, 1, 0, 1)), Key));
        ReceivedMessage? got = null;
        for (int i = 0; i < 200 && got is null; i++) { if (!a.TryReceive(out got)) Thread.Sleep(10); }
        Assert.NotNull(got);
        Assert.Equal(WireType.Heartbeat, got!.Message.Type);
    }
}

public class ExecutorTests
{
    private static Telemetry At(Vec3 p) => new() { Position = p, Mode = FlightMode.Shot };

    [Fact]
    public void Follow_StaysBehindTheSubject()
    {
        var ex = new ShotExecutor(ShotLibrary.Follow("car", 15, 12, 180), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        MotionObjective? o = null;
        for (int i = 0; i < 20; i++)
        {
            double t = i * 0.1;
            var subj = new Vec3(10 * t, 0, 0); // driving north at 10 m/s
            o = ex.Update(t, At(new Vec3(-15, 0, -12)), new SubjectTrack(t, "car", subj, new Vec3(10, 0, 0), 1, true));
        }
        var subjNow = new Vec3(19 + 10 * ex.Plan.Segments[0].Parameters.LeadTimeS, 0, 0);
        Assert.NotNull(o?.Position);
        Assert.True(o!.Position!.Value.X < subjNow.X - 14, "drone target must be south of (behind) a north-bound subject");
        Assert.Equal(-12, o.Position.Value.Z, 6);
        Assert.Equal(10, o.Velocity!.Value.X, 6);
    }

    [Fact]
    public void Orbit_ClockwiseIncreasesBearing()
    {
        var ex = new ShotExecutor(ShotLibrary.Orbit("p", 20, 12, 20, clockwise: true), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var subj = new SubjectTrack(0, "p", Vec3.Zero, Vec3.Zero, 1, true);
        var o1 = ex.Update(0, At(new Vec3(20, 0, -12)), subj)!;
        var o2 = ex.Update(1, At(new Vec3(20, 0, -12)), subj with { Time = 1 })!;
        double b1 = System.Math.Atan2(o1.Position!.Value.Y, o1.Position.Value.X);
        double b2 = System.Math.Atan2(o2.Position!.Value.Y, o2.Position.Value.X);
        Assert.True(MathUtil.WrapPi(b2 - b1) > 0);
        Assert.Equal(20, o2.Position.Value.HorizontalLength, 6);
    }

    /// <summary>Car seen driving north at 10 m/s for 1 s, then lost.</summary>
    private static ShotExecutor SeenThenLost(out Vec3 lastSeen)
    {
        var ex = new ShotExecutor(ShotLibrary.Follow("car"), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        lastSeen = Vec3.Zero;
        for (int i = 0; i <= 10; i++)
        {
            double t = i * 0.1;
            lastSeen = new Vec3(10 * t, 0, 0);
            ex.Update(t, At(new Vec3(lastSeen.X - 15, 0, -12)), new SubjectTrack(t, "car", lastSeen, new Vec3(10, 0, 0), 1, true));
        }
        return ex;
    }

    [Fact]
    public void LostSubject_FollowsItsLastKnownDirection()
    {
        var ex = SeenThenLost(out var last);
        var o = ex.Update(6, At(new Vec3(20, 0, -12)), null)!;
        Assert.True(ex.Searching);
        Assert.Contains("last direction", ex.Status);
        // 5 s after the last detection the car should be about 50 m further north: the drone follows 15 m behind that
        double predicted = last.X + 10 * (5 + ex.Plan.Segments[0].Parameters.LeadTimeS);
        Assert.Equal(predicted - 15, o.Position!.Value.X, 0);
        Assert.Equal(10, o.Velocity!.Value.X, 1);
        Assert.Equal(predicted, o.Gimbal!.LookAt.X, 0);
    }

    [Fact]
    public void LostSubject_HoldsAfterTheSearchTime()
    {
        var ex = SeenThenLost(out _);
        double end = 1 + 2 + ex.Plan.Segments[0].Parameters.LostSearchS;
        var o = ex.Update(end + 1, At(new Vec3(5, 5, -12)), null)!;
        Assert.False(ex.Searching);
        Assert.True(ex.WaitingForSubject);
        Assert.Equal(new Vec3(5, 5, -12), o.Position);
        Assert.Contains("lost", ex.Status);
    }

    [Fact]
    public void LostSubject_ReacquiredResumesTheShot()
    {
        var ex = SeenThenLost(out _);
        ex.Update(20, At(new Vec3(5, 5, -12)), null);
        Assert.True(ex.WaitingForSubject);
        ex.Update(20.1, At(new Vec3(5, 5, -12)), new SubjectTrack(20.1, "car", new Vec3(120, 0, 0), new Vec3(10, 0, 0), 1, true));
        Assert.False(ex.WaitingForSubject);
        Assert.Equal("following", ex.Status);
    }

    [Fact]
    public void Pause_FreezesTheSegmentClock()
    {
        var plan = new ShotPlan { Name = "hold", Segments = [new ShotSegment { Preset = ShotPreset.Hold, DurationS = 10 }] };
        var ex = new ShotExecutor(plan, OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        Assert.NotNull(ex.Update(1, At(Vec3.Zero), null));
        ex.Pause(5, "test");
        Assert.Null(ex.Update(6, At(Vec3.Zero), null));
        ex.Resume(20);                                   // 15 s paused: 5 s of the segment remain
        Assert.NotNull(ex.Update(24, At(Vec3.Zero), null));
        Assert.False(ex.IsFinished);
        Assert.Null(ex.Update(25.5, At(Vec3.Zero), null));
        Assert.True(ex.IsFinished);
    }

    [Fact]
    public void FrameOffset_ReachesGimbalTarget()
    {
        var plan = ShotLibrary.ExampleFromBrief();
        var ex = new ShotExecutor(plan, OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var o = ex.Update(0, At(new Vec3(0, 0, -12)), new SubjectTrack(0, "red-car", new Vec3(40, 0, 0), new Vec3(5, 0, 0), 1, true))!;
        Assert.Equal(0.33, o.Gimbal!.FrameOffsetX);
    }
}

public class PlanJsonTests
{
    [Fact]
    public void LibraryPlans_RoundTripAndValidate()
    {
        foreach (var plan in new[] { ShotLibrary.Follow("a"), ShotLibrary.Orbit("a"), ShotLibrary.Dolly("a"), ShotLibrary.Reveal("a"), ShotLibrary.ExampleFromBrief() })
        {
            var json = ShotPlanJson.Serialize(plan);
            var back = ShotPlanJson.Deserialize(json);
            Assert.Empty(ShotPlanJson.Validate(back));
            Assert.Equal(plan.Segments.Length, back.Segments.Length);
            Assert.Equal(plan.Segments[0].Preset, back.Segments[0].Preset);
        }
    }

    [Fact]
    public void Validation_CatchesBadPlans()
    {
        var bad = ShotLibrary.Follow("a") with { Segments = [new ShotSegment { Preset = ShotPreset.Follow, Parameters = new ShotParameters { HeightM = 300, DistanceM = -1, FrameOffsetX = 2 } }] };
        var errors = ShotPlanJson.Validate(bad);
        Assert.True(errors.Count >= 3);
        Assert.NotEmpty(ShotPlanJson.Validate(new ShotPlan()));
    }

    [Fact]
    public void SamplePlans_ParseAndValidate()
    {
        var dir = FindSamples();
        var files = Directory.GetFiles(dir, "*.json").Where(f => !f.EndsWith(".schema.json")).ToList();
        Assert.NotEmpty(files);
        foreach (var f in files)
        {
            var plan = ShotPlanJson.Deserialize(File.ReadAllText(f));
            Assert.True(ShotPlanJson.Validate(plan).Count == 0, $"{Path.GetFileName(f)}: {string.Join("; ", ShotPlanJson.Validate(plan))}");
        }
    }

    private static string FindSamples()
    {
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d is not null && !Directory.Exists(Path.Combine(d.FullName, "samples", "plans"))) d = d.Parent;
        return Path.Combine(d?.FullName ?? ".", "samples", "plans");
    }
}
