using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Simulation;

namespace Kite.Simulation.Tests;

public class PhysicsTests
{
    private static SimWorld Airborne(Vec3? pos = null, SensorSpec? sensors = null) =>
        new(new SimulationConfig { InitialPosition = pos ?? new Vec3(0, 0, -50), Sensors = sensors ?? SensorSpec.Ideal }, new WorldScene());

    private static double HoverCommand(SimWorld w) => w.Config.Airframe.HoverThrustN / w.Config.Airframe.TotalMaxThrustN / 0.98;

    private static void Run(SimWorld w, MotorOutputs u, double seconds)
    {
        for (int i = 0; i < (int)(seconds * 1000); i++) w.Step(0.001, u, true, default);
    }

    [Fact]
    public void ConstantHoverCommand_HoldsAltitude()
    {
        var w = Airborne();
        // spin up, then recompute the command for the voltage under load (the pack sags at hover current)
        double U() => w.Config.Airframe.HoverThrustN / w.Config.Airframe.TotalMaxThrustN
                      / System.Math.Clamp(System.Math.Pow(w.Battery.Voltage / w.Config.Battery.NominalVoltage, 2), 0.6, 1.05);
        Run(w, MotorOutputs.Uniform(U()), 0.3);
        Run(w, MotorOutputs.Uniform(U()), 0.3);
        double u = U();
        w.Teleport(new Vec3(0, 0, -50), 0);
        Run(w, MotorOutputs.Uniform(u), 0.05);
        double z0 = w.Truth.Position.Z;
        Run(w, MotorOutputs.Uniform(u), 2);
        Assert.True(System.Math.Abs(w.Truth.Position.Z - z0) < 0.1, $"drift {w.Truth.Position.Z - z0}");
    }

    [Fact]
    public void LeftMotorsHarder_RollsRight()
    {
        var w = Airborne();
        double u = HoverCommand(w);
        Run(w, new MotorOutputs { M0 = u * 0.95, M1 = u * 1.05, M2 = u * 1.05, M3 = u * 0.95 }, 0.2);
        Assert.True(w.Truth.AngularRate.X > 0);
    }

    [Fact]
    public void FrontMotorsHarder_PitchesUp()
    {
        var w = Airborne();
        double u = HoverCommand(w);
        Run(w, new MotorOutputs { M0 = u * 1.05, M1 = u * 0.95, M2 = u * 1.05, M3 = u * 0.95 }, 0.2);
        Assert.True(w.Truth.AngularRate.Y > 0);
    }

    [Fact]
    public void CcwMotorsHarder_YawsClockwise()
    {
        var w = Airborne();
        double u = HoverCommand(w);
        Run(w, new MotorOutputs { M0 = u * 1.1, M1 = u * 1.1, M2 = u * 0.9, M3 = u * 0.9 }, 0.3);
        Assert.True(w.Truth.AngularRate.Z > 0);
    }

    [Fact]
    public void Disarmed_InTheAir_FallsAtG()
    {
        var w = Airborne();
        w.Step(0.001, default, false, default);
        Assert.Equal(Frames.Gravity, w.Truth.Acceleration.Z, 3);
    }

    [Fact]
    public void ImuAtRest_ReadsMinusG()
    {
        var w = new SimWorld(new SimulationConfig { Sensors = SensorSpec.Ideal }, new WorldScene());
        w.Step(0.01, default, false, default);
        var f = w.ReadSensors().Imu.Accel;
        Assert.True((f - new Vec3(0, 0, -Frames.Gravity)).Length < 1e-6);
    }

    [Fact]
    public void Gnss_ArrivesWithLatencyAtTenHertz()
    {
        var w = new SimWorld(new SimulationConfig(), new WorldScene());
        int n = 0;
        for (int i = 0; i < 2000; i++)
        {
            w.Step(0.001, default, false, default);
            var s = w.ReadSensors();
            if (s.Gnss is GnssSample g)
            {
                n++;
                Assert.Equal(w.Config.Sensors.GnssLatencyS, w.Time - g.Time, 2);
            }
        }
        Assert.InRange(n, 18, 21);
    }

    [Fact]
    public void Drop_FromTenMetres_Crashes()
    {
        var w = Airborne(new Vec3(0, 0, -10));
        for (int i = 0; i < 3000 && !w.Crashed; i++) w.Step(0.001, default, false, default);
        Assert.True(w.Crashed);
    }

    [Fact]
    public void FlyingIntoBuilding_Crashes()
    {
        var scene = new WorldScene();
        scene.Obstacles.Add(new Obstacle("wall", ObstacleKind.Building, new Vec2(0, 0), new Vec2(4, 4), 0, 20));
        var w = new SimWorld(new SimulationConfig { InitialPosition = new Vec3(0, 0, -10), Sensors = SensorSpec.Ideal }, scene);
        w.Step(0.001, default, false, default);
        Assert.True(w.Crashed);
        Assert.Contains("wall", w.CrashReason);
    }

    [Fact]
    public void SameSeed_IsDeterministic()
    {
        SimWorld Make() => new(new SimulationConfig { Seed = 7, Wind = WindSpec.From(5, 90, 1.5), InitialPosition = new Vec3(0, 0, -30) }, WorldScene.CreateDefault());
        var a = Make();
        var b = Make();
        var u = MotorOutputs.Uniform(0.33);
        for (int i = 0; i < 3000; i++)
        {
            a.Step(0.001, u, true, default); b.Step(0.001, u, true, default);
            a.ReadSensors(); b.ReadSensors();
        }
        Assert.Equal(a.Truth.Position, b.Truth.Position);
    }

    [Fact]
    public void Battery_HoverEnduranceIsPlausible()
    {
        var spec = BatterySpec.Default;
        double hoverPower = 4 * spec.RotorElectricalPowerW(AirframeSpec.Default.HoverThrustN / 4) + spec.AvionicsPowerW;
        double minutes = spec.CapacityAh * spec.NominalVoltage / hoverPower * 60;
        Assert.InRange(minutes, 15, 35);
    }
}

public class LinkAndTrackerTests
{
    [Fact]
    public void Link_DeliversInOrderAfterLatency_AndCutDropsEverything()
    {
        var link = new SimulatedLink<int>(new LinkSpec { LatencyS = 0.05, JitterS = 0.02, LossProbability = 0 }, 1);
        for (int i = 0; i < 10; i++) link.Send(i, i * 0.001);
        var sink = new List<int>();
        link.Receive(0.04, sink);
        Assert.Empty(sink);
        link.Receive(1.0, sink);
        Assert.Equal(Enumerable.Range(0, 10), sink);
        link.Cut = true;
        link.Send(42, 1.0);
        sink.Clear();
        link.Receive(2.0, sink);
        Assert.Empty(sink);
    }

    [Fact]
    public void Tracker_OnlyDetectsSubjectsInFrame()
    {
        var subj = new PathFollowerSubject("s", SubjectKind.Person, new Vec3(0.5, 0.5, 1.8), [new Vec2(20, 0), new Vec2(30, 0)], false, 0, 0, 1, 0, true);
        var tracker = new SimulatedTracker(new TrackerSpec { DetectionProbability = 1, LatencyS = 0 }, 1);
        var cam = CameraSpec.Default;
        var camPos = new Vec3(0, 0, -10);
        var looking = tracker.Observe(0, subj, camPos, Frames.CameraAttitude(0, -0.4, 0), cam); // looking north
        Assert.NotNull(looking);
        Assert.True(looking!.Value.Visible);

        var tracker2 = new SimulatedTracker(new TrackerSpec { DetectionProbability = 1, LatencyS = 0 }, 1);
        var away = tracker2.Observe(0, subj, camPos, Frames.CameraAttitude(System.Math.PI, -0.4, 0), cam);
        Assert.Null(away);
    }

    [Fact]
    public void DefaultScene_HomeIsInsideTheFenceAndClearOfZones()
    {
        var scene = WorldScene.CreateDefault();
        var e = scene.SuggestedSite.Geofence.Evaluate(Vec3.Zero);
        Assert.True(e.Inside);
        Assert.False(scene.CheckCollision(new Vec3(0, 0, -1), 0.5, out _));
    }
}

public class GimbalTests
{
    [Fact]
    public void Kinematics_RoundTrip()
    {
        var j = new Vec3(0.7, -0.3, -0.9);
        var back = GimbalSim.InverseKinematics(GimbalSim.ForwardKinematics(j));
        Assert.True((back - j).Length < 1e-9, back.ToString());
    }

    [Fact]
    public void SlowAirframeRoll_IsRejected_FastShakePartlyPassesThrough()
    {
        var g = new GimbalSim(GimbalSpec.Default with { VibrationStdDeg = 0 }, CameraSpec.Default, 1);
        var cmd = new GimbalCommand(-0.3, 0);
        double h = 0.001, maxSlowErr = 0, maxFastErr = 0;
        for (int i = 0; i < 6000; i++)
        {
            double t = i * h;
            double roll = 0.35 * System.Math.Sin(2 * System.Math.PI * 0.3 * t);      // slow 20 deg banking
            double shake = 0.03 * System.Math.Sin(2 * System.Math.PI * 25 * t);       // 25 Hz airframe shake
            g.Step(h, Quat.FromEuler(roll + (t > 3 ? shake : 0), 0.1, 0.5), cmd, 0.4);
            var e = g.CameraAttitude.ToEuler();
            double err = System.Math.Abs(e.X) * 57.3 + System.Math.Abs(e.Y + 0.3) * 57.3;
            if (t > 1 && t < 3) maxSlowErr = System.Math.Max(maxSlowErr, err);
            if (t > 4) maxFastErr = System.Math.Max(maxFastErr, err);
        }
        Assert.True(maxSlowErr < 0.3, $"slow banking leaks {maxSlowErr:F2} deg");
        Assert.True(maxFastErr > 0.05, "a finite-bandwidth gimbal cannot fully reject 25 Hz shake");
        Assert.True(maxFastErr < 1.7, $"25 Hz shake should be attenuated, got {maxFastErr:F2} deg");
    }

    [Fact]
    public void JointLimit_IsReported()
    {
        var g = new GimbalSim(GimbalSpec.Default, CameraSpec.Default, 1);
        for (int i = 0; i < 2000; i++) g.Step(0.001, Quat.FromEuler(1.0, 0, 0), new GimbalCommand(0, 0), 0);
        Assert.True(g.AtLimit);
    }

    [Fact]
    public void Eis_RemovesShakeAndLevelsHorizon()
    {
        var cam = CameraSpec.Default;
        var eis = new ElectronicStabilizer(cam);
        var raw = new FootageQuality();
        var stab = new FootageQuality();
        var rng = new Random(3);
        for (int i = 0; i < 5000; i++)
        {
            double t = i * 0.002;
            var shake = new Vec3(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * 0.01;
            var actual = Quat.FromEuler(0.02, -0.3, 0.2 * t) * Quat.FromRotationVector(shake);
            var o = eis.Update(actual, 0.002);
            raw.Add(actual, 0.002);
            stab.Add(o, 0.002);
        }
        Assert.True(stab.JitterRmsDeg < raw.JitterRmsDeg / 2, $"{raw.JitterRmsDeg:F3} -> {stab.JitterRmsDeg:F3}");
        Assert.True(stab.HorizonRmsDeg < 0.1, $"horizon {stab.HorizonRmsDeg:F2}");
    }
}

public class EnvironmentTests
{
    [Theory]
    [InlineData("default")]
    [InlineData("citylife")]
    public void EverySceneHasASafeHomeAndPilot(string id)
    {
        var scene = Environments.Find(id)!.Create();
        Assert.Equal(id, scene.Id);
        var fence = scene.SuggestedSite.Geofence;
        Assert.True(fence.IsAllowed(new Vec3(0, 0, -10)), "home must be inside the operating area and outside no-fly zones");
        Assert.True(fence.KeepIn!.Contains(scene.SuggestedSite.PilotPosition.Horizontal));
        Assert.DoesNotContain(scene.Obstacles, o => (o.CentreNE - scene.HomePad).Length < 12);
        Assert.False(scene.CheckCollision(new Vec3(0, 0, -1), 1.0, out var hit), hit);
        Assert.Contains(scene.Subjects, s => s.Id == "red-car");
        Assert.Contains(scene.Subjects, s => s.Id == "hiker");
    }

    [Fact]
    public void CityLife_TowersAreInsideNoFlyZones()
    {
        var scene = CityLifeScene.Create();
        var fence = scene.SuggestedSite.Geofence;
        foreach (var id in new[] { "torre-allianz", "torre-generali", "torre-pwc" })
        {
            var tower = scene.Obstacles.Single(o => o.Name == id);
            Assert.True(tower.Height > 170);
            foreach (var corner in tower.Footprint())
                Assert.False(fence.IsAllowed(corner.ToVec3(-60)), $"{id} corner must be in a no-fly zone");
        }
        // roofs below 120 m are no-fly only below roof + margin
        var oval = scene.Obstacles.Single(o => o.Name == "cityoval");
        Assert.False(fence.IsAllowed(oval.CentreNE.ToVec3(-40)));
        Assert.True(fence.Evaluate(oval.CentreNE.ToVec3(-60)).ViolatedNoFlyZone is null);
    }
}

public class VerticalWindTests
{
    [Fact]
    public void VerticalCurrent_FadesToZeroAtTheGround()
    {
        var w = new WindModel(new WindSpec { UpdraftMps = 3 }, 1);
        Assert.Equal(0, w.MeanAt(new Vec3(0, 0, 0)).Z, 9);
        Assert.Equal(-3, w.MeanAt(new Vec3(0, 0, -30)).Z, 9);   // NED: up is negative
        Assert.InRange(-w.MeanAt(new Vec3(0, 0, -5)).Z, 0.5, 2.5);
    }

    [Fact]
    public void ShearLayer_ChangesSpeedAndDirectionAboveItsHeight()
    {
        var spec = WindSpec.From(5, 270) with { ShearLayerHeightM = 40, ShearLayerDeltaMps = 5, ShearLayerTurnDeg = 90 };
        var w = new WindModel(spec, 1);
        var below = w.MeanAt(new Vec3(0, 0, -20));
        var above = w.MeanAt(new Vec3(0, 0, -60));
        Assert.Equal(5, below.HorizontalLength, 6);
        Assert.Equal(10, above.HorizontalLength, 6);
        double turn = MathUtil.WrapPi(System.Math.Atan2(above.Y, above.X) - System.Math.Atan2(below.Y, below.X)) * MathUtil.Rad2Deg;
        Assert.Equal(90, turn, 6);
    }

    [Fact]
    public void Thermals_RiseInTheCoreAndSinkAround()
    {
        var w = new WindModel(new WindSpec { ThermalStrengthMps = 4, ThermalSpacingM = 400 }, 1);
        var (centre, k) = w.CellsNear(new Vec2(200, 200), 300).First();
        Assert.InRange(w.Thermal(centre), 4 * k * 0.95, 4 * k * 1.05);
        Assert.True(w.Thermal(centre + new Vec2(60, 0)) < 0, "gentle sink outside the core");
        var down = new WindModel(new WindSpec { ThermalStrengthMps = -4, ThermalSpacingM = 400 }, 1);
        Assert.True(down.Thermal(centre) < -2, "negative strength = downburst");
    }
}

public class SimCameraTests
{
    [Fact]
    public void ShutterPriority_ExposesCorrectly_WithTheFittedNd()
    {
        var cam = new SimCamera(CameraSpec.Default);
        cam.Apply(new Kite.Core.Camera.CameraSettings { FrameRate = 50, Exposure = Kite.Core.Camera.ExposureMode.ShutterPriority, ShutterAngleDeg = 180, Nd = 16, IsoMax = 800 });
        for (int i = 0; i < 100; i++) cam.Step(0.02, 14, 30);
        var s = cam.Status;
        Assert.Equal(0.01, s.ShutterS, 9);
        Assert.InRange(s.Aperture, 2.8, 11);
        Assert.InRange(s.ExposureErrorEv, -0.1, 0.1);
    }

    [Fact]
    public void Manual_InTooMuchLight_ReportsOverexposure()
    {
        var cam = new SimCamera(CameraSpec.Default);
        cam.Apply(new Kite.Core.Camera.CameraSettings { Exposure = Kite.Core.Camera.ExposureMode.Manual, ShutterS = 1.0 / 60, Aperture = 2.8, Iso = 100 });
        for (int i = 0; i < 100; i++) cam.Step(0.02, 15, 30);
        Assert.True(cam.Status.ExposureErrorEv > 4, $"{cam.Status.ExposureErrorEv:F1} EV");
    }

    [Fact]
    public void ZoomAndFocus_TakeTheirMotorTime()
    {
        var spec = CameraSpec.Default;
        var cam = new SimCamera(spec);
        cam.Apply(new Kite.Core.Camera.CameraSettings { FocalLengthMm = spec.TeleFocal35Mm, Focus = Kite.Core.Camera.FocusMode.Manual, FocusDistanceM = 2 });
        cam.Step(0.5, 14, 30);
        Assert.InRange(cam.ZoomRatio, 1.2, spec.MaxZoom - 0.5);              // half-way (in log), not there yet
        for (int i = 0; i < 20; i++) cam.Step(0.25, 14, 30);
        Assert.Equal(spec.MaxZoom, cam.ZoomRatio, 6);
        Assert.Equal(2, cam.FocusDistanceM, 6);
        Assert.Equal(spec.TeleFocal35Mm, cam.Status.FocalLengthMm, 6);
    }
}

public class SimCameraZoomTimeTests
{
    [Fact]
    public void ZoomTime_GivesAnEvenSlowerMove()
    {
        var spec = CameraSpec.Default;
        var cam = new SimCamera(spec);
        cam.Apply(new Kite.Core.Camera.CameraSettings { FocalLengthMm = spec.TeleFocal35Mm, ZoomTimeS = 6 });
        for (int i = 0; i < 150; i++) cam.Step(0.02, 14, 30);                   // 3 s of 6
        Assert.Equal(System.Math.Sqrt(spec.MaxZoom), cam.ZoomRatio, 2);         // half-way in log
        for (int i = 0; i < 160; i++) cam.Step(0.02, 14, 30);
        Assert.Equal(spec.MaxZoom, cam.ZoomRatio, 6);
    }
}
