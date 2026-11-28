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
        var drone = VehicleState.AtRest(0, new Vec3(0, 0, -10), 0); // looking north
        var looking = tracker.Observe(0, subj, drone, new GimbalState(-0.4, 0, 0), cam);
        Assert.NotNull(looking);
        Assert.True(looking!.Value.Visible);

        var tracker2 = new SimulatedTracker(new TrackerSpec { DetectionProbability = 1, LatencyS = 0 }, 1);
        var away = tracker2.Observe(0, subj, VehicleState.AtRest(0, new Vec3(0, 0, -10), System.Math.PI), new GimbalState(-0.4, 0, 0), cam);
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
