using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Core.Tests;

/// <summary>Locks in the frame conventions every other module depends on.</summary>
public class ConventionTests
{
    private const double Tol = 1e-9;

    private static void AssertVec(Vec3 expected, Vec3 actual, double tol = 1e-9)
    {
        Assert.True((expected - actual).Length < tol, $"expected {expected} got {actual}");
    }

    [Fact]
    public void PositivePitch_PointsNoseUp()
    {
        var q = Quat.FromEuler(0, 0.3, 0);
        var noseWorld = q.Rotate(Vec3.UnitX);
        Assert.True(noseWorld.Z < 0, "nose-up pitch must give the forward axis a negative Down component");
    }

    [Fact]
    public void PositiveRoll_PutsRightSideDown()
    {
        var q = Quat.FromEuler(0.3, 0, 0);
        var rightWingWorld = q.Rotate(Vec3.UnitY);
        Assert.True(rightWingWorld.Z > 0, "positive roll must lower the right side (positive Down)");
    }

    [Fact]
    public void PositiveYaw_TurnsNoseFromNorthToEast()
    {
        var q = Quat.FromEuler(0, 0, System.Math.PI / 2);
        AssertVec(new Vec3(0, 1, 0), q.Rotate(Vec3.UnitX));
        Assert.Equal(System.Math.PI / 2, q.Yaw, 9);
    }

    [Theory]
    [InlineData(0.1, -0.2, 0.3)]
    [InlineData(-1.0, 0.5, -2.5)]
    [InlineData(0.0, 1.2, 3.0)]
    public void Euler_RoundTrips(double roll, double pitch, double yaw)
    {
        var e = Quat.FromEuler(roll, pitch, yaw).ToEuler();
        Assert.Equal(roll, e.X, 9);
        Assert.Equal(pitch, e.Y, 9);
        Assert.Equal(yaw, e.Z, 9);
    }

    [Fact]
    public void Matrix_MatchesRotate()
    {
        var q = Quat.FromEuler(0.2, -0.4, 1.1);
        var v = new Vec3(1.5, -2, 0.7);
        AssertVec(q.Rotate(v), q.ToMatrix() * v);
        var back = Quat.FromMatrix(q.ToMatrix());
        Assert.True(Quat.AngleBetween(q, back) < 1e-9);
    }

    [Fact]
    public void BodyRateIntegration_PositiveR_IncreasesYaw()
    {
        var q = Quat.Identity;
        for (int i = 0; i < 1000; i++) q = q.IntegrateBodyRate(new Vec3(0, 0, 0.5), 0.001);
        Assert.Equal(0.5, q.Yaw, 6);
    }

    [Fact]
    public void RotationVector_RoundTrips()
    {
        var r = new Vec3(0.3, -0.2, 0.9);
        AssertVec(r, Quat.FromRotationVector(r).ToRotationVector(), 1e-9);
    }

    [Fact]
    public void FromTwoVectors_MapsFromToTo()
    {
        var a = new Vec3(0, 0, -1);
        var b = new Vec3(0.3, -0.2, -1).Normalized();
        AssertVec(b, Quat.FromTwoVectors(a, b).Rotate(a), 1e-9);
    }

    [Fact]
    public void AccelerometerAtRest_ReadsMinusG()
    {
        // specific force f_body = R^T (a - g); at rest a = 0
        var q = Quat.FromEuler(0, 0, 1.0);
        var f = q.InverseRotate(Vec3.Zero - Frames.GravityNed);
        AssertVec(new Vec3(0, 0, -Frames.Gravity), f);
    }

    [Fact]
    public void QuadX_MotorLayout_ProducesExpectedTorqueSigns()
    {
        var motors = AirframeSpec.QuadX(0.25, 10);
        // thrust force on the body is along -Z (up); torque = r x F
        Vec3 Torque(int i, double thrust) => Vec3.Cross(motors[i].PositionBody, new Vec3(0, 0, -thrust));
        // front-right motor: roll left (negative roll torque) and pitch up (positive pitch torque)
        var t0 = Torque(0, 1);
        Assert.True(t0.X < 0);
        Assert.True(t0.Y > 0);
        // yaw reaction torques cancel at equal thrust
        Assert.Equal(0, motors.Sum(m => m.YawTorqueSign));
    }

    [Fact]
    public void ImageProjection_RightAndBelowArePositive()
    {
        var cam = CameraSpec.Default;
        var att = Frames.CameraAttitude(0, 0, 0); // looking north, level
        Assert.True(Frames.ProjectToImage(new Vec3(10, 2, 1), Vec3.Zero, att, cam, out double x, out double y));
        Assert.True(x > 0);
        Assert.True(y > 0);
        Assert.False(Frames.ProjectToImage(new Vec3(-10, 0, 0), Vec3.Zero, att, cam, out _, out _));
    }

    [Fact]
    public void WrapPi_StaysInRange()
    {
        foreach (var a in new[] { -10.0, -System.Math.PI, 0, System.Math.PI, 7.0, 100.0 })
        {
            double w = MathUtil.WrapPi(a);
            Assert.InRange(w, -System.Math.PI + 1e-12, System.Math.PI);
            Assert.Equal(System.Math.Sin(a), System.Math.Sin(w), 9);
        }
    }
}

public class GeofenceTests
{
    [Fact]
    public void Polygon_ContainsAndSignedDistance()
    {
        var p = Polygon2.Rectangle(-100, -100, 100, 100);
        Assert.True(p.Contains(new Vec2(0, 0)));
        Assert.False(p.Contains(new Vec2(150, 0)));
        Assert.Equal(100, p.SignedDistance(new Vec2(0, 0)), 9);
        Assert.Equal(-50, p.SignedDistance(new Vec2(150, 0)), 9);
    }

    [Fact]
    public void Geofence_EvaluatesAllMargins()
    {
        var fence = new Geofence
        {
            KeepIn = Polygon2.Rectangle(-200, -200, 200, 200),
            MaxAltitudeAgl = 120,
            NoFlyZones = [new NoFlyZone { Name = "school", Centre = new Vec2(100, 0), Radius = 30 }],
        };
        var ok = fence.Evaluate(Frames.FromAltitude(new Vec2(0, 0), 50));
        Assert.True(ok.Inside);
        Assert.Equal(70, ok.CeilingMargin, 9);
        Assert.Equal(70, ok.NoFlyMargin, 9);

        var inZone = fence.Evaluate(Frames.FromAltitude(new Vec2(100, 10), 50));
        Assert.False(inZone.Inside);
        Assert.Equal("school", inZone.ViolatedNoFlyZone);

        var tooHigh = fence.Evaluate(Frames.FromAltitude(new Vec2(0, 0), 130));
        Assert.False(tooHigh.Inside);
    }

    [Fact]
    public void SegmentCrossing_FindsBoundary()
    {
        var p = Polygon2.Rectangle(-10, -10, 10, 10);
        var t = p.FirstBoundaryCrossing(new Vec2(0, 0), new Vec2(20, 0));
        Assert.NotNull(t);
        Assert.Equal(0.5, t!.Value, 9);
    }

    [Fact]
    public void GeoReference_RoundTrips()
    {
        var r = new GeoReference(new GeoPoint(45.0, 9.0, 120));
        var ned = new Vec3(350, -420, -35);
        var back = r.ToNed(r.ToGeo(ned));
        Assert.True((back - ned).Length < 1e-6);
    }
}

public class ReturnConeTests
{
    private static readonly OperationalLimits Lim = OperationalLimits.Default;

    [Fact]
    public void NearThePad_ComesBackAtItsHeight()
    {
        Assert.Equal(8, Lim.ReturnAltitudeFor(8, 0), 9);       // straight above home: no climb
        Assert.Equal(8, Lim.ReturnAltitudeFor(8, 5), 9);       // 5 m away needs 5 m
        Assert.Equal(3, Lim.ReturnAltitudeFor(1.5, 0), 9);     // never below head height
    }

    [Fact]
    public void FarAway_ClimbsWithTheCone_UpToTheReturnHeight()
    {
        Assert.Equal(20, Lim.ReturnAltitudeFor(8, 20), 9);     // 45 deg cone: 1 m per metre
        Assert.Equal(30, Lim.ReturnAltitudeFor(8, 200), 9);    // capped at ReturnAltitudeAgl
        Assert.Equal(60, Lim.ReturnAltitudeFor(60, 200), 9);   // already higher: keeps its height
        var wide = Lim with { ReturnConeHalfAngleDeg = 60 };
        Assert.Equal(20 / System.Math.Tan(System.Math.PI / 3), wide.ReturnAltitudeFor(3, 20), 9);
    }
}
