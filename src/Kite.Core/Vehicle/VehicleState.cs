using Kite.Core.Math;

namespace Kite.Core.Vehicle;

/// <summary>Kinematic state of the vehicle (truth in the simulator, estimate in the FBW). World = NED, body = FRD.</summary>
public readonly record struct VehicleState(
    double Time,
    Vec3 Position,
    Vec3 Velocity,
    Vec3 Acceleration,
    Quat Attitude,
    Vec3 AngularRate)
{
    public double AltitudeAgl => Frames.AltitudeAgl(Position);
    public double Yaw => Attitude.Yaw;
    public Vec3 Euler => Attitude.ToEuler();
    public double GroundSpeed => Velocity.HorizontalLength;
    public static VehicleState AtRest(double time, Vec3 position, double yaw) =>
        new(time, position, Vec3.Zero, Vec3.Zero, Quat.FromYaw(yaw), Vec3.Zero);
}

/// <summary>Health of the onboard state estimate.</summary>
public readonly record struct EstimatorStatus(
    bool AttitudeValid,
    bool HorizontalPositionValid,
    bool VerticalPositionValid,
    bool GnssHealthy,
    double HorizontalStdDev,
    double VerticalStdDev)
{
    public bool PositionValid => HorizontalPositionValid && VerticalPositionValid;
    public static EstimatorStatus Perfect => new(true, true, true, true, 0, 0);
}
