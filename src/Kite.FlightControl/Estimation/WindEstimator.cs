using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Estimation;

/// <summary>
/// Estimates the horizontal wind from what the vehicle already measures: the thrust it commands and the attitude it
/// holds (IMU), and its acceleration and ground velocity (GNSS/IMU fusion). The horizontal force not explained by thrust
/// and acceleration is aerodynamic drag; inverting the drag model of <see cref="AirframeSpec"/> gives the air speed
/// relative to the vehicle, and wind = ground velocity - air-relative velocity.
/// Accuracy depends on the drag and mass model: calibrate them with real flights (hover in known wind or fly
/// constant-speed legs) before relying on the numbers.
/// </summary>
public sealed class WindEstimator
{
    private const double AirDensity = 1.225;
    private readonly AirframeSpec _model;
    private readonly LowPass1Vec3 _filter;
    private double _validSince = double.NaN;

    public WindEstimator(AirframeSpec model, double cutoffHz = 0.3)
    {
        _model = model;
        _filter = new LowPass1Vec3(cutoffHz);
    }

    /// <summary>Wind (NED m/s, direction the air moves towards). Horizontal only.</summary>
    public Vec3 Wind { get; private set; }

    /// <summary>True after a few seconds of airborne operation with a position estimate.</summary>
    public bool Valid { get; private set; }

    public void Reset()
    {
        Wind = Vec3.Zero;
        Valid = false;
        _validSince = double.NaN;
        _filter.Clear();
    }

    public void Update(double time, in VehicleState s, double collectiveThrustN, double dt, bool airborne, bool positionValid)
    {
        if (!airborne || !positionValid || !s.Velocity.IsFinite || !s.Acceleration.IsFinite)
        {
            Reset();
            return;
        }
        double m = _model.MassKg;
        var thrustAcc = s.Attitude.Rotate(new Vec3(0, 0, -collectiveThrustN / m));
        var dragAcc = s.Acceleration - thrustAcc - Frames.GravityNed;
        var drag = dragAcc.Horizontal * m;                       // N, horizontal
        double f = drag.Length;
        double c1 = _model.LinearDrag.X, c2 = 0.5 * AirDensity * _model.QuadraticDragArea.X;
        double u = c2 > 1e-9 ? (-c1 + System.Math.Sqrt(c1 * c1 + 4 * c2 * f)) / (2 * c2) : f / System.Math.Max(c1, 1e-6);
        var airRel = f > 1e-6 ? -drag / f * u : Vec2.Zero;      // vehicle velocity relative to the air
        var wind = s.Velocity.Horizontal - airRel;
        Wind = _filter.Update(wind.ToVec3(0), dt);
        if (double.IsNaN(_validSince)) _validSince = time;
        Valid = time - _validSince > 3.0;
    }
}
