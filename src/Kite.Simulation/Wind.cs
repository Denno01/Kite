using Kite.Core.Math;

namespace Kite.Simulation;

/// <summary>
/// Wind field: a mean NED wind vector (the direction the air moves TOWARDS), an optional power-law shear profile, an
/// optional shear layer (speed and direction change above a height), vertical currents (a uniform updraft or
/// downdraft and a field of thermals or downbursts drifting with the wind) and Ornstein-Uhlenbeck gusts per axis.
/// Vertical air motion fades to zero towards the ground. Default = calm air.
/// </summary>
public sealed record WindSpec
{
    /// <summary>Mean wind at <see cref="ShearReferenceHeightM"/> (or everywhere when shear is off), NED m/s.</summary>
    public Vec3 MeanNed { get; init; } = Vec3.Zero;

    /// <summary>Standard deviation of the gust component per NED axis (m/s). Zero = no gusts.</summary>
    public Vec3 GustSigma { get; init; } = Vec3.Zero;

    /// <summary>Correlation time of the gusts (s). Larger = slower, longer gusts.</summary>
    public double GustTimeConstantS { get; init; } = 2.0;

    /// <summary>Power-law shear exponent alpha (0 = no shear, 0.14 open terrain, 0.25 suburbs).</summary>
    public double ShearExponent { get; init; }

    /// <summary>Height at which <see cref="MeanNed"/> is specified when shear is on (m AGL).</summary>
    public double ShearReferenceHeightM { get; init; } = 10.0;

    /// <summary>Lowest height used by the shear law, to avoid zero wind at the surface (m AGL).</summary>
    public double ShearMinimumHeightM { get; init; } = 0.5;

    /// <summary>Height of a shear layer (m AGL); 0 = none. Above it the wind changes speed and direction.</summary>
    public double ShearLayerHeightM { get; init; }

    /// <summary>Change of horizontal wind speed above the shear layer (m/s).</summary>
    public double ShearLayerDeltaMps { get; init; }

    /// <summary>Change of wind direction above the shear layer (deg, + clockwise seen from above).</summary>
    public double ShearLayerTurnDeg { get; init; }

    /// <summary>Thickness over which the shear layer blends (m).</summary>
    public double ShearLayerThicknessM { get; init; } = 6.0;

    /// <summary>Uniform vertical air motion (m/s, + = updraft). Fades to zero below <see cref="VerticalFadeHeightM"/>.</summary>
    public double UpdraftMps { get; init; }

    /// <summary>Peak vertical speed of the thermal cells (m/s): + = thermals (rising cores), - = downbursts (sinking cores).</summary>
    public double ThermalStrengthMps { get; init; }

    /// <summary>Core radius of a thermal cell (m).</summary>
    public double ThermalRadiusM { get; init; } = 35.0;

    /// <summary>Spacing of the thermal cells (m); cells drift with the mean wind.</summary>
    public double ThermalSpacingM { get; init; } = 160.0;

    /// <summary>Vertical air motion grows from zero at the ground to full strength at this height (m AGL).</summary>
    public double VerticalFadeHeightM { get; init; } = 10.0;

    /// <summary>Calm air.</summary>
    public static WindSpec Calm { get; } = new();

    /// <summary>
    /// Wind from the meteorological direction <paramref name="fromDeg"/> (0 = blowing FROM the north, i.e. towards the
    /// south; 90 = from the east), with isotropic horizontal gusts and one third of that vertically.
    /// </summary>
    public static WindSpec From(double speedMps, double fromDeg, double gustSigmaMps = 0.0, double shearExponent = 0.0)
    {
        double a = fromDeg * MathUtil.Deg2Rad;
        return new WindSpec
        {
            MeanNed = new Vec3(-speedMps * System.Math.Cos(a), -speedMps * System.Math.Sin(a), 0),
            GustSigma = new Vec3(gustSigmaMps, gustSigmaMps, gustSigmaMps / 3.0),
            ShearExponent = shearExponent,
        };
    }
}

/// <summary>
/// Time-varying wind generator for one <see cref="WindSpec"/>. Gusts are an exactly discretised Ornstein-Uhlenbeck
/// process, so their statistics do not depend on the step size. Deterministic for a given seed and step sequence.
/// </summary>
public sealed class WindModel
{
    private readonly GaussianRandom _rng;
    private Vec3 _gust;
    private double _t;

    /// <summary>Creates the wind field. The gusts start from a stationary draw so there is no warm-up transient.</summary>
    public WindModel(WindSpec spec, int seed)
    {
        ArgumentNullException.ThrowIfNull(spec);
        Spec = spec;
        _rng = new GaussianRandom(seed);
        _gust = _rng.NextGaussianVec3(spec.GustSigma.X, spec.GustSigma.Y, spec.GustSigma.Z);
    }

    /// <summary>Wind specification. Can be changed while the simulation runs (gust state is kept).</summary>
    public WindSpec Spec { get; set; }

    /// <summary>Present gust component (NED m/s).</summary>
    public Vec3 Gust => _gust;

    /// <summary>True if the field changes over time (gusts enabled).</summary>
    public bool HasGusts => Spec.GustSigma != Vec3.Zero && Spec.GustTimeConstantS > 0;

    /// <summary>Advances the gust process by <paramref name="dt"/> seconds.</summary>
    public void Step(double dt)
    {
        if (dt > 0) _t += dt;
        if (!HasGusts || !(dt > 0)) return;
        double phi = System.Math.Exp(-dt / Spec.GustTimeConstantS);
        double k = System.Math.Sqrt(System.Math.Max(0.0, 1.0 - phi * phi));
        var s = Spec.GustSigma;
        _gust = new Vec3(
            phi * _gust.X + k * _rng.NextGaussian(s.X),
            phi * _gust.Y + k * _rng.NextGaussian(s.Y),
            phi * _gust.Z + k * _rng.NextGaussian(s.Z));
    }

    /// <summary>Wind vector (NED m/s) at <paramref name="altitudeAglM"/>: sheared mean, uniform vertical current, gust (no thermal cells).</summary>
    public Vec3 WindAt(double altitudeAglM) => Mean(altitudeAglM) + new Vec3(0, 0, -Spec.UpdraftMps * VerticalFade(altitudeAglM)) + _gust;

    /// <summary>Wind vector (NED m/s) at a position, including the thermal cells there.</summary>
    public Vec3 WindAt(Vec3 positionNed) => MeanAt(positionNed) + _gust;

    /// <summary>Wind without gusts at a position (for profiles and displays).</summary>
    public Vec3 MeanAt(Vec3 positionNed)
    {
        double alt = -positionNed.Z;
        double w = (Spec.UpdraftMps + Thermal(positionNed.Horizontal)) * VerticalFade(alt);
        return Mean(alt) + new Vec3(0, 0, -w);
    }

    /// <summary>Horizontal mean wind at a height: power-law shear, then the shear layer.</summary>
    private Vec3 Mean(double altitudeAglM)
    {
        var m = Spec.MeanNed * ShearFactor(altitudeAglM);
        if (!(Spec.ShearLayerHeightM > 0) || (Spec.ShearLayerDeltaMps == 0 && Spec.ShearLayerTurnDeg == 0)) return m;
        double half = System.Math.Max(0.5, Spec.ShearLayerThicknessM / 2);
        double u = MathUtil.Clamp01((altitudeAglM - (Spec.ShearLayerHeightM - half)) / (2 * half));
        double s = u * u * (3 - 2 * u);
        if (s <= 0) return m;
        double speed = m.HorizontalLength;
        double dir = speed > 1e-6 ? System.Math.Atan2(m.Y, m.X) : System.Math.Atan2(Spec.MeanNed.Y, Spec.MeanNed.X);
        double sp = System.Math.Max(0, speed + Spec.ShearLayerDeltaMps * s);
        double d = dir + Spec.ShearLayerTurnDeg * MathUtil.Deg2Rad * s;
        return new Vec3(sp * System.Math.Cos(d), sp * System.Math.Sin(d), m.Z);
    }

    private double VerticalFade(double altitudeAglM)
    {
        double f = MathUtil.Clamp01(altitudeAglM / System.Math.Max(0.1, Spec.VerticalFadeHeightM));
        return f * f * (3 - 2 * f);
    }

    /// <summary>Vertical speed (m/s, + up) of the thermal cells at a horizontal position.</summary>
    public double Thermal(Vec2 ne)
    {
        if (Spec.ThermalStrengthMps == 0) return 0;
        double w = 0, r2 = Spec.ThermalRadiusM * Spec.ThermalRadiusM;
        foreach (var (c, k) in CellsNear(ne, Spec.ThermalSpacingM * 1.5))
        {
            double u2 = (ne - c).LengthSquared / r2;
            // Mexican hat: rising (or sinking) core, gentle opposite flow around it, about zero net
            w += Spec.ThermalStrengthMps * k * (1 - u2) * System.Math.Exp(-u2);
        }
        return w;
    }

    /// <summary>Centres and strength factors (0.6..1) of the cells within <paramref name="range"/> of a point.</summary>
    public IEnumerable<(Vec2 Centre, double Factor)> CellsNear(Vec2 ne, double range)
    {
        double sp = System.Math.Max(20, Spec.ThermalSpacingM);
        var drift = Spec.MeanNed.Horizontal * _t;
        var q = ne - drift;
        int i0 = (int)System.Math.Floor((q.X - range) / sp), i1 = (int)System.Math.Floor((q.X + range) / sp);
        int j0 = (int)System.Math.Floor((q.Y - range) / sp), j1 = (int)System.Math.Floor((q.Y + range) / sp);
        for (int i = i0; i <= i1; i++)
        {
            for (int j = j0; j <= j1; j++)
            {
                var c = new Vec2((i + 0.5 + 0.6 * (Hash(i, j, 1) - 0.5)) * sp, (j + 0.5 + 0.6 * (Hash(i, j, 2) - 0.5)) * sp) + drift;
                if ((c - ne).Length <= range) yield return (c, 0.6 + 0.4 * Hash(i, j, 3));
            }
        }
    }

    private static double Hash(int i, int j, int k)
    {
        unchecked
        {
            uint h = (uint)(i * 73856093) ^ (uint)(j * 19349663) ^ (uint)(k * 83492791);
            h ^= h >> 13; h *= 0x5bd1e995; h ^= h >> 15;
            return (h & 0xFFFFFF) / (double)0x1000000;
        }
    }

    /// <summary>Power-law shear factor (h / h_ref)^alpha; 1 when shear is off.</summary>
    public double ShearFactor(double altitudeAglM)
    {
        if (Spec.ShearExponent == 0 || !(Spec.ShearReferenceHeightM > 0)) return 1.0;
        double h = System.Math.Max(double.IsFinite(altitudeAglM) ? altitudeAglM : 0.0, System.Math.Max(1e-3, Spec.ShearMinimumHeightM));
        return System.Math.Pow(h / Spec.ShearReferenceHeightM, Spec.ShearExponent);
    }
}
