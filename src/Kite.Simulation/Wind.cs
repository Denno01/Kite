using Kite.Core.Math;

namespace Kite.Simulation;

/// <summary>
/// Wind field: a mean NED wind vector (the direction the air moves TOWARDS), an optional power-law shear profile and
/// Ornstein-Uhlenbeck gusts per axis. Default = calm air.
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
        if (!HasGusts || !(dt > 0)) return;
        double phi = System.Math.Exp(-dt / Spec.GustTimeConstantS);
        double k = System.Math.Sqrt(System.Math.Max(0.0, 1.0 - phi * phi));
        var s = Spec.GustSigma;
        _gust = new Vec3(
            phi * _gust.X + k * _rng.NextGaussian(s.X),
            phi * _gust.Y + k * _rng.NextGaussian(s.Y),
            phi * _gust.Z + k * _rng.NextGaussian(s.Z));
    }

    /// <summary>Wind vector (NED m/s) at <paramref name="altitudeAglM"/>: sheared mean plus gust.</summary>
    public Vec3 WindAt(double altitudeAglM) => Spec.MeanNed * ShearFactor(altitudeAglM) + _gust;

    /// <summary>Power-law shear factor (h / h_ref)^alpha; 1 when shear is off.</summary>
    public double ShearFactor(double altitudeAglM)
    {
        if (Spec.ShearExponent == 0 || !(Spec.ShearReferenceHeightM > 0)) return 1.0;
        double h = System.Math.Max(double.IsFinite(altitudeAglM) ? altitudeAglM : 0.0, System.Math.Max(1e-3, Spec.ShearMinimumHeightM));
        return System.Math.Pow(h / Spec.ShearReferenceHeightM, Spec.ShearExponent);
    }
}
