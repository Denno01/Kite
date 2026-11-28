using Kite.Core.Math;

namespace Kite.Simulation;

/// <summary>
/// Seeded pseudo-random source with Gaussian draws (Marsaglia polar method). Wraps <see cref="System.Random"/> with an
/// explicit seed so every simulation run is reproducible. Not thread-safe.
/// </summary>
internal sealed class GaussianRandom
{
    private readonly Random _random;
    private bool _hasSpare;
    private double _spare;

    public GaussianRandom(int seed) => _random = new Random(seed);

    /// <summary>Uniform draw in [0, 1).</summary>
    public double NextDouble() => _random.NextDouble();

    /// <summary>Uniform draw in [min, max).</summary>
    public double NextUniform(double min, double max) => min + (max - min) * _random.NextDouble();

    /// <summary>Standard normal draw (mean 0, standard deviation 1).</summary>
    public double NextGaussian()
    {
        if (_hasSpare)
        {
            _hasSpare = false;
            return _spare;
        }

        double u, v, s;
        do
        {
            u = 2.0 * _random.NextDouble() - 1.0;
            v = 2.0 * _random.NextDouble() - 1.0;
            s = u * u + v * v;
        }
        while (s >= 1.0 || s == 0.0);

        double m = System.Math.Sqrt(-2.0 * System.Math.Log(s) / s);
        _spare = v * m;
        _hasSpare = true;
        return u * m;
    }

    /// <summary>Normal draw with the given standard deviation (0 returns 0 without consuming randomness).</summary>
    public double NextGaussian(double sigma) => sigma > 0 ? sigma * NextGaussian() : 0.0;

    /// <summary>Independent normal draws per axis with the given standard deviations.</summary>
    public Vec3 NextGaussianVec3(double sigmaX, double sigmaY, double sigmaZ) =>
        new(NextGaussian(sigmaX), NextGaussian(sigmaY), NextGaussian(sigmaZ));

    /// <summary>Independent normal draws per axis with a common standard deviation.</summary>
    public Vec3 NextGaussianVec3(double sigma) => NextGaussianVec3(sigma, sigma, sigma);
}

/// <summary>Derives independent, reproducible sub-stream seeds from one master seed (SplitMix64 finaliser).</summary>
internal static class SeedMixer
{
    /// <summary>Random-stream identifiers. Keeping streams separate means adding noise to one sensor never changes another.</summary>
    public const int Wind = 1, Imu = 2, Baro = 3, Gnss = 4, Mag = 5, BatterySensor = 6, Gimbal = 7;

    public static int Derive(int seed, int stream)
    {
        unchecked
        {
            ulong z = (ulong)(uint)seed * 0x9E3779B97F4A7C15UL + (ulong)(uint)stream * 0xD1B54A32D192ED03UL + 0x632BE59BD9B4E019UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            z ^= z >> 31;
            return (int)(z ^ (z >> 32));
        }
    }
}
