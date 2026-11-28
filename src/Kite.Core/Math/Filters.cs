namespace Kite.Core.Math;

/// <summary>First-order low-pass filter with a time constant derived from a cutoff frequency. Works with variable dt.</summary>
public sealed class LowPass1
{
    private readonly double _cutoffHz;
    private bool _initialized;
    public double Value { get; private set; }

    public LowPass1(double cutoffHz) { _cutoffHz = cutoffHz; }

    public double Update(double sample, double dt)
    {
        if (!_initialized || _cutoffHz <= 0 || dt <= 0)
        {
            _initialized = true;
            Value = sample;
            return Value;
        }
        double rc = 1.0 / (MathUtil.TwoPi * _cutoffHz);
        double alpha = dt / (rc + dt);
        Value += alpha * (sample - Value);
        return Value;
    }

    public void Reset(double value) { Value = value; _initialized = true; }
    public void Clear() { _initialized = false; Value = 0; }
}

/// <summary>First-order low-pass filter for vectors.</summary>
public sealed class LowPass1Vec3
{
    private readonly double _cutoffHz;
    private bool _initialized;
    public Vec3 Value { get; private set; }

    public LowPass1Vec3(double cutoffHz) { _cutoffHz = cutoffHz; }

    public Vec3 Update(Vec3 sample, double dt)
    {
        if (!_initialized || _cutoffHz <= 0 || dt <= 0)
        {
            _initialized = true;
            Value = sample;
            return Value;
        }
        double rc = 1.0 / (MathUtil.TwoPi * _cutoffHz);
        double alpha = dt / (rc + dt);
        Value += alpha * (sample - Value);
        return Value;
    }

    public void Reset(Vec3 value) { Value = value; _initialized = true; }
    /// <summary>Forgets the state; the next sample initialises the filter.</summary>
    public void Clear() { _initialized = false; Value = Vec3.Zero; }
}

/// <summary>
/// Second-order Butterworth low-pass (biquad, bilinear transform), fixed sample rate.
/// Same structure as PX4's LowPassFilter2p. Use for gyro and D-term filtering.
/// </summary>
public sealed class LowPass2p
{
    private readonly double _b0, _b1, _b2, _a1, _a2;
    private double _d1, _d2;
    private readonly bool _bypass;

    public LowPass2p(double sampleHz, double cutoffHz)
    {
        if (cutoffHz <= 0 || sampleHz <= 0 || cutoffHz >= sampleHz / 2)
        {
            _bypass = true;
            _b0 = 1; return;
        }
        double fr = sampleHz / cutoffHz;
        double ohm = System.Math.Tan(System.Math.PI / fr);
        double c = 1.0 + 2.0 * System.Math.Cos(System.Math.PI / 4.0) * ohm + ohm * ohm;
        _b0 = ohm * ohm / c;
        _b1 = 2.0 * _b0;
        _b2 = _b0;
        _a1 = 2.0 * (ohm * ohm - 1.0) / c;
        _a2 = (1.0 - 2.0 * System.Math.Cos(System.Math.PI / 4.0) * ohm + ohm * ohm) / c;
    }

    public double Update(double sample)
    {
        if (_bypass) return sample;
        double d0 = sample - _d1 * _a1 - _d2 * _a2;
        if (!double.IsFinite(d0)) d0 = sample;
        double output = d0 * _b0 + _d1 * _b1 + _d2 * _b2;
        _d2 = _d1;
        _d1 = d0;
        return output;
    }

    /// <summary>Resets the internal state so that a constant input of <paramref name="value"/> produces that output.</summary>
    public void Reset(double value)
    {
        if (_bypass) return;
        double dval = value / (_b0 + _b1 + _b2);
        _d1 = dval;
        _d2 = dval;
    }
}

/// <summary>Three independent <see cref="LowPass2p"/> filters for a vector.</summary>
public sealed class LowPass2pVec3
{
    private readonly LowPass2p _x, _y, _z;

    public LowPass2pVec3(double sampleHz, double cutoffHz)
    {
        _x = new LowPass2p(sampleHz, cutoffHz);
        _y = new LowPass2p(sampleHz, cutoffHz);
        _z = new LowPass2p(sampleHz, cutoffHz);
    }

    public Vec3 Update(Vec3 v) => new(_x.Update(v.X), _y.Update(v.Y), _z.Update(v.Z));
    public void Reset(Vec3 v) { _x.Reset(v.X); _y.Reset(v.Y); _z.Reset(v.Z); }
}
