using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Estimation;

/// <summary>Tuning and noise parameters of the state estimator.</summary>
public sealed record EstimatorConfig
{
    // attitude (Mahony complementary filter, PX4 attitude_estimator_q style)
    public double AccelWeight { get; init; } = 0.2;
    public double MagWeight { get; init; } = 0.1;
    public double GyroBiasWeight { get; init; } = 0.1;
    public double MaxGyroBias { get; init; } = 0.05;
    /// <summary>The accelerometer is not used for attitude when | |f - a| - g | exceeds this (m/s^2).</summary>
    public double AccelRejectThreshold { get; init; } = 2.0;
    /// <summary>
    /// Cut-off of the linear acceleration removed from the accelerometer before it corrects the tilt (Hz). That
    /// acceleration is the derivative of the GNSS/baro-anchored velocity, never the attitude-derived one.
    /// </summary>
    public double AccelCompensationCutoffHz { get; init; } = 2.0;
    public double AlignmentTimeS { get; init; } = 0.5;
    public double GyroCutoffHz { get; init; } = 80.0;
    /// <summary>Earth magnetic field in NED (only its horizontal direction is used).</summary>
    public Vec3 EarthMagneticFieldNed { get; init; } = new(0.23, 0.01, 0.40);

    // translation (Kalman filter)
    public double AccelNoise { get; init; } = 0.5;
    public double AccelBiasNoise { get; init; } = 0.003;
    public double BaroBiasNoise { get; init; } = 0.02;
    public double GnssPositionNoiseMin { get; init; } = 0.7;
    public double GnssVerticalNoise { get; init; } = 10.0;
    public double GnssVelocityNoise { get; init; } = 0.2;
    public double BaroNoise { get; init; } = 0.3;
    public double InnovationGateSigma { get; init; } = 5.0;
    /// <summary>After this many consecutive rejected GNSS samples the filter resets to GNSS.</summary>
    public int GnssResetAfterRejections { get; init; } = 30;
    public double GnssTimeoutS { get; init; } = 1.0;
    public double AccelerationCutoffHz { get; init; } = 20.0;
}

/// <summary>
/// Onboard navigation filter: fuses IMU, barometer, GNSS and magnetometer into a <see cref="VehicleState"/>
/// (NED position/velocity/acceleration, body-to-NED attitude, body rates) plus a health status.
/// Attitude: Mahony complementary filter with gyro-bias estimation, acceleration compensation and horizontal-only
/// magnetometer heading correction. Translation: one Kalman filter per axis (vertical axis with accelerometer and
/// barometer bias states), GNSS fused at its time of validity using a short state history.
/// </summary>
public sealed class StateEstimator
{
    private const int HistoryLength = 512;
    private static readonly double[] BaroRow = [-1.0, 0, 0, 1.0];

    private readonly EstimatorConfig _c;
    private readonly double _magDecl;
    private readonly LowPass2pVec3 _gyroFilter;
    private readonly LowPass1Vec3 _accFilter;
    private readonly LowPass1Vec3 _accCompFilter;

    // attitude
    private Quat _q = Quat.Identity;
    private Vec3 _biasCorr;
    private bool _aligned;
    private double _alignStart = double.NaN;
    private Vec3 _alignAcc, _alignGyro, _alignMag;
    private int _alignN, _alignMagN;

    // translation: horizontal axes [p, v]; vertical [p, v, accelBias, baroBias]
    private readonly Kf _kx = new(2), _ky = new(2), _kz = new(4);
    private bool _hInit, _vInit;
    private double _lastGnssTime = double.NegativeInfinity;
    private int _gnssRejects;
    private int _baroRejects;
    private Vec3 _accWorld; // linear acceleration (no gravity), unfiltered
    private Vec3 _vPrev;    // velocity of the previous step, for the tilt-correction acceleration
    private bool _vPrevValid;
    private double _lastTime = double.NaN;

    // history for delayed GNSS
    private readonly double[] _hT = new double[HistoryLength];
    private readonly Vec3[] _hP = new Vec3[HistoryLength], _hV = new Vec3[HistoryLength];
    private int _hHead, _hCount;

    private VehicleState _state;
    private Vec3 _rate;

    public StateEstimator(EstimatorConfig config, double baseRateHz)
    {
        _c = config;
        _magDecl = System.Math.Atan2(config.EarthMagneticFieldNed.Y, config.EarthMagneticFieldNed.X);
        _gyroFilter = new LowPass2pVec3(baseRateHz, config.GyroCutoffHz);
        _accFilter = new LowPass1Vec3(config.AccelerationCutoffHz);
        _accCompFilter = new LowPass1Vec3(config.AccelCompensationCutoffHz);
    }

    public VehicleState State => _state;

    public EstimatorStatus Status => new(
        _aligned,
        _hInit && _aligned && GnssHealthy,
        _vInit && _aligned,
        GnssHealthy,
        System.Math.Sqrt(System.Math.Max(_kx.P[0, 0], _ky.P[0, 0])),
        System.Math.Sqrt(_kz.P[0, 0]));

    private bool GnssHealthy => _state.Time - _lastGnssTime <= _c.GnssTimeoutS;

    /// <summary>Number of times the filter was reset to GNSS after persistent disagreement.</summary>
    public int GnssResets { get; private set; }

    /// <summary>Set by the land detector: the vehicle is resting on the ground (allows zero-velocity updates).</summary>
    public bool LandedHint { get; set; } = true;

    /// <summary>Called when the vehicle arms on the ground: re-zeroes the altitude so the take-off point is 0 m AGL.</summary>
    public void OnArm()
    {
        if (!_vInit) return;
        // altitude: baro = -p + b -> choose b so that p = 0 now
        _kz.X[3] -= _kz.X[0];
        _kz.X[0] = 0;
        _kz.X[1] = 0;
        // The pad defines the height datum. Condition the covariance as well as the mean,
        // otherwise correlated GNSS height errors move this datum immediately after launch.
        _kz.Update(0, 1.0, 0, 0.05 * 0.05, double.PositiveInfinity);
        _vPrevValid = false;
    }

    /// <summary>Processes one sensor frame. Called once per base-rate step, before the controllers.</summary>
    public void Update(double time, in SensorFrame sensors)
    {
        double dt = double.IsNaN(_lastTime) ? 0 : time - _lastTime;
        _lastTime = time;
        if (dt < 0 || dt > 0.1) dt = 0;

        var gyro = sensors.Imu.Gyro;
        var acc = sensors.Imu.Accel;

        if (!_aligned)
        {
            Align(time, gyro, acc, sensors.Mag);
            _state = new VehicleState(time, Vec3.Zero, Vec3.Zero, Vec3.Zero, _q, Vec3.Zero);
            if (sensors.Baro is BaroSample b0 && !_vInit) InitVertical(b0.Altitude);
            return;
        }

        if (dt > 0 && gyro.IsFinite && acc.IsFinite) UpdateAttitude(gyro, acc, sensors.Mag, dt);
        _rate = _gyroFilter.Update(gyro + _biasCorr);

        // translational prediction
        var accW = _q.Rotate(acc) + Frames.GravityNed;
        if (dt > 0 && accW.IsFinite)
        {
            _accWorld = accW;
            _kx.PredictPV(accW.X, dt, _c.AccelNoise);
            _ky.PredictPV(accW.Y, dt, _c.AccelNoise);
            _kz.PredictVertical(accW.Z, dt, _c.AccelNoise, _c.AccelBiasNoise, _c.BaroBiasNoise);
            PushHistory(time);
        }

        if (LandedHint)
        {
            const double r = 0.05 * 0.05;
            _kx.Update(1, 1.0, 0, r, double.PositiveInfinity);
            _ky.Update(1, 1.0, 0, r, double.PositiveInfinity);
            _kz.Update(1, 1.0, 0, r, double.PositiveInfinity);
        }

        if (sensors.Baro is BaroSample b && double.IsFinite(b.Altitude))
        {
            if (!_vInit) InitVertical(b.Altitude);
            else
            {
                // z_baro = -p + bb
                if (_kz.UpdateGeneric(BaroRow, b.Altitude, _c.BaroNoise * _c.BaroNoise, _c.InnovationGateSigma * 2)) _baroRejects = 0;
                else if (++_baroRejects > 25)
                {
                    // persistent disagreement: re-synchronise the vertical channel on the barometer
                    _kz.X[0] = _kz.X[3] - b.Altitude;
                    _kz.X[1] = 0;
                    _vPrevValid = false;
                    _kz.SetDiag(1.0, 1.0, 0.05, 1.0);
                    _baroRejects = 0;
                }
            }
        }

        if (sensors.Gnss is GnssSample g) FuseGnss(time, g);

        var p = new Vec3(_kx.X[0], _ky.X[0], _kz.X[0]);
        var v = new Vec3(_kx.X[1], _ky.X[1], _kz.X[1]);
        var a = _accFilter.Update(_accWorld - new Vec3(0, 0, _kz.X[2]), dt);
        if (dt > 0 && _vPrevValid) _accCompFilter.Update((v - _vPrev) / dt, dt);
        _vPrev = v;
        _vPrevValid = true;
        _state = new VehicleState(time, p, v, a, _q, _rate);
    }

    // ---- attitude --------------------------------------------------------------------------------------------------

    private void Align(double time, Vec3 gyro, Vec3 acc, MagSample? mag)
    {
        if (double.IsNaN(_alignStart)) _alignStart = time;
        if (acc.IsFinite) { _alignAcc += acc; _alignGyro += gyro; _alignN++; }
        if (mag is MagSample m && m.Field.IsFinite) { _alignMag += m.Field; _alignMagN++; }
        if (time - _alignStart < _c.AlignmentTimeS || _alignN < 10) return;

        var f = _alignAcc / _alignN;
        double roll = System.Math.Atan2(-f.Y, -f.Z);
        double pitch = System.Math.Atan2(f.X, System.Math.Sqrt(f.Y * f.Y + f.Z * f.Z));
        double yaw = 0;
        if (_alignMagN > 0)
        {
            var level = Quat.FromEuler(roll, pitch, 0).Rotate(_alignMag / _alignMagN);
            yaw = MathUtil.WrapPi(_magDecl - System.Math.Atan2(level.Y, level.X));
        }
        _q = Quat.FromEuler(roll, pitch, yaw);
        var meanGyro = _alignGyro / _alignN;
        if (meanGyro.Length < 0.05) _biasCorr = -meanGyro; // vehicle at rest: average gyro = bias
        _gyroFilter.Reset(Vec3.Zero);
        _aligned = true;
    }

    private void UpdateAttitude(Vec3 gyro, Vec3 acc, MagSample? mag, double dt)
    {
        var corr = Vec3.Zero;

        // gravity, with the linear acceleration removed
        // The acceleration removed is the derivative of the velocity that GNSS (horizontal) and the barometer
        // (vertical) hold, never the one the IMU gives through the attitude: that one is q*f + g, and removing it
        // leaves exactly the gravity the current attitude predicts, so a tilt error is never corrected. In the air
        // the tilt then wanders with the gyro noise, and through the 60 deg inclination of the Earth field it shows up
        // as a heading error (the long-flight heading drift). Without GNSS the horizontal velocity is IMU-only too, so
        // no horizontal compensation then (accelerations are taken as zero-mean, plain Mahony).
        // On the ground (LandedHint) the vehicle is not accelerating: no compensation, and a 5x stronger correction.
        var k = _q.InverseRotate(Vec3.UnitZ);
        var ac = _accCompFilter.Value;
        bool hAnchored = _hInit && GnssHealthy;
        var aLin = new Vec3(hAnchored ? ac.X : 0, hAnchored ? ac.Y : 0, _vInit ? ac.Z : 0);
        var aLinBody = LandedHint ? Vec3.Zero : _q.InverseRotate(aLin);
        var fComp = acc - aLinBody;
        double dev = System.Math.Abs(fComp.Length - Frames.Gravity);
        if (dev < _c.AccelRejectThreshold && fComp.LengthSquared > 1)
        {
            double w = _c.AccelWeight * (1 - dev / _c.AccelRejectThreshold) * (LandedHint ? 5 : 1);
            corr += Vec3.Cross(k, fComp.Normalized()) * w;
        }

        // heading from the magnetometer, horizontal only
        if (mag is MagSample m && m.Field.IsFinite && m.Field.LengthSquared > 1e-6)
        {
            var mEarth = _q.Rotate(m.Field);
            double err = MathUtil.WrapPi(System.Math.Atan2(mEarth.Y, mEarth.X) - _magDecl);
            double gain = _c.MagWeight * (_rate.Length > 0.87 ? 5 : 1);
            corr += _q.InverseRotate(new Vec3(0, 0, -err)) * gain;
        }

        // gyro bias (only when rotating slowly)
        if (gyro.Length < 0.175)
        {
            _biasCorr += corr * (_c.GyroBiasWeight * dt);
            double bm = _c.MaxGyroBias;
            _biasCorr = new Vec3(MathUtil.Clamp(_biasCorr.X, -bm, bm), MathUtil.Clamp(_biasCorr.Y, -bm, bm), MathUtil.Clamp(_biasCorr.Z, -bm, bm));
        }

        var omega = gyro + _biasCorr + corr;
        var q = _q.IntegrateBodyRate(omega, dt);
        if (q.IsFinite) _q = q;
    }

    // ---- translation -----------------------------------------------------------------------------------------------

    private void InitVertical(double baroAlt)
    {
        _kz.X[0] = 0; _kz.X[1] = 0; _kz.X[2] = 0; _kz.X[3] = baroAlt;
        _kz.SetDiag(1.0, 0.25, 0.05, 1.0);
        _vInit = true;
    }

    private void PushHistory(double t)
    {
        _hT[_hHead] = t;
        _hP[_hHead] = new Vec3(_kx.X[0], _ky.X[0], _kz.X[0]);
        _hV[_hHead] = new Vec3(_kx.X[1], _ky.X[1], _kz.X[1]);
        _hHead = (_hHead + 1) % HistoryLength;
        if (_hCount < HistoryLength) _hCount++;
    }

    private bool HistoryAt(double t, out Vec3 p, out Vec3 v)
    {
        p = v = Vec3.Zero;
        for (int i = 1; i <= _hCount; i++)
        {
            int idx = (_hHead - i + HistoryLength) % HistoryLength;
            if (_hT[idx] <= t + 1e-6)
            {
                p = _hP[idx]; v = _hV[idx];
                return true;
            }
        }
        return false;
    }

    private void FuseGnss(double now, GnssSample g)
    {
        if (!g.HasFix || !g.Position.IsFinite || !g.Velocity.IsFinite) return;
        if (!_hInit)
        {
            _kx.X[0] = g.Position.X; _kx.X[1] = g.Velocity.X;
            _ky.X[0] = g.Position.Y; _ky.X[1] = g.Velocity.Y;
            _kx.SetDiag(4, 1); _ky.SetDiag(4, 1);
            _hInit = true;
            _lastGnssTime = now;
            _hCount = 0;
            _vPrevValid = false;
            return;
        }

        if (!HistoryAt(g.Time, out var pPast, out var vPast)) { pPast = _state.Position; vPast = _state.Velocity; }
        // innovations at the time of validity, applied to the current state
        double rp = System.Math.Pow(System.Math.Max(_c.GnssPositionNoiseMin, 0.5 * g.HorizontalAccuracy), 2);
        double rv = System.Math.Pow(System.Math.Max(_c.GnssVelocityNoise, 0.5 * g.SpeedAccuracy), 2);
        double gate = _c.InnovationGateSigma;
        bool ok = true;
        ok &= _kx.UpdateDelayed(0, g.Position.X - pPast.X, rp, gate);
        ok &= _ky.UpdateDelayed(0, g.Position.Y - pPast.Y, rp, gate);
        _kx.UpdateDelayed(1, g.Velocity.X - vPast.X, rv, gate);
        _ky.UpdateDelayed(1, g.Velocity.Y - vPast.Y, rv, gate);
        _kz.UpdateDelayed(1, g.Velocity.Z - vPast.Z, rv * 2, gate);
        if (_vInit) _kz.UpdateDelayed(0, g.Position.Z - pPast.Z, _c.GnssVerticalNoise * _c.GnssVerticalNoise, gate);

        if (ok)
        {
            _gnssRejects = 0;
            _lastGnssTime = now;
        }
        else if (++_gnssRejects >= _c.GnssResetAfterRejections)
        {
            // persistent disagreement (e.g. after a long outage): trust GNSS again
            _kx.X[0] = g.Position.X; _kx.X[1] = g.Velocity.X;
            _ky.X[0] = g.Position.Y; _ky.X[1] = g.Velocity.Y;
            _kx.SetDiag(4, 1); _ky.SetDiag(4, 1);
            _gnssRejects = 0;
            _lastGnssTime = now;
            _hCount = 0;
            GnssResets++;
            _vPrevValid = false;
        }
    }

    /// <summary>Small Kalman filter with dense covariance (n = 2 or 4), allocation-free after construction.</summary>
    private sealed class Kf
    {
        public readonly int N;
        public readonly double[] X;
        public readonly double[,] P;
        private readonly double[] _ph;
        private readonly double[,] _tmp;

        public Kf(int n)
        {
            N = n; X = new double[n]; P = new double[n, n]; _ph = new double[n]; _tmp = new double[n, n];
            for (int i = 0; i < n; i++) P[i, i] = 100;
        }

        public void SetDiag(params double[] d)
        {
            for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) P[i, j] = i == j ? d[i] : 0;
        }

        /// <summary>[p, v] with acceleration input a.</summary>
        public void PredictPV(double a, double dt, double accNoise)
        {
            X[0] += X[1] * dt + 0.5 * a * dt * dt;
            X[1] += a * dt;
            // P = F P F^T + Q, F = [1 dt; 0 1]
            double p00 = P[0, 0], p01 = P[0, 1], p11 = P[1, 1];
            double n00 = p00 + dt * (2 * p01 + dt * p11);
            double n01 = p01 + dt * p11;
            double q = accNoise * accNoise * dt;
            P[0, 0] = n00 + q * dt * dt / 4; P[0, 1] = P[1, 0] = n01 + q * dt / 2; P[1, 1] = p11 + q;
        }

        /// <summary>[p, v, accelBias, baroBias]: v' = a - ba.</summary>
        public void PredictVertical(double a, double dt, double accNoise, double biasNoise, double baroBiasNoise)
        {
            double acc = a - X[2];
            X[0] += X[1] * dt + 0.5 * acc * dt * dt;
            X[1] += acc * dt;
            // F = [1 dt -dt^2/2 0; 0 1 -dt 0; 0 0 1 0; 0 0 0 1]
            var f = _tmp;
            for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) f[i, j] = i == j ? 1 : 0;
            f[0, 1] = dt; f[0, 2] = -0.5 * dt * dt; f[1, 2] = -dt;
            // P = F P F^T
            Span<double> fp = stackalloc double[16];
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                {
                    double s = 0;
                    for (int k = 0; k < 4; k++) s += f[i, k] * P[k, j];
                    fp[i * 4 + j] = s;
                }
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                {
                    double s = 0;
                    for (int k = 0; k < 4; k++) s += fp[i * 4 + k] * f[j, k];
                    P[i, j] = s;
                }
            double q = accNoise * accNoise * dt;
            P[0, 0] += q * dt * dt / 4; P[0, 1] += q * dt / 2; P[1, 0] += q * dt / 2; P[1, 1] += q;
            P[2, 2] += biasNoise * biasNoise * dt;
            P[3, 3] += baroBiasNoise * baroBiasNoise * dt;
        }

        /// <summary>Scalar update of state component <paramref name="idx"/> with measurement z (scaled by h).</summary>
        public bool Update(int idx, double h, double z, double r, double gateSigma)
        {
            double innov = z - h * X[idx];
            return UpdateDelayed(idx, innov / (h == 0 ? 1 : h), r, gateSigma);
        }

        /// <summary>Scalar update of component <paramref name="idx"/> given a precomputed innovation.</summary>
        public bool UpdateDelayed(int idx, double innov, double r, double gateSigma)
        {
            double s = P[idx, idx] + r;
            if (!double.IsFinite(innov) || s <= 0) return false;
            if (innov * innov > gateSigma * gateSigma * s) return false;
            for (int i = 0; i < N; i++) _ph[i] = P[i, idx] / s;
            for (int i = 0; i < N; i++) X[i] += _ph[i] * innov;
            for (int i = 0; i < N; i++)
                for (int j = 0; j < N; j++)
                    _tmp[i, j] = P[i, j] - _ph[i] * P[idx, j];
            for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) P[i, j] = 0.5 * (_tmp[i, j] + _tmp[j, i]);
            return true;
        }

        /// <summary>Scalar update with an arbitrary measurement row h.</summary>
        public bool UpdateGeneric(double[] h, double z, double r, double gateSigma)
        {
            double pred = 0;
            for (int i = 0; i < N; i++) pred += h[i] * X[i];
            double innov = z - pred;
            Span<double> ph = stackalloc double[N];
            for (int i = 0; i < N; i++)
            {
                double s0 = 0;
                for (int j = 0; j < N; j++) s0 += P[i, j] * h[j];
                ph[i] = s0;
            }
            double s = r;
            for (int i = 0; i < N; i++) s += h[i] * ph[i];
            if (!double.IsFinite(innov) || s <= 0 || innov * innov > gateSigma * gateSigma * s) return false;
            for (int i = 0; i < N; i++) X[i] += ph[i] / s * innov;
            for (int i = 0; i < N; i++)
                for (int j = 0; j < N; j++)
                    _tmp[i, j] = P[i, j] - ph[i] * ph[j] / s;
            for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) P[i, j] = 0.5 * (_tmp[i, j] + _tmp[j, i]);
            return true;
        }
    }
}
