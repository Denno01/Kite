using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Simulation;

/// <summary>
/// Ground-truth simulation of the quadcopter and its world: 6-DOF rigid body (semi-implicit Euler at
/// <see cref="SimulationConfig.PhysicsRateHz"/>), first-order motors with battery-voltage dependence, rotor and
/// quadratic drag, wind and gusts, ground contact and crash detection, obstacle collisions, battery, gimbal actuator,
/// moving subjects and noisy sensors with realistic rates and GNSS latency. Fully deterministic for a given seed.
/// </summary>
public sealed class SimWorld
{
    private const double AirDensity = 1.225;

    private readonly AirframeSpec _af;
    private readonly SensorSpec _ss;
    private readonly double _dt;
    private readonly Vec3 _inertia;
    private readonly double[] _thrust;
    private readonly WindModel _wind;
    private readonly BatteryModel _battery;
    private readonly GaussianRandom _imuRng, _baroRng, _gnssRng, _magRng, _batRng;

    // truth
    private Vec3 _p, _v, _a, _omega;
    private Quat _q;

    // sensor state
    private Vec3 _gyroBias, _accelBias;
    private double _baroDrift, _baroLast;
    private Vec3 _gnssErr;
    private double _nextBaro, _nextMag, _nextGnss;
    private readonly Queue<GnssSample> _gnssQueue = new();
    private ImuSample _imu;
    private BaroSample? _pendingBaro;
    private GnssSample? _pendingGnss;
    private MagSample? _pendingMag;

    // gimbal
    private readonly GimbalSim _gimbal;

    public SimWorld(SimulationConfig config, WorldScene scene)
    {
        Config = config;
        Scene = scene;
        _af = config.Airframe;
        _ss = config.Sensors;
        _dt = 1.0 / config.PhysicsRateHz;
        _inertia = _af.Inertia;
        _thrust = new double[_af.Motors.Length];
        _wind = new WindModel(config.Wind, SeedMixer.Derive(config.Seed, SeedMixer.Wind));
        _battery = new BatteryModel(config.Battery);
        _imuRng = new GaussianRandom(SeedMixer.Derive(config.Seed, SeedMixer.Imu));
        _baroRng = new GaussianRandom(SeedMixer.Derive(config.Seed, SeedMixer.Baro));
        _gnssRng = new GaussianRandom(SeedMixer.Derive(config.Seed, SeedMixer.Gnss));
        _magRng = new GaussianRandom(SeedMixer.Derive(config.Seed, SeedMixer.Mag));
        _batRng = new GaussianRandom(SeedMixer.Derive(config.Seed, SeedMixer.BatterySensor));

        _p = config.InitialPosition;
        _q = Quat.FromYaw(config.InitialYaw);
        OnGround = _p.Z >= -1e-6;
        if (OnGround) _p = _p.WithZ(0);

        _gyroBias = _imuRng.NextGaussianVec3(_ss.GyroInitialBiasStdRadS);
        _accelBias = _imuRng.NextGaussianVec3(_ss.AccelInitialBiasStdMps2);
        _gnssErr = new Vec3(_gnssRng.NextGaussian(_ss.GnssHorizontalErrorStdM), _gnssRng.NextGaussian(_ss.GnssHorizontalErrorStdM),
            _gnssRng.NextGaussian(_ss.GnssVerticalErrorStdM));
        _gimbal = new GimbalSim(config.Gimbal, config.Camera, SeedMixer.Derive(config.Seed, SeedMixer.Gimbal));
        Camera = new SimCamera(config.Camera);
        _gimbal.Step(_dt, _q, default, 0);
        SampleImu();
    }

    public SimulationConfig Config { get; }
    public WorldScene Scene { get; }
    public FaultInjection Faults { get; } = new();
    public double Time { get; private set; }
    public VehicleState Truth => new(Time, _p, _v, _a, _q, _omega);
    public bool OnGround { get; private set; }
    public bool Crashed { get; private set; }
    public string? CrashReason { get; private set; }
    public IReadOnlyList<double> MotorThrustN => _thrust;
    public MotorOutputs MotorCommand { get; private set; }
    public BatteryState Battery => _battery.State;
    /// <summary>Stabilised gimbal angles as the gimbal reports them (camera pitch and roll in the world, pan relative to the nose).</summary>
    public GimbalState Gimbal => _gimbal.State(_q);
    /// <summary>True camera attitude (camera FRD to NED) including residual motion and vibration.</summary>
    public Quat CameraAttitude => _gimbal.CameraAttitude;
    /// <summary>Camera optical centre in NED.</summary>
    public Vec3 CameraPosition => _p + _q.Rotate(Config.Gimbal.MountOffsetBody);
    public GimbalSim GimbalModel => _gimbal;
    /// <summary>The camera (zoom, focus, exposure, recording).</summary>
    public SimCamera Camera { get; }

    /// <summary>Distance along the camera axis to the ground (what autofocus at the frame centre would find), capped at 1 km.</summary>
    public double CentreDistanceM
    {
        get
        {
            var dir = CameraAttitude.Rotate(new Vec3(1, 0, 0));
            var p = CameraPosition;
            return dir.Z > 1e-3 ? System.Math.Min(1000, -p.Z / dir.Z) : 1000;
        }
    }
    public Vec3 WindAtVehicle { get; private set; }
    public IReadOnlyList<SimSubject> Subjects => Scene.Subjects;

    /// <summary>Current wind field specification.</summary>
    public WindSpec Wind => _wind.Spec;

    /// <summary>The wind field itself (profiles, thermal cells) for displays.</summary>
    public WindModel WindField => _wind;

    /// <summary>Changes the wind while the simulation runs (sandbox wind panel, scenarios).</summary>
    public void SetWind(WindSpec spec) => _wind.Spec = spec;

    /// <summary>Sets the battery state of charge (scenario setup / fault injection).</summary>
    public void ForceBatteryRemaining(double fraction) => _battery.ForceRemaining(fraction);

    /// <summary>Places the vehicle (scenario setup). Velocity and rates are zeroed.</summary>
    public void Teleport(Vec3 position, double yaw)
    {
        _p = position; _v = Vec3.Zero; _a = Vec3.Zero; _omega = Vec3.Zero; _q = Quat.FromYaw(yaw);
        OnGround = _p.Z >= -1e-6;
        if (OnGround) _p = _p.WithZ(0);
    }

    /// <summary>Advances the simulation by <paramref name="dt"/> seconds (rounded to whole physics steps).</summary>
    public void Step(double dt, in MotorOutputs commands, bool armed, GimbalCommand gimbalCommand)
    {
        MotorCommand = commands;
        int n = System.Math.Max(1, (int)System.Math.Round(dt / _dt));
        for (int i = 0; i < n; i++) SubStep(commands, armed, gimbalCommand);
        Camera.Step(n * _dt, Config.LightEv100, CentreDistanceM);
    }

    private void SubStep(in MotorOutputs u, bool armed, GimbalCommand gc)
    {
        Physics(u, armed);
        _gimbal.Step(_dt, _q, gc, ThrustFraction());
    }

    private void Physics(in MotorOutputs u, bool armed)
    {
        double h = _dt;
        Time += h;

        foreach (var s in Scene.Subjects) s.Step(Time, h);
        _wind.Step(h);
        WindAtVehicle = _wind.WindAt(_p) + Faults.ExtraWind;

        // ---- motors ----------------------------------------------------------------------------------------
        double vfac = MathUtil.Clamp(System.Math.Pow(_battery.State.Voltage / Config.Battery.NominalVoltage, 2), 0.6, 1.05);
        double motorAlpha = 1 - System.Math.Exp(-h / System.Math.Max(_af.MotorTimeConstant, 1e-4));
        double totalThrust = 0, power = Config.Battery.AvionicsPowerW;
        for (int i = 0; i < _thrust.Length; i++)
        {
            double target = armed && !Crashed && i < MotorOutputs.Count
                ? MathUtil.Clamp01(u[i]) * _af.Motors[i].MaxThrustN * Faults.EfficiencyOf(i) * vfac
                : 0.0;
            _thrust[i] += (target - _thrust[i]) * motorAlpha;
            totalThrust += _thrust[i];
            power += Config.Battery.RotorElectricalPowerW(_thrust[i]);
        }
        _battery.Step(h, power, Faults.SafeDrainMultiplier);

        if (Crashed)
        {
            _v = Vec3.Zero; _a = Vec3.Zero; _omega = Vec3.Zero;
            SampleImu();
            UpdateSlowSensors();
            return;
        }

        // ---- forces and torques ------------------------------------------------------------------------------
        var vRelBody = _q.InverseRotate(_v - WindAtVehicle);
        var dragBody = -Vec3.Mul(_af.LinearDrag, vRelBody)
                       - 0.5 * AirDensity * new Vec3(
                           _af.QuadraticDragArea.X * System.Math.Abs(vRelBody.X) * vRelBody.X,
                           _af.QuadraticDragArea.Y * System.Math.Abs(vRelBody.Y) * vRelBody.Y,
                           _af.QuadraticDragArea.Z * System.Math.Abs(vRelBody.Z) * vRelBody.Z);
        var forceBody = new Vec3(0, 0, -totalThrust) + dragBody;
        var forceWorld = _q.Rotate(forceBody) + Frames.GravityNed * _af.MassKg;

        var torque = Vec3.Zero;
        for (int i = 0; i < _thrust.Length; i++)
        {
            var m = _af.Motors[i];
            torque += Vec3.Cross(m.PositionBody, new Vec3(0, 0, -_thrust[i]));
            torque += new Vec3(0, 0, m.YawTorqueSign * _af.TorqueToThrust * _thrust[i]);
        }
        torque -= Vec3.Mul(_af.AngularDamping, _omega);

        if (OnGround)
        {
            // Resting on the ground: lift off only when the net vertical force points up.
            if (forceWorld.Z < -1e-6)
            {
                OnGround = false;
            }
            else
            {
                _v = Vec3.Zero;
                _a = Vec3.Zero;
                SettleOnLegs(h);
                // a yaw torque can still turn a vehicle on its legs only with enough thrust: ignore it on the ground
                SampleImu();
                UpdateSlowSensors();
                return;
            }
        }

        // ---- integrate (semi-implicit Euler) -------------------------------------------------------------------
        _a = forceWorld / _af.MassKg;
        _v += _a * h;
        _p += _v * h;
        var iw = Vec3.Mul(_inertia, _omega);
        var omegaDot = Vec3.Div(torque - Vec3.Cross(_omega, iw), _inertia);
        _omega += omegaDot * h;
        _q = _q.IntegrateBodyRate(_omega, h);

        // ---- ground contact -----------------------------------------------------------------------------------
        if (_p.Z >= 0)
        {
            double vz = _v.Z;
            double tiltDeg = _q.TiltAngle * MathUtil.Rad2Deg;
            double vh = _v.HorizontalLength;
            _p = _p.WithZ(0);
            if (vz > Config.CrashVerticalSpeedMps) Crash($"hard landing at {vz:F1} m/s");
            else if (tiltDeg > Config.CrashTiltDeg) Crash($"touched the ground tilted {tiltDeg:F0} deg");
            else if (vh > Config.CrashHorizontalSpeedMps) Crash($"touched the ground moving at {vh:F1} m/s");
            else
            {
                OnGround = true;
                _v = Vec3.Zero;
                _omega = Vec3.Zero;
                _a = Vec3.Zero;
                // the vehicle then rocks onto its legs (SettleOnLegs): a real rotation the gyro measures
            }
        }

        // ---- obstacles -------------------------------------------------------------------------------------------
        if (!Crashed && Scene.CheckCollision(_p, Config.CollisionRadiusM, out var obstacle))
            Crash($"collision with {obstacle}");

        SampleImu();
        UpdateSlowSensors();
    }

    /// <summary>
    /// A vehicle that touched down tilted rocks back onto its legs within a fraction of a second. The rotation is
    /// integrated with a matching body rate, so the IMU measures it exactly as a real gyro would (an instant snap
    /// to level would leave the on-board attitude estimate tilted).
    /// </summary>
    private void SettleOnLegs(double h)
    {
        var level = Quat.FromEuler(0, 0, _q.ToEuler().Z);
        var err = (_q.Conjugate() * level).ToRotationVector();
        if (err.Length < 1e-5) { _q = level; _omega = Vec3.Zero; return; }
        var rate = err / 0.08;
        if (rate.Length > 4.0) rate = rate * (4.0 / rate.Length);
        if (rate.Length * h > err.Length) rate = err / h;
        _omega = rate;
        _q = _q.IntegrateBodyRate(_omega, h).Normalized();
    }

    private void Crash(string reason)
    {
        if (Crashed) return;
        Crashed = true;
        CrashReason = reason;
        _v = Vec3.Zero; _a = Vec3.Zero; _omega = Vec3.Zero;
        for (int i = 0; i < _thrust.Length; i++) _thrust[i] = 0;
    }

    // ---- sensors --------------------------------------------------------------------------------------------------

    private double ThrustFraction()
    {
        double t = 0, max = 0;
        for (int i = 0; i < _thrust.Length; i++) { t += _thrust[i]; max += _af.Motors[i].MaxThrustN; }
        return max > 0 ? t / max : 0;
    }

    private void SampleImu()
    {
        double sq = System.Math.Sqrt(_dt);
        _gyroBias += _imuRng.NextGaussianVec3(_ss.GyroBiasRandomWalk * sq);
        _accelBias += _imuRng.NextGaussianVec3(_ss.AccelBiasRandomWalk * sq);
        double vib = ThrustFraction();
        var gyro = _omega + _gyroBias + Faults.ImuGyroBias
                   + _imuRng.NextGaussianVec3(_ss.GyroNoiseStdRadS) + _imuRng.NextGaussianVec3(_ss.GyroVibrationStdRadS * vib);
        var specific = _q.InverseRotate(_a - Frames.GravityNed);
        var accel = specific + _accelBias + _imuRng.NextGaussianVec3(_ss.AccelNoiseStdMps2)
                    + _imuRng.NextGaussianVec3(_ss.AccelVibrationStdMps2 * vib);
        double gr = _ss.GyroRangeRadS, ar = _ss.AccelRangeMps2;
        gyro = new Vec3(MathUtil.Clamp(gyro.X, -gr, gr), MathUtil.Clamp(gyro.Y, -gr, gr), MathUtil.Clamp(gyro.Z, -gr, gr));
        accel = new Vec3(MathUtil.Clamp(accel.X, -ar, ar), MathUtil.Clamp(accel.Y, -ar, ar), MathUtil.Clamp(accel.Z, -ar, ar));
        _imu = new ImuSample(Time, gyro, accel);
    }

    private void UpdateSlowSensors()
    {
        if (Time >= _nextBaro)
        {
            _nextBaro += 1.0 / _ss.BaroRateHz;
            _baroDrift += _baroRng.NextGaussian(_ss.BaroDriftRandomWalk * System.Math.Sqrt(1.0 / _ss.BaroRateHz));
            if (!Faults.BaroFrozen) _baroLast = -_p.Z + _baroDrift + _baroRng.NextGaussian(_ss.BaroNoiseStdM);
            _pendingBaro = new BaroSample(Time, _baroLast);
        }

        if (Time >= _nextMag)
        {
            _nextMag += 1.0 / _ss.MagRateHz;
            var field = _q.InverseRotate(_ss.EarthFieldNedGauss) + _ss.MagCurrentCouplingGaussPerA * _battery.State.CurrentA
                        + Faults.MagDisturbance + _magRng.NextGaussianVec3(_ss.MagNoiseStdGauss);
            _pendingMag = new MagSample(Time, field);
        }

        if (Time >= _nextGnss)
        {
            double period = 1.0 / _ss.GnssRateHz;
            _nextGnss += period;
            double phi = System.Math.Exp(-period / _ss.GnssErrorTimeConstantS);
            double k = System.Math.Sqrt(1 - phi * phi);
            _gnssErr = new Vec3(
                phi * _gnssErr.X + k * _gnssRng.NextGaussian(_ss.GnssHorizontalErrorStdM),
                phi * _gnssErr.Y + k * _gnssRng.NextGaussian(_ss.GnssHorizontalErrorStdM),
                phi * _gnssErr.Z + k * _gnssRng.NextGaussian(_ss.GnssVerticalErrorStdM));
            GnssSample s;
            if (Faults.GnssOutage)
            {
                s = new GnssSample(Time, Vec3.Zero, Vec3.Zero, GnssFixType.NoFix, 0, 99, 99, 99);
            }
            else
            {
                var white = new Vec3(_gnssRng.NextGaussian(_ss.GnssHorizontalWhiteNoiseM), _gnssRng.NextGaussian(_ss.GnssHorizontalWhiteNoiseM),
                    _gnssRng.NextGaussian(_ss.GnssVerticalWhiteNoiseM));
                var vNoise = new Vec3(_gnssRng.NextGaussian(_ss.GnssVelocityNoiseMps), _gnssRng.NextGaussian(_ss.GnssVelocityNoiseMps),
                    _gnssRng.NextGaussian(_ss.GnssVerticalVelocityNoiseMps));
                s = new GnssSample(Time, _p + _gnssErr + white + Faults.GnssOffset, _v + vNoise, GnssFixType.Fix3D, _ss.GnssSatellites,
                    System.Math.Max(0.5, 1.5 * _ss.GnssHorizontalErrorStdM), System.Math.Max(0.8, 1.5 * _ss.GnssVerticalErrorStdM),
                    System.Math.Max(0.1, 2 * _ss.GnssVelocityNoiseMps));
            }
            _gnssQueue.Enqueue(s);
        }
        while (_gnssQueue.Count > 0 && _gnssQueue.Peek().Time + _ss.GnssLatencyS <= Time + 1e-9)
            _pendingGnss = _gnssQueue.Dequeue();
    }

    /// <summary>
    /// Returns the newest IMU sample plus any baro / GNSS / mag sample that became available since the previous call.
    /// </summary>
    public SensorFrame ReadSensors()
    {
        var b = _battery.State;
        var frame = new SensorFrame
        {
            Imu = _imu,
            Baro = _pendingBaro,
            Gnss = _pendingGnss,
            Mag = _pendingMag,
            Battery = new BatterySample(Time, b.Voltage + _batRng.NextGaussian(_ss.BatteryVoltageNoiseStdV),
                b.CurrentA + _batRng.NextGaussian(_ss.BatteryCurrentNoiseStdA), b.RemainingFraction),
            Gimbal = Gimbal,
            Camera = Camera.Status,
        };
        _pendingBaro = null;
        _pendingGnss = null;
        _pendingMag = null;
        return frame;
    }
}
