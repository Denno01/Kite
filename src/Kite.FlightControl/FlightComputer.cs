using Kite.Core;
using Kite.Core.Compliance;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.FlightControl.Control;
using Kite.FlightControl.Estimation;
using Kite.FlightControl.Supervisor;

namespace Kite.FlightControl;

/// <summary>
/// The Kite fly-by-wire. Composes the state estimator, the guidance/supervision layer (mode manager, failsafes,
/// objective validation, envelope protection, trajectory shaping) and the control cascade.
/// Priority of authority: pilot (RC) &gt; failsafes &gt; operator &gt; AI.
/// </summary>
public sealed class FlightComputer : IFlightComputer
{
    private readonly FlightControlConfig _cfg;
    private readonly OperationalLimits _lim;
    private readonly StateEstimator _estimator;
    private readonly PositionController _posCtl;
    private readonly AttitudeController _attCtl;
    private readonly RateController _rateCtl;
    private readonly ControlAllocator _alloc;
    private readonly GimbalController _gimbal;
    private readonly EnvelopeProtection _env;
    private readonly TrajectoryShaper _shaper;
    private readonly ObjectiveValidator _validator;
    private readonly LandDetector _landDet = new();
    private readonly WindEstimator _wind;
    private readonly int _outerDecimation;
    private readonly OperatorRegistration? _registration;
    private readonly string? _registrationError;

    private long _step;
    private double _lastStepTime = double.NaN, _lastOuterTime = double.NaN, _time;
    private FlightMode _mode = FlightMode.Idle;
    private bool _armed;
    private VehicleState _s;
    private EstimatorStatus _est;
    private BatterySample _battery;
    private GimbalState _gimbalState;

    private AttitudeThrustSetpoint _attSp = new(Quat.Identity, 0, 0);
    private PositionReference _ref;
    private bool _shaperValid;
    private MotorOutputs _motors;
    private GimbalCommand _gimbalCmd;
    private bool _allocSaturated;

    // RC
    private RcInput _rc, _rcPrev;
    private bool _rcPrevValid, _rcOk, _rcEverOk;
    private double _rcLastNewFrame = double.NegativeInfinity, _rcLastSenderTime = double.NaN;

    // laptop link
    private double _lastLaptopMsg = double.NegativeInfinity;
    private bool _laptopOk;
    private double _linkLossHoldStart = double.NaN;
    // who asked for the current landing / return: the operator or the AI (abortable) or a failsafe / the pilot (not)
    private bool _landCommanded, _rthCommanded;

    /// <summary>An aborted landing holds at least this high above the ground (m): out of ground effect, above heads.</summary>
    public const double AbortLandingMinHeightM = 3.0;

    /// <summary>Failsafes that require the drone to come down or come home: while any is active a landing cannot be aborted.</summary>
    // critical battery countdown (NaN = none), last-reserve landing, drain rate for the advance estimate
    private double _critLandAt = double.NaN;
    private bool _reserveHandled;
    private double _drainRate = double.NaN, _drainRem = double.NaN, _drainT = double.NaN, _lastCountdownWarn = double.PositiveInfinity;
    private double _batReserveSince = double.NaN;

    private const FailsafeFlags RequiresLanding = FailsafeFlags.BatteryReserve | FailsafeFlags.RcLinkLost | FailsafeFlags.BatteryLow | FailsafeFlags.BatteryCritical
        | FailsafeFlags.GnssLost | FailsafeFlags.EstimatorFailure | FailsafeFlags.AttitudeUpset;
    private bool _linkLossReturnDone;

    // failsafes
    private FailsafeFlags _fs;
    private bool _batteryLowHandled, _batteryCriticalHandled, _breachHandled;
    private double _batLowSince = double.NaN, _batCritSince = double.NaN, _trackErrSince = double.NaN, _upsetSince = double.NaN, _terminatedQuietSince = double.NaN;

    // mode data
    private Vec3 _holdTarget;
    private double _holdYaw;
    private double _idleArmedSince;
    private double _autoDisarmDelay;
    private double _rthAltitude;
    private bool _rthClimbing;
    private List<Vec2> _rthPath = new();
    private int _rthIndex;
    private Vec2 _landXY;
    /// <summary>How far the landing spot may stay from the drone when the wind pushes it away (m).</summary>
    private const double LandSpotDriftM = 5.0;
    /// <summary>A normal landing that has not descended 0.5 m in this time becomes a forced landing (s).</summary>
    private const double LandStallS = 6.0;
    private double _landProgressZ, _landProgressSince, _driftBrakeUntil;
    private bool _manualHHold = true, _manualVHold = true, _manualYawHold = true;
    private double _altHoldZ;
    private double _manualAltYaw;

    // objectives
    private ConstrainedTarget? _active;
    private double _activeExpiry;
    private ObjectiveVerdict? _lastVerdict;
    private bool _lowSpeed;
    private readonly Dictionary<MessageSource, uint> _lastCommandSeq = new();
    private readonly Dictionary<MessageSource, uint> _lastCameraSeq = new();
    private bool _operatorZoom;
    private readonly Payload.CameraController _camera;

    // telemetry and events
    private Telemetry _telemetry = new();
    private double _nextTelemetry;
    private readonly List<FlightEvent> _events = new();
    private readonly Dictionary<string, double> _eventLast = new();
    private string[] _preArm = [];
    private string? _status;

    public FlightComputer(FlightControlConfig config)
    {
        _cfg = config;
        _lim = config.Limits.AtSite(config.Site);
        _estimator = new StateEstimator(config.Estimator, config.BaseRateHz);
        _posCtl = new PositionController(config.Gains, config.Model, config.Limits);
        _attCtl = new AttitudeController(config.Gains, config.Limits);
        _rateCtl = new RateController(config.Gains, config.Model, config.BaseRateHz);
        _alloc = new ControlAllocator(config.Model);
        _gimbal = new GimbalController(config.Camera);
        _camera = new Payload.CameraController(config.Camera);
        _env = new EnvelopeProtection(config.Limits, config.Site);
        _shaper = new TrajectoryShaper(config.Limits);
        _validator = new ObjectiveValidator(config.Limits);
        _wind = new WindEstimator(config.Model);
        _outerDecimation = System.Math.Max(1, (int)System.Math.Round(config.BaseRateHz / config.OuterRateHz));
        if (config.OperatorRegistration is not null)
            Core.Compliance.OperatorRegistration.TryParse(config.OperatorRegistration, out _registration, out _registrationError);
        else _registrationError = "operator registration not configured";
        _gimbal.SetNeutral();
    }

    public FlightControlConfig Config => _cfg;
    public double BaseRateHz => _cfg.BaseRateHz;
    public Telemetry Telemetry => _telemetry;
    public VehicleState EstimatedState => _s;
    public FlightMode Mode => _mode;
    public ConstrainedTarget? ActiveObjective => _active;
    public bool Armed => _armed;
    public PositionReference CurrentReference => _ref;
    public EnvelopeProtection Envelope => _env;
    public FailsafeFlags Failsafes => _fs;
    public bool Landed => _landDet.Landed;
    /// <summary>On-board wind estimate (NED m/s, towards). Zero until <see cref="WindEstimateValid"/>.</summary>
    public Vec3 WindEstimate => _wind.Valid ? _wind.Wind : Vec3.Zero;
    public bool WindEstimateValid => _wind.Valid;
    /// <summary>Remaining return-home waypoints (for visualisation).</summary>
    public IReadOnlyList<Vec2> ReturnPath => _rthPath.Skip(_rthIndex).ToList();

    /// <summary>
    /// DEBUG/VALIDATION ONLY: when set, replaces the estimator output with this state (e.g. simulator ground truth)
    /// so controller behaviour can be separated from estimation errors. Must be null in real flight.
    /// </summary>
    public VehicleState? ExternalStateOverride { get; set; }

    public int DrainEvents(List<FlightEvent> sink)
    {
        int n = _events.Count;
        sink.AddRange(_events);
        _events.Clear();
        return n;
    }

    // =================================================================================================================
    // Base-rate step
    // =================================================================================================================

    public FlightOutputs Step(double time, in SensorFrame sensors, in RcInput rc)
    {
        double dt = double.IsNaN(_lastStepTime) ? 1.0 / _cfg.BaseRateHz : MathUtil.Clamp(time - _lastStepTime, 1e-4, 0.05);
        _lastStepTime = time;
        _time = time;

        _estimator.LandedHint = !_armed || (_mode == FlightMode.Idle && _landDet.Landed);
        _estimator.Update(time, sensors);
        if (ExternalStateOverride is VehicleState truth)
        {
            _s = truth;
            _est = EstimatorStatus.Perfect;
        }
        else
        {
            _s = _estimator.State;
            _est = _estimator.Status;
        }
        _battery = sensors.Battery;
        _gimbalState = sensors.Gimbal;
        _camera.OnStatus(sensors.Camera);
        // frame offsets are angles within the field of view: the gimbal needs the zoom to place the subject right
        _gimbal.ZoomRatio = _camera.Status?.ZoomRatio ?? 1;
        _rc = rc;
        // A kill frame can arrive between guidance ticks. Latch it before producing any outputs.
        if (rc.Valid && rc.KillSwitch && _armed) Terminate("pilot kill switch");

        if (_step % _outerDecimation == 0)
        {
            double odt = double.IsNaN(_lastOuterTime) ? 1.0 / _cfg.OuterRateHz : MathUtil.Clamp(time - _lastOuterTime, 1e-3, 0.2);
            _lastOuterTime = time;
            GuidanceTick(time, odt);
        }
        _step++;

        // ---- inner loops ------------------------------------------------------------------------------------
        if (!_armed || _mode == FlightMode.Terminated)
        {
            _motors = MotorOutputs.Off;
            _rateCtl.Reset();
        }
        else if (_mode == FlightMode.Idle)
        {
            _motors = MotorOutputs.Uniform(_cfg.Model.IdleCommand);
            _rateCtl.Reset();
        }
        else
        {
            var rateSp = _attCtl.Update(_attSp.Attitude, _s.Attitude, _attSp.YawRateFeedForward);
            var torque = _rateCtl.Update(rateSp, _s.AngularRate, dt, _landDet.Landed || _allocSaturated);
            _motors = _alloc.Allocate(torque, _attSp.ThrustN, _cfg.Model.IdleCommand, out var res);
            _allocSaturated = res.Saturated;
        }

        if (time >= _nextTelemetry)
        {
            _nextTelemetry = time + 1.0 / _cfg.TelemetryRateHz;
            BuildTelemetry();
        }
        return new FlightOutputs(_motors, _gimbalCmd, _armed && _mode != FlightMode.Terminated, _camera.TakePending());
    }

    // =================================================================================================================
    // Guidance tick
    // =================================================================================================================

    private void GuidanceTick(double t, double dt)
    {
        UpdateLinks(t);
        _lowSpeed = _rcOk && _rc.LowSpeedSwitch;

        _env.ExpireBystanders(t);

        bool descending = _mode is FlightMode.Land or FlightMode.EmergencyLand or FlightMode.Terminated
                          || (_mode == FlightMode.Manual && _rc.Throttle < -0.5) || (_mode == FlightMode.ManualAltitude && _rc.Throttle < -0.5);
        _landDet.Update(t, _s, _attSp.ThrustN, _posCtl.HoverThrustEstimateN, descending, _armed && _mode != FlightMode.Terminated);

        HandleArming(t);
        _wind.Update(t, _s, _attSp.ThrustN, dt, _armed && !_landDet.Landed && _mode is not (FlightMode.Idle or FlightMode.Terminated), _est.HorizontalPositionValid);
        if (!_armed && _mode != FlightMode.Terminated)
        {
            if (_mode != FlightMode.Idle) SetMode(FlightMode.Idle, "disarmed");
            _preArm = PreArmChecks().ToArray();
            _attSp = new AttitudeThrustSetpoint(Quat.FromYaw(_s.Yaw), 0, 0);
            UpdateGimbal(dt);
            Remember();
            return;
        }

        if (_mode == FlightMode.Terminated)
        {
            bool quiet = _s.AltitudeAgl < 1.0 && _s.Velocity.Length < 0.5;
            if (quiet) { if (double.IsNaN(_terminatedQuietSince)) _terminatedQuietSince = t; }
            else _terminatedQuietSince = double.NaN;
            if ((!double.IsNaN(_terminatedQuietSince) && t - _terminatedQuietSince > 1.0) || (_rcOk && !_rc.ArmSwitch))
            {
                _armed = false;
                SetMode(FlightMode.Idle, "terminated vehicle at rest");
            }
            Remember();
            return;
        }

        _preArm = [];
        if (_landDet.Landed && _mode is not (FlightMode.Idle or FlightMode.Takeoff) && !(_mode == FlightMode.Manual && _rc.Throttle > 0.3))
        {
            SetMode(FlightMode.Idle, "landed");
            _autoDisarmDelay = 2.0;
            _idleArmedSince = t;
        }

        if (!_landDet.Landed || _mode is not FlightMode.Idle)
            EvaluateFailsafes(t);
        HandlePilot();
        RunMode(t, dt);
        UpdateGimbal(dt);
        Remember();
    }

    private void Remember()
    {
        _rcPrev = _rc;
        _rcPrevValid = _rcOk;
    }

    private void UpdateLinks(double t)
    {
        if (_rc.Valid && _rc.Time != _rcLastSenderTime)
        {
            _rcLastSenderTime = _rc.Time;
            _rcLastNewFrame = t;
        }
        bool rcOk = _rc.Valid && t - _rcLastNewFrame <= _lim.RcLinkTimeout;
        if (rcOk != _rcOk && _rcEverOk) Event(rcOk ? EventSeverity.Notice : EventSeverity.Critical, "link", rcOk ? "RC link restored" : "RC link LOST");
        _rcOk = rcOk;
        _rcEverOk |= rcOk;

        bool laptopOk = t - _lastLaptopMsg <= _lim.LaptopLinkTimeout;
        if (laptopOk != _laptopOk && !double.IsNegativeInfinity(_lastLaptopMsg))
            Event(laptopOk ? EventSeverity.Notice : EventSeverity.Warning, "link", laptopOk ? "laptop link restored" : "laptop link lost");
        _laptopOk = laptopOk;
    }

    private void HandleArming(double t)
    {
        bool armEdge = _rcOk && _rcPrevValid && _rc.ArmSwitch && !_rcPrev.ArmSwitch;
        if (!_armed && _mode != FlightMode.Terminated && armEdge) TryArm(t, "RC arm switch");
        if (_armed && _mode != FlightMode.Terminated && _rcOk && !_rc.ArmSwitch && _rcPrevValid && _rcPrev.ArmSwitch)
        {
            if (_landDet.Landed) Disarm("RC arm switch off");
            else Event(EventSeverity.Warning, "arming", "disarm refused in flight (use the kill switch to stop the motors)");
        }
        if (_armed && _mode == FlightMode.Idle && _landDet.Landed && t - _idleArmedSince > _autoDisarmDelay)
            Disarm("auto-disarm");
    }

    private bool TryArm(double t, string source)
    {
        var fails = PreArmChecks().ToList();
        if (fails.Count > 0)
        {
            Event(EventSeverity.Warning, "arming", $"arming refused ({source}): {string.Join("; ", fails)}");
            return false;
        }
        _armed = true;
        _estimator.OnArm();
        _landDet.Force(true);
        _posCtl.Reset();
        _rateCtl.Reset();
        _idleArmedSince = t;
        _autoDisarmDelay = _cfg.AutoDisarmDelayS;
        _batteryLowHandled = _batteryCriticalHandled = _reserveHandled = false;
        _critLandAt = double.NaN;
        SetMode(FlightMode.Idle, $"armed ({source})");
        Event(EventSeverity.Notice, "arming", $"ARMED by {source}");
        return true;
    }

    private void Disarm(string reason)
    {
        _armed = false;
        SetMode(FlightMode.Idle, reason);
        Event(EventSeverity.Notice, "arming", $"DISARMED: {reason}");
    }

    private void Terminate(string reason)
    {
        _armed = false;
        _terminatedQuietSince = double.NaN;
        SetMode(FlightMode.Terminated, reason, EventSeverity.Critical);
    }

    /// <summary>Reasons the vehicle may not arm right now (empty = ready).</summary>
    public IEnumerable<string> PreArmChecks()
    {
        if (!_est.AttitudeValid) yield return "attitude not aligned";
        else if (_s.Attitude.TiltAngle > _lim.MaxArmTiltDeg * MathUtil.Deg2Rad)
            yield return $"vehicle not level ({_s.Attitude.TiltAngle * MathUtil.Rad2Deg:F0} deg, max {_lim.MaxArmTiltDeg:F0})";
        if (!_est.HorizontalPositionValid || !_est.VerticalPositionValid) yield return "no position estimate";
        if (!_est.GnssHealthy) yield return "GNSS not healthy";
        if (_battery.RemainingFraction < _lim.BatteryLowFraction + 0.1) yield return "battery too low";
        if (!_rcOk) yield return "RC link not available";
        if (_rc.KillSwitch || _mode == FlightMode.Terminated) yield return "kill switch active or termination pending";
        if (!(_rc.MaxStickDeflection <= 0.05)) yield return "centre the sticks before arming";
        if (!double.IsFinite(_lim.EffectiveCeilingAgl) || _lim.EffectiveCeilingAgl < _lim.MinShotAltitudeAgl)
            yield return "site ceiling leaves no flight margin";
        var fence = _cfg.Site.Geofence.Evaluate(Vec3.Zero);
        if (fence.KeepInMargin < 0) yield return "home outside the geofence";
        if (fence.NoFlyMargin < 0) yield return "home inside a no-fly zone";
        if ((_cfg.Site.PilotPosition.Horizontal).Length > _lim.MaxDistanceFromPilot) yield return "pilot too far from home";
        if (_cfg.RequireOperatorRegistration && _registration is null) yield return "operator registration invalid: " + _registrationError;
        if (_cfg.Model.MassKg >= 25) yield return "MTOM must be below 25 kg";
    }

    // =================================================================================================================
    // Failsafes and pilot authority
    // =================================================================================================================

    private bool Airborne => !_landDet.Landed;

    /// <summary>Failsafes that forbid starting or resuming a shot while they are active.</summary>
    private const FailsafeFlags BlockingShot = FailsafeFlags.BatteryReserve | FailsafeFlags.RcLinkLost | FailsafeFlags.BatteryLow | FailsafeFlags.BatteryCritical
        | FailsafeFlags.GeofenceBreach | FailsafeFlags.PilotDistanceExceeded | FailsafeFlags.AltitudeCeilingBreach | FailsafeFlags.GnssLost
        | FailsafeFlags.EstimatorFailure | FailsafeFlags.PositionTrackingLost | FailsafeFlags.AttitudeUpset;

    private void EvaluateFailsafes(double t)
    {
        var fs = FailsafeFlags.None;
        if (!_rcOk) fs |= FailsafeFlags.RcLinkLost;
        if (!_laptopOk) fs |= FailsafeFlags.LaptopLinkLost;
        if (!_est.HorizontalPositionValid) fs |= FailsafeFlags.GnssLost;
        if (!_est.AttitudeValid) fs |= FailsafeFlags.EstimatorFailure;
        if (_est.HorizontalPositionValid) fs |= _env.BreachFlags(_s.Position);

        double rem = _battery.RemainingFraction;
        _batLowSince = rem < _lim.BatteryLowFraction ? (double.IsNaN(_batLowSince) ? t : _batLowSince) : double.NaN;
        _batCritSince = rem < _lim.BatteryCriticalFraction ? (double.IsNaN(_batCritSince) ? t : _batCritSince) : double.NaN;
        if (!double.IsNaN(_batLowSince) && t - _batLowSince > 2) fs |= FailsafeFlags.BatteryLow;
        if (!double.IsNaN(_batCritSince) && t - _batCritSince > 2) fs |= FailsafeFlags.BatteryCritical;
        _batReserveSince = rem < _lim.BatteryReserveFraction ? (double.IsNaN(_batReserveSince) ? t : _batReserveSince) : double.NaN;
        if (!double.IsNaN(_batReserveSince) && t - _batReserveSince > 2) fs |= FailsafeFlags.BatteryReserve;
        UpdateDrainRate(t, rem);

        bool shaped = _shaperValid && _mode is FlightMode.Shot or FlightMode.Hold or FlightMode.ReturnHome;
        if (shaped && (_ref.Position - _s.Position).Length > _lim.TrackingLossDistance)
        {
            if (double.IsNaN(_trackErrSince)) _trackErrSince = t;
            if (t - _trackErrSince > _lim.TrackingLossTime) fs |= FailsafeFlags.PositionTrackingLost;
        }
        else _trackErrSince = double.NaN;

        if (Airborne && _s.Attitude.TiltAngle > 60 * MathUtil.Deg2Rad)
        {
            if (double.IsNaN(_upsetSince)) _upsetSince = t;
            if (t - _upsetSince > 0.5) fs |= FailsafeFlags.AttitudeUpset;
        }
        else _upsetSince = double.NaN;

        if (_mode == FlightMode.Shot && _active is not null && t > _activeExpiry) fs |= FailsafeFlags.ObjectiveTimeout;
        if (_mode == FlightMode.Shot && _active is null && (_fs & FailsafeFlags.ObjectiveTimeout) != 0) fs |= FailsafeFlags.ObjectiveTimeout;

        var raised = fs & ~_fs;
        var cleared = _fs & ~fs;
        _fs = fs;
        foreach (FailsafeFlags f in Enum.GetValues<FailsafeFlags>())
        {
            if (f == FailsafeFlags.None) continue;
            if ((raised & f) != 0 && f != FailsafeFlags.LaptopLinkLost && f != FailsafeFlags.RcLinkLost)
                Event(f is FailsafeFlags.AttitudeUpset or FailsafeFlags.BatteryCritical ? EventSeverity.Critical : EventSeverity.Warning, "failsafe", $"{f} raised");
            if ((cleared & f) != 0 && f != FailsafeFlags.LaptopLinkLost && f != FailsafeFlags.RcLinkLost)
                Event(EventSeverity.Info, "failsafe", $"{f} cleared");
        }

        if (!Airborne && _mode is FlightMode.Idle) return;

        bool hasPos = _est.HorizontalPositionValid;

        // 1. RC loss: the pilot can no longer intervene -> come home (or land in place without position)
        if ((fs & FailsafeFlags.RcLinkLost) != 0 && _mode is FlightMode.Manual or FlightMode.ManualAltitude or FlightMode.Hold or FlightMode.Shot or FlightMode.Takeoff)
        {
            if (hasPos) SetMode(FlightMode.ReturnHome, "RC link lost", EventSeverity.Critical);
            else SetMode(FlightMode.EmergencyLand, "RC link lost without position", EventSeverity.Critical);
        }

        // 2. GNSS loss: degrade modes that need a position
        if (!hasPos && _mode is FlightMode.Takeoff or FlightMode.Hold or FlightMode.Shot or FlightMode.Manual or FlightMode.ReturnHome or FlightMode.Land)
        {
            if (_rcOk) SetMode(FlightMode.ManualAltitude, "GNSS lost: pilot flies with altitude hold", EventSeverity.Critical);
            else SetMode(FlightMode.EmergencyLand, "GNSS lost and no RC", EventSeverity.Critical);
        }

        // 3. battery
        if ((fs & FailsafeFlags.BatteryReserve) != 0 && !_reserveHandled)
        {
            // last reserve: no countdown, whatever happened before (the pilot can still override)
            _reserveHandled = _batteryCriticalHandled = _batteryLowHandled = true;
            _critLandAt = double.NaN;
            if (Airborne && _mode is not (FlightMode.Land or FlightMode.EmergencyLand))
                SetMode(FlightMode.EmergencyLand, "battery reserve reached: landing in place now", EventSeverity.Critical);
        }
        else if ((fs & FailsafeFlags.BatteryCritical) != 0 && !_batteryCriticalHandled)
        {
            _batteryCriticalHandled = true;
            _batteryLowHandled = true;
            if (Airborne && _mode is not (FlightMode.Land or FlightMode.EmergencyLand))
            {
                // a countdown only makes sense if the pilot can take over and the drone can hold its position
                if (_lim.BatteryCriticalGraceS > 0 && _rcOk && hasPos)
                {
                    SetMode(FlightMode.Hold, $"battery critical: forced landing in {_lim.BatteryCriticalGraceS:F0} s; pilot, take over to land elsewhere", EventSeverity.Critical);
                    _critLandAt = t + _lim.BatteryCriticalGraceS;
                }
                else SetMode(FlightMode.EmergencyLand, "battery critical: landing now", EventSeverity.Critical);
            }
        }
        else if ((fs & FailsafeFlags.BatteryLow) != 0 && !_batteryLowHandled)
        {
            _batteryLowHandled = true;
            if (_mode is not (FlightMode.ReturnHome or FlightMode.Land or FlightMode.EmergencyLand) && hasPos)
                SetMode(FlightMode.ReturnHome, "battery low: returning home", EventSeverity.Warning);
        }
        if (!double.IsNaN(_critLandAt))
        {
            // the countdown ends early when the pilot takes over (Manual, return switch) or a landing starts
            if (_mode != FlightMode.Hold)
            {
                if (_mode is FlightMode.Manual or FlightMode.ManualAltitude or FlightMode.ReturnHome)
                    Event(EventSeverity.Warning, "failsafe", $"pilot took over the battery-critical landing ({_mode}); the drone lands by itself at {_lim.BatteryReserveFraction * 100:F0} %");
                _critLandAt = double.NaN;
            }
            else if (t >= _critLandAt)
            {
                _critLandAt = double.NaN;
                SetMode(FlightMode.EmergencyLand, "battery critical: countdown over, landing in place", EventSeverity.Critical);
            }
        }
        if (ForcedLandingInS is double eta)
        {
            // one warning when the estimate crosses 60 s and one at 30 s (a single one if both are crossed at once)
            if (double.IsNaN(_critLandAt) && new[] { 60.0, 30.0 }.Any(mark => eta <= mark && _lastCountdownWarn > mark))
                Event(EventSeverity.Warning, "battery", $"forced landing in about {System.Math.Ceiling(eta / 5) * 5:F0} s: choose a landing spot");
            _lastCountdownWarn = eta;
        }
        else _lastCountdownWarn = double.PositiveInfinity;

        // 4. laptop link
        if ((fs & FailsafeFlags.LaptopLinkLost) != 0)
        {
            if (_mode == FlightMode.Shot)
            {
                SetMode(FlightMode.Hold, "laptop link lost: holding position", EventSeverity.Warning);
                _linkLossHoldStart = t;
            }
            else if (_mode == FlightMode.Hold && !double.IsNaN(_linkLossHoldStart) && !_linkLossReturnDone
                     && t - _linkLossHoldStart > _lim.LaptopLinkLossReturnDelay)
            {
                _linkLossReturnDone = true;
                SetMode(FlightMode.ReturnHome, "laptop link still lost: returning home", EventSeverity.Warning);
            }
        }
        else
        {
            _linkLossHoldStart = double.NaN;
            _linkLossReturnDone = false;
        }

        // 5. geofence / ceiling / VLOS breach
        var breach = fs & (FailsafeFlags.GeofenceBreach | FailsafeFlags.AltitudeCeilingBreach | FailsafeFlags.PilotDistanceExceeded);
        if (breach != 0 && hasPos)
        {
            if (!_breachHandled && _mode is FlightMode.Shot or FlightMode.Hold or FlightMode.Manual)
            {
                _breachHandled = true;
                SetMode(FlightMode.Hold, $"envelope breach ({breach}): returning inside", EventSeverity.Warning);
                var flags = ConstraintFlags.None;
                _holdTarget = _env.ProjectInside(_s.Position, 1.0, ref flags, Vec3.Zero.WithZ(-_lim.ReturnAltitudeAgl));
            }
        }
        else _breachHandled = false;

        // 6. tracking loss
        if ((fs & FailsafeFlags.PositionTrackingLost) != 0 && _mode == FlightMode.Shot)
            SetMode(FlightMode.Hold, "cannot follow the reference (wind?)", EventSeverity.Warning);
    }

    private void HandlePilot()
    {
        if (!_rcOk || !_armed) return;
        var sw = _rc.ModeSwitch;
        bool swChanged = _rcPrevValid && sw != _rcPrev.ModeSwitch;
        if (swChanged && Airborne)
        {
            if (sw == RcModeSwitch.Manual) EnterManual("pilot mode switch");
            else if (sw == RcModeSwitch.Hold && _mode != FlightMode.Hold) SetMode(FlightMode.Hold, "pilot mode switch");
        }
        if (_mode == FlightMode.Shot && sw != RcModeSwitch.Shot)
            SetMode(FlightMode.Hold, "AI authority removed by the pilot switch");

        if (_rc.ReturnSwitch && !(_rcPrevValid && _rcPrev.ReturnSwitch) && Airborne && _est.HorizontalPositionValid)
        {
            _rthCommanded = false;
            SetMode(FlightMode.ReturnHome, "pilot return switch");
        }

        bool automatic = _mode is FlightMode.Takeoff or FlightMode.Hold or FlightMode.Shot or FlightMode.ReturnHome or FlightMode.Land
                         || (_mode == FlightMode.EmergencyLand && _est.HorizontalPositionValid);
        if (_lim.PilotStickOverride && automatic && _rc.MaxStickDeflection > _lim.StickOverrideThreshold)
            EnterManual("pilot stick override");

        // manual take-off from the ground
        if (_mode == FlightMode.Idle && _landDet.Landed && sw == RcModeSwitch.Manual
            && _rcPrevValid && _rcPrev.Throttle <= 0.5 && _rc.Throttle > 0.5 && _est.HorizontalPositionValid)
        {
            ResetControllers();
            EnterManual("manual take-off");
        }
    }

    private void EnterManual(string reason)
    {
        if (_est.HorizontalPositionValid) SetMode(FlightMode.Manual, reason);
        else SetMode(FlightMode.ManualAltitude, reason);
    }

    private void ResetControllers()
    {
        _posCtl.Reset();
        _rateCtl.Reset();
        _shaper.Reset(_s);
        _shaperValid = true;
    }

    // =================================================================================================================
    // Modes
    // =================================================================================================================

    private Vec3 StoppingPoint()
    {
        var v = _shaperValid ? _shaper.Velocity : _s.Velocity;
        var p = _shaperValid ? _shaper.Position : _s.Position;
        double a = System.Math.Max(_lim.MaxHorizontalAccel * 0.6, 0.5);
        var stop = p + v.WithZ(0) * (v.HorizontalLength / (2 * a));
        var flags = ConstraintFlags.None;
        return _env.ProjectInside(stop, 1.0, ref flags, p);
    }

    private void SetMode(FlightMode mode, string reason, EventSeverity severity = EventSeverity.Notice)
    {
        if (mode == _mode && mode != FlightMode.Hold) return;
        var old = _mode;
        bool needsShaperReset = !_shaperValid || old is FlightMode.Idle or FlightMode.ManualAltitude or FlightMode.EmergencyLand or FlightMode.Terminated;

        // a return or a landing is a failsafe's (or the pilot's) unless a laptop command says otherwise right after
        if (mode == FlightMode.ReturnHome) _rthCommanded = false;
        if (mode == FlightMode.Land) _landCommanded = old == FlightMode.ReturnHome && _rthCommanded;

        switch (mode)
        {
            case FlightMode.Idle:
                _shaperValid = false;
                _active = null;
                _idleArmedSince = _time;
                break;
            case FlightMode.Takeoff:
                ResetControllers();
                break;
            case FlightMode.Hold:
                if (needsShaperReset) { _shaper.Reset(_s); _shaperValid = true; }
                _holdTarget = StoppingPoint();
                _holdYaw = _shaper.Yaw;
                break;
            case FlightMode.Shot:
                if (needsShaperReset) { _shaper.Reset(_s); _shaperValid = true; }
                _active = null;
                _holdTarget = StoppingPoint();
                _holdYaw = _shaper.Yaw;
                break;
            case FlightMode.Manual:
                if (needsShaperReset) { _shaper.Reset(_s); _shaperValid = true; }
                _manualHHold = _manualVHold = _manualYawHold = true;
                _holdTarget = StoppingPoint();
                _holdYaw = _shaper.Yaw;
                break;
            case FlightMode.ManualAltitude:
                _shaperValid = false;
                _altHoldZ = _s.Position.Z;
                _manualAltYaw = _s.Yaw;
                break;
            case FlightMode.ReturnHome:
                if (needsShaperReset) { _shaper.Reset(_s); _shaperValid = true; }
                _rthAltitude = _lim.ReturnAltitudeFor(_s.AltitudeAgl, _s.Position.HorizontalLength);
                _rthClimbing = _s.AltitudeAgl < _rthAltitude - 1.0;
                _holdTarget = StoppingPoint();
                _rthPath = PathPlanner.Plan(_holdTarget.Horizontal, Vec2.Zero, _rthAltitude, _env);
                _rthIndex = 0;
                if (_rthPath.Count == 0)
                {
                    SetMode(FlightMode.Hold, "no safe return path: holding for pilot", EventSeverity.Critical);
                    return;
                }
                _gimbal.SetNeutral();
                break;
            case FlightMode.Land:
            case FlightMode.EmergencyLand:
                if (_est.HorizontalPositionValid && needsShaperReset) { _shaper.Reset(_s); _shaperValid = true; }
                _landXY = (_shaperValid ? StoppingPoint() : _s.Position).Horizontal;
                _landProgressZ = _s.Position.Z;
                _landProgressSince = _time;
                _driftBrakeUntil = double.NaN;
                if (mode == FlightMode.EmergencyLand && !_est.HorizontalPositionValid) { _shaperValid = false; _altHoldZ = _s.Position.Z; }
                break;
            case FlightMode.Terminated:
                _shaperValid = false;
                _active = null;
                break;
        }
        if (old == FlightMode.Shot && mode != FlightMode.Shot) _active = null;
        _mode = mode;
        if (old != mode) Event(severity, "mode", $"{old} -> {mode}: {reason}");
        _status = reason;
    }

    private void RunMode(double t, double dt)
    {
        double speed = _env.SpeedLimit(_lowSpeed);
        var input = new ShaperInput
        {
            Target = _holdTarget,
            MaxHorizontalSpeed = speed,
            MaxClimbRate = _lim.MaxClimbRate,
            MaxDescentRate = _lim.MaxDescentRate,
            YawTarget = _holdYaw,
            ApplyEnvelope = true,
        };

        switch (_mode)
        {
            case FlightMode.Idle:
                _attSp = new AttitudeThrustSetpoint(Quat.FromYaw(_s.Yaw), 0, 0);
                if (_armed && !_landDet.Landed && _est.HorizontalPositionValid) SetMode(FlightMode.Hold, "airborne");
                return;

            case FlightMode.Takeoff:
                input.MaxClimbRate = _lim.TakeoffClimbRate;
                if (_s.AltitudeAgl >= -_holdTarget.Z - 0.3) SetMode(FlightMode.Hold, "take-off complete");
                break;

            case FlightMode.Hold:
                break;

            case FlightMode.Shot:
                input.FloorAgl = _lim.MinShotAltitudeAgl;
                if (_active is ConstrainedTarget a && t <= _activeExpiry)
                {
                    input.MaxHorizontalSpeed = System.Math.Min(speed, a.SpeedLimit);
                    if (a.VelocityOnly)
                    {
                        input.HorizontalVelocityOnly = true;
                        input.VerticalVelocityOnly = true;
                        input.FeedForward = a.Velocity;
                    }
                    else
                    {
                        input.Target = a.Position;
                        input.FeedForward = a.Velocity;
                    }
                    input.YawTarget = ResolveHeading(a.Heading);
                    _holdTarget = _shaper.Position;
                    _holdYaw = input.YawTarget;
                }
                else if (_active is not null)
                {
                    // objective expired: brake and hover, stay in Shot so the AI can resume
                    _active = null;
                    _holdTarget = StoppingPoint();
                    _holdYaw = _shaper.Yaw;
                    input.Target = _holdTarget;
                    input.YawTarget = _holdYaw;
                    Event(EventSeverity.Warning, "objective", "objective stream stopped: braking to a hover");
                }
                break;

            case FlightMode.Manual:
                RunManual(ref input, speed);
                break;

            case FlightMode.ManualAltitude:
                RunManualAltitude(dt);
                return;

            case FlightMode.ReturnHome:
                RunReturnHome(ref input, speed);
                break;

            case FlightMode.Land:
            case FlightMode.EmergencyLand:
                // GNSS lost during a forced landing: keep descending level, without a position
                if (_shaperValid && !_est.HorizontalPositionValid) { _shaperValid = false; _altHoldZ = _s.Position.Z; }
                if (!_shaperValid)
                {
                    double vl = LandingRate(_s.AltitudeAgl);
                    _attSp = _posCtl.UpdateAltitudeOnly(0, 0, _s.Yaw, 0, _s.Position.Z, vl, false, _s, dt);
                    return;
                }
                // The descent never waits for the horizontal position: the shaper leashes vertical and horizontal lag
                // separately, and the vertical axis has thrust priority in the position controller.
                input.VerticalVelocityOnly = true;
                input.FeedForward = new Vec3(0, 0, LandingRate(System.Math.Min(-_shaper.Position.Z, _s.AltitudeAgl)));
                input.ApplyEnvelope = false;
                if (_mode == FlightMode.Land)
                {
                    // hold the landing spot, but if the wind pushes the drone away let the spot follow it (at most
                    // LandSpotDriftM upwind) so it never flies a long way back low over the ground
                    var off = _landXY - _s.Position.Horizontal;
                    if (off.Length > LandSpotDriftM) _landXY = _s.Position.Horizontal + off * (LandSpotDriftM / off.Length);
                    _shaper.KeepNear(_s, LandSpotDriftM);
                    input.Target = _landXY.ToVec3(0);

                    if (_s.Position.Z >= _landProgressZ + 0.5) { _landProgressZ = _s.Position.Z; _landProgressSince = t; }
                    else if (t - _landProgressSince > LandStallS && _s.AltitudeAgl > 1.0)
                    {
                        SetMode(FlightMode.EmergencyLand, $"landing not descending for {LandStallS:F0} s: forced landing", EventSeverity.Critical);
                        return;
                    }
                }
                else
                {
                    // forced landing: brake against the drift (zero ground speed) but never fly back to a spot
                    input.HorizontalVelocityOnly = true;
                    _shaper.KeepNear(_s, 0);
                }
                break;

            case FlightMode.Terminated:
                return;
        }

        if (!_shaperValid) { _shaper.Reset(_s); _shaperValid = true; }
        _ref = _shaper.Update(input, _s, _env, dt);
        _attSp = _posCtl.Update(_ref, _s, dt, holding: _mode == FlightMode.Hold);
    }

    private double LandingRate(double height)
    {
        // Leave vertical authority for gust rejection. Near touchdown, give the horizontal
        // controller time to brake drift without ever suspending an emergency descent.
        double fast = 0.85 * _lim.MaxDescentRate;
        double rate = height > _lim.LandingSlowdownAltitude ? fast : System.Math.Min(fast, _lim.LandingSpeed);
        if (!_est.HorizontalPositionValid) return rate;

        // Slow for lateral drift until the reference reaches the pad.
        if (height > 0 && height < 2.5)
        {
            rate *= MathUtil.Clamp(1 - (_s.GroundSpeed - 1.5) * 0.6, 0.15, 1);
            // Only a normal landing can briefly pause the descent to ride out a late gust.
            // Keep the pause below the stall timeout and never extend it on subsequent gusts.
            if (_mode == FlightMode.Land && height < 1.5 && (_fs & RequiresLanding) == 0
                && (_s.GroundSpeed > 2 || (_s.GroundSpeed > 1 && _time < _driftBrakeUntil)))
            {
                if (double.IsNaN(_driftBrakeUntil)) _driftBrakeUntil = _time + 4;
                if (_time < _driftBrakeUntil) return 0;
            }
        }
        if (_s.GroundSpeed > _lim.MaxHorizontalSpeed * 0.9 && height > 0)
        {
            rate = System.Math.Min(rate, 0.1);
            Event(EventSeverity.Critical, "landing", "excessive drift: braking, landing point may move", rateKey: "landing-drift");
        }
        return rate;
    }

    private void RunManual(ref ShaperInput input, double speed)
    {
        const double db = 0.05;
        double vmax = System.Math.Min(_lim.ManualMaxHorizontalSpeed, speed);
        double fwd = MathUtil.Expo(MathUtil.Deadband(_rc.Pitch, db), 0.3) * vmax;
        double right = MathUtil.Expo(MathUtil.Deadband(_rc.Roll, db), 0.3) * vmax;
        double thr = MathUtil.Deadband(_rc.Throttle, db);
        double yawStick = MathUtil.Deadband(_rc.Yaw, db);
        double yaw = _shaper.Yaw;
        double c = System.Math.Cos(yaw), s = System.Math.Sin(yaw);
        var vH = new Vec2(c * fwd - s * right, s * fwd + c * right);
        double vz = thr > 0 ? -thr * _lim.MaxClimbRate : -thr * _lim.MaxDescentRate;

        if (vH.Length > 0.01) { input.HorizontalVelocityOnly = true; _manualHHold = false; }
        else if (!_manualHHold) { _manualHHold = true; _holdTarget = StoppingPoint().WithZ(_holdTarget.Z); }

        if (System.Math.Abs(vz) > 0.01) { input.VerticalVelocityOnly = true; _manualVHold = false; }
        else if (!_manualVHold) { _manualVHold = true; _holdTarget = _holdTarget.WithZ(System.Math.Min(_shaper.Position.Z, -0.5)); }

        input.FeedForward = new Vec3(vH.X, vH.Y, vz);
        input.Target = _holdTarget;
        input.MaxHorizontalSpeed = vmax;
        if (System.Math.Abs(yawStick) > 0) { input.YawRateCommand = yawStick * _lim.MaxYawRateRad; _manualYawHold = false; }
        else if (!_manualYawHold) { _manualYawHold = true; _holdYaw = _shaper.Yaw; }
        input.YawTarget = _holdYaw;
    }

    private void RunManualAltitude(double dt)
    {
        const double maxAngle = 25 * MathUtil.Deg2Rad;
        double roll = MathUtil.Deadband(_rc.Roll, 0.05) * maxAngle;
        double pitch = -MathUtil.Deadband(_rc.Pitch, 0.05) * maxAngle;
        double yawRate = MathUtil.Deadband(_rc.Yaw, 0.05) * _lim.MaxYawRateRad;
        double thr = MathUtil.Deadband(_rc.Throttle, 0.05);
        if (!_rcOk) { roll = pitch = yawRate = 0; thr = 0; }
        _manualAltYaw = MathUtil.WrapPi(_manualAltYaw + yawRate * dt);
        double vz = thr > 0 ? -thr * _lim.MaxClimbRate : -thr * _lim.MaxDescentRate;
        bool hold = System.Math.Abs(thr) < 1e-6;
        if (!hold) _altHoldZ = _s.Position.Z;
        double ceilingZ = -_lim.EffectiveCeilingAgl;
        if (_s.Position.Z < ceilingZ && vz < 0) { vz = 0; hold = true; _altHoldZ = ceilingZ; }
        _attSp = _posCtl.UpdateAltitudeOnly(roll, pitch, _manualAltYaw, yawRate, _altHoldZ, hold ? 0 : vz, hold, _s, dt);
    }

    private void RunReturnHome(ref ShaperInput input, double speed)
    {
        input.MaxHorizontalSpeed = System.Math.Min(_lim.ReturnSpeed, speed);
        if (_rthClimbing)
        {
            input.Target = _holdTarget.WithZ(-_rthAltitude);
            input.YawTarget = _holdYaw;
            if (_s.AltitudeAgl >= _rthAltitude - 1.0) _rthClimbing = false;
            return;
        }
        var wp = _rthIndex < _rthPath.Count ? _rthPath[_rthIndex] : Vec2.Zero;
        double dist = (wp - _s.Position.Horizontal).Length;
        if (dist < 3.0 && _rthIndex < _rthPath.Count - 1) _rthIndex++;
        input.Target = wp.ToVec3(-_rthAltitude);
        if (dist > 5.0) _holdYaw = Frames.BearingTo(_s.Position, wp.ToVec3(0));
        input.YawTarget = _holdYaw;
        if (_rthIndex >= _rthPath.Count - 1 && _s.Position.HorizontalLength < 1.5 && _s.Velocity.HorizontalLength < 0.5)
            SetMode(FlightMode.Land, "above home: landing");
    }

    private double ResolveHeading(HeadingTarget? h)
    {
        if (h is null) return _holdYaw;
        switch (h.Mode)
        {
            case HeadingMode.Absolute: return MathUtil.WrapPi(h.YawRad);
            case HeadingMode.LookAt:
                return (h.LookAt - _s.Position).HorizontalLength > 1.0 ? Frames.BearingTo(_s.Position, h.LookAt) : _holdYaw;
            case HeadingMode.AlongVelocity:
                var v = _shaper.Velocity;
                return v.HorizontalLength > 1.0 ? System.Math.Atan2(v.Y, v.X) : _holdYaw;
            default: return _holdYaw;
        }
    }

    private void UpdateGimbal(double dt)
    {
        GimbalTarget? target = _mode == FlightMode.Shot && _active?.Gimbal is GimbalTarget g ? g : null;
        _gimbalCmd = _gimbal.Update(target, _s, dt, out _);
    }

    // =================================================================================================================
    // Laptop messages
    // =================================================================================================================

    public ObjectiveVerdict OnObjective(ObjectiveMessage message, double receivedAt)
    {
        var src = message?.Header.Source ?? MessageSource.Ai;
        uint seq = message?.Header.Sequence ?? 0;
        var rr = _validator.Check(message, receivedAt, out double ttl, out string? detail);
        if (rr != RejectReason.RateLimited && rr != RejectReason.Malformed) _lastLaptopMsg = receivedAt;
        if (rr != RejectReason.None) return Reject(src, seq, rr, detail, receivedAt);
        if (_mode != FlightMode.Shot) return Reject(src, seq, RejectReason.WrongMode, $"objectives are only executed in Shot mode (now {_mode})", receivedAt);
        if (!_rcOk || _rc.ModeSwitch != RcModeSwitch.Shot) return Reject(src, seq, RejectReason.NotAuthorized, "pilot has not enabled AI authority", receivedAt);
        if (!_est.HorizontalPositionValid) return Reject(src, seq, RejectReason.Unsafe, "no position estimate", receivedAt);

        var ct = _env.Constrain(message!.Objective, _s, _lowSpeed, receivedAt);
        _active = ct;
        _activeExpiry = receivedAt + ttl;
        var kind = ct.Constraints == ConstraintFlags.None ? VerdictKind.Accepted : VerdictKind.Modified;
        var v = new ObjectiveVerdict(receivedAt, src, seq, kind, ct.Constraints, RejectReason.None, null);
        _lastVerdict = v;
        if (kind == VerdictKind.Modified) Event(EventSeverity.Info, "objective", $"objective clipped: {ct.Constraints}", rateKey: "clip:" + ct.Constraints);
        return v;
    }

    private ObjectiveVerdict Reject(MessageSource src, uint seq, RejectReason reason, string? detail, double t)
    {
        var v = new ObjectiveVerdict(t, src, seq, VerdictKind.Rejected, ConstraintFlags.None, reason, detail);
        _lastVerdict = v;
        Event(EventSeverity.Warning, "objective", $"{src} message #{seq} rejected: {reason}{(detail is null ? "" : " (" + detail + ")")}", rateKey: "rej:" + reason);
        return v;
    }

    /// <summary>
    /// Camera settings from the laptop. The operator may set the camera at any time; the AI only while it has authority
    /// (Shot mode, pilot's switch in SHOT). Requests are clipped to the camera and the verdict says what changed.
    /// </summary>
    public ObjectiveVerdict OnCamera(CameraMessage message, double receivedAt)
    {
        var src = message?.Header.Source ?? MessageSource.Ai;
        uint seq = message?.Header.Sequence ?? 0;
        if (!Enum.IsDefined(src) || message?.Settings is null || !message.Settings.IsFinite) return Reject(src, seq, RejectReason.Malformed, "bad camera settings", receivedAt);
        if (_lastCameraSeq.TryGetValue(src, out var last) && seq <= last) return Reject(src, seq, RejectReason.OutOfSequence, null, receivedAt);
        _lastCameraSeq[src] = seq;
        _lastLaptopMsg = receivedAt;
        if (src == MessageSource.Ai && (_mode != FlightMode.Shot || !_rcOk || _rc.ModeSwitch != RcModeSwitch.Shot))
            return Reject(src, seq, RejectReason.NotAuthorized, "the AI sets the camera only with AI authority (Shot mode)", receivedAt);
        // the zoom: the operator can take it from the AI and give it back (operator > AI)
        var settings = message.Settings;
        var held = new List<string>();
        if (src == MessageSource.Operator)
        {
            if (settings.OperatorZoom is bool oz) _operatorZoom = oz;
            else if (settings.FocalLengthMm is not null) _operatorZoom = true;
        }
        else if (_operatorZoom && settings.FocalLengthMm is not null)
        {
            settings = settings with { FocalLengthMm = null, ZoomTimeS = null };
            held.Add("zoom held by the operator");
        }
        var notes = held.Concat(_camera.Apply(settings, Airborne)).ToList();
        var v = notes.Count == 0
            ? new ObjectiveVerdict(receivedAt, src, seq, VerdictKind.Accepted, ConstraintFlags.None, RejectReason.None, "camera")
            : new ObjectiveVerdict(receivedAt, src, seq, VerdictKind.Modified, ConstraintFlags.CameraLimit, RejectReason.None, "camera: " + string.Join("; ", notes));
        _lastVerdict = v;
        if (notes.Count > 0) Event(EventSeverity.Info, "camera", v.Detail!, rateKey: "cam:" + v.Detail);
        return v;
    }

    public ObjectiveVerdict OnCommand(CommandMessage message, double receivedAt)
    {
        var src = message?.Header.Source ?? MessageSource.Ai;
        uint seq = message?.Header.Sequence ?? 0;
        if (!Enum.IsDefined(src) || message?.Command is null || !double.IsFinite(message.Command.Param)) return Reject(src, seq, RejectReason.Malformed, "bad command", receivedAt);
        if (_lastCommandSeq.TryGetValue(src, out var last) && seq <= last) return Reject(src, seq, RejectReason.OutOfSequence, null, receivedAt);
        _lastCommandSeq[src] = seq;
        _lastLaptopMsg = receivedAt;
        var cmd = message.Command;

        ObjectiveVerdict Ok(string what)
        {
            var v = new ObjectiveVerdict(receivedAt, src, seq, VerdictKind.Accepted, ConstraintFlags.None, RejectReason.None, what);
            _lastVerdict = v;
            Event(EventSeverity.Info, "command", $"{src} {cmd.Type} accepted");
            return v;
        }

        // ResumeShot and ForceLand are deliberately operator-only: a human acknowledges the warnings, and a human decides to
        // give up the landing spot over ground the AI cannot judge.
        bool aiAllowed = cmd.Type is CommandType.Hold or CommandType.Land or CommandType.ReturnHome or CommandType.StopShot or CommandType.TrafficAvoid;
        if (src == MessageSource.Ai && !aiAllowed) return Reject(src, seq, RejectReason.NotAuthorized, $"the AI may not send {cmd.Type}", receivedAt);
        bool hasPos = _est.HorizontalPositionValid;

        // A laptop cannot take authority from the pilot or cancel a required recovery.
        if (cmd.Type is CommandType.Hold or CommandType.Land or CommandType.ReturnHome or CommandType.TrafficAvoid
            or CommandType.ForceLand or CommandType.StopShot)
        {
            if (_mode is FlightMode.Manual or FlightMode.ManualAltitude)
                return Reject(src, seq, RejectReason.NotAuthorized, "pilot has control", receivedAt);
            if (src == MessageSource.Ai && (_mode != FlightMode.Shot || !_rcOk || _rc.ModeSwitch != RcModeSwitch.Shot))
                return Reject(src, seq, RejectReason.NotAuthorized, "AI requires active Shot authority", receivedAt);
            if (_mode == FlightMode.ReturnHome && (!_rthCommanded || _rc.ReturnSwitch || (_fs & RequiresLanding) != 0)
                && cmd.Type is CommandType.Hold or CommandType.TrafficAvoid or CommandType.Land)
                return Reject(src, seq, RejectReason.NotAuthorized, "protected return in progress", receivedAt);
            if (_mode == FlightMode.Land && cmd.Type == CommandType.TrafficAvoid)
                return Reject(src, seq, RejectReason.NotAuthorized, "already descending", receivedAt);
        }

        // A forced landing (operator ForceLand, battery critical, stalled landing, no position and no RC) can only be
        // taken over by the pilot: sticks, mode switch, return switch or kill switch.
        if (_mode == FlightMode.EmergencyLand && Airborne && cmd.Type is CommandType.Land or CommandType.ReturnHome or CommandType.Hold
                or CommandType.StartShot or CommandType.ResumeShot or CommandType.TrafficAvoid)
            return Reject(src, seq, RejectReason.NotAuthorized, "forced landing in progress: only the pilot can take over", receivedAt);
        // the critical-battery countdown: the laptop may land sooner, but not fly anywhere
        if (!double.IsNaN(_critLandAt) && cmd.Type is CommandType.ReturnHome or CommandType.StartShot or CommandType.ResumeShot)
            return Reject(src, seq, RejectReason.NotAuthorized, "battery critical: landing in place; only the pilot can take over", receivedAt);

        switch (cmd.Type)
        {
            case CommandType.Terminate:
                // the AI never gets here (see aiAllowed); the operator only when the configuration allows it
                if (src != MessageSource.Operator || !_lim.AllowOperatorTerminate)
                    return Reject(src, seq, RejectReason.NotAuthorized, "flight termination only from the pilot's kill switch", receivedAt);
                if (!_armed) return Ok("motors already off");
                Terminate("operator kill (dashboard)");
                return Ok("motors stopped");
            case CommandType.Arm:
                if (!_lim.AllowOperatorArm) return Reject(src, seq, RejectReason.NotAuthorized, "arming only from the RC", receivedAt);
                if (_armed) return Ok("already armed");
                return TryArm(receivedAt, "operator") ? Ok("armed") : Reject(src, seq, RejectReason.Unsafe, string.Join("; ", PreArmChecks()), receivedAt);
            case CommandType.Disarm:
                if (!_lim.AllowOperatorArm) return Reject(src, seq, RejectReason.NotAuthorized, "disarming only from the RC", receivedAt);
                if (!_landDet.Landed) return Reject(src, seq, RejectReason.Unsafe, "cannot disarm in flight", receivedAt);
                Disarm("operator");
                return Ok("disarmed");
            case CommandType.Takeoff:
                if (!_armed || !_landDet.Landed || _mode != FlightMode.Idle) return Reject(src, seq, RejectReason.WrongMode, "take-off needs an armed vehicle on the ground", receivedAt);
                if (!_rcOk || !hasPos) return Reject(src, seq, RejectReason.Unsafe, "take-off needs RC link and a position estimate", receivedAt);
                double alt = cmd.Param > 0 ? cmd.Param : _lim.TakeoffAltitudeAgl;
                alt = MathUtil.Clamp(alt, 1.5, _lim.EffectiveCeilingAgl);
                SetMode(FlightMode.Takeoff, $"take-off to {alt:F0} m");
                _holdTarget = new Vec3(_s.Position.X, _s.Position.Y, -alt);
                _holdYaw = _s.Yaw;
                return Ok("taking off");
            case CommandType.Land:
                if (!Airborne) return Reject(src, seq, RejectReason.WrongMode, "on the ground", receivedAt);
                if (_mode == FlightMode.Land) return Ok("already landing");
                SetMode(_est.HorizontalPositionValid ? FlightMode.Land : FlightMode.EmergencyLand, $"{src} land command");
                _landCommanded = _mode == FlightMode.Land;
                return Ok("landing");
            case CommandType.ReturnHome:
                if (!Airborne || !hasPos) return Reject(src, seq, RejectReason.WrongMode, "not flying or no position", receivedAt);
                if (_mode == FlightMode.Land && LandingAbortBlocker() is string noRth) return Reject(src, seq, RejectReason.NotAuthorized, noRth, receivedAt);
                bool wasReturning = _mode == FlightMode.ReturnHome;
                SetMode(FlightMode.ReturnHome, $"{src} return command");
                if (_mode != FlightMode.ReturnHome) return Reject(src, seq, RejectReason.Unsafe, "no safe return path", receivedAt);
                if (!wasReturning) _rthCommanded = true;
                return Ok("returning");
            case CommandType.Hold:
                if (!Airborne || !hasPos) return Reject(src, seq, RejectReason.WrongMode, "not flying or no position", receivedAt);
                if (_mode == FlightMode.Land && LandingAbortBlocker() is string noHold) return Reject(src, seq, RejectReason.NotAuthorized, noHold, receivedAt);
                SetMode(FlightMode.Hold, $"{src} hold command");
                return Ok("holding");
            case CommandType.AbortLanding:
            {
                if (src != MessageSource.Operator) return Reject(src, seq, RejectReason.NotAuthorized, "only the operator can abort a landing", receivedAt);
                if (_mode != FlightMode.Land) return Reject(src, seq, RejectReason.WrongMode, $"not landing ({_mode})", receivedAt);
                if (LandingAbortBlocker() is string why) return Reject(src, seq, RejectReason.NotAuthorized, why, receivedAt);
                SetMode(FlightMode.Hold, "operator aborted the landing");
                if (-_holdTarget.Z < AbortLandingMinHeightM) _holdTarget = _holdTarget.WithZ(-AbortLandingMinHeightM);
                return Ok("landing aborted: holding");
            }
            case CommandType.StartShot:
                if (!Airborne || !hasPos || _mode is not (FlightMode.Hold or FlightMode.Shot))
                    return Reject(src, seq, RejectReason.WrongMode, "start a shot from Hold, in flight", receivedAt);
                if (!_rcOk || _rc.ModeSwitch != RcModeSwitch.Shot)
                    return Reject(src, seq, RejectReason.NotAuthorized, "the pilot's mode switch must be in Shot", receivedAt);
                if (_mode != FlightMode.Shot && (_fs & BlockingShot) != 0)
                    return Reject(src, seq, RejectReason.Unsafe, $"still active: {_fs & BlockingShot}", receivedAt);
                if (_mode != FlightMode.Shot) SetMode(FlightMode.Shot, "operator started a shot");
                return Ok("shot mode");
            case CommandType.ResumeShot:
            {
                if (_mode == FlightMode.Shot) return Ok("already in Shot mode");
                if (!Airborne || !hasPos) return Reject(src, seq, RejectReason.WrongMode, "not flying or no position", receivedAt);
                if (_mode is FlightMode.Manual or FlightMode.ManualAltitude)
                    return Reject(src, seq, RejectReason.NotAuthorized, "the pilot is flying: the pilot must switch to HOLD, then SHOT", receivedAt);
                bool resumable = _mode == FlightMode.Hold || (_mode == FlightMode.ReturnHome && !_rc.ReturnSwitch);
                if (!resumable) return Reject(src, seq, RejectReason.WrongMode, $"cannot resume from {_mode}", receivedAt);
                if (!_rcOk || _rc.ModeSwitch != RcModeSwitch.Shot)
                    return Reject(src, seq, RejectReason.NotAuthorized, "the pilot's mode switch must be in Shot", receivedAt);
                if ((_fs & BlockingShot) != 0)
                    return Reject(src, seq, RejectReason.Unsafe, $"still active: {_fs & BlockingShot}", receivedAt);
                // the operator has seen the warnings: restart the tracking-error timer from zero
                _trackErrSince = double.NaN;
                SetMode(FlightMode.Shot, "operator cleared the warnings and resumed the shot");
                return Ok("shot resumed");
            }
            case CommandType.ForceLand:
                if (!Airborne) return Reject(src, seq, RejectReason.WrongMode, "on the ground", receivedAt);
                if (_mode == FlightMode.EmergencyLand) return Ok("already landing");
                SetMode(FlightMode.EmergencyLand, $"{src} forced landing: descending in place, accepting wind drift", EventSeverity.Warning);
                return Ok("forced landing");
            case CommandType.StopShot:
                if (_mode == FlightMode.Shot) SetMode(FlightMode.Hold, $"{src} stopped the shot");
                return Ok("shot stopped");
            case CommandType.TrafficAvoid:
                if (!Airborne || !hasPos) return Reject(src, seq, RejectReason.WrongMode, "not flying or no position", receivedAt);
                SetMode(FlightMode.Hold, "manned traffic: descending", EventSeverity.Warning);
                _holdTarget = _holdTarget.WithZ(-System.Math.Min(_s.AltitudeAgl, _lim.TrafficAvoidAltitudeAgl));
                return Ok("traffic avoidance");
        }
        return Reject(src, seq, RejectReason.Malformed, "unknown command", receivedAt);
    }

    /// <summary>Battery drain (fraction per second), low-pass filtered over about 10 s, while flying.</summary>
    private void UpdateDrainRate(double t, double rem)
    {
        if (!Airborne || !double.IsFinite(rem)) { _drainRate = _drainRem = _drainT = double.NaN; return; }
        if (double.IsNaN(_drainT)) { _drainT = t; _drainRem = rem; return; }
        // a step in the gauge (recalibration, a pack swap in the simulator) is not drain: restart from the new level
        if (System.Math.Abs(rem - _drainRem) > 0.01 && t - _drainT < 2.0) { _drainT = t; _drainRem = rem; return; }
        if (t - _drainT < 1.0) return;
        double r = (_drainRem - rem) / (t - _drainT);
        _drainRate = double.IsNaN(_drainRate) ? r : _drainRate + 0.1 * (r - _drainRate);
        _drainT = t; _drainRem = rem;
    }

    /// <summary>
    /// Seconds until the battery forces a landing: the critical countdown while it runs, else an estimate from the drain
    /// rate to the next battery landing (critical + countdown, or the last reserve after a pilot takeover), under 5 min.
    /// </summary>
    public double? ForcedLandingInS
    {
        get
        {
            if (!double.IsNaN(_critLandAt)) return System.Math.Max(0, _critLandAt - _time);
            if (!Airborne || _mode is FlightMode.Land or FlightMode.EmergencyLand or FlightMode.Idle || _reserveHandled) return null;
            if (!(_drainRate > 1e-6)) return null;
            double rem = _battery.RemainingFraction;
            double eta = _batteryCriticalHandled
                ? (rem - _lim.BatteryReserveFraction) / _drainRate
                : (rem - _lim.BatteryCriticalFraction) / _drainRate + 2 + _lim.BatteryCriticalGraceS;
            return eta < 300 ? System.Math.Max(0, eta) : null;
        }
    }

    /// <summary>
    /// Why the current landing may not be called off from the laptop, or null if it may: only a landing the operator or
    /// the AI asked for, while no failsafe that requires it is active, and before touchdown.
    /// </summary>
    private string? LandingAbortBlocker()
    {
        if (!_landCommanded) return "this landing was started by a failsafe or the pilot: only the pilot can take over";
        if ((_fs & RequiresLanding) is var f and not 0) return $"still active: {f}";
        if (_landDet.Landed || _s.AltitudeAgl < 0.3) return "already touching down";
        return null;
    }

    public void OnHeartbeat(HeartbeatMessage message, double receivedAt)
    {
        if (message is not null) _lastLaptopMsg = receivedAt;
    }

    // =================================================================================================================
    // Telemetry and events
    // =================================================================================================================

    private void Event(EventSeverity severity, string category, string message, string? rateKey = null)
    {
        if (rateKey is not null)
        {
            if (_eventLast.TryGetValue(rateKey, out var last) && _time - last < 1.0) return;
            _eventLast[rateKey] = _time;
        }
        _events.Add(new FlightEvent(_time, severity, category, message));
        if (_events.Count > 2000) _events.RemoveRange(0, 500);
    }

    private void BuildTelemetry()
    {
        _telemetry = new Telemetry
        {
            Time = _time,
            Mode = _mode,
            Armed = _armed,
            Landed = _landDet.Landed,
            Position = _s.Position,
            Velocity = _s.Velocity,
            Attitude = _s.Attitude,
            AltitudeAgl = _s.AltitudeAgl,
            Home = Vec3.Zero,
            DistanceFromHome = _s.Position.HorizontalLength,
            DistanceFromPilot = (_s.Position - _cfg.Site.PilotPosition).HorizontalLength,
            Gimbal = _gimbalState,
            Camera = _camera.Status,
            OperatorZoom = _operatorZoom,
            BatteryVoltage = _battery.Voltage,
            BatteryRemaining = _battery.RemainingFraction,
            ForcedLandingInS = ForcedLandingInS,
            LaptopLinkOk = _laptopOk,
            RcLinkOk = _rcOk,
            Failsafes = _fs,
            Estimator = _est,
            ReferencePosition = _ref.Position,
            ReferenceVelocity = _ref.Velocity,
            ActiveTarget = _mode == FlightMode.Shot ? _active?.Position : (_mode is FlightMode.Hold or FlightMode.Takeoff ? _holdTarget : null),
            LastVerdict = _lastVerdict,
            PreArmFailures = _preArm,
            StatusText = _status,
            LowSpeedMode = _lowSpeed,
            SpeedLimit = _env.SpeedLimit(_lowSpeed),
            WindEstimate = WindEstimate,
        };
    }
}
