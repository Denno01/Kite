using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.FlightControl;
using Kite.Shots.Perception;
using Kite.Simulation;
using Kite.Testbed.Recording;
using Kite.Testbed.Safety;

namespace Kite.Testbed;

/// <summary>
/// Software-in-the-loop host: runs the physics simulator, the real fly-by-wire code, the pilot's RC, the laptop
/// (tracker + shot executor + operator) and the radio links between them on a single deterministic fixed-step clock.
///
/// Clock: physics at SimulationConfig.PhysicsRateHz (1 kHz), FBW at FlightControlConfig.BaseRateHz (500 Hz);
/// everything else is decimated from the physics clock. Identical seed and inputs give identical runs.
/// </summary>
public sealed class SimulationHost
{
    private readonly double _physicsDt;
    private readonly int _fbwDecimation;
    private long _stepIndex;

    private MotorOutputs _motorCommands;
    private bool _armedOutput;
    private GimbalCommand _gimbalCommand;

    private readonly SimulatedLink<RcInput> _rcLink;
    private readonly List<RcInput> _rcBuffer = new();
    private RcInput _lastRcFrame;
    private double _lastRcPacketTime = double.NegativeInfinity;

    private readonly List<object> _uplinkBuffer = new();
    private readonly List<FlightEvent> _eventBuffer = new();

    private double _nextRcTime, _nextLaptopTime, _nextTelemetryTime, _nextSafetyTime, _nextRecordTime;

    public SimulationHost(HostConfig? config = null)
    {
        Config = config ?? new HostConfig();
        Scene = Config.Scene ?? WorldScene.CreateDefault();

        var simConfig = (Config.Simulation ?? new SimulationConfig()) with
        {
            Seed = Config.Simulation?.Seed ?? Config.Seed,
            InitialPosition = Config.StartPosition,
            InitialYaw = Config.StartYawRad,
        };
        World = new SimWorld(simConfig, Scene);

        FlightControlConfig = Config.FlightControl ?? DefaultFlightControl(Scene);
        Fbw = new FlightComputer(FlightControlConfig);

        _physicsDt = 1.0 / simConfig.PhysicsRateHz;
        _fbwDecimation = System.Math.Max(1, (int)System.Math.Round(simConfig.PhysicsRateHz / FlightControlConfig.BaseRateHz));

        Uplink = new SimulatedLink<object>(Config.Uplink, Config.Seed * 7919 + 1);
        Downlink = new SimulatedLink<object>(Config.Downlink, Config.Seed * 7919 + 2);
        _rcLink = new SimulatedLink<RcInput>(Config.RcLink, Config.Seed * 7919 + 3);

        Pilot = new PilotStation();
        ISubjectTracker tracker = Config.Perception == PerceptionMode.Oracle
            ? new OracleTracker(this, new SimulatedTracker(Config.Tracker ?? new TrackerSpec(), Config.Seed * 7919 + 4))
            : new VisionTracker(this, new SimulatedDetector(Config.Detector ?? new DetectorSpec(), Config.Seed * 7919 + 4),
                new SubjectPerception(FlightControlConfig.Camera, simConfig.Gimbal.MountOffsetBody), Config.Seed * 7919 + 5)
              { OperatorErrorM = Config.OperatorDesignationErrorM };
        Laptop = new LaptopStation(this, tracker);
        Safety = new SafetyMonitor(FlightControlConfig.Limits, FlightControlConfig.Site);
        Recorder = new FlightRecorder();
        Stabilizer = new ElectronicStabilizer(simConfig.Camera);
        _lastRcFrame = RcInput.Lost(0);
    }

    /// <summary>Demo operator registration used by the sandbox (valid checksum, not a real registration).</summary>
    public static readonly string DemoOperatorRegistration = Core.Compliance.OperatorRegistration.Create("ITA", "kite0demo001", "abc").ToString();

    /// <summary>Default FBW configuration for a scene: its suggested site, and the registration interlock enabled.</summary>
    public static FlightControlConfig DefaultFlightControl(WorldScene scene) => new()
    {
        Site = scene.SuggestedSite,
        OperatorRegistration = DemoOperatorRegistration,
        RequireOperatorRegistration = true,
    };

    public HostConfig Config { get; }
    public WorldScene Scene { get; }
    public SimWorld World { get; }
    public FlightControlConfig FlightControlConfig { get; }
    public FlightComputer Fbw { get; }
    public PilotStation Pilot { get; }
    public LaptopStation Laptop { get; }
    public SafetyMonitor Safety { get; }
    public FlightRecorder Recorder { get; }
    /// <summary>How closely the recording matches the director's camera setup (framing, size, focus, exposure, smear).</summary>
    public ShotCompliance Compliance { get; } = new();

    /// <summary>Electronic image stabilisation applied to the camera feed (what the viewer / the AI sees).</summary>
    public ElectronicStabilizer Stabilizer { get; }
    /// <summary>Footage quality of the gimbal camera, before electronic stabilisation.</summary>
    public FootageQuality RawFootage { get; } = new();
    /// <summary>Footage quality after electronic stabilisation.</summary>
    public FootageQuality StabilizedFootage { get; } = new();

    /// <summary>Laptop to drone channel. Carries ObjectiveMessage, CommandMessage and HeartbeatMessage.</summary>
    public SimulatedLink<object> Uplink { get; }
    /// <summary>Drone to laptop channel. Carries Telemetry, ObjectiveVerdict and FlightEvent.</summary>
    public SimulatedLink<object> Downlink { get; }

    public double Time => World.Time;
    public double PhysicsDt => _physicsDt;
    public MotorOutputs MotorCommands => _motorCommands;
    public bool ArmedOutput => _armedOutput;
    public GimbalCommand GimbalCommand => _gimbalCommand;
    /// <summary>The RC frame the FBW saw on its last step.</summary>
    public RcInput LastRcFrameSeen { get; private set; }

    /// <summary>True when the vehicle is flying (not resting on the ground and not crashed).</summary>
    public bool Airborne => !World.OnGround && !World.Crashed;

    /// <summary>Raised after every FBW step (for probes that need full-rate data).</summary>
    public event Action<SimulationHost>? AfterFbwStep;

    /// <summary>Advances the simulation by one physics step.</summary>
    public void Step()
    {
        World.Step(_physicsDt, _motorCommands, _armedOutput, _gimbalCommand);
        _stepIndex++;
        double now = World.Time;

        // --- pilot transmitter -> RC link ------------------------------------------------------------------
        _rcLink.Cut = Pilot.LinkCut || !Pilot.TransmitterOn;
        if (now >= _nextRcTime)
        {
            _nextRcTime += 1.0 / Config.RcFrameRateHz;
            if (Pilot.TransmitterOn) _rcLink.Send(Pilot.Frame(now), now);
        }

        // --- laptop (tracker, shot executor, operator, heartbeats) ---------------------------------------------
        if (now >= _nextLaptopTime)
        {
            _nextLaptopTime += 1.0 / Config.LaptopRateHz;
            Laptop.Tick(now);
            Compliance.Sample(this);
        }

        // --- flight computer ---------------------------------------------------------------------------------
        if (_stepIndex % _fbwDecimation == 0)
            StepFlightComputer(now);

        // --- telemetry downlink --------------------------------------------------------------------------------
        if (now >= _nextTelemetryTime)
        {
            _nextTelemetryTime += 1.0 / Config.TelemetryRateHz;
            Downlink.Send(Fbw.Telemetry, now);
        }

        // --- safety invariants on ground truth -------------------------------------------------------------------
        if (now >= _nextSafetyTime)
        {
            _nextSafetyTime += 1.0 / Config.SafetySampleRateHz;
            var truth = World.Truth;
            Safety.Sample(now, truth, Fbw.Mode, Airborne, World.Crashed, World.CrashReason, World.Subjects.Select(s => s.Position));
        }

        // --- flight recorder ---------------------------------------------------------------------------------------
        if (now >= _nextRecordTime)
        {
            _nextRecordTime += 1.0 / Config.RecordRateHz;
            var tel = Fbw.Telemetry;
            Recorder.Add(new FlightLogRow(now, World.Truth, Fbw.EstimatedState, tel.ReferencePosition, tel.ReferenceVelocity,
                tel.ActiveTarget, Fbw.Mode, _armedOutput, tel.Failsafes, _motorCommands, World.Gimbal,
                World.Battery.RemainingFraction, World.Battery.Voltage, World.WindAtVehicle)
            {
                BatteryCurrentA = World.Battery.CurrentA, ConsumedWh = World.Battery.ConsumedWh,
                FbwTelemetry = tel, Track = Laptop.LastTrack, Mission = Laptop.Shot?.Plan.Name,
                Segment = Laptop.Shot?.SegmentIndex, ShotStatus = Laptop.Shot?.Status,
                UplinkDropped = Uplink.Dropped, DownlinkDropped = Downlink.Dropped
            });
        }
    }

    private void StepFlightComputer(double now)
    {
        // Deliver laptop messages that arrived over the radio.
        _uplinkBuffer.Clear();
        Uplink.Receive(now, _uplinkBuffer);
        foreach (var msg in _uplinkBuffer)
        {
            switch (msg)
            {
                case ObjectiveMessage o:
                {
                    var previousMode = Fbw.Mode;
                    var v = Fbw.OnObjective(o, now);
                    Safety.OnVerdict(v, Fbw.Mode, isObjective: true);
                    Recorder.ObserveArmed(Fbw.Armed);
                    Recorder.AddDecision(o, v, previousMode, Fbw.Mode, v.Kind == VerdictKind.Rejected ? null : Fbw.ActiveObjective);
                    Downlink.Send(v, now);
                    break;
                }
                case CommandMessage c:
                {
                    var previousMode = Fbw.Mode;
                    var v = Fbw.OnCommand(c, now);
                    Safety.OnVerdict(v, previousMode, isObjective: false);
                    Recorder.ObserveArmed(Fbw.Armed);
                    Recorder.AddDecision(c, v, previousMode, Fbw.Mode);
                    Downlink.Send(v, now);
                    break;
                }
                case HeartbeatMessage h:
                    Fbw.OnHeartbeat(h, now);
                    break;
                case CameraMessage cm:
                {
                    var previousMode = Fbw.Mode;
                    var v = Fbw.OnCamera(cm, now);
                    Recorder.ObserveArmed(Fbw.Armed);
                    Recorder.AddDecision(cm, v, previousMode, Fbw.Mode);
                    Downlink.Send(v, now);
                    break;
                }
            }
        }

        // RC receiver: newest packet, or failsafe frames when packets stop arriving.
        _rcBuffer.Clear();
        _rcLink.Receive(now, _rcBuffer);
        if (_rcBuffer.Count > 0)
        {
            _lastRcFrame = _rcBuffer[^1];
            _lastRcPacketTime = now;
        }
        var rc = now - _lastRcPacketTime > Config.RcReceiverFailsafeS ? RcInput.Lost(now) : _lastRcFrame;
        LastRcFrameSeen = rc;

        if (Config.UseTruthState) Fbw.ExternalStateOverride = World.Truth;
        var sensors = World.ReadSensors();
        var outputs = Fbw.Step(now, sensors, rc);
        _motorCommands = outputs.Motors;
        _armedOutput = outputs.Armed;
        Recorder.ObserveArmed(Fbw.Armed);
        _gimbalCommand = outputs.Gimbal;
        if (outputs.Camera is { } cameraSettings) World.Camera.Apply(cameraSettings);

        _eventBuffer.Clear();
        if (Fbw.DrainEvents(_eventBuffer) > 0)
        {
            foreach (var e in _eventBuffer)
            {
                Recorder.ObserveArmed(Fbw.Armed);
                Recorder.Add(e);
                Downlink.Send(e, now);
            }
        }

        // camera pipeline: gimbal output -> electronic stabilisation -> quality statistics (only while flying)
        double fdt = 1.0 / FlightControlConfig.BaseRateHz;
        var cam = World.CameraAttitude;
        Compliance.RecordPose(now, World.CameraPosition, cam);
        var eis = Stabilizer.Update(cam, fdt);
        if (Airborne)
        {
            RawFootage.Add(cam, fdt);
            StabilizedFootage.Add(eis, fdt);
        }

        AfterFbwStep?.Invoke(this);
    }

    /// <summary>Advances the simulation by <paramref name="seconds"/> of simulated time.</summary>
    public void Advance(double seconds)
    {
        long steps = (long)System.Math.Round(seconds / _physicsDt);
        for (long i = 0; i < steps; i++) Step();
    }

    /// <summary>Runs until <paramref name="condition"/> is true or <paramref name="timeoutS"/> elapses. Returns whether the condition was met.</summary>
    public bool RunUntil(Func<SimulationHost, bool> condition, double timeoutS)
    {
        double end = Time + timeoutS;
        while (Time < end)
        {
            Step();
            if (condition(this)) return true;
        }
        return condition(this);
    }
}
