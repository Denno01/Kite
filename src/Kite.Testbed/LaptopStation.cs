using Kite.Core.Camera;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Shots;
using Kite.Simulation;

namespace Kite.Testbed;

/// <summary>
/// The field laptop as seen by the drone: operator dashboard actions, the AI tracker (<see cref="ISubjectTracker"/>: by
/// default the vision pipeline, which finds the subject among the detector's boxes) and the shot executor that turns a
/// <see cref="ShotPlan"/> into motion objectives.
/// In external-AI mode the internal tracker/executor are disabled and objectives come from a real AI process over UDP.
/// </summary>
public sealed class LaptopStation
{
    private readonly SimulationHost _host;
    private readonly List<object> _downlinkBuffer = new();
    private readonly List<ObjectiveVerdict> _verdicts = new();
    private readonly List<FlightEvent> _events = new();
    private uint _operatorSeq;
    private uint _aiSeq;
    private double _nextHeartbeat;
    private CommandMessage? _pendingEnd;
    private double _nextEndRetry;
    private CameraMessage? _pendingCamera;
    private double _nextCameraRetry;
    private int _cameraRetries;

    public bool EndActionPending => _pendingEnd is not null;
    public string? EndActionError { get; private set; }

    internal LaptopStation(SimulationHost host, ISubjectTracker tracker)
    {
        _host = host;
        Tracker = tracker;
    }

    /// <summary>The AI tracker (vision pipeline, or the oracle kept for comparison).</summary>
    public ISubjectTracker Tracker { get; }

    /// <summary>People the tracker reported as bystanders in the last objective (vision mode).</summary>
    public Vec3[]? LastBystanders { get; private set; }

    /// <summary>TTL attached to objectives produced by the internal executor.</summary>
    public double ObjectiveTtlS { get; set; } = 0.5;

    /// <summary>When true the internal shot executor is idle (objectives come from an external AI over UDP).</summary>
    public bool ExternalAi { get; set; }

    /// <summary>When false no heartbeats are sent (to test heartbeat-only link monitoring).</summary>
    public bool HeartbeatEnabled { get; set; } = true;

    /// <summary>Fault injection: cuts both directions of the laptop radio link.</summary>
    public bool LinkCut
    {
        get => _host.Uplink.Cut;
        set { _host.Uplink.Cut = value; _host.Downlink.Cut = value; }
    }

    public Telemetry? LastTelemetry { get; private set; }
    public ObjectiveVerdict? LastVerdict { get; private set; }
    public IReadOnlyList<ObjectiveVerdict> Verdicts => _verdicts;
    public IReadOnlyList<FlightEvent> Events => _events;
    public SubjectTrack? LastTrack { get; private set; }
    public MotionObjective? LastObjectiveSent { get; private set; }

    public ShotExecutor? Shot { get; private set; }
    /// <summary>The camera operator (the vision model's job): framing, zoom, focus and recording for the running plan.</summary>
    public CameraOperator? CameraOp { get; private set; }
    /// <summary>Optional local camera measurement for framing, zoom and focus only.</summary>
    public Func<double, string, SubjectTrack?>? CameraMeasurement { get; set; }
    /// <summary>Last camera settings sent.</summary>
    public Kite.Core.Camera.CameraSettings? LastCameraSent { get; private set; }

    // ---- the operator's zoom ----------------------------------------------------------------------------------------
    private int _opZoomDir;
    private double _opZoom = double.NaN, _opZoomNextSend, _lastTick = double.NaN;
    /// <summary>Operator zoom speed while a zoom key is held: the zoom doubles (or halves) every second.</summary>
    public const double OperatorZoomRate = 0.693;
    /// <summary>The drone reports that the operator holds the zoom (the AI's zoom requests are ignored).</summary>
    public bool OperatorHoldsZoom => LastTelemetry?.OperatorZoom == true;
    /// <summary>Direction of the operator's zoom key now: +1 in, -1 out, 0 none.</summary>
    public int OperatorZoomDirection => _opZoomDir;

    /// <summary>
    /// The operator's zoom key: +1 zooming in, -1 zooming out, 0 released (the zoom stops where it is). Any operator zoom
    /// takes the zoom from the AI until <see cref="ReleaseZoom"/> (or the next <see cref="StartShot"/>).
    /// </summary>
    public void OperatorZoom(int direction)
    {
        direction = System.Math.Sign(direction);
        if (direction == _opZoomDir) return;
        var cam = _host.FlightControlConfig.Camera;
        if (direction == 0 && !double.IsNaN(_opZoom))
            SendCamera(new Kite.Core.Camera.CameraSettings { FocalLengthMm = cam.WideFocal35Mm * _opZoom, ZoomTimeS = 0.2, OperatorZoom = true }, MessageSource.Operator);
        if (direction != 0 && double.IsNaN(_opZoom)) _opZoom = LastTelemetry?.Camera?.ZoomRatio ?? 1;
        if (direction == 0) _opZoom = double.NaN;
        _opZoomDir = direction;
        _opZoomNextSend = _host.Time;
    }

    /// <summary>Gives the zoom back to the AI (the director's plan and the camera operator).</summary>
    public void ReleaseZoom()
    {
        _opZoomDir = 0;
        _opZoom = double.NaN;
        SendCamera(new Kite.Core.Camera.CameraSettings { OperatorZoom = false }, MessageSource.Operator);
    }

    private void TickOperatorZoom(double time)
    {
        double dt = double.IsNaN(_lastTick) ? 0 : System.Math.Clamp(time - _lastTick, 0, 0.1);
        _lastTick = time;
        if (_opZoomDir == 0 || double.IsNaN(_opZoom)) return;
        var cam = _host.FlightControlConfig.Camera;
        double max = System.Math.Max(1, cam.MaxZoom);
        _opZoom = System.Math.Clamp(_opZoom * System.Math.Exp(_opZoomDir * OperatorZoomRate * dt), 1, max);
        if (time < _opZoomNextSend) return;
        // ten times a second: where the zoom will be in 0.2 s, reached in 0.2 s (a continuous zoom, stops promptly)
        _opZoomNextSend = time + 0.1;
        double ahead = System.Math.Clamp(_opZoom * System.Math.Exp(_opZoomDir * OperatorZoomRate * 0.2), 1, max);
        SendCamera(new Kite.Core.Camera.CameraSettings { FocalLengthMm = cam.WideFocal35Mm * ahead, ZoomTimeS = 0.2, OperatorZoom = true }, MessageSource.Operator);
    }
    public ShotPlan? ActivePlan { get; private set; }

    /// <summary>Raised for every message the laptop receives from the drone (used by the UDP bridge).</summary>
    public event Action<object>? DownlinkReceived;

    /// <summary>
    /// True after <see cref="StartShot"/> until the drone reports Shot mode. Like a real dashboard, the laptop keeps
    /// asking (once per second) while the drone is holding in flight, and streams nothing until the shot has started.
    /// </summary>
    public bool StartPending { get; private set; }
    private double _nextStartRetry;

    /// <summary>
    /// True when the drone left Shot mode on its own (failsafe, pilot switch or sticks, operator hold) while a plan was
    /// running. The laptop then stops streaming objectives the drone would only reject, keeps tracking the subject, and
    /// waits for the operator to clear the warnings and resume (<see cref="ResumeShot"/>).
    /// </summary>
    public bool Paused => Shot?.IsPaused == true;
    /// <summary>Why the drone left Shot mode (its status text at that moment).</summary>
    public string? PauseReason { get; private set; }
    /// <summary>True after <see cref="ResumeShot"/> until the drone answers.</summary>
    public bool ResumePending { get; private set; }
    private double _resumeDeadline;

    /// <summary>Human-readable state of the laptop side (for the HUD).</summary>
    public string ShotStatus => EndActionError ?? (_pendingEnd is { } pending ? $"confirming {pending.Command.Type}"
        : Shot is null ? "no shot"
        : StartPending ? (LastTelemetry?.Mode == FlightMode.Hold ? "starting the shot..." : $"waiting: the drone must be holding in flight (now {LastTelemetry?.Mode})")
        : ResumePending ? "resuming..."
        : Shot.UntilStatus is string u ? $"{Shot.Status} · {u}"
        : Shot.Status);

    /// <summary>Subject the tracker is following (the plan's subject, or the current route target).</summary>
    public string? TrackedSubjectId { get; private set; }

    /// <summary>The subject the route was filming at the last tick (null between subjects).</summary>
    private string? _routeSubject;

    /// <summary>
    /// The operator points out the plan's subject (in the field: a click on the dashboard's map or video). The simulator
    /// looks the subject up only to stand for the operator's eyes; the tracker gets the operator's rough point.
    /// </summary>
    private void DesignateSubject()
    {
        var id = Shot?.ActiveSubjectId ?? ActivePlan?.SubjectId;
        var subject = id is null ? null : _host.World.Subjects.FirstOrDefault(s => s.Id == id);
        if (subject is not null) Tracker.Designate(_host.Time, subject);
        TrackedSubjectId = subject?.Id;
    }

    public uint NextSequence(MessageSource source) => source == MessageSource.Ai ? ++_aiSeq : ++_operatorSeq;

    private MessageHeader Header(MessageSource source, double ttl) => new(source, NextSequence(source), _host.Time, ttl);

    /// <summary>
    /// Operator emergency kill (dashboard, held for a second): the motors stop and the drone falls. Sent three times, each
    /// with its own sequence number, so one lost radio packet does not stop it; the shot ends here too.
    /// </summary>
    public void Kill()
    {
        if (Shot is not null) StopShot(sendStopCommand: false);
        for (int i = 0; i < 3; i++) SendCommand(CommandType.Terminate);
    }

    /// <summary>Ground launch requires a fresh confirmation from this arming cycle.</summary>
    public bool ConfirmsArmedIdle(double since) =>
        LastTelemetry is { Armed: true, Landed: true, RcLinkOk: true, Mode: FlightMode.Idle } t
        && t.Time >= since && _host.Time - t.Time <= 1.0;

    /// <summary>Operator (dashboard button) or AI command.</summary>
    public void SendCommand(CommandType type, double param = 0, MessageSource source = MessageSource.Operator,
        CancellationToken cancellation = default)
    {
        if (source == MessageSource.Operator && EndActionPending) CancelEnd("superseded by operator");
        _host.Uplink.Send(new CommandMessage(Header(source, 1.0), new VehicleCommand(type, param)), _host.Time, cancellation);
    }

    private void CancelEnd(string reason)
    {
        EndActionError = $"{_pendingEnd?.Command.Type} unconfirmed: {reason}";
        _events.Add(new FlightEvent(_host.Time, EventSeverity.Warning, "mission", EndActionError));
        _pendingEnd = null;
    }

    private void CheckDelivery(double time)
    {
        if (_pendingEnd is { } end)
        {
            var pilot = _host.Pilot;
            var t = LastTelemetry;
            bool confirmed = t is not null && t.Time >= end.Header.SentTime && end.Command.Type switch
            {
                CommandType.ReturnHome => t.Mode is FlightMode.ReturnHome or FlightMode.Land,
                CommandType.Land => t.Mode == FlightMode.Land,
                _ => t.Mode == FlightMode.Hold,
            };
            if (confirmed) _pendingEnd = null;
            else if (pilot.ModeSwitch != RcModeSwitch.Shot || pilot.ReturnSwitch || pilot.KillSwitch
                || pilot.Frame(time).MaxStickDeflection > _host.FlightControlConfig.Limits.StickOverrideThreshold
                || t is null || !t.Armed || !t.RcLinkOk || t.Mode is not (FlightMode.Hold or FlightMode.Shot)
                || (t.Failsafes & ~FailsafeFlags.ObjectiveTimeout) != 0)
                CancelEnd("pilot or failsafe took control");
            else if (time - end.Header.SentTime >= end.Header.TimeToLive) CancelEnd("no acknowledgement");
            else if (time >= _nextEndRetry)
            {
                // Keep the original sequence so a lost acknowledgement cannot repeat a manoeuvre.
                _host.Uplink.Send(end, time);
                _nextEndRetry = time + 0.25;
            }
        }

        if (_pendingCamera is { } camera && time >= _nextCameraRetry)
        {
            if (_cameraRetries == 0)
            {
                _events.Add(new FlightEvent(time, EventSeverity.Warning, "camera", "camera settings unconfirmed"));
                _pendingCamera = null;
            }
            else if (camera.Header.Source == MessageSource.Operator || LastTelemetry?.Mode == FlightMode.Shot)
            {
                _cameraRetries--;
                // Zoom and focus may have advanced since the original packet. Retry only the setup.
                QueueCamera(camera.Settings, camera.Header.Source);
            }
        }
    }

    /// <summary>Sends one objective now.</summary>
    public void SendObjective(MotionObjective objective, MessageSource source = MessageSource.Ai, double? ttl = null)
    {
        LastObjectiveSent = objective;
        _host.Uplink.Send(new ObjectiveMessage(Header(source, ttl ?? ObjectiveTtlS), objective), _host.Time);
    }

    /// <summary>Sends camera settings now (AI by default: the camera operator; the operator's dashboard uses Operator).</summary>
    public void SendCamera(Kite.Core.Camera.CameraSettings settings, MessageSource source = MessageSource.Ai)
    {
        LastCameraSent = settings;
        if (settings.Record is not null || settings.Resolution is not null || settings.FrameRate is not null
            || settings.Profile is not null || settings.Nd is not null || settings.Exposure is not null)
        {
            _cameraRetries = 3;
            QueueCamera(settings, source);
        }
        else _host.Uplink.Send(new CameraMessage(Header(source, 1.0), settings), _host.Time);
    }

    private void QueueCamera(CameraSettings settings, MessageSource source)
    {
        var message = new CameraMessage(Header(source, 1.0), settings);
        _host.Uplink.Send(message, _host.Time);
        _pendingCamera = message with { Settings = settings with { FocalLengthMm = null, ZoomTimeS = null, FocusDistanceM = null } };
        _nextCameraRetry = _host.Time + 0.35;
    }

    /// <summary>Sends an arbitrary pre-built message (used by robustness tests to send stale, replayed or malformed traffic).</summary>
    public void SendRaw(object message) => _host.Uplink.Send(message, _host.Time);

    /// <summary>Loads a shot plan into the executor and asks the drone to enter Shot mode.</summary>
    public void StartShot(ShotPlan plan, bool sendStartCommand = true)
    {
        _pendingEnd = null;
        EndActionError = null;
        _pendingCamera = null;
        ActivePlan = plan;
        // a new plan: its director has the zoom again
        if (OperatorHoldsZoom || _opZoomDir != 0) ReleaseZoom();
        Shot = new ShotExecutor(plan, _host.FlightControlConfig.Limits, _host.FlightControlConfig.Camera)
        {
            RadarMaxRangeM = Tracker.SearchRangeM,   // a sweep is pointless where the tracker cannot see
        };
        CameraOp = new CameraOperator(_host.FlightControlConfig.Camera);
        Shot.Start(_host.Time);
        DesignateSubject();
        _routeSubject = Shot.ActiveSubjectId;
        StartPending = sendStartCommand;
        _nextStartRetry = _host.Time + 1.0;
        if (sendStartCommand) SendCommand(CommandType.StartShot);
    }

    /// <summary>
    /// Operator "clear warnings and resume": asks the drone to acknowledge the warnings and go back to Shot mode, and
    /// continues the paused plan where it stopped. If the tracker has lost the subject, the operator re-designates it
    /// (in the real dashboard: clicks it on the video). Returns false when there is nothing to resume.
    /// </summary>
    public bool ResumeShot()
    {
        if (Shot is null || !Paused || StartPending) return false;
        if (Shot.SinceSeen(_host.Time) > 2.0) DesignateSubject();
        ResumePending = true;
        _resumeDeadline = _host.Time + 2.0;
        SendCommand(CommandType.ResumeShot);
        return true;
    }

    /// <summary>Stops the executor and asks the drone to leave Shot mode.</summary>
    public void StopShot(bool sendStopCommand = true)
    {
        _pendingEnd = null;
        _pendingCamera = null;
        // stop recording (as the operator: the AI loses its authority as soon as the shot ends)
        if (CameraOp is not null && LastTelemetry?.Camera?.Recording == true)
            SendCamera(new Kite.Core.Camera.CameraSettings { Record = false }, MessageSource.Operator);
        CameraOp = null;
        Shot = null;
        ActivePlan = null;
        StartPending = false;
        ResumePending = false;
        PauseReason = null;
        TrackedSubjectId = null;
        LastBystanders = null;
        Tracker.Clear();
        if (sendStopCommand) SendCommand(CommandType.StopShot);
    }

    internal void Tick(double time)
    {
        _downlinkBuffer.Clear();
        _host.Downlink.Receive(time, _downlinkBuffer);
        foreach (var m in _downlinkBuffer)
        {
            switch (m)
            {
                case Telemetry t: LastTelemetry = t; Tracker.OnTelemetry(t); break;
                case ObjectiveVerdict v:
                    if (_pendingEnd is { } end && v.Source == end.Header.Source && v.Sequence == end.Header.Sequence)
                    {
                        if (v.Kind != VerdictKind.Rejected) _pendingEnd = null;
                        else if (v.Reject != RejectReason.OutOfSequence) CancelEnd(v.Detail ?? v.Reject.ToString());
                    }
                    if (_pendingCamera is { } camera && v.Source == camera.Header.Source && v.Sequence == camera.Header.Sequence
                        && v.Kind != VerdictKind.Rejected) _pendingCamera = null;
                    LastVerdict = v;
                    _verdicts.Add(v);
                    if (_verdicts.Count > 5000) _verdicts.RemoveRange(0, 1000);
                    break;
                case FlightEvent e:
                    _events.Add(e);
                    if (_events.Count > 5000) _events.RemoveRange(0, 1000);
                    break;
            }
            DownlinkReceived?.Invoke(m);
        }

        TickOperatorZoom(time);

        if (ExternalAi) return;
        CheckDelivery(time);

        if (HeartbeatEnabled && time >= _nextHeartbeat)
        {
            _nextHeartbeat = time + 1.0 / _host.Config.HeartbeatRateHz;
            _host.Uplink.Send(new HeartbeatMessage(Header(MessageSource.Operator, 1.0)), time);
        }

        if (Shot is null) return;

        if (StartPending)
        {
            if (LastTelemetry?.Mode == FlightMode.Shot)
            {
                // the drone accepted the shot: (re)acquire the subject and start the plan's clock now
                StartPending = false;
                DesignateSubject();
                Shot.Start(time);
            }
            else
            {
                if (LastTelemetry?.Mode == FlightMode.Hold && LastTelemetry.RcLinkOk && time >= _nextStartRetry)
                {
                    _nextStartRetry = time + 1.0;
                    SendCommand(CommandType.StartShot);
                }
                return;
            }
        }

        // The AI tracker: what the camera, the detector and the laptop's tracking report about the subject.
        SubjectTrack? track = null;
        // a route can film several subjects one after the other: the operator (re)designates each one as the route
        // turns to it, also one designated earlier (the plan's subject at the start): that track is long out of date
        string? active = Shot.ActiveSubjectId;
        if (active is not null && (active != TrackedSubjectId || active != _routeSubject))
        {
            DesignateSubject();
            Shot.ResetSubject();
        }
        _routeSubject = active;
        track = Tracker.Tick(time);
        if (track is not null) LastTrack = track;

        if (LastTelemetry is null) return;

        // The drone left Shot mode by itself: pause instead of streaming objectives it can only reject. Continue as
        // soon as the drone is back in Shot mode (after ResumeShot, or a StartShot sent by someone else).
        var mode = LastTelemetry.Mode;
        if (mode == FlightMode.Shot)
        {
            if (Shot.IsPaused) { Shot.Resume(time); PauseReason = null; }
            ResumePending = false;
        }
        else
        {
            if (!Shot.IsPaused)
            {
                PauseReason = LastTelemetry.StatusText ?? mode.ToString();
                Shot.Pause(time, $"drone in {mode} ({PauseReason})");
            }
            bool refused = LastVerdict is { Kind: VerdictKind.Rejected, Source: MessageSource.Operator } v && v.Time >= _resumeDeadline - 2.0;
            if (ResumePending && (time > _resumeDeadline || refused)) ResumePending = false;
        }
        if (Shot.IsPaused)
        {
            Shot.Observe(time, track);
            return;
        }

        var objective = Shot.Update(time, LastTelemetry, track);
        // the camera operator frames the subject as the director asked (gimbal offsets) and drives zoom, focus, recording
        if (CameraOp is not null && !Shot.IsFinished)
        {
            var gimbal = objective?.Gimbal;
            var cameraTrack = track;
            if (CameraMeasurement != null && Shot.ActiveSubjectId is string id)
                cameraTrack = CameraMeasurement(time, id) ?? track;
            var cam = CameraOp.Update(time, Shot.CurrentCameraSetup, LastTelemetry, cameraTrack, Shot.RecordingNow, ref gimbal, CameraClock.Of(Shot));
            if (objective is not null && !ReferenceEquals(gimbal, objective.Gimbal)) objective = objective with { Gimbal = gimbal };
            if (cam is not null) SendCamera(cam);
        }
        if (objective is not null && _host.Config.ReportBystanders && Tracker.Bystanders(time, LastTelemetry.Position) is { Length: > 0 } people)
        {
            // uninvolved people the camera sees: the drone keeps its distance from them (EASA: 30 m in A2, horizontal 1:1)
            objective = objective with { Bystanders = objective.Bystanders is { } b ? [.. b, .. people] : people };
            LastBystanders = people;
        }
        else if (objective is not null) LastBystanders = null;
        if (objective is not null) SendObjective(objective);

        if (Shot.IsFinished)
        {
            var end = ActivePlan?.EndAction ?? PlanEndAction.Hold;
            StopShot(sendStopCommand: false);
            var action = end switch
            {
                PlanEndAction.ReturnHome => CommandType.ReturnHome,
                PlanEndAction.Land => CommandType.Land,
                _ => CommandType.StopShot,
            };
            _pendingEnd = new CommandMessage(Header(MessageSource.Operator, 1.0), new VehicleCommand(action));
            _nextEndRetry = time;
            CheckDelivery(time);
        }
    }
}
