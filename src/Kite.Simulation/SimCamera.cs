using Kite.Core.Camera;
using Kite.Core.Vehicle;

namespace Kite.Simulation;

/// <summary>
/// The camera itself, as the simulator sees it: zoom and focus motors with their travel times, autofocus, automatic
/// exposure (fixed values where the director asked for them) and recording. It receives the settings the drone checked
/// and reports a <see cref="CameraStatus"/>. Scene brightness is a single light value (EV at ISO 100).
/// </summary>
public sealed class SimCamera
{
    private readonly CameraSpec _c;
    private string _resolution;
    private double _fps = 30;
    private ExposureMode _mode = ExposureMode.Auto;
    private double? _shutterReq, _apertureReq, _isoReq;
    private double _isoMax;
    private double _nd = 1, _comp;
    private double? _wb;
    private FocusMode _focusMode;
    private double _focusTarget = 10;
    private double _zoomTarget = 1;
    private double _zoomRate = double.PositiveInfinity; // log-zoom per second asked for the current move (motor limit applies)
    private PictureProfile _profile = PictureProfile.Standard;
    private bool _recording;
    // state
    private double _zoom = 1, _focus = 10, _shutter = 1.0 / 60, _aperture, _iso = 100, _meteredEv = double.NaN;

    public SimCamera(CameraSpec camera)
    {
        _c = camera;
        _resolution = camera.Resolutions.Length > 0 ? camera.Resolutions[0] : "1920x1080";
        _aperture = System.Math.Clamp(5.6, camera.ApertureMin, camera.ApertureMax);
        _isoMax = camera.IsoMax;
        _focusMode = camera.Autofocus ? FocusMode.Auto : FocusMode.Manual;
        _focus = camera.Autofocus ? 10 : FixedFocus();
    }

    public CameraSpec Spec => _c;
    public double ZoomRatio => _zoom;
    public double FocusDistanceM => _focus;

    /// <summary>Field of view as it is now (zoomed).</summary>
    public CameraSpec Current => _c.Zoomed(_zoom);

    private double FixedFocus() => _c.FixedFocusM > 0 ? _c.FixedFocusM : Optics.HyperfocalM(_c, 1, _c.ApertureMin, Optics.WidthPx(_resolution));

    /// <summary>Applies settings the drone sent (only the fields that are set).</summary>
    public void Apply(CameraSettings s)
    {
        if (s.Resolution is string r) _resolution = r;
        if (s.FrameRate is double f && f > 0) _fps = f;
        if (s.Exposure is ExposureMode m) { _mode = m; if (m == ExposureMode.Auto) _shutterReq = _apertureReq = _isoReq = null; }
        if (s.ShutterTime(_fps) is double t) _shutterReq = t;
        if (s.Aperture is double n) _apertureReq = n;
        if (s.Iso is double iso) _isoReq = iso;
        if (s.IsoMax is double im) _isoMax = im;
        if (s.Nd is double nd) _nd = nd;
        if (s.ExposureCompensationEv is double c) _comp = c;
        if (s.WhiteBalanceK is double wb) _wb = wb;
        if (s.Focus is FocusMode fm && _c.Autofocus) _focusMode = fm;
        if (s.FocusDistanceM is double fd && _c.Autofocus) _focusTarget = fd;
        if (s.FocalLengthMm is double fl)
        {
            _zoomTarget = System.Math.Clamp(fl / _c.WideFocal35Mm, 1, _c.MaxZoom);
            // a timed move: an even speed that arrives in ZoomTimeS
            _zoomRate = s.ZoomTimeS is double zt && zt > 0
                ? System.Math.Abs(System.Math.Log(_zoomTarget) - System.Math.Log(_zoom)) / zt
                : double.PositiveInfinity;
        }
        if (s.Profile is PictureProfile p) _profile = p;
        if (s.Record is bool rec) _recording = rec;
    }

    /// <param name="sceneEv100">Brightness of what the camera looks at (EV at ISO 100: 15 full sun, 12 overcast).</param>
    /// <param name="centreDistanceM">Distance to whatever is at the centre of the frame (for autofocus).</param>
    public void Step(double dt, double sceneEv100, double centreDistanceM)
    {
        if (!(dt > 0)) return;
        // zoom motor: constant speed in log space, wide to full tele in ZoomTravelS
        double maxZ = System.Math.Max(1, _c.MaxZoom);
        double rate = maxZ > 1 ? System.Math.Min(System.Math.Log(maxZ) / System.Math.Max(0.1, _c.ZoomTravelS), _zoomRate) : 0;
        double dz = System.Math.Log(_zoomTarget) - System.Math.Log(_zoom);
        _zoom = System.Math.Exp(System.Math.Log(_zoom) + System.Math.Clamp(dz, -rate * dt, rate * dt));

        // focus motor: constant speed in dioptres (1/m), closest focus to infinity in FocusTravelS
        if (_c.Autofocus)
        {
            double target = _focusMode switch
            {
                FocusMode.Auto => centreDistanceM,
                FocusMode.Infinity => 1e4,
                _ => _focusTarget,
            };
            target = System.Math.Clamp(target, _c.MinFocusM, 1e4);
            double dRate = 1.0 / _c.MinFocusM / System.Math.Max(0.05, _c.FocusTravelS);
            double d = 1 / _focus, dt0 = 1 / target;
            _focus = 1 / System.Math.Clamp(d + System.Math.Clamp(dt0 - d, -dRate * dt, dRate * dt), 1e-4, 1 / _c.MinFocusM);
        }
        else _focus = FixedFocus();

        // light meter: the automatic exposure follows the scene with a short lag
        _meteredEv = double.IsNaN(_meteredEv) ? sceneEv100 : _meteredEv + (sceneEv100 - _meteredEv) * System.Math.Min(1, dt / 0.4);
        Expose(_meteredEv);
    }

    /// <summary>Picks shutter, aperture and ISO for the mode, so that the settings' EV matches the target.</summary>
    private void Expose(double sceneEv)
    {
        double target = sceneEv + _comp;                       // the settings' EV that exposes correctly
        double maxShutter = System.Math.Min(_c.ShutterMaxS, 1.0 / _fps);
        double isoLo = _c.IsoMin, isoHi = System.Math.Clamp(_isoMax, _c.IsoMin, _c.IsoMax);
        double Ev(double n, double t, double iso) => Optics.SettingsEv(n, t, iso, _nd);
        double IsoFor(double n, double t) => System.Math.Clamp(100 * System.Math.Pow(2, Ev(n, t, 100) - target), isoLo, isoHi);
        double ShutterFor(double n, double iso) => System.Math.Clamp(n * n * System.Math.Max(_nd, 1) * 100 / iso / System.Math.Pow(2, target), _c.ShutterMinS, maxShutter);
        double ApertureFor(double t, double iso) => System.Math.Clamp(System.Math.Sqrt(t * System.Math.Pow(2, target) * iso / 100 / System.Math.Max(_nd, 1)), _c.ApertureMin, _c.ApertureMax);

        switch (_mode)
        {
            case ExposureMode.Manual:
                _shutter = System.Math.Clamp(_shutterReq ?? 1.0 / (2 * _fps), _c.ShutterMinS, maxShutter);
                _aperture = System.Math.Clamp(_apertureReq ?? _aperture, _c.ApertureMin, _c.ApertureMax);
                _iso = _isoReq is double fixedIso ? System.Math.Clamp(fixedIso, _c.IsoMin, _c.IsoMax) : IsoFor(_aperture, _shutter);
                break;
            case ExposureMode.ShutterPriority:
                _shutter = System.Math.Clamp(_shutterReq ?? 1.0 / (2 * _fps), _c.ShutterMinS, maxShutter);
                _aperture = ApertureFor(_shutter, isoLo);
                _iso = IsoFor(_aperture, _shutter);
                break;
            case ExposureMode.AperturePriority:
                _aperture = System.Math.Clamp(_apertureReq ?? _aperture, _c.ApertureMin, _c.ApertureMax);
                _shutter = ShutterFor(_aperture, isoLo);
                _iso = IsoFor(_aperture, _shutter);
                break;
            default:
                // keep the shutter at 180 degrees and the aperture around f/5.6 while ISO can absorb it
                _shutter = System.Math.Clamp(1.0 / (2 * _fps), _c.ShutterMinS, maxShutter);
                _aperture = System.Math.Clamp(5.6, _c.ApertureMin, _c.ApertureMax);
                _iso = IsoFor(_aperture, _shutter);
                if (Ev(_aperture, _shutter, _iso) < target - 0.01) { _aperture = ApertureFor(_shutter, _iso); _shutter = ShutterFor(_aperture, _iso); }
                else if (Ev(_aperture, _shutter, _iso) > target + 0.01) { _aperture = ApertureFor(_shutter, _iso); _iso = IsoFor(_aperture, _shutter); }
                break;
        }
    }

    public CameraStatus Status => new()
    {
        Resolution = _resolution,
        FrameRate = _fps,
        Exposure = _mode,
        ShutterS = _shutter,
        Aperture = _aperture,
        Iso = _iso,
        Nd = _nd,
        ExposureCompensationEv = _comp,
        WhiteBalanceK = _wb,
        Focus = _focusMode,
        FocusDistanceM = _focus,
        FocalLengthMm = _c.WideFocal35Mm * _zoom,
        ZoomRatio = _zoom,
        Profile = _profile,
        Recording = _recording,
        ExposureErrorEv = double.IsNaN(_meteredEv) ? 0 : Optics.ExposureErrorEv(_meteredEv, _aperture, _shutter, _iso, _nd, _comp),
    };
}
