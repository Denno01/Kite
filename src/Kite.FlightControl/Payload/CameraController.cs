using Kite.Core.Camera;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Payload;

/// <summary>
/// The drone's side of the camera: checks every request against what the camera can do (<see cref="CameraSpec"/>),
/// clips it and says what was changed, and queues the result for the camera. Autofocus, automatic exposure and the
/// zoom and focus motors are the camera's own job; their state comes back as <see cref="CameraStatus"/>.
/// Nothing here can affect flight: the camera is a payload.
/// </summary>
public sealed class CameraController
{
    private readonly CameraSpec _cam;
    private CameraSettings? _pending;

    public CameraController(CameraSpec camera) => _cam = camera;

    /// <summary>Last status reported by the camera.</summary>
    public CameraStatus? Status { get; private set; }

    public void OnStatus(CameraStatus? status) { if (status is not null) Status = status; }

    /// <summary>Settings to send to the camera now (merged since the last call), or null.</summary>
    public CameraSettings? TakePending()
    {
        var p = _pending;
        _pending = null;
        return p;
    }

    /// <summary>Clips <paramref name="request"/> to the camera, queues it, and returns what had to change (empty = as asked).</summary>
    public List<string> Apply(CameraSettings request, bool airborne)
    {
        var notes = new List<string>();
        var s = Clip(request, airborne, notes);
        _pending = _pending is null ? s : _pending.Merge(s);
        return notes;
    }

    /// <summary>The request reduced to what this camera can do; <paramref name="notes"/> explains each change.</summary>
    public CameraSettings Clip(CameraSettings r, bool airborne, List<string> notes)
    {
        string? res = r.Resolution;
        if (res is not null && !_cam.Resolutions.Contains(res))
        {
            notes.Add($"{res} not available: {_cam.Resolutions[0]}");
            res = _cam.Resolutions[0];
        }
        double? fps = r.FrameRate;
        if (fps is double f && !_cam.FrameRates.Any(x => System.Math.Abs(x - f) < 0.01))
        {
            double best = _cam.FrameRates.Where(x => x <= f).DefaultIfEmpty(_cam.FrameRates.Min()).Max();
            notes.Add($"{f:0.##} fps not available: {best:0.##} fps");
            fps = best;
        }
        double frameRate = fps ?? Status?.FrameRate ?? 30;

        double? shutter = r.ShutterTime(frameRate);
        if (shutter is double t)
        {
            double max = System.Math.Min(_cam.ShutterMaxS, 1.0 / frameRate);
            double c = System.Math.Clamp(t, _cam.ShutterMinS, max);
            if (System.Math.Abs(c - t) > 1e-9) notes.Add($"shutter 1/{1 / t:0} not possible at {frameRate:0.##} fps: 1/{1 / c:0}");
            shutter = c;
        }

        double? aperture = r.Aperture;
        if (aperture is double n && (n < _cam.ApertureMin - 1e-6 || n > _cam.ApertureMax + 1e-6))
        {
            double c = System.Math.Clamp(n, _cam.ApertureMin, _cam.ApertureMax);
            notes.Add(_cam.FixedAperture ? $"fixed aperture f/{_cam.ApertureMin:0.#}" : $"f/{n:0.#} outside the lens (f/{_cam.ApertureMin:0.#}-f/{_cam.ApertureMax:0.#}): f/{c:0.#}");
            aperture = c;
        }

        double? iso = Clamp(r.Iso, _cam.IsoMin, _cam.IsoMax, "ISO", notes);
        double? isoMax = Clamp(r.IsoMax, _cam.IsoMin, _cam.IsoMax, "max ISO", notes);

        double? nd = r.Nd;
        if (nd is double fnd)
        {
            double nearest = _cam.NdFilters.MinBy(x => System.Math.Abs(System.Math.Log2(x) - System.Math.Log2(System.Math.Max(fnd, 1))));
            if (System.Math.Abs(nearest - fnd) > 1e-6) notes.Add($"no ND{fnd:0}: ND{nearest:0}");
            nd = nearest;
            if (!_cam.VariableNd && airborne && Status is not null && System.Math.Abs(nd.Value - Status.Nd) > 1e-6)
            {
                notes.Add($"ND filters are changed on the ground (ND{Status.Nd:0} fitted)");
                nd = null;
            }
        }

        double? comp = Clamp(r.ExposureCompensationEv, -3, 3, "exposure compensation", notes);
        double? wb = Clamp(r.WhiteBalanceK, 2000, 10000, "white balance", notes);

        FocusMode? focus = r.Focus;
        double? focusDist = r.FocusDistanceM;
        if (!_cam.Autofocus && (focus is not null || focusDist is not null))
        {
            notes.Add("fixed-focus lens: focus cannot be set");
            focus = null;
            focusDist = null;
        }
        else if (focusDist is double fd && fd < _cam.MinFocusM)
        {
            notes.Add($"closest focus is {_cam.MinFocusM:0.#} m");
            focusDist = _cam.MinFocusM;
        }

        double? focal = r.FocalLengthMm;
        if (focal is double fl)
        {
            double c = System.Math.Clamp(fl, _cam.WideFocal35Mm, _cam.TeleFocal35Mm);
            if (System.Math.Abs(c - fl) > 0.05) notes.Add($"{fl:0} mm outside the zoom ({_cam.WideFocal35Mm:0}-{_cam.TeleFocal35Mm:0} mm): {c:0} mm");
            focal = c;
        }

        double? zoomTime = r.ZoomTimeS is double zt ? System.Math.Clamp(zt, 0, 600) : null;

        PictureProfile? profile = r.Profile;
        if (profile == PictureProfile.Log && !_cam.LogProfile)
        {
            notes.Add("no log profile: flat");
            profile = PictureProfile.Flat;
        }

        return new CameraSettings
        {
            Resolution = res, FrameRate = fps, Exposure = r.Exposure, ShutterS = shutter, Aperture = aperture, Iso = iso, IsoMax = isoMax,
            Nd = nd, ExposureCompensationEv = comp, WhiteBalanceK = wb, Focus = focus, FocusDistanceM = focusDist,
            FocalLengthMm = focal, ZoomTimeS = focal is null ? null : zoomTime, Profile = profile, Record = r.Record,
        };
    }

    private static double? Clamp(double? v, double lo, double hi, string what, List<string> notes)
    {
        if (v is not double x) return null;
        double c = System.Math.Clamp(x, lo, hi);
        if (System.Math.Abs(c - x) > 1e-9) notes.Add($"{what} {x:0.##} outside {lo:0.##}-{hi:0.##}: {c:0.##}");
        return c;
    }
}
