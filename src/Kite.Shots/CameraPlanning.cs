using Kite.Core.Camera;
using Kite.Core.Vehicle;

namespace Kite.Shots;

/// <summary>
/// Pre-flight check of the director's camera setups against the camera (<see cref="CameraSpec"/>) and the light: can
/// this camera deliver what the plan asks for? Errors are things it cannot do (an aperture the lens does not have, a
/// shutter longer than a frame, focus on a fixed-focus lens, too much light for any ND filter it has); warnings are
/// compromises (digital zoom, a shutter far from 180 degrees, an ND to fit before take-off).
/// </summary>
public static class CameraPlanning
{
    /// <param name="sceneEv100">Expected scene brightness (EV at ISO 100): 15 full sun, 14 bright day, 12 overcast.</param>
    public static List<RouteIssue> Check(ShotPlan plan, CameraSpec cam, double sceneEv100)
    {
        var issues = new List<RouteIssue>();
        var seen = new HashSet<string>();
        void Add(RouteIssueLevel level, int wp, string where, string msg)
        {
            if (seen.Add(msg)) issues.Add(new RouteIssue(level, wp, false, $"{where}: {msg}"));
        }

        void CheckOne(CameraSetup? setup, int wp, string where)
        {
            if (setup is null) return;
            foreach (var (level, msg) in Problems(setup, cam, sceneEv100)) Add(level, wp, where, msg);
        }

        CheckOne(plan.CameraSetup, -1, "camera");
        for (int i = 0; i < plan.Segments.Length; i++)
        {
            var seg = plan.Segments[i];
            if (seg.CameraSetup is not null) CheckOne(CameraSetup.Chain(plan.CameraSetup, seg.CameraSetup), -1, $"segment {i + 1} camera");
            for (int k = 0; k < (seg.Waypoints?.Length ?? 0); k++)
                if (seg.Waypoints![k].CameraSetup is { } wc)
                    CheckOne(CameraSetup.Chain(plan.CameraSetup, seg.CameraSetup, wc), k, $"WP{k + 1} camera");
        }
        return issues;
    }

    /// <summary>What this camera cannot do (errors) or does only with a compromise (warnings) for one setup.</summary>
    public static IEnumerable<(RouteIssueLevel Level, string Message)> Problems(CameraSetup setup, CameraSpec cam, double sceneEv100)
    {
        const RouteIssueLevel E = RouteIssueLevel.Error, W = RouteIssueLevel.Warning;
        var s = setup.Settings ?? new CameraSettings();
        double fps = s.FrameRate ?? 30;

        if (s.Resolution is string r && !cam.Resolutions.Contains(r)) yield return (E, $"{r} is not available ({string.Join(", ", cam.Resolutions)})");
        if (s.FrameRate is double f && !cam.FrameRates.Any(x => System.Math.Abs(x - f) < 0.01))
            yield return (E, $"{f:0.##} fps is not available ({string.Join(", ", cam.FrameRates.Select(x => x.ToString("0.##")))})");

        double? shutter = s.ShutterTime(fps);
        if (shutter is double t)
        {
            if (t > 1.0 / fps + 1e-9) yield return (E, $"shutter 1/{1 / t:0} is longer than a frame at {fps:0.##} fps");
            else if (t < cam.ShutterMinS) yield return (E, $"shutter 1/{1 / t:0} is faster than the camera's 1/{1 / cam.ShutterMinS:0}");
            else if (t > cam.ShutterMaxS + 1e-9) yield return (E, $"shutter 1/{1 / t:0} is slower than the camera's 1/{1 / cam.ShutterMaxS:0}");
            else
            {
                double stops = System.Math.Log2(t * 2 * fps);
                if (System.Math.Abs(stops) > 1)
                    yield return (W, $"shutter 1/{1 / t:0} is {System.Math.Abs(stops):0.#} stops from 180 degrees (1/{2 * fps:0}): motion will look {(stops < 0 ? "choppy" : "smeared")}");
            }
        }

        if (s.Aperture is double n && (n < cam.ApertureMin - 1e-6 || n > cam.ApertureMax + 1e-6))
            yield return (E, cam.FixedAperture ? $"f/{n:0.#} asked, but the lens has a fixed f/{cam.ApertureMin:0.#}"
                : $"f/{n:0.#} is outside the lens (f/{cam.ApertureMin:0.#}-f/{cam.ApertureMax:0.#})");

        if (s.FocalLengthMm is double fl)
        {
            double opticalTele = cam.WideFocal35Mm * cam.OpticalZoomMax;
            if (fl > cam.TeleFocal35Mm + 0.5) yield return (E, $"{fl:0} mm is beyond the zoom ({cam.WideFocal35Mm:0}-{cam.TeleFocal35Mm:0} mm)");
            else if (fl < cam.WideFocal35Mm - 0.5) yield return (E, $"{fl:0} mm is wider than the lens ({cam.WideFocal35Mm:0} mm)");
            else if (fl > opticalTele + 0.5) yield return (W, $"{fl:0} mm needs digital zoom beyond {opticalTele:0} mm: less detail");
        }
        if (setup.Framing?.SubjectHeight is not null && cam.MaxZoom <= 1.0001)
            yield return (W, "the camera cannot zoom: the subject's size in the frame depends on the distance only");
        if (setup.Zoom is { } z)
        {
            if (cam.MaxZoom <= 1.0001) yield return (E, $"{z}: this camera has no zoom");
            else
            {
                double opticalTele = cam.WideFocal35Mm * cam.OpticalZoomMax;
                foreach (var fm in new[] { z.FromMm, z.ToMm }.OfType<double>())
                {
                    if (fm > cam.TeleFocal35Mm + 0.5) yield return (E, $"{z}: {fm:0} mm is beyond the zoom ({cam.WideFocal35Mm:0}-{cam.TeleFocal35Mm:0} mm)");
                    else if (fm < cam.WideFocal35Mm - 0.5) yield return (E, $"{z}: {fm:0} mm is wider than the lens ({cam.WideFocal35Mm:0} mm)");
                    else if (fm > opticalTele + 0.5) yield return (W, $"{z}: {fm:0} mm needs digital zoom beyond {opticalTele:0} mm: less detail");
                }
                // a zoom faster than the motor is played at the motor's speed
                if (z.ToMm is double to && z.DurationS is double d)
                {
                    double from = z.FromMm ?? cam.WideFocal35Mm, need = System.Math.Abs(System.Math.Log(to / from)) / System.Math.Log(System.Math.Max(1.0001, cam.MaxZoom)) * cam.ZoomTravelS;
                    if (need > d * 1.5 + 0.5) yield return (W, $"{z}: the zoom motor needs about {need:0.#} s for that");
                }
            }
        }

        if (!cam.Autofocus && (s.Focus is not null || s.FocusDistanceM is not null))
            yield return (E, "the lens has fixed focus: focus cannot be set");
        else if (s.FocusDistanceM is double fd && fd < cam.MinFocusM)
            yield return (E, $"focus at {fd:0.#} m is closer than the lens can ({cam.MinFocusM:0.#} m)");

        if (s.Profile == PictureProfile.Log && !cam.LogProfile) yield return (W, "the camera has no log profile: it will record flat");
        if (s.Iso is double iso && (iso < cam.IsoMin || iso > cam.IsoMax)) yield return (E, $"ISO {iso:0} is outside {cam.IsoMin:0}-{cam.IsoMax:0}");

        foreach (var p in ExposureProblems(s, cam, sceneEv100, fps)) yield return p;
    }

    /// <summary>
    /// Can the exposure work in this light? With what the director fixed (shutter, aperture, ISO, ND), the free values
    /// span a range of exposures; the scene must fall inside it (half a stop of tolerance).
    /// </summary>
    private static IEnumerable<(RouteIssueLevel, string)> ExposureProblems(CameraSettings s, CameraSpec cam, double ev, double fps)
    {
        var mode = s.Exposure ?? ExposureMode.Auto;
        double nd = s.Nd ?? 1;
        double maxShutter = System.Math.Min(cam.ShutterMaxS, 1.0 / fps);
        double isoHi = System.Math.Clamp(s.IsoMax ?? cam.IsoMax, cam.IsoMin, cam.IsoMax);
        double isoLo = cam.IsoMin;
        if (s.Iso is double fixedIso && mode == ExposureMode.Manual) isoLo = isoHi = System.Math.Clamp(fixedIso, cam.IsoMin, cam.IsoMax);
        double t180 = System.Math.Clamp(1.0 / (2 * fps), cam.ShutterMinS, maxShutter);
        double comp = s.ExposureCompensationEv ?? 0;
        double target = ev + comp;

        // the darkest and the brightest settings the camera may use in this mode
        (double nMin, double nMax) = mode switch
        {
            ExposureMode.Manual or ExposureMode.AperturePriority when s.Aperture is double a => (a, a),
            _ => (cam.ApertureMin, cam.ApertureMax),
        };
        (double tMin, double tMax) = mode switch
        {
            ExposureMode.Manual or ExposureMode.ShutterPriority => (s.ShutterTime(fps) ?? t180, s.ShutterTime(fps) ?? t180),
            ExposureMode.Auto => (cam.ShutterMinS, maxShutter),
            _ => (cam.ShutterMinS, maxShutter),
        };
        double darkest = Core.Camera.Optics.SettingsEv(nMax, tMin, isoLo, nd);     // most light blocked
        double brightest = Core.Camera.Optics.SettingsEv(nMin, tMax, isoHi, nd);   // most light let in

        if (target > darkest + 0.5)
        {
            double over = target - darkest;
            double need = nd * System.Math.Pow(2, over);
            double? filter = cam.NdFilters.Where(x => x >= need / 1.41).DefaultIfEmpty(double.NaN).Min();
            if (filter is double fnd && double.IsFinite(fnd) && fnd > nd)
                yield return (RouteIssueLevel.Error, $"{over:0.#} EV too bright at EV {ev:0} with these settings: fit an ND{fnd:0} filter before take-off (set nd: {fnd:0})");
            else
                yield return (RouteIssueLevel.Error, $"{over:0.#} EV too bright at EV {ev:0}, beyond the ND filters available: use a faster shutter or a smaller aperture");
        }
        else if (target < brightest - 0.5)
            yield return (RouteIssueLevel.Error, $"{brightest - target:0.#} EV too dark at EV {ev:0}: allow a higher ISO (isoMax), a wider aperture or a slower shutter");

        // automatic modes: keeping 180 degrees in bright light needs an ND
        if (mode is ExposureMode.Auto or ExposureMode.AperturePriority)
        {
            double nUse = mode == ExposureMode.AperturePriority && s.Aperture is double a2 ? a2 : cam.ApertureMax;
            double at180 = Core.Camera.Optics.SettingsEv(nUse, t180, cam.IsoMin, nd);
            if (target > at180 + 1.5)
            {
                double need = nd * System.Math.Pow(2, target - at180);
                double? filter = cam.NdFilters.Where(x => x >= need / 1.41).DefaultIfEmpty(double.NaN).Min();
                yield return (RouteIssueLevel.Warning, $"at EV {ev:0} the shutter will be far faster than 180 degrees (1/{2 * fps:0}): crisp, stuttering motion" +
                    (filter is double f2 && double.IsFinite(f2) ? $"; an ND{f2:0} keeps it natural" : ""));
            }
        }
    }
}
