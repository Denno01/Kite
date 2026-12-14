using System.Text.Json.Serialization;
using Kite.Core.Vehicle;

namespace Kite.Core.Camera;

/// <summary>How the exposure is set: by the camera, or with some values fixed by the director.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ExposureMode>))]
public enum ExposureMode
{
    /// <summary>The camera chooses everything (shutter kept near 180 degrees, aperture around f/5.6, then ISO).</summary>
    Auto,
    /// <summary>Shutter and aperture fixed; ISO fixed too, or automatic up to <see cref="CameraSettings.IsoMax"/> when not given.</summary>
    Manual,
    /// <summary>Shutter fixed (e.g. 180 degrees for natural motion blur); the camera picks aperture, then ISO.</summary>
    ShutterPriority,
    /// <summary>Aperture fixed (depth of field); the camera picks the shutter, then ISO.</summary>
    AperturePriority,
}

/// <summary>Where the camera focuses.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<FocusMode>))]
public enum FocusMode
{
    /// <summary>Continuous autofocus on the centre of the frame.</summary>
    Auto,
    /// <summary>Focus on the tracked subject: the vision model keeps sending its distance.</summary>
    Subject,
    /// <summary>Fixed distance (<see cref="CameraSettings.FocusDistanceM"/>).</summary>
    Manual,
    Infinity,
}

[JsonConverter(typeof(JsonStringEnumConverter<PictureProfile>))]
public enum PictureProfile { Standard, Flat, Log }

/// <summary>
/// Camera settings: the director's request in a plan, or a change sent over the link. Every field is optional: a
/// missing field means "leave it as it is" (in a plan: "the camera's default"). Shutter can be given as a time
/// (<see cref="ShutterS"/>) or as an angle at the frame rate (180 = half the frame time, the cinema standard).
/// Focal length is 35 mm-equivalent.
/// </summary>
public sealed record CameraSettings
{
    /// <summary>"3840x2160", "1920x1080"...</summary>
    public string? Resolution { get; init; }
    public double? FrameRate { get; init; }
    public ExposureMode? Exposure { get; init; }
    public double? ShutterS { get; init; }
    public double? ShutterAngleDeg { get; init; }
    /// <summary>f-number (2.8 = f/2.8).</summary>
    public double? Aperture { get; init; }
    public double? Iso { get; init; }
    /// <summary>Highest ISO the automatic exposure may use (noise limit).</summary>
    public double? IsoMax { get; init; }
    /// <summary>ND filter factor (16 = ND16, 4 stops). Without a variable ND this is the filter fitted before take-off.</summary>
    public double? Nd { get; init; }
    /// <summary>Exposure compensation (EV): + brighter, - darker.</summary>
    public double? ExposureCompensationEv { get; init; }
    /// <summary>Colour temperature (K); null = automatic white balance.</summary>
    public double? WhiteBalanceK { get; init; }
    public FocusMode? Focus { get; init; }
    public double? FocusDistanceM { get; init; }
    /// <summary>35 mm-equivalent focal length (zoom).</summary>
    public double? FocalLengthMm { get; init; }
    /// <summary>
    /// Time to reach <see cref="FocalLengthMm"/> (s): the zoom moves there at an even speed, a smooth move for the
    /// footage (never faster than the motor). Null or 0 = as fast as the motor goes. A stream of targets, each with the
    /// time to the next, gives a continuous zoom.
    /// </summary>
    public double? ZoomTimeS { get; init; }
    /// <summary>
    /// Operator only: true takes the zoom from the AI (its zoom requests are then ignored), false gives it back. An
    /// operator message with a focal length takes the zoom too. Pilot &gt; failsafes &gt; operator &gt; AI.
    /// </summary>
    public bool? OperatorZoom { get; init; }
    public PictureProfile? Profile { get; init; }
    /// <summary>Start (true) or stop (false) recording.</summary>
    public bool? Record { get; init; }

    /// <summary>Shutter time: <see cref="ShutterS"/>, or the angle at the frame rate.</summary>
    public double? ShutterTime(double frameRate) =>
        ShutterS ?? (ShutterAngleDeg is double a && frameRate > 0 ? a / 360.0 / frameRate : null);

    /// <summary>These settings with every field that <paramref name="over"/> sets replaced.</summary>
    public CameraSettings Merge(CameraSettings? over) => over is null ? this : new()
    {
        Resolution = over.Resolution ?? Resolution,
        FrameRate = over.FrameRate ?? FrameRate,
        Exposure = over.Exposure ?? Exposure,
        // a shutter given one way replaces one given the other way
        ShutterS = over.ShutterS ?? (over.ShutterAngleDeg is null ? ShutterS : null),
        ShutterAngleDeg = over.ShutterAngleDeg ?? (over.ShutterS is null ? ShutterAngleDeg : null),
        Aperture = over.Aperture ?? Aperture,
        Iso = over.Iso ?? Iso,
        IsoMax = over.IsoMax ?? IsoMax,
        Nd = over.Nd ?? Nd,
        ExposureCompensationEv = over.ExposureCompensationEv ?? ExposureCompensationEv,
        WhiteBalanceK = over.WhiteBalanceK ?? WhiteBalanceK,
        Focus = over.Focus ?? Focus,
        FocusDistanceM = over.FocusDistanceM ?? FocusDistanceM,
        FocalLengthMm = over.FocalLengthMm ?? FocalLengthMm,
        ZoomTimeS = over.FocalLengthMm is not null ? over.ZoomTimeS : over.ZoomTimeS ?? ZoomTimeS,
        OperatorZoom = over.OperatorZoom ?? OperatorZoom,
        Profile = over.Profile ?? Profile,
        Record = over.Record ?? Record,
    };

    /// <summary>True when every number is finite (link validation).</summary>
    public bool IsFinite =>
        new[] { FrameRate, ShutterS, ShutterAngleDeg, Aperture, Iso, IsoMax, Nd, ExposureCompensationEv, WhiteBalanceK, FocusDistanceM, FocalLengthMm, ZoomTimeS }
            .All(v => v is null || double.IsFinite(v.Value));
}

/// <summary>What the camera is actually doing (telemetry).</summary>
public sealed record CameraStatus
{
    public string Resolution { get; init; } = "1920x1080";
    public double FrameRate { get; init; } = 30;
    public ExposureMode Exposure { get; init; }
    public double ShutterS { get; init; }
    public double Aperture { get; init; }
    public double Iso { get; init; }
    public double Nd { get; init; } = 1;
    public double ExposureCompensationEv { get; init; }
    public double? WhiteBalanceK { get; init; }
    public FocusMode Focus { get; init; }
    public double FocusDistanceM { get; init; }
    public double FocalLengthMm { get; init; }
    /// <summary>Total zoom (optical x digital) relative to the wide end.</summary>
    public double ZoomRatio { get; init; } = 1;
    public PictureProfile Profile { get; init; }
    public bool Recording { get; init; }
    /// <summary>Metered exposure error (EV): + overexposed, - underexposed, after compensation.</summary>
    public double ExposureErrorEv { get; init; }
}

/// <summary>Photographic arithmetic shared by the drone, the planner and the simulator.</summary>
public static class Optics
{
    /// <summary>
    /// Exposure value of camera settings, referred to ISO 100: log2(N^2 / t) + log2(ND) - log2(ISO / 100). A scene of
    /// light value EV100 is exposed correctly when the settings have the same value.
    /// </summary>
    public static double SettingsEv(double aperture, double shutterS, double iso, double nd = 1) =>
        System.Math.Log2(aperture * aperture / shutterS) + System.Math.Log2(System.Math.Max(nd, 1)) - System.Math.Log2(iso / 100.0);

    /// <summary>Exposure error (EV, + overexposed) of settings in a scene, after compensation (+ comp = brighter on purpose).</summary>
    public static double ExposureErrorEv(double sceneEv100, double aperture, double shutterS, double iso, double nd = 1, double compensationEv = 0) =>
        sceneEv100 + compensationEv - SettingsEv(aperture, shutterS, iso, nd);

    /// <summary>Real (not 35 mm-equivalent) focal length of the optics at a total zoom, in mm (digital zoom does not change it).</summary>
    public static double RealFocalMm(CameraSpec cam, double zoom) =>
        cam.WideFocal35Mm * System.Math.Min(System.Math.Max(zoom, 1), cam.OpticalZoomMax) * cam.SensorWidthMm / 36.0;

    /// <summary>
    /// Diameter of the blur circle of a point at <paramref name="subjectM"/> when focused at <paramref name="focusM"/>,
    /// in output pixels across <paramref name="imageWidthPx"/> (digital zoom crops the sensor, so it enlarges the blur).
    /// </summary>
    public static double BlurPx(CameraSpec cam, double zoom, double aperture, double focusM, double subjectM, int imageWidthPx)
    {
        double f = RealFocalMm(cam, zoom);
        double d = System.Math.Max(subjectM, 0.05) * 1000, s = System.Math.Max(focusM, 0.05) * 1000;
        double blurMm = s > 1e6 ? f * f / (aperture * d) : f * f / (aperture * System.Math.Max(s - f, 1e-3)) * System.Math.Abs(d - s) / d;
        double digital = System.Math.Max(1, System.Math.Max(zoom, 1) / cam.OpticalZoomMax);
        double croppedWidthMm = cam.SensorWidthMm / digital;
        return blurMm / croppedWidthMm * imageWidthPx;
    }

    /// <summary>Hyperfocal distance (m) for a blur limit of <paramref name="maxBlurPx"/> output pixels.</summary>
    public static double HyperfocalM(CameraSpec cam, double zoom, double aperture, int imageWidthPx, double maxBlurPx = 2)
    {
        double f = RealFocalMm(cam, zoom);
        double cocMm = maxBlurPx * cam.SensorWidthMm / imageWidthPx;
        return (f * f / (aperture * cocMm) + f) / 1000;
    }

    /// <summary>Width in pixels of a resolution string ("3840x2160" -> 3840); 1920 if it cannot be read.</summary>
    public static int WidthPx(string? resolution) =>
        resolution is not null && resolution.Split('x') is [var w, _] && int.TryParse(w, out int px) && px > 0 ? px : 1920;
}
