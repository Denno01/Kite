using Kite.Core.Geo;
using Kite.Core.Math;

namespace Kite.Core.Vehicle;

/// <summary>
/// Flight envelope and failsafe timing enforced by the fly-by-wire. Defaults are conservative values for a
/// privately built drone flown in the EASA Open category (A3) and must be reviewed for each site and operation.
/// Every objective coming from the AI is clipped to these limits; the FBW never trusts the sender to respect them.
/// </summary>
public sealed record OperationalLimits
{
    // ---- Altitude -----------------------------------------------------------------------------------------
    /// <summary>Legal ceiling above ground (EASA Open category: 120 m). Also used by the invariant monitor.</summary>
    public double MaxAltitudeAgl { get; init; } = 120.0;
    /// <summary>The FBW keeps targets this far below the ceiling, to absorb overshoot and baro error.</summary>
    public double CeilingMargin { get; init; } = 5.0;
    /// <summary>Lowest altitude an AI objective may command (landing is a separate, pilot/FBW decision).</summary>
    public double MinShotAltitudeAgl { get; init; } = 3.0;

    // ---- Horizontal --------------------------------------------------------------------------------------
    /// <summary>Visual-line-of-sight bubble around the remote pilot (m). Configure per site and per pilot.</summary>
    public double MaxDistanceFromPilot { get; init; } = 300.0;
    /// <summary>Distance the FBW keeps from every geofence boundary.</summary>
    public double GeofenceMargin { get; init; } = 5.0;
    /// <summary>Minimum 3D distance from the tracked subject.</summary>
    public double MinSubjectStandoff { get; init; } = 5.0;

    // ---- Kinematics --------------------------------------------------------------------------------------
    public double MaxHorizontalSpeed { get; init; } = 12.0;
    public double MaxClimbRate { get; init; } = 3.0;
    public double MaxDescentRate { get; init; } = 2.0;
    public double MaxHorizontalAccel { get; init; } = 4.0;
    public double MaxVerticalAccel { get; init; } = 3.0;
    public double MaxJerk { get; init; } = 8.0;
    public double MaxTiltDeg { get; init; } = 35.0;
    /// <summary>Largest tilt of the vehicle on the ground (estimated) that still allows arming: a sloping pad or uneven legs.</summary>
    public double MaxArmTiltDeg { get; init; } = 10.0;
    public double MaxYawRateDeg { get; init; } = 90.0;
    /// <summary>Speed used by manual position-assist mode at full stick.</summary>
    public double ManualMaxHorizontalSpeed { get; init; } = 8.0;
    /// <summary>
    /// Absolute ground-speed cap that no configuration, mode or objective can exceed. Kept below 19 m/s: the EASA
    /// class C1 maximum and the limit proposed for privately built drones in A3 (EASA Opinion 06/2026).
    /// </summary>
    public double AbsoluteMaxGroundSpeed { get; init; } = 18.0;
    /// <summary>Ground-speed cap while the pilot's low-speed switch is on (5 m/s = STS-01 / PDRA-S01; use 3 m/s for C2-like operations).</summary>
    public double LowSpeedLimit { get; init; } = 3.0;

    // ---- People ------------------------------------------------------------------------------------------
    /// <summary>Minimum horizontal distance from an uninvolved person (EASA AMC1 UAS.OPEN.040(1): at least 30 m).</summary>
    public double MinBystanderDistance { get; init; } = 30.0;
    /// <summary>The bystander distance is also at least this many seconds of flight at the current speed limit (AMC: 2 s).</summary>
    public double BystanderTimeHorizonS { get; init; } = 2.0;
    /// <summary>Altitude for the traffic-avoidance descent (EASA GM: descend below about 10 m when manned traffic is seen).</summary>
    public double TrafficAvoidAltitudeAgl { get; init; } = 10.0;

    // ---- Automatic manoeuvres ----------------------------------------------------------------------------
    public double TakeoffAltitudeAgl { get; init; } = 5.0;
    public double TakeoffClimbRate { get; init; } = 1.5;
    /// <summary>Highest height a return home climbs to (m AGL); see <see cref="ReturnAltitudeFor"/>.</summary>
    public double ReturnAltitudeAgl { get; init; } = 30.0;
    /// <summary>
    /// Half-angle of the return cone above home (deg from vertical): the height a return needs grows with the distance
    /// from home, distance / tan(angle), so 45 deg = 1 m of height per metre of distance. Near the pad there is nothing to
    /// clear (the take-off spot was chosen clear) and the drone comes straight back; far away it climbs over trees and
    /// buildings it cannot see. Same idea as PX4's RTL_CONE_ANG.
    /// </summary>
    public double ReturnConeHalfAngleDeg { get; init; } = 45.0;
    /// <summary>A return never flies lower than this (m AGL): above people's heads.</summary>
    public double ReturnMinAltitudeAgl { get; init; } = 3.0;
    public double ReturnSpeed { get; init; } = 6.0;

    /// <summary>
    /// Height to fly a return home at, from <paramref name="currentAgl"/> and the horizontal distance to home: the cone
    /// height (distance / tan(half-angle), between <see cref="ReturnMinAltitudeAgl"/> and <see cref="ReturnAltitudeAgl"/>)
    /// when the drone is below it, otherwise the current height (a return never descends before reaching home). Capped
    /// by the ceiling.
    /// </summary>
    public double ReturnAltitudeFor(double currentAgl, double distanceToHomeM)
    {
        double angle = System.Math.Clamp(ReturnConeHalfAngleDeg, 1, 89) * System.Math.PI / 180;
        double cone = distanceToHomeM / System.Math.Tan(angle);
        double needed = System.Math.Clamp(cone, ReturnMinAltitudeAgl, System.Math.Max(ReturnMinAltitudeAgl, ReturnAltitudeAgl));
        return System.Math.Min(System.Math.Max(currentAgl, needed), EffectiveCeilingAgl);
    }
    public double LandingSpeed { get; init; } = 0.7;
    /// <summary>Faster descent allowed above this altitude while landing.</summary>
    public double LandingSlowdownAltitude { get; init; } = 8.0;

    // ---- Objectives --------------------------------------------------------------------------------------
    /// <summary>Upper bound for the time-to-live of an AI objective; larger requested TTLs are clamped.</summary>
    public double MaxObjectiveTtl { get; init; } = 1.0;
    /// <summary>Maximum accepted objective rate (Hz). Faster streams are throttled.</summary>
    public double MaxObjectiveRateHz { get; init; } = 50.0;

    // ---- Failsafes ---------------------------------------------------------------------------------------
    /// <summary>Laptop (AI/operator) link considered lost after this many seconds without any valid message.</summary>
    public double LaptopLinkTimeout { get; init; } = 1.0;
    /// <summary>While the laptop link is lost the drone holds position; after this delay it returns home.</summary>
    public double LaptopLinkLossReturnDelay { get; init; } = 10.0;
    /// <summary>Pilot RC link considered lost after this many seconds without a valid frame.</summary>
    public double RcLinkTimeout { get; init; } = 0.5;
    /// <summary>Return home when the battery estimate falls below this fraction.</summary>
    public double BatteryLowFraction { get; init; } = 0.25;
    /// <summary>Forced landing when the battery estimate falls below this fraction (after <see cref="BatteryCriticalGraceS"/>).</summary>
    public double BatteryCriticalFraction { get; init; } = 0.12;
    /// <summary>
    /// At critical battery the drone first stops and holds for this long, counting down, so the pilot can take over
    /// (sticks, MANUAL, return switch) and land somewhere better; then it lands in place. 0 = land at once. Only with
    /// the RC link up and a position: otherwise there is nobody to take over and it lands at once.
    /// </summary>
    public double BatteryCriticalGraceS { get; init; } = 10.0;
    /// <summary>Last reserve: below this fraction the drone lands in place at once, even after a pilot takeover (the pilot can still override).</summary>
    public double BatteryReserveFraction { get; init; } = 0.05;
    /// <summary>If the vehicle stays farther than this from its reference for <see cref="TrackingLossTime"/>, it holds and alerts.</summary>
    public double TrackingLossDistance { get; init; } = 15.0;
    public double TrackingLossTime { get; init; } = 3.0;

    // ---- Pilot authority ---------------------------------------------------------------------------------
    /// <summary>When true, moving any stick beyond the threshold during an automatic mode hands control to the pilot.</summary>
    public bool PilotStickOverride { get; init; } = true;
    public double StickOverrideThreshold { get; init; } = 0.25;
    /// <summary>When false, arming is only possible from the pilot's RC (recommended).</summary>
    public bool AllowOperatorArm { get; init; } = false;
    /// <summary>
    /// When true, the operator's dashboard can stop the motors (emergency kill, held for a second on the dashboard so a
    /// slip of the mouse does not do it). The pilot's kill switch always can; the AI never can.
    /// </summary>
    public bool AllowOperatorTerminate { get; init; } = true;

    public double MaxTiltRad => MaxTiltDeg * MathUtil.Deg2Rad;
    public double MaxYawRateRad => MaxYawRateDeg * MathUtil.Deg2Rad;
    /// <summary>Altitude above ground the FBW actually allows targets up to.</summary>
    public double EffectiveCeilingAgl => MaxAltitudeAgl - CeilingMargin;

    /// <summary>Apply the stricter ceiling before computing margins or return altitudes.</summary>
    public OperationalLimits AtSite(SiteConfig site) =>
        this with { MaxAltitudeAgl = System.Math.Min(MaxAltitudeAgl, site.Geofence.MaxAltitudeAgl) };

    public static OperationalLimits Default { get; } = new();
}

/// <summary>Everything specific to one flying site and session.</summary>
public sealed record SiteConfig
{
    public string Name { get; init; } = "Default site";
    public Geofence Geofence { get; init; } = new();
    /// <summary>Remote pilot position (NED, relative to home), used for the VLOS distance limit.</summary>
    public Vec3 PilotPosition { get; init; } = Vec3.Zero;
    /// <summary>Optional geographic origin of the NED frame (for logs, Remote ID and importing UAS zones).</summary>
    public GeoReference? Origin { get; init; }
}
