using Kite.Core.Math;
using Kite.FlightControl.Supervisor;
using Kite.Shots;

namespace Kite.Testbed;

public enum FeasibilityStatus { EstimatedFeasible, InsufficientBattery, Indeterminate }

public sealed record FeasibilityReport(FeasibilityStatus Status, double DistanceM, double MissionSeconds,
    double RecoverySeconds, double RequiredFraction, double RemainingFraction, double ReserveFraction,
    double WindMps, IReadOnlyList<string> Warnings);

/// <summary>Simulator-only advisory budget; never grants authority or replaces FBW checks.</summary>
public static class MissionFeasibility
{
    public static FeasibilityReport Analyze(SimulationHost host, ShotPlan fitted)
    {
        var world = host.World;
        var lim = host.Fbw.Envelope.Limits;
        var battery = world.Config.Battery;
        var airframe = world.Config.Airframe;
        var wind = System.Math.Max(world.WindAtVehicle.Length, world.Wind.MeanNed.Length + 2 * world.Wind.GustSigma.Length);
        var warnings = new List<string>();
        double remaining = world.Battery.RemainingFraction;
        double reserve = lim.BatteryLowFraction;
        double seconds = 0, distance = 0, charge = 0, recovery = 0;
        bool uncertain = false, unknownPosition = false;
        var pos = world.Truth.Position;
        double Power(double speed, double climb)
        {
            double relative = speed + wind;
            double drag = System.Math.Max(airframe.LinearDrag.X, airframe.LinearDrag.Y) * relative
                + 0.5 * battery.AirDensity * System.Math.Max(airframe.QuadraticDragArea.X, airframe.QuadraticDragArea.Y) * relative * relative;
            double thrust = System.Math.Sqrt(airframe.HoverThrustN * airframe.HoverThrustN + drag * drag);
            return 4 * battery.RotorElectricalPowerW(thrust / 4) + battery.AvionicsPowerW
                + airframe.HoverThrustN * System.Math.Max(0, climb) / battery.PropulsionEfficiency;
        }
        void Budget(double time, double speed, double climb = 0)
        {
            seconds += time;
            // Coulomb budget at a pessimistic low loaded voltage; extra 20% for maneuvering/model uncertainty.
            charge += time * Power(speed, climb) * 1.2 / (3600 * battery.CapacityAh * battery.CellCount * 3.3);
        }

        if (ShotPlanJson.Validate(fitted).Count() != 0)
            return new(FeasibilityStatus.Indeterminate, 0, 0, 0, 0, remaining, reserve, wind, ["Invalid or empty plan."]);
        if (!host.Airborne)
        {
            var height = MissionFlight.TakeoffHeight(fitted);
            Budget(height / lim.MaxClimbRate + 10, 0, lim.MaxClimbRate);
            pos = pos.WithZ(-height);
        }
        foreach (var segment in fitted.Segments)
        {
            Budget(segment.TransitionS, lim.MaxHorizontalSpeed);
            if (segment.Waypoints is { Length: > 0 } route)
            {
                if (segment.TransitHeightM is double transit && transit > -pos.Z)
                {
                    Budget((transit + pos.Z) / lim.MaxClimbRate, 0, lim.MaxClimbRate);
                    pos = pos.WithZ(-transit);
                }
                var e = RoutePlanning.Estimate(route, lim, pos);
                var speed = System.Math.Min(lim.MaxHorizontalSpeed, route.Max(w => w.SpeedMps));
                Budget(e.DurationS, speed, lim.MaxClimbRate);
                distance += e.DistanceM;
                pos = RoutePlanning.Pos(route[^1]);
                if (unknownPosition)
                {
                    uncertain = true;
                    warnings.Add("Route starts after a subject-driven shot; transit distance may differ.");
                }
                unknownPosition = false;
            }
            else
            {
                double duration = segment.Until?.MaxS ?? segment.DurationS;
                if (duration <= 0)
                {
                    uncertain = true;
                    warnings.Add("An unlimited shot has no finite energy estimate; only known portions are budgeted.");
                }
                else Budget(duration, lim.MaxHorizontalSpeed);
                unknownPosition = true;
                uncertain = true;
            }
        }
        if (unknownPosition)
            warnings.Add("Subject-driven endpoint unknown; recovery uses the operating radius, not a verified path.");
        double mission = seconds;
        // Hold still needs recovery; even a local land plan gets a conservative backup home allowance.
        double back = unknownPosition ? lim.MaxDistanceFromPilot + host.FlightControlConfig.Site.PilotPosition.HorizontalLength : pos.HorizontalLength;
        double altitude = lim.ReturnAltitudeFor(unknownPosition ? lim.MaxAltitudeAgl : System.Math.Max(0, -pos.Z), back);
        if (!unknownPosition)
        {
            var path = PathPlanner.Plan(pos.Horizontal, Vec2.Zero, altitude, host.Fbw.Envelope);
            if (path.Count == 0)
            {
                uncertain = true;
                warnings.Add("No verified horizontal return path at return altitude.");
            }
            else
            {
                back = 0;
                var from = pos.Horizontal;
                foreach (var point in path) { back += (point - from).Length; from = point; }
            }
        }
        Budget(System.Math.Max(0, altitude + pos.Z) / lim.MaxClimbRate, 0, lim.MaxClimbRate);
        Budget(back / lim.ReturnSpeed, lim.ReturnSpeed);
        Budget(altitude / lim.MaxDescentRate + 15, 0);
        recovery = seconds - mission;
        if (wind >= lim.ReturnSpeed)
        {
            uncertain = true;
            warnings.Add("Wind equals/exceeds commanded return speed; return performance is uncertain.");
        }
        if (charge + reserve > remaining) warnings.Insert(0, "Estimated energy plus low-battery reserve exceeds current charge.");
        var status = charge + reserve > remaining ? FeasibilityStatus.InsufficientBattery :
            uncertain ? FeasibilityStatus.Indeterminate : FeasibilityStatus.EstimatedFeasible;
        return new(status, distance, mission, recovery, charge, remaining, reserve, wind, warnings);
    }
}
