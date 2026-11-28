using Kite.Core.Math;

namespace Kite.Simulation;

/// <summary>
/// Flight battery and propulsion power model. Defaults: 4S 5000 mAh LiPo feeding four 10-inch propellers.
/// Electrical power of a rotor = ideal (momentum theory) hover power F^1.5 / sqrt(2 rho A) divided by an overall
/// efficiency (figure of merit x motor x ESC, about 0.55), plus a constant avionics load.
/// </summary>
public sealed record BatterySpec
{
    /// <summary>Cells in series.</summary>
    public int CellCount { get; init; } = 4;

    /// <summary>Rated capacity (Ah). Coulomb counting runs from full (1.0) to empty (0.0) over this charge.</summary>
    public double CapacityAh { get; init; } = 5.0;

    /// <summary>Internal resistance per cell (ohm), including wiring and connector.</summary>
    public double InternalResistancePerCellOhm { get; init; } = 0.015;

    /// <summary>Nominal cell voltage (V). The motors deliver their rated MaxThrustN at CellCount x this voltage.</summary>
    public double NominalCellVoltage { get; init; } = 3.7;

    /// <summary>State-of-charge breakpoints of the open-circuit-voltage curve, ascending in [0, 1].</summary>
    public double[] OcvCurveSoc { get; init; } = [0.00, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00];

    /// <summary>Open-circuit cell voltage (V) at each <see cref="OcvCurveSoc"/> breakpoint (typical LiPo, 3.3 V empty to 4.2 V full).</summary>
    public double[] OcvCurveCellVoltage { get; init; } = [3.30, 3.45, 3.55, 3.66, 3.72, 3.76, 3.80, 3.84, 3.90, 3.98, 4.08, 4.20];

    /// <summary>Propeller diameter (m). 10 inch by default.</summary>
    public double PropDiameterM { get; init; } = 0.254;

    /// <summary>Overall propulsion efficiency: ideal rotor power / electrical power.</summary>
    public double PropulsionEfficiency { get; init; } = 0.55;

    /// <summary>Constant electrical load of flight computer, receiver, radios, camera and gimbal (W).</summary>
    public double AvionicsPowerW { get; init; } = 6.0;

    /// <summary>Air density used by the power model (kg/m^3).</summary>
    public double AirDensity { get; init; } = 1.225;

    /// <summary>Charge at the start of the simulation, fraction of <see cref="CapacityAh"/>.</summary>
    public double InitialRemainingFraction { get; init; } = 1.0;

    /// <summary>Pack voltage at which the motors produce their rated maximum thrust (V).</summary>
    public double NominalVoltage => CellCount * NominalCellVoltage;

    /// <summary>Pack internal resistance (ohm).</summary>
    public double InternalResistanceOhm => CellCount * InternalResistancePerCellOhm;

    /// <summary>Propeller disk area (m^2).</summary>
    public double DiskAreaM2 => System.Math.PI * 0.25 * PropDiameterM * PropDiameterM;

    /// <summary>Open-circuit cell voltage for a state of charge (piecewise linear, clamped to the curve ends).</summary>
    public double CellOpenCircuitVoltage(double stateOfCharge)
    {
        var s = OcvCurveSoc;
        var v = OcvCurveCellVoltage;
        if (s.Length == 0 || s.Length != v.Length) throw new InvalidOperationException("OCV curve arrays must be non-empty and of equal length");
        if (!(stateOfCharge > s[0])) return v[0];
        if (stateOfCharge >= s[^1]) return v[^1];
        for (int i = 1; i < s.Length; i++)
        {
            if (stateOfCharge <= s[i])
            {
                double t = (stateOfCharge - s[i - 1]) / (s[i] - s[i - 1]);
                return v[i - 1] + t * (v[i] - v[i - 1]);
            }
        }
        return v[^1];
    }

    /// <summary>Open-circuit pack voltage for a state of charge (V).</summary>
    public double PackOpenCircuitVoltage(double stateOfCharge) => CellCount * CellOpenCircuitVoltage(stateOfCharge);

    /// <summary>Electrical power (W) one rotor draws while producing <paramref name="thrustN"/>.</summary>
    public double RotorElectricalPowerW(double thrustN)
    {
        if (!(thrustN > 0)) return 0.0;
        double ideal = thrustN * System.Math.Sqrt(thrustN) / System.Math.Sqrt(2.0 * AirDensity * DiskAreaM2);
        return ideal / PropulsionEfficiency;
    }

    /// <summary>Default 4S 5000 mAh pack.</summary>
    public static BatterySpec Default { get; } = new();
}

/// <summary>Ground-truth battery state.</summary>
/// <param name="Voltage">Terminal voltage under the present load (V).</param>
/// <param name="CurrentA">Current drawn from the pack (A).</param>
/// <param name="RemainingFraction">Remaining charge from coulomb counting, [0, 1].</param>
/// <param name="ConsumedWh">Energy delivered at the terminals since the start (Wh).</param>
public readonly record struct BatteryState(double Voltage, double CurrentA, double RemainingFraction, double ConsumedWh);

/// <summary>
/// LiPo pack model: open-circuit voltage from the state of charge, series internal resistance, constant-power load
/// (the ESCs regulate power, so the current rises as the voltage sags) and coulomb counting.
/// </summary>
public sealed class BatteryModel
{
    private double _consumedAh;
    private double _consumedWh;

    /// <summary>Creates a pack charged to <see cref="BatterySpec.InitialRemainingFraction"/> carrying only the avionics load.</summary>
    public BatteryModel(BatterySpec spec)
    {
        ArgumentNullException.ThrowIfNull(spec);
        if (spec.CellCount <= 0 || !(spec.CapacityAh > 0)) throw new ArgumentException("battery must have cells and capacity", nameof(spec));
        if (!(spec.PropulsionEfficiency > 0)) throw new ArgumentException("propulsion efficiency must be positive", nameof(spec));
        Spec = spec;
        _consumedAh = (1.0 - MathUtil.Clamp01(spec.InitialRemainingFraction)) * spec.CapacityAh;
        Solve(spec.AvionicsPowerW);
    }

    /// <summary>Pack specification.</summary>
    public BatterySpec Spec { get; }

    /// <summary>Present state.</summary>
    public BatteryState State { get; private set; }

    /// <summary>Open-circuit voltage at the present state of charge (V).</summary>
    public double OpenCircuitVoltage { get; private set; }

    /// <summary>Charge drawn since the start (Ah), including the drain multiplier.</summary>
    public double ConsumedAh => _consumedAh;

    /// <summary>Remaining charge fraction in [0, 1].</summary>
    public double RemainingFraction => MathUtil.Clamp01(1.0 - _consumedAh / Spec.CapacityAh);

    /// <summary>
    /// Advances the pack by <paramref name="dt"/> seconds under a constant electrical load of
    /// <paramref name="loadPowerW"/> (W). <paramref name="drainMultiplier"/> scales the counted charge (fault injection).
    /// </summary>
    public void Step(double dt, double loadPowerW, double drainMultiplier = 1.0)
    {
        if (!(dt > 0)) return;
        Solve(loadPowerW);
        double m = double.IsFinite(drainMultiplier) && drainMultiplier > 0 ? drainMultiplier : 0.0;
        _consumedAh = System.Math.Min(Spec.CapacityAh, _consumedAh + State.CurrentA * dt / 3600.0 * m);
        _consumedWh += State.Voltage * State.CurrentA * dt / 3600.0 * m;
        State = State with { RemainingFraction = RemainingFraction, ConsumedWh = _consumedWh };
    }

    /// <summary>Sets the remaining charge (e.g. to start a scenario with a half-empty pack). Keeps the present load.</summary>
    public void ForceRemaining(double fraction)
    {
        _consumedAh = (1.0 - MathUtil.Clamp01(fraction)) * Spec.CapacityAh;
        double load = State.Voltage * State.CurrentA;
        Solve(load > 0 ? load : Spec.AvionicsPowerW);
    }

    private void Solve(double loadPowerW)
    {
        double p = double.IsFinite(loadPowerW) && loadPowerW > 0 ? loadPowerW : 0.0;
        double ocv = Spec.PackOpenCircuitVoltage(RemainingFraction);
        double r = Spec.InternalResistanceOhm;
        // Constant-power load on a Thevenin source: V^2 - OCV V + P R = 0, take the high-voltage root.
        double disc = ocv * ocv - 4.0 * p * r;
        double v = disc > 0 ? 0.5 * (ocv + System.Math.Sqrt(disc)) : 0.5 * ocv;
        double i = v > 1e-6 ? p / v : 0.0;
        OpenCircuitVoltage = ocv;
        State = new BatteryState(v, i, RemainingFraction, _consumedWh);
    }
}
