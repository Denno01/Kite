using Kite.Simulation;

namespace Kite.Testbed.Scenarios;

/// <summary>
/// Monte Carlo dispersions applied per seed: wind (0-7 m/s from a random direction, with gusts), true mass
/// -10 %..+15 % versus the FBW's model, true inertia +/-20 %, motor time constant 20-45 ms. Sensor noise differs by seed.
/// </summary>
public static class MonteCarlo
{
    public static HostConfig Randomise(HostConfig config, int seed)
    {
        var rng = new Random(seed * 104729 + 17);
        double U(double a, double b) => a + (b - a) * rng.NextDouble();
        var sim = config.Simulation ?? new SimulationConfig();
        var af = sim.Airframe;
        double massScale = U(0.9, 1.15);
        double inertiaScale = U(0.8, 1.2);
        sim = sim with
        {
            Seed = seed,
            Airframe = af with
            {
                MassKg = af.MassKg * massScale,
                Inertia = af.Inertia * inertiaScale,
                MotorTimeConstant = U(0.02, 0.045),
            },
            Wind = WindSpec.From(U(0, 7), U(0, 360), U(0, 1.5)),
        };
        return config with { Simulation = sim };
    }
}
