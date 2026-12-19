using System.Globalization;
using Kite.Sandbox;

// Kite 3D sandbox.
//   dotnet run --project src/Kite.Sandbox                       free flight (press F1 for controls)
//   dotnet run --project src/Kite.Sandbox -- --scenario S30     watch a validation scenario in 3D
//   dotnet run --project src/Kite.Sandbox -- --external-ai      let an external AI fly it over UDP 14550 -> 14551
//   dotnet run --project src/Kite.Sandbox -- --env citylife     skip the boot menu (environments: default, citylife)
//   dotnet run --project src/Kite.Sandbox -- --env citylife --mission example   load the example route and fly it
//   dotnet run --project src/Kite.Sandbox -- --env default --brief "Gira attorno al boschetto"   map + request planned by the local model
//   dotnet run --project src/Kite.Sandbox -- --fullscreen       borderless at the monitor's resolution (Alt+Enter toggles)
//   dotnet run --project src/Kite.Sandbox -- --size 3440x1440    exact window size; --ui-scale 1.6 fixes the UI scale (Ctrl+= / Ctrl+- live)
//   dotnet run --project src/Kite.Sandbox -- --start-in brief   boot menu with "Written brief" chosen (the launcher's default)
//   dotnet run --project src/Kite.Sandbox -- --env default --open plan.json   a plan (e.g. from kite-brief plan) in the map, to edit and fly
//   options: --screen boot|flight|map  --seed N  --wind M/S  --key HEX  --screenshot file.png --at SECONDS --camera chase|orbit|pilot|topdown|gimbal  --auto-arm manual|hold|shot

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

var opt = new SandboxOptions();
for (int i = 0; i < args.Length; i++)
{
    switch (args[i])
    {
        case "--scenario": opt = opt with { ScenarioId = args[++i] }; break;
        case "--external-ai": opt = opt with { ExternalAi = true }; break;
        case "--operator-key": opt = opt with { OperatorKeyHex = args[++i] }; break;
        case "--bind": opt = opt with { BindAddress = args[++i] }; break;
        case "--key": opt = opt with { KeyHex = args[++i] }; break;
        case "--seed": opt = opt with { Seed = int.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--wind": opt = opt with { WindMps = double.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--screenshot": opt = opt with { ScreenshotPath = Path.GetFullPath(args[++i]) }; break;
        case "--at": opt = opt with { ScreenshotAtS = double.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--camera": opt = opt with { ScreenshotCamera = args[++i] }; break;
        case "--auto-arm": opt = opt with { AutoArmMode = args[++i] }; break;
        case "--env": opt = opt with { Env = args[++i] }; break;
        case "--screen": opt = opt with { Screen = args[++i] }; break;
        case "--start-in": opt = opt with { StartIn = args[++i] }; break;
        case "--mission": opt = opt with { Mission = args[++i] }; break;
        case "--brief": opt = opt with { Brief = args[++i] }; break;
        case "--open": opt = opt with { Open = args[++i] }; break;
        case "--select-step": opt = opt with { SelectStep = int.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--shot-at-step": opt = opt with { ShotAtStep = int.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--wind-tab": opt = opt with { WindTab = args[++i] }; break;
        case "--size":
        {
            var parts = args[++i].ToLowerInvariant().Split('x');
            opt = opt with { Size = (int.Parse(parts[0], CultureInfo.InvariantCulture), int.Parse(parts[1], CultureInfo.InvariantCulture)) };
            break;
        }
        case "--fullscreen": opt = opt with { Fullscreen = true }; break;
        case "--ui-scale": opt = opt with { UiScale = double.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        default:
            Console.Error.WriteLine($"unknown option {args[i]}");
            return 2;
    }
}

using var app = new SandboxApp(opt);
app.Run();
return 0;
