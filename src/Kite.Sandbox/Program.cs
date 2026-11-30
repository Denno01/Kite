using System.Globalization;
using Kite.Sandbox;

// Kite 3D sandbox.
//   dotnet run --project src/Kite.Sandbox                       free flight (press F1 for controls)
//   dotnet run --project src/Kite.Sandbox -- --scenario S30     watch a validation scenario in 3D
//   dotnet run --project src/Kite.Sandbox -- --external-ai      let an external AI fly it over UDP 14550 -> 14551
//   dotnet run --project src/Kite.Sandbox -- --env citylife     skip the boot menu (environments: default, citylife)
//   dotnet run --project src/Kite.Sandbox -- --env citylife --mission example   load the example route and fly it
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
        case "--key": opt = opt with { KeyHex = args[++i] }; break;
        case "--seed": opt = opt with { Seed = int.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--wind": opt = opt with { WindMps = double.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--screenshot": opt = opt with { ScreenshotPath = Path.GetFullPath(args[++i]) }; break;
        case "--at": opt = opt with { ScreenshotAtS = double.Parse(args[++i], CultureInfo.InvariantCulture) }; break;
        case "--camera": opt = opt with { ScreenshotCamera = args[++i] }; break;
        case "--auto-arm": opt = opt with { AutoArmMode = args[++i] }; break;
        case "--env": opt = opt with { Env = args[++i] }; break;
        case "--screen": opt = opt with { Screen = args[++i] }; break;
        case "--mission": opt = opt with { Mission = args[++i] }; break;
        case "--wind-tab": opt = opt with { WindTab = args[++i] }; break;
        default:
            Console.Error.WriteLine($"unknown option {args[i]}");
            return 2;
    }
}

using var app = new SandboxApp(opt);
app.Run();
return 0;
