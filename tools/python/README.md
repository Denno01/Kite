# Python example client

`kite_client.py` shows the AI side of the protocol with the Python standard library only. It sends heartbeats,
takes off, starts a shot and streams an orbit objective at 10 Hz, then prints telemetry, verdicts and events.

```powershell
# terminal 1: sandbox with the UDP bridge; the pilot is armed automatically with the RC switch in SHOT
dotnet run --project src/Kite.Sandbox -- --external-ai --auto-arm shot

# terminal 2
python tools/python/kite_client.py --takeoff --orbit-centre 60 40 --radius 20 --height 15
```

Without `--auto-arm`, arm in the sandbox yourself: press Enter (arm switch), then 3 (RC switch to SHOT).

With authentication, start the sandbox with `--key <hex>` and pass the same `--key <hex>` to the client.

To plug in a real tracker, replace `orbit_objective(...)` with objectives built from your detections, for example
the Follow geometry in `src/Kite.Shots/ShotExecutor.cs`. Always fill `subjectPosition`, and `bystanders` when you
detect uninvolved people. See [docs/PROTOCOL.md](../../docs/PROTOCOL.md).
