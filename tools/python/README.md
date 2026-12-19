# Python example client

Start the local simulator and the tracker in separate terminals.

```powershell
dotnet run --project src/Kite.Sandbox -- --external-ai
python tools/python/kite_client.py --orbit-centre 60 40 --radius 20 --height 15
```

In the sandbox press **T** and wait for Hold. Press **3** to enable AI authority, then **F5**
to start accepting external objectives. The client sends AI heartbeats at 5 Hz and orbit objectives at 10 Hz.

For a remote simulator, bind the sandbox with `--bind ADDRESS --key HEX` and set
`--drone ADDRESS --key HEX` on the client. Keys must be at least 16 random bytes encoded as hex.
By default only the local sandbox controls can issue operator commands.
For an operator-controlled test client, pass a separate `--operator-key HEX` to both ends as well as
`--key HEX`. This enables the client's optional `--takeoff` command and automatic shot start.
Keep the operator key separate from untrusted AI processes. See [the protocol](../../docs/PROTOCOL.md).
