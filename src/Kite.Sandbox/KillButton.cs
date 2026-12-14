using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// The operator's emergency kill on the dashboard: stops the motors, the drone falls. It fires only after the button is
/// held for <see cref="HoldS"/> seconds of real time (a bar fills up), so a slip of the mouse cannot do it. Each place it
/// is drawn has its own hold state.
/// </summary>
internal static class KillButton
{
    public const double HoldS = 1.0;
    private static readonly Dictionary<string, (double PressedAt, bool Fired)> State = new();

    /// <summary>Draws the button; true once, the moment it has been held long enough.</summary>
    public static bool Draw(string id, Rectangle r, bool armed, bool terminated, int size = 15)
    {
        var mp = Raylib.GetMousePosition();
        bool over = mp.X >= r.X && mp.X <= r.X + r.Width && mp.Y >= r.Y && mp.Y <= r.Y + r.Height;
        double now = Raylib.GetTime();
        var (pressedAt, fired) = State.GetValueOrDefault(id, (double.NaN, false));
        bool down = armed && over && Raylib.IsMouseButtonDown(MouseButton.Left);
        if (!down) { pressedAt = double.NaN; fired = false; }
        else if (double.IsNaN(pressedAt) && Raylib.IsMouseButtonPressed(MouseButton.Left)) pressedAt = now;   // the press began here
        double u = double.IsNaN(pressedAt) ? 0 : System.Math.Clamp((now - pressedAt) / HoldS, 0, 1);
        bool fire = !fired && u >= 1;
        if (fire) fired = true;
        State[id] = (pressedAt, fired);

        Raylib.DrawRectangleRec(r, armed ? new Color(110, 18, 18, over ? 255 : 230) : new Color(40, 28, 30, 220));
        if (u > 0) Raylib.DrawRectangleRec(new Rectangle(r.X, r.Y, (float)(r.Width * u), r.Height), new Color(235, 40, 30, 255));
        Raylib.DrawRectangleLinesEx(r, 2, armed ? new Color(255, 90, 80, 255) : new Color(90, 60, 64, 255));
        string label = terminated ? "MOTORS STOPPED"
            : !armed ? "KILL  (motors are off)"
            : u > 0 ? "KEEP HOLDING TO KILL..."
            : "KILL MOTORS  (hold 1 s)";
        Ui.TextCentered(label, r, size, armed || terminated ? Color.White : Ui.Faint);
        if (over && armed) Raylib.SetMouseCursor(MouseCursor.PointingHand);
        return fire;
    }
}
