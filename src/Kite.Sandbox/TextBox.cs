using System.Numerics;
using System.Text;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// Multi-line text box: word wrap, caret (arrows, Home/End, click), Backspace/Delete with key repeat, Ctrl+V paste,
/// Ctrl+C copy (all), Ctrl+A select all (the next key replaces it), Ctrl+Backspace deletes a word. Enter submits,
/// Shift+Enter starts a new line. Unicode input (Italian accents, typographic quotes) comes from GetCharPressed.
/// </summary>
internal sealed class TextBox
{
    public string Text { get; private set; } = "";
    public bool Focused { get; set; }
    public int MaxLength { get; init; } = 1200;
    public string Placeholder { get; init; } = "";

    private int _caret;
    private bool _all;
    private float _scroll;
    private double _blinkFrom;

    public void Set(string text)
    {
        Text = Clean(text);
        if (Text.Length > MaxLength) Text = Text[..MaxLength];
        _caret = Text.Length;
        _all = false;
        _blinkFrom = Raylib.GetTime();
    }

    /// <summary>Handles input (when focused) and draws the box; true when the user pressed Enter to submit.</summary>
    public bool Frame(Rectangle r, int size = 15, bool enabled = true)
    {
        bool submit = false;
        if (Ui.Clicked(r) && enabled) Focused = true;
        else if (Raylib.IsMouseButtonPressed(MouseButton.Left) && !Ui.Hover(r)) Focused = false;
        if (!enabled) Focused = false;

        int pad = 10, lineH = (int)(size * 1.08f) + 5;
        float innerW = r.Width - 2 * pad - 6;
        var lines = Layout(Text, innerW, size);

        if (Focused)
        {
            bool ctrl = Raylib.IsKeyDown(KeyboardKey.LeftControl) || Raylib.IsKeyDown(KeyboardKey.RightControl);
            bool shift = Raylib.IsKeyDown(KeyboardKey.LeftShift) || Raylib.IsKeyDown(KeyboardKey.RightShift);
            bool P(KeyboardKey k) => Raylib.IsKeyPressed(k) || Raylib.IsKeyPressedRepeat(k);
            int before = Text.Length + _caret;

            if (ctrl && P(KeyboardKey.A)) _all = true;
            if (ctrl && P(KeyboardKey.C)) Raylib.SetClipboardText(Text);
            if (ctrl && P(KeyboardKey.V) && Raylib.GetClipboardText_() is string pasted && pasted.Length > 0) Insert(pasted);
            if (P(KeyboardKey.Backspace))
            {
                if (_all) Clear();
                else if (_caret > 0)
                {
                    int from = ctrl ? WordStart(_caret) : _caret - 1;
                    Text = Text.Remove(from, _caret - from);
                    _caret = from;
                }
            }
            if (P(KeyboardKey.Delete))
            {
                if (_all) Clear();
                else if (_caret < Text.Length) Text = Text.Remove(_caret, 1);
            }
            if (P(KeyboardKey.Left)) { _caret = _all ? 0 : System.Math.Max(0, ctrl ? WordStart(_caret) : _caret - 1); _all = false; }
            if (P(KeyboardKey.Right)) { _caret = _all ? Text.Length : System.Math.Min(Text.Length, _caret + 1); _all = false; }
            if (P(KeyboardKey.Home)) { _caret = ctrl ? 0 : LineOf(lines, _caret).Start; _all = false; }
            if (P(KeyboardKey.End)) { var l = LineOf(lines, _caret); _caret = ctrl ? Text.Length : l.Start + l.Text.TrimEnd('\n').Length; _all = false; }
            if (P(KeyboardKey.Up) || P(KeyboardKey.Down)) { _caret = Vertical(lines, _caret, P(KeyboardKey.Up) ? -1 : 1, size); _all = false; }
            if (P(KeyboardKey.Enter) || P(KeyboardKey.KpEnter))
            {
                if (shift) Insert("\n");
                else submit = true;
            }
            int ch;
            var typed = new StringBuilder();
            while ((ch = Raylib.GetCharPressed()) > 0)
                if (ch >= 32 && !ctrl) typed.Append(char.ConvertFromUtf32(ch));
            if (typed.Length > 0) Insert(typed.ToString());
            if (Text.Length + _caret != before) _blinkFrom = Raylib.GetTime();
            lines = Layout(Text, innerW, size);
        }

        // ---- draw ----
        Ui.Box(r, enabled ? new Color(14, 17, 23, 255) : new Color(22, 26, 34, 255), 0.25f);
        Ui.Outline(r, Focused ? Ui.Accent : Ui.Hover(r) && enabled ? Ui.Faint : Ui.Line, Focused ? 2f : 1.5f, 0.25f);
        if (Ui.Hover(r) && enabled) Raylib.SetMouseCursor(MouseCursor.IBeam);

        // keep the caret line in view
        var (cl, cx) = CaretAt(lines, _caret, size);
        float viewH = r.Height - 2 * pad, contentH = lines.Count * lineH;
        if (Focused)
        {
            if (cl * lineH - _scroll < 0) _scroll = cl * lineH;
            if ((cl + 1) * lineH - _scroll > viewH) _scroll = (cl + 1) * lineH - viewH;
        }
        if (Ui.Hover(r)) _scroll -= Raylib.GetMouseWheelMove() * lineH * 2;
        _scroll = System.Math.Clamp(_scroll, 0, System.Math.Max(0, contentH - viewH));

        var clip = new Rectangle(r.X + 2, r.Y + 2, r.Width - 4, r.Height - 4);
        var outer = Ui.ClipRect;
        Ui.BeginClip(clip);
        float x0 = r.X + pad, y0 = r.Y + pad - _scroll;
        if (Text.Length == 0 && !Focused)
            Ui.Wrapped(Placeholder, (int)x0, (int)y0, (int)innerW, size, Ui.Faint, 5);
        if (_all && Text.Length > 0)
            for (int i = 0; i < lines.Count; i++)
                Raylib.DrawRectangle((int)x0 - 2, (int)(y0 + i * lineH) - 1, Ui.Measure(lines[i].Text.TrimEnd('\n'), size) + 4, lineH, Ui.A(Ui.Accent, 0.35f));
        for (int i = 0; i < lines.Count; i++)
            Ui.Text(lines[i].Text.TrimEnd('\n'), x0, y0 + i * lineH, size, enabled ? Ui.Fg : Ui.Dim);
        if (Focused && ((Raylib.GetTime() - _blinkFrom) % 1.0) < 0.6)
            Raylib.DrawRectangle((int)(x0 + cx), (int)(y0 + cl * lineH), 2, lineH - 2, Ui.Accent);
        Ui.EndClip();
        if (outer is Rectangle o) Ui.BeginClip(o);

        // click to place the caret
        if (enabled && Ui.Clicked(r))
        {
            var m = Raylib.GetMousePosition();
            int li = System.Math.Clamp((int)((m.Y - y0) / lineH), 0, lines.Count - 1);
            _caret = NearestIndex(lines[li], m.X - x0, size);
            _all = false;
            _blinkFrom = Raylib.GetTime();
        }
        if (Text.Length > MaxLength * 0.9)
            Ui.Text($"{Text.Length}/{MaxLength}", r.X + r.Width - 64, r.Y + r.Height - 18, 11, Text.Length >= MaxLength ? Ui.Bad : Ui.Faint);
        return submit;
    }

    private void Clear() { Text = ""; _caret = 0; _all = false; }

    private void Insert(string s)
    {
        s = Clean(s);
        if (_all) { Text = ""; _caret = 0; _all = false; }
        int room = MaxLength - Text.Length;
        if (room <= 0) return;
        if (s.Length > room) s = s[..room];
        Text = Text.Insert(_caret, s);
        _caret += s.Length;
    }

    /// <summary>Normalises pasted text: CRLF to LF, tabs to spaces, no other control characters.</summary>
    private static string Clean(string s)
    {
        var sb = new StringBuilder(s.Length);
        foreach (var c in s.Replace("\r\n", "\n").Replace('\r', '\n'))
            sb.Append(c == '\t' ? ' ' : c == '\n' || !char.IsControl(c) ? c : ' ');
        return sb.ToString();
    }

    private int WordStart(int i)
    {
        while (i > 0 && char.IsWhiteSpace(Text[i - 1])) i--;
        while (i > 0 && !char.IsWhiteSpace(Text[i - 1])) i--;
        return i;
    }

    private readonly record struct Line(int Start, string Text);

    /// <summary>Word-wrapped lines; each keeps its trailing space or newline so the indices add up to the text.</summary>
    private static List<Line> Layout(string text, float width, int size)
    {
        var lines = new List<Line>();
        int start = 0;
        while (start <= text.Length)
        {
            int nl = text.IndexOf('\n', start);
            int end = nl < 0 ? text.Length : nl;
            // greedy wrap of text[start..end]
            int lineStart = start;
            while (true)
            {
                int fit = lineStart, lastSpace = -1;
                while (fit < end && Ui.Measure(text[lineStart..(fit + 1)], size) <= width)
                {
                    if (text[fit] == ' ') lastSpace = fit;
                    fit++;
                }
                if (fit >= end) { lines.Add(new Line(lineStart, text[lineStart..end] + (nl >= 0 ? "\n" : ""))); break; }
                int brk = lastSpace >= lineStart ? lastSpace + 1 : System.Math.Max(fit, lineStart + 1);
                lines.Add(new Line(lineStart, text[lineStart..brk]));
                lineStart = brk;
            }
            if (nl < 0) break;
            start = nl + 1;
            if (start == text.Length) { lines.Add(new Line(start, "")); break; }
        }
        if (lines.Count == 0) lines.Add(new Line(0, ""));
        return lines;
    }

    private static Line LineOf(List<Line> lines, int caret)
    {
        for (int i = lines.Count - 1; i >= 0; i--)
            if (caret >= lines[i].Start) return lines[i];
        return lines[0];
    }

    private static (int Line, float X) CaretAt(List<Line> lines, int caret, int size)
    {
        for (int i = lines.Count - 1; i >= 0; i--)
        {
            if (caret < lines[i].Start) continue;
            // a caret at the very end of a wrapped line shows at the start of the next one
            int k = System.Math.Min(caret - lines[i].Start, lines[i].Text.TrimEnd('\n').Length);
            return (i, Ui.Measure(lines[i].Text[..k], size));
        }
        return (0, 0);
    }

    private static int NearestIndex(Line line, float x, int size)
    {
        string t = line.Text.TrimEnd('\n');
        int best = 0; float bestD = float.MaxValue;
        for (int k = 0; k <= t.Length; k++)
        {
            float d = System.Math.Abs(Ui.Measure(t[..k], size) - x);
            if (d < bestD) { bestD = d; best = k; }
        }
        // a click after a wrapped line's trailing space stays on that line
        if (best == t.Length && t.EndsWith(' ') && line.Text == t) best = System.Math.Max(0, t.Length - 1);
        return line.Start + best;
    }

    private static int Vertical(List<Line> lines, int caret, int dir, int size)
    {
        var (li, x) = CaretAt(lines, caret, size);
        int target = li + dir;
        if (target < 0) return 0;
        if (target >= lines.Count) return lines[^1].Start + lines[^1].Text.Length;
        return NearestIndex(lines[target], x, size);
    }
}
