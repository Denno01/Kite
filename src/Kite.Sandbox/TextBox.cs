using System.Numerics;
using System.Text;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// Multi-line text box with word wrap and a real selection, like an ordinary text field:
/// <list type="bullet">
/// <item>mouse: click places the caret, drag selects, Shift+click extends, double click selects a word, triple click
/// the whole text;</item>
/// <item>keys: arrows, Home/End, Up/Down (Ctrl+Left/Right by word, Ctrl+Home/End to the ends), Shift with any of them
/// extends the selection; Ctrl+A selects all;</item>
/// <item>editing: typing, Backspace or Delete replace the selection; Ctrl+Backspace / Ctrl+Delete delete a word;
/// Ctrl+C / Ctrl+X / Ctrl+V copy, cut and paste; Ctrl+Z undoes, Ctrl+Y (or Ctrl+Shift+Z) redoes.</item>
/// </list>
/// Enter submits, Shift+Enter starts a new line. Unicode input (Italian accents, typographic quotes) comes from
/// GetCharPressed.
/// </summary>
internal sealed class TextBox
{
    public string Text { get; private set; } = "";
    public bool Focused { get; set; }
    public int MaxLength { get; init; } = 1200;
    public string Placeholder { get; init; } = "";

    private int _caret, _anchor;          // the selection is [min, max) of the two; empty when they are equal
    private bool _dragging;
    private double _lastClick = -10;
    private int _clicks;
    private Vector2 _lastClickAt;
    private float _scroll;
    private double _blinkFrom;
    private readonly List<(string Text, int Caret)> _undo = [], _redo = [];
    private bool _typingRun;              // consecutive typed characters undo as one step

    private int SelStart => System.Math.Min(_caret, _anchor);
    private int SelEnd => System.Math.Max(_caret, _anchor);
    private bool HasSelection => _caret != _anchor;

    public void Set(string text)
    {
        Snapshot();
        Text = Clean(text);
        if (Text.Length > MaxLength) Text = Text[..MaxLength];
        _caret = _anchor = Text.Length;
        _blinkFrom = Raylib.GetTime();
    }

    /// <summary>Handles input (when focused) and draws the box; true when the user pressed Enter to submit.</summary>
    public bool Frame(Rectangle r, int size = 15, bool enabled = true)
    {
        bool submit = false;
        bool pressed = Raylib.IsMouseButtonPressed(MouseButton.Left);
        if (pressed && Ui.Hover(r) && enabled) Focused = true;
        else if (pressed && !Ui.Hover(r)) Focused = false;
        if (!enabled) { Focused = false; _dragging = false; }

        int pad = 10, lineH = (int)(size * 1.08f) + 5;
        float innerW = r.Width - 2 * pad - 6;
        var lines = Layout(Text, innerW, size);

        if (Focused)
        {
            bool ctrl = Raylib.IsKeyDown(KeyboardKey.LeftControl) || Raylib.IsKeyDown(KeyboardKey.RightControl);
            bool shift = Raylib.IsKeyDown(KeyboardKey.LeftShift) || Raylib.IsKeyDown(KeyboardKey.RightShift);
            bool P(KeyboardKey k) => Raylib.IsKeyPressed(k) || Raylib.IsKeyPressedRepeat(k);
            string beforeText = Text;
            int beforeCaret = _caret, beforeAnchor = _anchor;

            // moves the caret; Shift keeps the anchor (extends the selection), otherwise the selection collapses
            void Move(int to) { _caret = System.Math.Clamp(to, 0, Text.Length); if (!shift) _anchor = _caret; _typingRun = false; }

            if (ctrl && P(KeyboardKey.A)) { _anchor = 0; _caret = Text.Length; }
            if (ctrl && P(KeyboardKey.C) && HasSelection) Raylib.SetClipboardText(Text[SelStart..SelEnd]);
            if (ctrl && P(KeyboardKey.X) && HasSelection) { Raylib.SetClipboardText(Text[SelStart..SelEnd]); Edit(""); }
            if (ctrl && P(KeyboardKey.V) && Raylib.GetClipboardText_() is string pasted && pasted.Length > 0) Edit(pasted);
            if (ctrl && P(KeyboardKey.Z)) { if (shift) Redo(); else Undo(); }
            if (ctrl && P(KeyboardKey.Y)) Redo();
            if (P(KeyboardKey.Backspace))
            {
                if (!HasSelection && _caret > 0) _anchor = ctrl ? WordStart(_caret) : _caret - 1;
                if (HasSelection) Edit("");
            }
            if (P(KeyboardKey.Delete))
            {
                if (!HasSelection && _caret < Text.Length) _anchor = ctrl ? WordEnd(_caret) : _caret + 1;
                if (HasSelection) Edit("");
            }
            if (P(KeyboardKey.Left))
                Move(HasSelection && !shift ? SelStart : ctrl ? WordStart(_caret) : _caret - 1);
            if (P(KeyboardKey.Right))
                Move(HasSelection && !shift ? SelEnd : ctrl ? WordEnd(_caret) : _caret + 1);
            if (P(KeyboardKey.Home)) Move(ctrl ? 0 : LineOf(lines, _caret).Start);
            if (P(KeyboardKey.End)) { var l = LineOf(lines, _caret); Move(ctrl ? Text.Length : l.Start + l.Text.TrimEnd('\n').Length); }
            if (P(KeyboardKey.Up)) Move(Vertical(lines, _caret, -1, size));
            if (P(KeyboardKey.Down)) Move(Vertical(lines, _caret, 1, size));
            if (P(KeyboardKey.Enter) || P(KeyboardKey.KpEnter))
            {
                if (shift) Edit("\n");
                else submit = true;
            }
            int ch;
            var typed = new StringBuilder();
            while ((ch = Raylib.GetCharPressed()) > 0)
                if (ch >= 32 && !ctrl) typed.Append(char.ConvertFromUtf32(ch));
            if (typed.Length > 0) Edit(typed.ToString(), typing: true);
            if (Text != beforeText || _caret != beforeCaret || _anchor != beforeAnchor) _blinkFrom = Raylib.GetTime();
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

        float x0 = r.X + pad, y0 = r.Y + pad - _scroll;

        // ---- mouse: click, Shift+click, drag, double and triple click ----
        if (enabled)
        {
            var m = Raylib.GetMousePosition();
            int Hit()
            {
                int li = System.Math.Clamp((int)System.Math.Floor((m.Y - y0) / lineH), 0, lines.Count - 1);
                return NearestIndex(lines[li], m.X - x0, size);
            }
            if (pressed && Ui.Hover(r))
            {
                double now = Raylib.GetTime();
                _clicks = now - _lastClick < 0.4 && Vector2.Distance(m, _lastClickAt) < 6 ? _clicks + 1 : 1;
                _lastClick = now;
                _lastClickAt = m;
                int at = Hit();
                bool shift = Raylib.IsKeyDown(KeyboardKey.LeftShift) || Raylib.IsKeyDown(KeyboardKey.RightShift);
                if (_clicks == 2) { _anchor = WordStartAt(at); _caret = WordEndAt(at); _dragging = false; }
                else if (_clicks >= 3) { _anchor = 0; _caret = Text.Length; _dragging = false; }
                else { _caret = at; if (!shift) _anchor = at; _dragging = true; }
                _typingRun = false;
                _blinkFrom = now;
            }
            else if (_dragging && Raylib.IsMouseButtonDown(MouseButton.Left))
            {
                _caret = Hit();
                // dragging above or below the box scrolls it
                if (m.Y < r.Y) _scroll -= lineH * 0.5f;
                if (m.Y > r.Y + r.Height) _scroll += lineH * 0.5f;
            }
            if (!Raylib.IsMouseButtonDown(MouseButton.Left)) _dragging = false;
        }

        var clip = new Rectangle(r.X + 2, r.Y + 2, r.Width - 4, r.Height - 4);
        var outer = Ui.ClipRect;
        Ui.BeginClip(clip);
        if (Text.Length == 0 && !Focused)
            Ui.Wrapped(Placeholder, (int)x0, (int)y0, (int)innerW, size, Ui.Faint, 5);
        if (HasSelection)
        {
            // the selected part of each line
            int s0 = SelStart, s1 = SelEnd;
            for (int i = 0; i < lines.Count; i++)
            {
                string t = lines[i].Text.TrimEnd('\n');
                int a = System.Math.Clamp(s0 - lines[i].Start, 0, t.Length), b = System.Math.Clamp(s1 - lines[i].Start, 0, lines[i].Text.Length);
                bool newline = b > t.Length;   // the selection runs on past this line's end
                b = System.Math.Min(b, t.Length);
                if (b < a || (b == a && !newline)) continue;
                float xa = Ui.Measure(t[..a], size), xb = Ui.Measure(t[..b], size) + (newline ? 6 : 0);
                Raylib.DrawRectangle((int)(x0 + xa), (int)(y0 + i * lineH) - 1, System.Math.Max(2, (int)(xb - xa)), lineH, Ui.A(Ui.Accent, Focused ? 0.38f : 0.2f));
            }
        }
        for (int i = 0; i < lines.Count; i++)
            Ui.Text(lines[i].Text.TrimEnd('\n'), x0, y0 + i * lineH, size, enabled ? Ui.Fg : Ui.Dim);
        if (Focused && ((Raylib.GetTime() - _blinkFrom) % 1.0) < 0.6)
        {
            (cl, cx) = CaretAt(lines, _caret, size);
            Raylib.DrawRectangle((int)(x0 + cx), (int)(y0 + cl * lineH), 2, lineH - 2, Ui.Accent);
        }
        Ui.EndClip();
        if (outer is Rectangle o) Ui.BeginClip(o);

        if (Text.Length > MaxLength * 0.9)
            Ui.Text($"{Text.Length}/{MaxLength}", r.X + r.Width - 64, r.Y + r.Height - 18, 11, Text.Length >= MaxLength ? Ui.Bad : Ui.Faint);
        return submit;
    }

    /// <summary>Replaces the selection (or inserts at the caret) with <paramref name="s"/>.</summary>
    private void Edit(string s, bool typing = false)
    {
        s = Clean(s);
        // a run of typed characters is one undo step; anything else starts a new one
        if (!typing || !_typingRun || HasSelection) Snapshot();
        _typingRun = typing;
        int a = SelStart, b = SelEnd;
        int room = MaxLength - (Text.Length - (b - a));
        if (s.Length > room) s = s[..System.Math.Max(0, room)];
        Text = Text.Remove(a, b - a).Insert(a, s);
        _caret = _anchor = a + s.Length;
    }

    private void Snapshot()
    {
        if (_undo.Count > 0 && _undo[^1].Text == Text) return;
        _undo.Add((Text, _caret));
        if (_undo.Count > 200) _undo.RemoveAt(0);
        _redo.Clear();
    }

    private void Undo()
    {
        _typingRun = false;
        if (_undo.Count == 0) return;
        var (t, c) = _undo[^1];
        _undo.RemoveAt(_undo.Count - 1);
        _redo.Add((Text, _caret));
        Text = t;
        _caret = _anchor = System.Math.Min(c, t.Length);
    }

    private void Redo()
    {
        _typingRun = false;
        if (_redo.Count == 0) return;
        var (t, c) = _redo[^1];
        _redo.RemoveAt(_redo.Count - 1);
        _undo.Add((Text, _caret));
        Text = t;
        _caret = _anchor = System.Math.Min(c, t.Length);
    }

    /// <summary>Normalises pasted text: CRLF to LF, tabs to spaces, no other control characters.</summary>
    private static string Clean(string s)
    {
        var sb = new StringBuilder(s.Length);
        foreach (var c in s.Replace("\r\n", "\n").Replace('\r', '\n'))
            sb.Append(c == '\t' ? ' ' : c == '\n' || !char.IsControl(c) ? c : ' ');
        return sb.ToString();
    }

    private static bool IsWord(char c) => char.IsLetterOrDigit(c) || c == '\'' || c == '’' || c == '_';

    /// <summary>Ctrl+Left / Ctrl+Backspace: back over spaces, then over the word.</summary>
    private int WordStart(int i)
    {
        while (i > 0 && char.IsWhiteSpace(Text[i - 1])) i--;
        while (i > 0 && !char.IsWhiteSpace(Text[i - 1])) i--;
        return i;
    }

    /// <summary>Ctrl+Right / Ctrl+Delete: over the word, then over the spaces after it.</summary>
    private int WordEnd(int i)
    {
        while (i < Text.Length && !char.IsWhiteSpace(Text[i])) i++;
        while (i < Text.Length && char.IsWhiteSpace(Text[i])) i++;
        return i;
    }

    /// <summary>Double click: the word (letters, digits, apostrophes) around index <paramref name="i"/>.</summary>
    private int WordStartAt(int i)
    {
        if (i < Text.Length && !IsWord(Text[i]) && (i == 0 || !IsWord(Text[i - 1]))) return i;
        while (i > 0 && IsWord(Text[i - 1])) i--;
        return i;
    }

    private int WordEndAt(int i)
    {
        if (i < Text.Length && !IsWord(Text[i]) && (i == 0 || !IsWord(Text[i - 1]))) return System.Math.Min(Text.Length, i + 1);
        while (i < Text.Length && IsWord(Text[i])) i++;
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
