using System.Numerics;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>Theme, font and small immediate-mode widgets shared by the menu, the map planner and the HUD.</summary>
internal static class Ui
{
    public static readonly Color Bg = new(13, 15, 20, 255);
    public static readonly Color Panel = new(19, 23, 31, 236);
    public static readonly Color Panel2 = new(27, 32, 43, 245);
    public static readonly Color Line = new(50, 58, 74, 255);
    public static readonly Color Fg = new(232, 236, 242, 255);
    public static readonly Color Dim = new(146, 155, 170, 255);
    public static readonly Color Faint = new(96, 104, 120, 255);
    public static readonly Color Accent = new(70, 160, 255, 255);
    public static readonly Color Good = new(82, 210, 122, 255);
    public static readonly Color Warn = new(255, 196, 64, 255);
    public static readonly Color Bad = new(255, 88, 76, 255);
    public static readonly Color Magenta = new(236, 92, 220, 255);

    private static Font _font;

    /// <summary>Current UI scale (logical to physical pixels), for the few calls that work in physical pixels (scissor).</summary>
    public static float Scale { get; set; } = 1;
    private static bool _custom;
    private static string? _active;

    /// <summary>Loads a smooth system font (Segoe UI, DejaVu Sans, Helvetica...), falling back to Raylib's pixel font.</summary>
    public static void Load()
    {
        string[] candidates =
        [
            @"C:\Windows\Fonts\segoeui.ttf", @"C:\Windows\Fonts\arial.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/TTF/DejaVuSans.ttf",
            "/System/Library/Fonts/Supplemental/Arial.ttf", "/Library/Fonts/Arial.ttf",
        ];
        var path = candidates.FirstOrDefault(File.Exists);
        if (path is null) { _font = Raylib.GetFontDefault(); return; }
        var cps = Enumerable.Range(32, 224).Concat([0x2192, 0x2190, 0x2022, 0x2013, 0x2014, 0x2026, 0x00B0, 0x2018, 0x2019, 0x201C, 0x201D, 0x20AC]).ToArray();
        // large glyphs + mipmaps: sharp at every UI scale, from 11 px labels to 54 px titles on a 1440p screen
        _font = Raylib.LoadFontEx(path, 96, cps, cps.Length);
        var tex = _font.Texture;
        Raylib.GenTextureMipmaps(ref tex);
        _font.Texture = tex;
        Raylib.SetTextureFilter(_font.Texture, TextureFilter.Trilinear);
        _custom = true;
    }

    public static void Unload()
    {
        if (_custom) Raylib.UnloadFont(_font);
        _custom = false;
    }

    // Raylib's pixel font is drawn at about 1.0x the requested size; the TTF looks best a touch larger.
    private static float Px(int size) => _custom ? size * 1.08f : size;
    private static float Spacing(int size) => _custom ? 0.2f : size / 10f;

    public static void Text(string s, int x, int y, int size, Color c) =>
        Raylib.DrawTextEx(_font, s, new Vector2(x, y), Px(size), Spacing(size), c);

    public static void Text(string s, float x, float y, int size, Color c) =>
        Raylib.DrawTextEx(_font, s, new Vector2(x, y), Px(size), Spacing(size), c);

    public static void TextRotated(string s, Vector2 centre, float deg, int size, Color c)
    {
        var m = Raylib.MeasureTextEx(_font, s, Px(size), Spacing(size));
        Raylib.DrawTextPro(_font, s, centre, m / 2, deg, Px(size), Spacing(size), c);
    }

    public static int Measure(string s, int size) => (int)Raylib.MeasureTextEx(_font, s, Px(size), Spacing(size)).X;

    public static void TextCentered(string s, Rectangle r, int size, Color c)
    {
        var m = Raylib.MeasureTextEx(_font, s, Px(size), Spacing(size));
        Raylib.DrawTextEx(_font, s, new Vector2(r.X + (r.Width - m.X) / 2, r.Y + (r.Height - m.Y) / 2), Px(size), Spacing(size), c);
    }

    /// <summary>Word-wraps <paramref name="s"/> into lines no wider than <paramref name="width"/>; returns the height used.</summary>
    public static int Wrapped(string s, int x, int y, int width, int size, Color c, int lineGap = 4)
    {
        int line = (int)Px(size) + lineGap, yy = y;
        var cur = "";
        foreach (var word in s.Split(' '))
        {
            var test = cur.Length == 0 ? word : cur + " " + word;
            if (Measure(test, size) > width && cur.Length > 0) { Text(cur, x, yy, size, c); yy += line; cur = word; }
            else cur = test;
        }
        if (cur.Length > 0) { Text(cur, x, yy, size, c); yy += line; }
        return yy - y;
    }

    /// <summary>The lines <see cref="Wrapped"/> would draw.</summary>
    public static List<string> WrapLines(string s, int width, int size)
    {
        var lines = new List<string>();
        var cur = "";
        foreach (var word in s.Split(' '))
        {
            var test = cur.Length == 0 ? word : cur + " " + word;
            if (Measure(test, size) > width && cur.Length > 0) { lines.Add(cur); cur = word; }
            else cur = test;
        }
        if (cur.Length > 0) lines.Add(cur);
        return lines;
    }

    public static string Clip(string s, int width, int size)
    {
        if (Measure(s, size) <= width) return s;
        while (s.Length > 1 && Measure(s + "…", size) > width) s = s[..^1];
        return s + "…";
    }

    public static Color A(Color c, float alpha) => new(c.R, c.G, c.B, (byte)System.Math.Clamp(alpha * 255, 0, 255));
    public static Color Mix(Color a, Color b, float t) => new(
        (byte)(a.R + (b.R - a.R) * t), (byte)(a.G + (b.G - a.G) * t), (byte)(a.B + (b.B - a.B) * t), (byte)(a.A + (b.A - a.A) * t));

    /// <summary>
    /// While set, widgets react to the mouse only inside this rectangle (logical coordinates): a scrolled panel clips
    /// its drawing with a scissor, and this keeps widgets scrolled out of view from being clicked.
    /// </summary>
    public static Rectangle? ClipRect { get; set; }

    public static bool Hover(Rectangle r)
    {
        var m = Raylib.GetMousePosition();
        if (ClipRect is Rectangle c && !(m.X >= c.X && m.X < c.X + c.Width && m.Y >= c.Y && m.Y < c.Y + c.Height)) return false;
        return m.X >= r.X && m.X < r.X + r.Width && m.Y >= r.Y && m.Y < r.Y + r.Height;
    }

    /// <summary>Starts clipping drawing and mouse input to <paramref name="r"/> (logical coordinates).</summary>
    public static void BeginClip(Rectangle r)
    {
        ClipRect = r;
        Raylib.BeginScissorMode((int)(r.X * Scale), (int)(r.Y * Scale), (int)System.Math.Ceiling(r.Width * Scale), (int)System.Math.Ceiling(r.Height * Scale));
    }

    public static void EndClip()
    {
        Raylib.EndScissorMode();
        ClipRect = null;
    }

    public static bool Clicked(Rectangle r) => Hover(r) && Raylib.IsMouseButtonPressed(MouseButton.Left);

    public static void Box(Rectangle r, Color fill, float round = 0.12f)
    {
        float rr = round * 24 / System.Math.Max(1, System.Math.Min(r.Width, r.Height));
        Raylib.DrawRectangleRounded(r, System.Math.Min(rr, 1), 8, fill);
    }

    public static void Outline(Rectangle r, Color c, float thick = 1.5f, float round = 0.12f)
    {
        float rr = round * 24 / System.Math.Max(1, System.Math.Min(r.Width, r.Height));
        Raylib.DrawRectangleRoundedLinesEx(r, System.Math.Min(rr, 1), 8, thick, c);
    }

    public enum Style { Normal, Primary, Danger, Ghost, Selected }

    /// <summary>Button: returns true on click (when enabled).</summary>
    public static bool Button(Rectangle r, string label, Style style = Style.Normal, bool enabled = true, int size = 15)
    {
        bool hover = enabled && Hover(r);
        Color fill = style switch
        {
            Style.Primary => Accent,
            Style.Danger => new Color(196, 52, 46, 255),
            Style.Ghost => new Color(0, 0, 0, 0),
            Style.Selected => new Color(46, 92, 150, 255),
            _ => new Color(40, 47, 62, 255),
        };
        if (!enabled) fill = new Color(32, 37, 48, 255);
        else if (hover) fill = Mix(fill, Color.White, 0.12f);
        Box(r, fill);
        if (style == Style.Ghost || style == Style.Normal) Outline(r, hover ? Faint : Line);
        TextCentered(label, r, size, enabled ? Fg : Dim);
        if (hover) Raylib.SetMouseCursor(MouseCursor.PointingHand);
        return enabled && hover && Raylib.IsMouseButtonPressed(MouseButton.Left);
    }

    /// <summary>Segmented control; returns the (possibly new) selected index.</summary>
    public static int Segmented(Rectangle r, string[] options, int selected, int size = 14)
    {
        Box(r, new Color(30, 36, 48, 255));
        float w = r.Width / options.Length;
        for (int i = 0; i < options.Length; i++)
        {
            var cell = new Rectangle(r.X + i * w + 2, r.Y + 2, w - 4, r.Height - 4);
            bool hover = Hover(cell);
            if (i == selected) Box(cell, new Color(52, 100, 160, 255));
            else if (hover) Box(cell, new Color(44, 52, 68, 255));
            TextCentered(options[i], cell, size, i == selected ? Fg : Dim);
            if (hover) Raylib.SetMouseCursor(MouseCursor.PointingHand);
            if (hover && Raylib.IsMouseButtonPressed(MouseButton.Left)) selected = i;
        }
        return selected;
    }

    /// <summary>"[-] value [+]" stepper; returns the new value.</summary>
    public static double Stepper(Rectangle r, string label, double value, double step, double min, double max, string format)
    {
        Text(label, (int)r.X, (int)r.Y + 6, 14, Dim);
        float bx = r.X + r.Width - 150;
        if (Button(new Rectangle(bx, r.Y, 30, r.Height), "-", Style.Normal, value > min, 16)) value = System.Math.Max(min, value - step);
        TextCentered(string.Format(System.Globalization.CultureInfo.InvariantCulture, format, value), new Rectangle(bx + 30, r.Y, 90, r.Height), 15, Fg);
        if (Button(new Rectangle(bx + 120, r.Y, 30, r.Height), "+", Style.Normal, value < max, 16)) value = System.Math.Min(max, value + step);
        return value;
    }

    /// <summary>Compact stepper: small label above "[-] value [+]". <paramref name="wrap"/> wraps around 0..360.</summary>
    public static double MiniStepper(Rectangle r, string label, double value, double step, double min, double max, string format, bool wrap = false)
    {
        Text(label, (int)r.X, (int)r.Y, 11, Faint);
        var row = new Rectangle(r.X, r.Y + 16, r.Width, 24);
        if (Button(new Rectangle(row.X, row.Y, 24, row.Height), "-", Style.Normal, wrap || value > min, 14)) value = wrap ? ((value - step) % 360 + 360) % 360 : System.Math.Max(min, value - step);
        TextCentered(string.Format(System.Globalization.CultureInfo.InvariantCulture, format, value), new Rectangle(row.X + 24, row.Y, row.Width - 48, row.Height), 13, Fg);
        if (Button(new Rectangle(row.X + row.Width - 24, row.Y, 24, row.Height), "+", Style.Normal, wrap || value < max, 14)) value = wrap ? (value + step) % 360 : System.Math.Min(max, value + step);
        return value;
    }

    /// <summary>Horizontal slider with drag state keyed by <paramref name="id"/>.</summary>
    public static double Slider(string id, Rectangle r, double value, double min, double max)
    {
        var m = Raylib.GetMousePosition();
        if (Hover(new Rectangle(r.X - 6, r.Y - 8, r.Width + 12, r.Height + 16)) && Raylib.IsMouseButtonPressed(MouseButton.Left)) _active = id;
        if (!Raylib.IsMouseButtonDown(MouseButton.Left) && _active == id) _active = null;
        if (_active == id) value = min + System.Math.Clamp((m.X - r.X) / r.Width, 0, 1) * (max - min);
        float f = (float)((value - min) / (max - min));
        Box(r, new Color(45, 52, 66, 255), 0.5f);
        Box(new Rectangle(r.X, r.Y, r.Width * f, r.Height), Accent, 0.5f);
        Raylib.DrawCircleV(new Vector2(r.X + r.Width * f, r.Y + r.Height / 2), r.Height + 3, Fg);
        return value;
    }

    /// <summary>Small on/off pill; returns the new value.</summary>
    public static bool Toggle(Rectangle r, string label, bool value, bool enabled = true, int size = 14)
    {
        bool hover = enabled && Hover(r);
        Box(r, value ? new Color(40, 86, 140, 255) : new Color(34, 40, 52, 255), 0.5f);
        if (hover) Outline(r, Faint, 1.5f, 0.5f);
        var dot = new Vector2(r.X + 12, r.Y + r.Height / 2);
        Raylib.DrawCircleV(dot, 4.5f, value ? Accent : Faint);
        Text(label, (int)r.X + 22, (int)(r.Y + (r.Height - Px(size)) / 2), size, enabled ? (value ? Fg : Dim) : Faint);
        if (hover) Raylib.SetMouseCursor(MouseCursor.PointingHand);
        return enabled && hover && Raylib.IsMouseButtonPressed(MouseButton.Left) ? !value : value;
    }

    public static void Chip(string s, int x, int y, Color c, int size = 12)
    {
        int w = Measure(s, size) + 14;
        var r = new Rectangle(x, y, w, Px(size) + 6);
        Box(r, A(c, 0.18f), 0.5f);
        Outline(r, A(c, 0.7f), 1, 0.5f);
        Text(s, x + 7, y + 3, size, c);
    }

    /// <summary>Small caps title with a rule up to <paramref name="right"/> (screen x).</summary>
    public static void SectionTitle(string s, int x, int y, int right)
    {
        Text(s.ToUpperInvariant(), x, y, 12, Faint);
        Raylib.DrawLine(x + Measure(s.ToUpperInvariant(), 12) + 8, y + 7, right, y + 7, Line);
    }

    public static void Key(string k, int x, int y)
    {
        int w = Measure(k, 12) + 10;
        var r = new Rectangle(x, y, w, 18);
        Box(r, new Color(40, 46, 60, 255), 0.3f);
        Outline(r, Line, 1, 0.3f);
        Text(k, x + 5, y + 2, 12, Fg);
    }
}
