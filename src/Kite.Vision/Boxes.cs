using Kite.Core.Vision;
using Box = Kite.Core.Vision.Detection;

namespace Kite.Vision;

public static class Boxes
{
    public static Box? Clip(ObjectClass cls, double x, double y, double w, double h, double confidence = 1)
    {
        double left = Math.Max(-1, x - w), top = Math.Max(-1, y - h);
        double right = Math.Min(1, x + w), bottom = Math.Min(1, y + h);
        if (!(right > left && bottom > top)) return null;
        return new Box(cls, (left + right) / 2, (top + bottom) / 2, (right - left) / 2, (bottom - top) / 2, confidence);
    }

    public static double IoU(Box a, Box b)
    {
        double w = Math.Min(a.X + a.HalfWidth, b.X + b.HalfWidth) - Math.Max(a.X - a.HalfWidth, b.X - b.HalfWidth);
        double h = Math.Min(a.Y + a.HalfHeight, b.Y + b.HalfHeight) - Math.Max(a.Y - a.HalfHeight, b.Y - b.HalfHeight);
        if (w <= 0 || h <= 0) return 0;
        return w * h / (4 * (a.HalfWidth * a.HalfHeight + b.HalfWidth * b.HalfHeight) - w * h);
    }
}
