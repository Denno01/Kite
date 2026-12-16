using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Core.Vision;
using Kite.Shots.Perception;
using Kite.Vision.Capture;
using Kite.Vision.Diagnostics;
using Box = Kite.Core.Vision.Detection;

namespace Kite.Vision.Tracking;

public sealed class VisualTracker(CameraSpec camera, Vec3 mount)
{
    private readonly CameraPoseHistory _poses = new() { MountOffsetBody = mount };
    private readonly MultiObjectTracker _tracker = new(camera);

    public Prediction[] Update(VideoFrame frame, DetectionFrame detections)
    {
        if (frame.Telemetry != null) _poses.Add(frame.Telemetry);
        var boxes = detections.Detections;
        var sensor = new Box[boxes.Count];
        var output = new Prediction[boxes.Count];
        for (int i = 0; i < boxes.Count; i++)
        {
            var box = boxes[i];
            // MOT projects into the uncropped sensor using time-stamped zoom from telemetry.
            sensor[i] = box with { X = box.X * frame.Crop, Y = box.Y * frame.Crop, Appearance = Histogram(frame, box) };
            output[i] = new Prediction(box);
        }
        _tracker.Update(new DetectionFrame(frame.Time, sensor), _poses);
        foreach (var t in _tracker.Tracks)
        {
            if (t.LastSeen != frame.Time) continue;
            int index = Array.IndexOf(sensor, t.LastDetection);
            if (index >= 0)
                output[index] = new Prediction(boxes[index] with { Appearance = t.Look }, t.Id, t.LastSigmaM, t.Position, t.Velocity, t.Confirmed);
        }
        return output;
    }

    private static float[] Histogram(VideoFrame frame, Box box)
    {
        var histogram = new float[13];
        int left = (int)((1 + box.X - box.HalfWidth * .65) * frame.Width / 2);
        int top = (int)((1 + box.Y - box.HalfHeight * .65) * frame.Height / 2);
        int right = (int)((1 + box.X + box.HalfWidth * .65) * frame.Width / 2);
        int bottom = (int)((1 + box.Y + box.HalfHeight * .65) * frame.Height / 2);
        for (int y = top; y < bottom; y += Math.Max(1, (bottom - top) / 24))
        {
            var row = frame.Row(y);
            for (int x = left; x < right; x += Math.Max(1, (right - left) / 24))
            {
                int i = x * 4;
                // Hue survives the renderer's white and black exposure overlays.
                int r = row[i], g = row[i + 1], b = row[i + 2];
                int delta = Math.Max(r, Math.Max(g, b)) - Math.Min(r, Math.Min(g, b));
                if (delta < 10) { histogram[12]++; continue; }
                double hue = Math.Atan2(1.732 * (g - b), 2 * r - g - b) * 6 / Math.PI + 6;
                int bin = (int)hue;
                histogram[bin % 12] += (float)(1 - (hue - bin));
                histogram[(bin + 1) % 12] += (float)(hue - bin);
            }
        }
        float length = MathF.Sqrt(histogram.Sum(x => x * x));
        if (length > 0) for (int i = 0; i < histogram.Length; i++) histogram[i] /= length;
        return histogram;
    }
}

/// <summary>Image-plane baseline for recordings without camera telemetry.</summary>
public sealed class ReplayTracker
{
    private readonly Dictionary<int, (Box Box, double Time)> _last = new();
    private int _nextId;

    public Prediction[] Update(DetectionFrame frame)
    {
        foreach (int id in _last.Keys.Where(k => frame.Time - _last[k].Time > .5).ToArray()) _last.Remove(id);
        var results = new List<Prediction>();
        foreach (var box in frame.Detections.OrderByDescending(d => d.Confidence))
        {
            var best = _last.Where(p => p.Value.Time < frame.Time && p.Value.Box.Class == box.Class)
                .OrderByDescending(p => Boxes.IoU(box, p.Value.Box)).FirstOrDefault();
            int id = best.Value.Box.HalfWidth > 0 && Boxes.IoU(box, best.Value.Box) >= .3 ? best.Key : ++_nextId;
            _last[id] = (box, frame.Time);
            results.Add(new Prediction(box, id));
        }
        return results.ToArray();
    }
}
