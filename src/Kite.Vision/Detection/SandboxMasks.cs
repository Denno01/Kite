using Kite.Core.Vision;
using Microsoft.ML.OnnxRuntime.Tensors;
using Box = Kite.Core.Vision.Detection;

namespace Kite.Vision.Detection;

/// <summary>Connected components of the three-channel synthetic segmentation model.
/// The score is mean foreground probability, not a calibrated probability of correct identity.</summary>
internal sealed class SandboxMasks(int width, int height)
{
    private readonly byte[] _classes = new byte[width * height];
    private readonly int[] _queue = new int[width * height];

    public DetectionFrame Decode(double time, Tensor<float> output, double threshold)
    {
        int n = _classes.Length;
        var scores = ((DenseTensor<float>)output).Buffer.Span;
        for (int i = 0; i < n; i++)
        {
            int cls = scores[n + i] > scores[2 * n + i] ? 1 : 2;
            float score = scores[cls * n + i];
            _classes[i] = score > scores[i] && score >= threshold ? (byte)cls : (byte)0;
        }

        List<Box> result = new();
        for (int index = 0; index < n; index++)
        {
            int cls = _classes[index];
            if (cls == 0) continue;
            int left = width, right = 0, top = height, bottom = 0;
            int count = 0;
            double sum = 0;
            void Visit(int i)
            {
                if (_classes[i] != cls) return;
                _classes[i] = 0;
                _queue[count++] = i;
            }
            Visit(index);
            for (int q = 0; q < count; q++)
            {
                int i = _queue[q], x = i % width, y = i / width;
                sum += scores[cls * n + i];
                left = Math.Min(x, left);
                right = Math.Max(x + 1, right);
                top = Math.Min(y, top);
                bottom = Math.Max(y + 1, bottom);
                if (x > 0) Visit(i - 1);
                if (x + 1 < width) Visit(i + 1);
                if (y > 0) Visit(i - width);
                if (y + 1 < height) Visit(i + width);
            }
            int w = right - left, h = bottom - top;
            if (count < 6 || w < 2 || h < 3) continue;
            double confidence = sum / count;
            if (count < 24 && confidence < .9) continue;
            // Thin horizontal roof strips can have the same colour as foreground pixels.
            if (cls == 1 && w > 1.25 * h || cls == 2 && w > 4 * h) continue;
            // Include the half-pixel transition at the edge of a resampled silhouette.
            var box = Boxes.Clip(cls == 1 ? ObjectClass.Person : ObjectClass.Car,
                (double)(left + right) / width - 1, (double)(top + bottom) / height - 1,
                (w + 1.0) / width, (h + 1.0) / height, confidence);
            if (box.HasValue) result.Add(box.Value);
        }
        JoinPersonParts(result);
        return new(time, result);
    }

    // At high zoom Raylib's sphere and cylinder can be separated by a narrow gap.
    private static void JoinPersonParts(List<Box> boxes)
    {
        for (int i = boxes.Count - 1; i >= 0; i--)
        {
            var head = boxes[i];
            if (head.Class != ObjectClass.Person) continue;
            int bodyIndex = boxes.FindIndex(body => body.Class == ObjectClass.Person &&
                body.HalfHeight > 2 * head.HalfHeight && head.HalfWidth < body.HalfWidth &&
                Math.Abs(head.X - body.X) < .6 * body.HalfWidth &&
                Math.Abs(body.Y - body.HalfHeight - head.Y - head.HalfHeight) < .25 * body.HalfHeight);
            if (bodyIndex < 0) continue;
            var body = boxes[bodyIndex];
            double top = head.Y - head.HalfHeight, bottom = body.Y + body.HalfHeight;
            boxes[bodyIndex] = body with { Y = (top + bottom) / 2, HalfHeight = (bottom - top) / 2 };
            boxes.RemoveAt(i);
        }
    }
}
