using System.Diagnostics;
using Kite.Core.Vision;
using Kite.Vision.Capture;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;

namespace Kite.Vision.Detection;

public interface IObjectDetector : IDisposable
{
    DetectionFrame Detect(VideoFrame frame, out double inferenceMs);
}

/// <summary>COCO exports with a pixel_values input and normalized cx/cy/w/h + sigmoid logits.
/// The detector has exclusive use of one sequential ORT session and reuses its input.</summary>
public sealed class OnnxDetector : IObjectDetector
{
    private readonly InferenceSession _session;
    private readonly DenseTensor<float> _input;
    private readonly NamedOnnxValue[] _inputs;
    private readonly int _size;
    private readonly int _height;
    private readonly SandboxMasks? _masks;
    private readonly bool _rf;
    private readonly double _threshold;
    private readonly float[][] _lookup = new float[3][];
    private static readonly ObjectClass[] Classes = [ObjectClass.Person, ObjectClass.Bicycle, ObjectClass.Car];

    public OnnxDetector(string path, double threshold, int adapter)
    {
        _threshold = threshold;
        string name = Path.GetFileNameWithoutExtension(path);
        _size = name switch
        {
            "rfdetr_nano" => 384,
            "rfdetr_small" => 512,
            "dfine_s_coco" or "yolo26n" or "sandbox" => 640,
            _ => throw new ArgumentException($"Unsupported ONNX profile: {name}")
        };
        _rf = name.StartsWith("rfdetr");
        _height = name == "sandbox" ? 360 : _size;
        if (name == "sandbox") _masks = new SandboxMasks(_size, _height);
        float[] mean = [0.485f, 0.456f, 0.406f], std = [0.229f, 0.224f, 0.225f];
        for (int c = 0; c < 3; c++)
            _lookup[c] = Enumerable.Range(0, 256).Select(i => _rf ? (i / 255f - mean[c]) / std[c] : i / 255f).ToArray();

        _input = new DenseTensor<float>(new[] { 1, 3, _height, _size });
        _inputs = [NamedOnnxValue.CreateFromTensor("pixel_values", _input)];
        using var options = new SessionOptions { EnableMemoryPattern = false, ExecutionMode = ExecutionMode.ORT_SEQUENTIAL };
        options.AddFreeDimensionOverrideByName("batch_size", 1);
        options.AddFreeDimensionOverrideByName("height", _height);
        options.AddFreeDimensionOverrideByName("width", _size);
        if (adapter >= 0) options.AppendExecutionProvider_DML(adapter);
        _session = new InferenceSession(path, options);
    }

    private void Resize(VideoFrame frame)
    {
        var input = _input.Buffer.Span;
        int plane = _size * _height;
        float scaleX = (float)frame.Width / _size, scaleY = (float)frame.Height / _height;
        for (int y = 0; y < _height; y++)
        {
            float sy = Math.Max(0, (y + 0.5f) * scaleY - 0.5f);
            int top = (int)sy;
            var a = frame.Row(top);
            var b = frame.Row(Math.Min(top + 1, frame.Height - 1));
            float dy = sy - top;
            for (int x = 0; x < _size; x++)
            {
                float sx = Math.Max(0, (x + 0.5f) * scaleX - 0.5f);
                int left = (int)sx, right = Math.Min(left + 1, frame.Width - 1);
                float dx = sx - left;
                for (int c = 0; c < 3; c++)
                {
                    int i = left * 4 + c, j = right * 4 + c;
                    float p = a[i] + dx * (a[j] - a[i]), q = b[i] + dx * (b[j] - b[i]);
                    input[c * plane + y * _size + x] = _lookup[c][(int)(p + dy * (q - p) + 0.5f)];
                }
            }
        }
    }

    public DetectionFrame Detect(VideoFrame frame, out double inferenceMs)
    {
        Resize(frame);
        long start = Stopwatch.GetTimestamp();
        using var outputs = _session.Run(_inputs);
        inferenceMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        if (_masks != null)
            return _masks.Decode(frame.Time, outputs.Single().AsTensor<float>(), _threshold);
        var logits = outputs.Single(x => x.Name == "logits").AsTensor<float>();
        var boxes = outputs.Single(x => x.Name == "pred_boxes").AsTensor<float>();
        var detections = new List<Core.Vision.Detection>();
        for (int i = 0; i < logits.Dimensions[1]; i++)
        {
            int best = 0;
            for (int c = 1; c < logits.Dimensions[2]; c++)
                if (logits[0, i, c] > logits[0, i, best]) best = c;
            double confidence = 1 / (1 + Math.Exp(-logits[0, i, best]));
            int index = _rf ? best - 1 : best;
            if (index < 0 || index >= Classes.Length || !(confidence >= _threshold)) continue;
            var box = Boxes.Clip(Classes[index], 2 * boxes[0, i, 0] - 1, 2 * boxes[0, i, 1] - 1,
                boxes[0, i, 2], boxes[0, i, 3], confidence);
            if (box is { } d) detections.Add(d);
        }
        // Some exports emit multiple high-scoring queries for the same object.
        var kept = new List<Core.Vision.Detection>();
        foreach (var d in detections.OrderByDescending(d => d.Confidence))
            if (!kept.Any(k => k.Class == d.Class && Boxes.IoU(k, d) > 0.6)) kept.Add(d);
        return new DetectionFrame(frame.Time, kept);
    }

    public void Dispose() => _session.Dispose();
}
