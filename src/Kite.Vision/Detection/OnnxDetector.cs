using System.Diagnostics;
using System.Runtime.InteropServices;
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

    public const int Cpu = -1;

    /// <summary>DirectML adapter in use, or <see cref="Cpu"/>.</summary>
    public int Adapter { get; }
    public string Provider => Adapter >= 0 ? $"GPU {Adapter}" : "CPU";
    /// <summary>Why the preferred device was not used. Null when the first choice worked.</summary>
    public string? FallbackReason { get; private set; }

    /// <summary>Opens the model on the requested device. Null selects automatically: the first GPU, then the CPU.</summary>
    public static OnnxDetector Open(string path, double threshold, int? adapter) =>
        Open(path, threshold, adapter is int fixedAdapter ? [fixedAdapter] : [0, Cpu]);

    /// <summary>Uses the first device that completes a blank inference. This checks what the machine can do
    /// instead of its Windows version: the driver and the graphics card matter too.</summary>
    public static OnnxDetector Open(string path, double threshold, IReadOnlyList<int> devices)
    {
        string? reason = null;
        for (int i = 0; ; i++)
        {
            OnnxDetector? detector = null;
            try
            {
                detector = new OnnxDetector(path, threshold, devices[i]);
                using (detector._session.Run(detector._inputs)) { }
                detector.FallbackReason = reason;
                return detector;
            }
            catch (Exception ex) when (ex is OnnxRuntimeException or SEHException or EntryPointNotFoundException && i + 1 < devices.Count)
            {
                detector?.Dispose();
                reason ??= ex.Message.Trim();
            }
            catch
            {
                detector?.Dispose();
                throw;
            }
        }
    }

    private OnnxDetector(string path, double threshold, int adapter)
    {
        Adapter = adapter;
        _threshold = threshold;
        string name = Path.GetFileNameWithoutExtension(path);
        _size = name switch
        {
            "rfdetr_nano" => 384,
            "rfdetr_small" => 512,
            "dfine_s_coco" or "yolo26n" => 640,
            "sandbox" => 0, // fixed in the file
            _ => throw new ArgumentException($"Unsupported ONNX profile: {name}")
        };
        _rf = name.StartsWith("rfdetr");
        _height = _size;
        float[] mean = [0.485f, 0.456f, 0.406f], std = [0.229f, 0.224f, 0.225f];
        for (int c = 0; c < 3; c++)
            _lookup[c] = Enumerable.Range(0, 256).Select(i => _rf ? (i / 255f - mean[c]) / std[c] : i / 255f).ToArray();

        using var options = new SessionOptions { EnableMemoryPattern = false, ExecutionMode = ExecutionMode.ORT_SEQUENTIAL };
        options.AddFreeDimensionOverrideByName("batch_size", 1);
        if (_size > 0)
        {
            options.AddFreeDimensionOverrideByName("height", _height);
            options.AddFreeDimensionOverrideByName("width", _size);
        }
        if (adapter >= 0) options.AppendExecutionProvider_DML(adapter);
        _session = new InferenceSession(path, options);
        if (_size == 0)
        {
            var shape = _session.InputMetadata["pixel_values"].Dimensions;
            (_height, _size) = (shape[2], shape[3]);
            _masks = new SandboxMasks(_size, _height);
        }
        _input = new DenseTensor<float>(new[] { 1, 3, _height, _size });
        _inputs = [NamedOnnxValue.CreateFromTensor("pixel_values", _input)];
    }

    private void Resize(VideoFrame frame)
    {
        var input = _input.Buffer.Span;
        int plane = _size * _height;
        if (frame.Width == _size && frame.Height == _height)
        {
            float[] red = _lookup[0], green = _lookup[1], blue = _lookup[2];
            for (int y = 0; y < _height; y++)
            {
                var row = frame.Row(y);
                var r = input.Slice(y * _size, _size);
                var g = input.Slice(plane + y * _size, _size);
                var b = input.Slice(2 * plane + y * _size, _size);
                for (int x = 0, i = 0; x < r.Length; x++, i += 4)
                    (r[x], g[x], b[x]) = (red[row[i]], green[row[i + 1]], blue[row[i + 2]]);
            }
            return;
        }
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
