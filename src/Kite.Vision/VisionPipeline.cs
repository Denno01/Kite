using System.Diagnostics;
using System.Threading.Channels;
using Kite.Vision.Capture;
using Kite.Vision.Detection;
using Kite.Vision.Diagnostics;
using Kite.Vision.Tracking;
using Kite.Vision.Events;

namespace Kite.Vision;

public record VisionResult(Prediction[] Predictions, double InferenceMs, double TotalMs, double Fps,
    Observation Observation);

/// <summary>One inference in flight, one pending image. The opaque evaluation context only
/// reaches the callback, after inference. The callback may inspect the image until it returns.</summary>
public sealed class VisionPipeline<T> : IDisposable
{
    private readonly Channel<(VideoFrame Frame, T Tag)> _queue;
    private readonly Task _worker;
    private int _dropped;
    private Exception? _error;
    public Exception? Error => Volatile.Read(ref _error);
    public int Dropped => Volatile.Read(ref _dropped);
    private readonly TaskCompletionSource _ready = new(TaskCreationOptions.RunContinuationsAsynchronously);
    public Task Ready => _ready.Task;

    public VisionPipeline(Func<IObjectDetector> create, Action<VideoFrame, VisionResult, T> completed, EventThresholds thresholds)
    {
        _queue = Channel.CreateBounded<(VideoFrame Frame, T Tag)>(new BoundedChannelOptions(1)
        {
            FullMode = BoundedChannelFullMode.DropOldest, SingleReader = true, SingleWriter = true
        }, item => Drop(item.Frame));
        _worker = Task.Run(async () =>
        {
            try
            {
                using var detector = create();
                _ready.TrySetResult();
                long start = 0;
                double fps = 0;
                int count = 0;
                VisualTracker? tracker = null;
                VisionEventEngine? events = null;
                string? subject = null;
                int epoch = -1;
                await foreach (var (frame, tag) in _queue.Reader.ReadAllAsync())
                {
                    using (frame)
                    {
                        if (start == 0) start = Stopwatch.GetTimestamp();
                        var detected = detector.Detect(frame, out double ms);
                        if (tracker == null || epoch != frame.Epoch)
                        {
                            tracker = new VisualTracker(frame.Camera, frame.Mount);
                            events = null;
                            epoch = frame.Epoch;
                        }
                        var predictions = tracker.Update(frame, detected);
                        if (events == null || subject != frame.Request.SubjectId)
                        {
                            subject = frame.Request.SubjectId;
                            events = new VisionEventEngine(thresholds);
                        }
                        var observation = events.Update(frame.Time, frame.Request, predictions);
                        count++;
                        double seconds = Stopwatch.GetElapsedTime(start).TotalSeconds;
                        if (seconds >= 1)
                        {
                            fps = count / seconds;
                            start = Stopwatch.GetTimestamp();
                            count = 0;
                        }
                        double total = Stopwatch.GetElapsedTime(frame.Started).TotalMilliseconds;
                        completed(frame, new VisionResult(predictions, ms, total, fps, observation), tag);
                    }
                }
            }
            catch (Exception ex)
            {
                Volatile.Write(ref _error, ex);
                _ready.TrySetException(ex);
                _queue.Writer.TryComplete();
                while (_queue.Reader.TryRead(out var pending)) Drop(pending.Frame);
            }
        });
    }

    private void Drop(VideoFrame frame)
    {
        Interlocked.Increment(ref _dropped);
        frame.Dispose();
    }

    public void Offer(VideoFrame frame, T tag)
    {
        if (!_queue.Writer.TryWrite((frame, tag))) Drop(frame);
    }

    public void Finish()
    {
        _queue.Writer.TryComplete();
        _worker.GetAwaiter().GetResult();
    }

    public void Dispose() => Finish();
}
