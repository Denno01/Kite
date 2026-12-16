namespace Kite.Core.Vision;

/// <summary>What a detector can tell apart (the COCO classes Kite uses).</summary>
public enum ObjectClass { Person, Car, Bicycle, Other }

/// <summary>
/// One object found in one camera frame, as a detector reports it: a class, a box and a confidence. A detection has no
/// identity and no position in the world: the tracker gives it an identity over time, the geolocator a position.
/// </summary>
/// <param name="X">Box centre, image coordinates (-1 left .. 1 right).</param>
/// <param name="Y">Box centre, image coordinates (-1 top .. 1 bottom).</param>
/// <param name="HalfWidth">Half the box width, image units (= box width as a fraction of the frame width).</param>
/// <param name="HalfHeight">Half the box height, image units (= box height as a fraction of the frame height).</param>
/// <param name="Appearance">Re-identification embedding (unit vector) when the detector gives one; null otherwise.</param>
public readonly record struct Detection(ObjectClass Class, double X, double Y, double HalfWidth, double HalfHeight, double Confidence, float[]? Appearance = null);

/// <summary>The detections of one camera frame. <see cref="Time"/> is when the frame was taken (not when it arrived).</summary>
public sealed record DetectionFrame(double Time, IReadOnlyList<Detection> Detections);

public static class Appearance
{
    /// <summary>Cosine similarity of two embeddings (1 = the same look); 0 when either is missing.</summary>
    public static double Similarity(float[]? a, float[]? b)
    {
        if (a is null || b is null || a.Length != b.Length) return 0;
        double d = 0, na = 0, nb = 0;
        for (int i = 0; i < a.Length; i++) { d += a[i] * b[i]; na += a[i] * a[i]; nb += b[i] * b[i]; }
        return na > 0 && nb > 0 ? d / System.Math.Sqrt(na * nb) : 0;
    }

    /// <summary>Running mean of embeddings: <paramref name="mean"/> moved towards <paramref name="sample"/> by <paramref name="rate"/>, renormalised.</summary>
    public static float[]? Blend(float[]? mean, float[]? sample, double rate)
    {
        if (sample is null) return mean;
        if (mean is null || mean.Length != sample.Length) return (float[])sample.Clone();
        var r = new float[mean.Length];
        double n = 0;
        for (int i = 0; i < r.Length; i++) { r[i] = (float)((1 - rate) * mean[i] + rate * sample[i]); n += r[i] * r[i]; }
        n = System.Math.Sqrt(n);
        if (n > 1e-9) for (int i = 0; i < r.Length; i++) r[i] = (float)(r[i] / n);
        return r;
    }
}
