using System.Text.Json;
using Key = Motus.Construction.BambooIcdMotion.MotionKey;

namespace Motus.Construction;

/// <summary>Bind sampled structural evidence to a specific nominal Warren replay, not merely a time percentage.
/// This checks consistency, not authenticity or structural safety. The viewer must still enforce its motion scan.</summary>
public static class BambooPeakReplay
{
    public sealed record Bundle(int Version, string Layout, string Motion, BambooBuildSearch.StagePeak[] Peaks);

    // Structural samples interpolate linearly. The viewer interpolates with smoothstep.
    // Invert smoothstep on [0,1] (monotone) without changing the existing playback.
    public static double PlaybackFraction(Key start, Key end, double segmentFraction)
    {
        if (!double.IsFinite(segmentFraction) || segmentFraction < 0 || segmentFraction > 1)
            throw new ArgumentOutOfRangeException(nameof(segmentFraction));
        if (segmentFraction == 0) return start.T;
        if (segmentFraction == 1) return end.T;
        var lo = 0.0;
        var hi = 1.0;
        for (var i = 0; i < 56; i++)
        {
            var mid = (lo + hi) / 2;
            if (mid * mid * (3 - 2 * mid) < segmentFraction) lo = mid;
            else hi = mid;
        }
        return start.T + (end.T - start.T) * ((lo + hi) / 2);
    }

    // Public replay data (no solver object graph or machine-local paths). Use exact comparison:
    // a numerically different path must be reverified rather than silently accepted.
    private static string MotionIdentity(BambooTrussMotion.TrussBuild build) =>
        JsonSerializer.Serialize(new { build.Tasks, build.Keys, build.Cycles, build.Built });

    public static string Write(BambooTrussMotion.TrussBuild build, IReadOnlyList<BambooBuildSearch.StagePeak> peaks)
    {
        var bundle = new Bundle(1, BambooTrussMotion.LayoutFingerprint, MotionIdentity(build), peaks.ToArray());
        Validate(bundle, build);
        return JsonSerializer.Serialize(bundle);
    }

    public static Bundle Read(string json, BambooTrussMotion.TrussBuild build)
    {
        var bundle = JsonSerializer.Deserialize<Bundle>(json) ?? throw new InvalidDataException("Missing evidence.");
        Validate(bundle, build);
        return bundle;
    }

    private static void Validate(Bundle bundle, BambooTrussMotion.TrussBuild build)
    {
        if (bundle.Version != 1) throw new InvalidDataException("Unsupported structural evidence version.");
        if (!string.IsNullOrEmpty(build.Error) || bundle.Layout != BambooTrussMotion.LayoutFingerprint ||
            bundle.Motion != MotionIdentity(build))
            throw new InvalidDataException("Structural evidence does not match this layout and motion.");
        if (bundle.Peaks is null || bundle.Peaks.Length == 0 || bundle.Peaks.Any(p => p is null) ||
            !bundle.Peaks.Select(p => p.Placement).SequenceEqual(build.Built, StringComparer.Ordinal))
            throw new InvalidDataException("Missing or out-of-order placement evidence.");
        foreach (var peak in bundle.Peaks)
        {
            var error = MetadataError(build.Keys, peak);
            if (error is not null) throw new InvalidDataException(error);
        }
    }

    private static string? MetadataError(IReadOnlyList<Key> keys, BambooBuildSearch.StagePeak peak)
    {
        if (peak.KeyIndex < 1 || peak.KeyIndex >= keys.Count)
            return "Peak key is outside this motion.";
        var start = keys[peak.KeyIndex - 1];
        var end = keys[peak.KeyIndex];
        var clamp = end.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true
            ? end.BaseOn[7..] : end.BaseOn;
        var held = peak.LoadState;
        if (held is < 0 or > 2 || peak.HoldingPayload != (held == 1) ||
            peak.Label != end.Label || peak.Clamp != clamp || (held != start.Hold && held != end.Hold))
            return "Peak label, clamp or payload state does not match this segment.";
        var mounted = BambooTrussLayout.Members.Any(m => m.Id == clamp) ||
            (clamp is not null && BambooTrussLayout.IsRelay(clamp));
        if (peak.RobotOnFrame != mounted) return "Peak support state does not match this clamp.";
        if (!double.IsFinite(peak.SegmentFraction) || peak.SegmentFraction < 0 || peak.SegmentFraction > 1 ||
            !double.IsFinite(peak.PlaybackFraction) || peak.PlaybackFraction < 0 || peak.PlaybackFraction > 1 ||
            Math.Abs(PlaybackFraction(start, end, peak.SegmentFraction) - peak.PlaybackFraction) > 1e-12)
            return "Peak is not on the declared replay segment.";
        if (!double.IsFinite(peak.TranslationM) || peak.TranslationM < 0 ||
            !double.IsFinite(peak.SelfWeightTranslationM) || peak.SelfWeightTranslationM < 0)
            return "Invalid peak translation.";
        return null;
    }

    /// <summary>Return a reason when ordinary playback cannot represent the exact sampled side of an event.
    /// Never change the hold state or bypass the collision scan to make a peak appear selectable.</summary>
    public static string? ReplayError(IReadOnlyList<Key> keys, BambooBuildSearch.StagePeak peak)
    {
        if (MetadataError(keys, peak) is { } error) return error;
        var start = keys[peak.KeyIndex - 1];
        var end = keys[peak.KeyIndex];
        var state = BambooTrussMotion.SampleState(keys, peak.PlaybackFraction);
        if (state.SegEnd != peak.KeyIndex || state.Hold != peak.LoadState)
            return "The selected side of this load transition is not representable by ordinary playback.";
        var u = peak.SegmentFraction;
        static bool Near(double a, double b) => Math.Abs(a - b) <= 1e-8;
        if (!Near(state.GL, start.GL + u * (end.GL - start.GL)) ||
            !Near(state.GR, start.GR + u * (end.GR - start.GR)) ||
            state.Q.Where((q, i) => !Near(q, start.Q[i] + u * (end.Q[i] - start.Q[i]))).Any())
            return "Playback pose differs from the structural sample.";
        return null;
    }
}
