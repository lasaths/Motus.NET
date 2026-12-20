using System.Text.Json;
using Key = Motus.Construction.BambooIcdMotion.MotionKey;

namespace Motus.Construction;

/// <summary>Bind sampled structural evidence to a specific nominal Warren replay, not merely a time percentage.
/// This checks consistency, not authenticity or structural safety. The viewer must still enforce its motion scan.</summary>
public static class BambooPeakReplay
{
    public sealed record Bundle(int Version, string Layout, string Motion, BambooBuildSearch.StagePeak[] Peaks)
    {
        public Field[]? Fields { get; init; }
    }

    public sealed record Curve(string Member, double[][] Points);
    public sealed record Field(BambooBuildSearch.StagePeak Sample, Curve[] Curves);

    private static Field Capture(BambooBuildSearch.StagePeak peak)
    {
        var solution = peak.Solution!;
        if (solution.MaxTranslationM != peak.TranslationM)
            throw new InvalidDataException("Retained solution differs from the reported peak.");
        var frame = solution.Frame;
        return new Field(peak, frame.Model.Members.Select(member =>
            new Curve(member.Id, Enumerable.Range(0, 33).Select(i =>
            {
                var point = frame.EvaluateMember(solution, member.Id, i / 32.0);
                var a = point.ReferenceFrame;
                var (x, y, z) = point.Displacement;
                return new[] { a[3], a[7], a[11], x, y, z };
            }).ToArray())).ToArray());
    }

    private static void CheckField(Field field, BambooBuildSearch.StagePeak peak)
    {
        if (field is null || field.Sample != peak || field.Curves is not { Length: > 0 and <= 32 })
            throw new InvalidDataException("Missing or mismatched structural field.");
        var names = new HashSet<string>();
        foreach (var curve in field.Curves)
        {
            if (curve is null || string.IsNullOrWhiteSpace(curve.Member) || !names.Add(curve.Member) ||
                curve.Points is not { Length: 33 })
                throw new InvalidDataException("Invalid member curve.");
            foreach (var p in curve.Points)
                if (p is not { Length: 6 } || p.Any(v => !double.IsFinite(v) || Math.Abs(v) > 100) ||
                    Math.Sqrt(p[3]*p[3] + p[4]*p[4] + p[5]*p[5]) > peak.TranslationM + 1e-10)
                    throw new InvalidDataException("Invalid or out-of-bound Warren displacement.");
        }
    }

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
        if (peaks.Any(p => p.Solution is not null))
        {
            if (peaks.Any(p => p.Solution is null)) throw new InvalidDataException("Incomplete retained fields.");
            bundle = bundle with { Version = 2, Fields = peaks.Select(Capture).ToArray() };
        }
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
        if (bundle.Version is not (1 or 2) || (bundle.Version == 1 && bundle.Fields is not null)) throw new InvalidDataException("Unsupported structural evidence version.");
        if (!string.IsNullOrEmpty(build.Error) || bundle.Layout != BambooTrussMotion.LayoutFingerprint ||
            bundle.Motion != MotionIdentity(build))
            throw new InvalidDataException("Structural evidence does not match this layout and motion.");
        if (bundle.Peaks is null || bundle.Peaks.Length == 0 || bundle.Peaks.Any(p => p is null) ||
            !bundle.Peaks.Select(p => p.Placement).SequenceEqual(build.Built, StringComparer.Ordinal))
            throw new InvalidDataException("Missing or out-of-order placement evidence.");
        if (bundle.Version == 2)
        {
            if (bundle.Fields is null || bundle.Fields.Length != bundle.Peaks.Length)
                throw new InvalidDataException("Incomplete structural fields.");
            for (var i = 0; i < bundle.Peaks.Length; i++) CheckField(bundle.Fields[i], bundle.Peaks[i]);
        }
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
