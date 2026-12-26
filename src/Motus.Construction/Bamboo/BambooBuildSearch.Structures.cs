using Motus.Construction.Structures;
using Motus.Core;
using Motus.Geometry;
using K = Motus.Construction.BambooGripKinematics;
using Key = Motus.Construction.BambooIcdMotion.MotionKey;

namespace Motus.Construction;

public static partial class BambooBuildSearch
{
    /// <summary>Largest first-order translation bound among sampled states of one accepted move.
    /// KeyIndex identifies the segment end. SegmentFraction is the linear structural interpolation.
    /// PlaybackFraction inverts smoothstep on the same [0,1] scale as MotionKey.T.
    /// At a transition the same time can include both payload states.</summary>
    public sealed record StagePeak(string Placement, int KeyIndex, string Label, double SegmentFraction,
        double PlaybackFraction, string Clamp, bool HoldingPayload, bool RobotOnFrame, double TranslationM)
    {
        /// <summary>Exact motion load state: 0 empty, 1 held, 2 released. HoldingPayload remains a convenience flag.</summary>
        public int LoadState { get; init; } = HoldingPayload ? 1 : 0;

        /// <summary>Assumed all-up robot mass, excluding the carried cane. Absent in older evidence.</summary>
        public double? RobotMassKg { get; init; }

        /// <summary>Maximum translation on the same active stage with self-weight alone.</summary>
        public double SelfWeightTranslationM { get; init; }

        /// <summary>Available when RetainPeakFields is enabled. Omit the solver object graph from JSON.</summary>
        [System.Text.Json.Serialization.JsonIgnore]
        public FrameSolution? Solution { get; init; }
    }

    internal sealed record SamplePeak(int Index, double U, string Clamp, int Hold, bool Mounted, double TranslationM,
        double SelfWeightTranslationM, double RobotMassKg, FrameSolution? Solution);

    static StagePeak[] ResolvePeaks(IReadOnlyList<Choice> order, IReadOnlyList<Key> keys)
    {
        var result = new List<StagePeak>();
        foreach (var choice in order)
        {
            if (choice.Peak is not { } peak) continue;
            var end = keys[peak.Index];
            var start = keys[Math.Max(0, peak.Index - 1)];
            result.Add(new StagePeak(choice.MemberId, peak.Index, end.Label, peak.U,
                BambooPeakReplay.PlaybackFraction(start, end, peak.U), peak.Clamp, peak.Hold == 1, peak.Mounted, peak.TranslationM)
            { RobotMassKg = peak.RobotMassKg, LoadState = peak.Hold, SelfWeightTranslationM = peak.SelfWeightTranslationM, Solution = peak.Solution });
        }
        return result.ToArray();
    }

    static void RecordSample(ref SamplePeak? peak, FrameSolution? solution, int index, double u, string clamp,
        int hold, bool mounted, BambooFrameStability.Settings settings)
    {
        if (solution is null) return;
        var value = solution.MaxTranslationM;
        if (peak is not null && (value < peak.TranslationM ||
            (value == peak.TranslationM && (index > peak.Index || (index == peak.Index && u >= peak.U))))) return;
        peak = new SamplePeak(index, u, clamp, hold, mounted, value,
            solution.Frame.SelfWeight!.MaxTranslationM, settings.RobotMassKg, settings.RetainPeakFields ? solution : null);
    }

    // One temporary branch per relay. Removing it restores the prior elastic state.
    internal static PreparedFrame ParkedFrame(BambooStructureGraph graph, List<string> placed,
        BambooTrussLayout.MemberDef relay, BambooFrameStability.Settings settings)
    {
        var tip = relay.Id + ":free";
        var end = relay.EdgeB;
        var edge = new BambooStructureGraph.Edge(relay.Id, relay.NodeA, tip) { PhysicalLengthM = relay.Length };
        var augmented = new BambooStructureGraph(graph.Nodes.Append(
            new BambooStructureGraph.Node(tip, end.X, end.Y, end.Z, false, null)), graph.Edges.Append(edge));
        var active = placed.Append(relay.Id).ToArray();
        var model = BambooFrameStability.Model(augmented, active.Select(augmented.EdgeOf).ToArray(), settings);
        var (stages, _, afterIndex) = BambooFrameStability.BuildStages(placed, relay.Id, settings);
        var staged = StagedFrame.Prepare(model, stages);
        return staged.Status == FrameStatus.Success ? staged.Stage(afterIndex) : PreparedFrame.Prepare(model);
    }

    internal static GripLoad ClampWrench(string on, double[] pose, IReadOnlyList<LinkMass> masses)
    {
        double fy = 0, mx = 0, mz = 0;
        foreach (var m in masses)
        {
            var w = 9.81 * m.MassKg;
            var x = pose[0] * m.ComX + pose[1] * m.ComY + pose[2] * m.ComZ;
            var z = pose[8] * m.ComX + pose[9] * m.ComY + pose[10] * m.ComZ;
            fy -= w;
            mx += w * z;
            mz -= w * x;
        }
        return new GripLoad(on, 0, (0, fy, 0), (mx, 0, mz));
    }

    static RobotAttachment? Attachment(PreparedFrame? frame, string on, double[] pose)
    {
        if (frame is null || !frame.Model.Members.Any(m => m.Id == on)) return null;
        var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
        var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
        double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
        var t = Math.Clamp(((pose[3] - a[3]) * dx + (pose[7] - a[7]) * dy + (pose[11] - a[11]) * dz)
            / (dx * dx + dy * dy + dz * dz), 0, 1);
        var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
        return new RobotAttachment(on, t, K.Mul(K.Inv(reference), pose));
    }

    static string? RobotLoadFailure(BambooStructureGraph graph, List<string> placed, string? id, BambooTrussPlanner p,
        int firstKey, BambooFrameStability.Settings s, Peaks? peaks, ref SamplePeak? peak)
    {
        var payload = id is null ? 0 : s.MassPerMetre * BambooTrussLayout.LengthOf(id);
        var installed = id is null ? placed : placed.Append(id).ToList();
        var model = BambooFrameStability.Model(graph, installed.Select(graph.EdgeOf).ToArray(), s);
        var (stages, beforeIndex, afterIndex) = BambooFrameStability.BuildStages(placed, id, s);
        var staged = stages.Length == 0 ? null : StagedFrame.Prepare(model, stages);
        if (staged is not null && staged.Status != FrameStatus.Success) return staged.Note;
        var after = staged is null ? null : staged.Stage(afterIndex);
        var before = beforeIndex < 0 ? null : id is null ? after : staged!.Stage(beforeIndex);
        var limits = new CouplingOptions { SpanDivisor = s.SpanDivisor, MaxStressPa = s.MaxStressPa, MaxTranslationM = s.MaxDeflectionM,
            MinBucklingFactor = s.MinBucklingFactor, MaxShearPa = s.MaxShearPa, CheckSecondOrderDrift = s.CheckSecondOrderDrift };
        var body = new TreeForwardKinematics(new KinematicTree("body", new[] { new KinematicLink("body") },
            Array.Empty<KinematicJoint>(), 0, Array.Empty<int>()));
        var diagnostics = new List<string>();
        if (after is not null && !StructureMountedRobot.CheckLimits(after.SelfWeight!, limits, diagnostics))
            return string.Join("; ", diagnostics);

        peaks?.Observe(before?.SelfWeight);
        peaks?.Observe(after?.SelfWeight);
        var active = before;
        string? parked = null;
        var installedFinal = id is null;
        for (var i = firstKey; i < p.Keys.Count; i++)
        {
            var key = p.Keys[i];
            var previous = i > 0 ? p.Keys[i - 1] : key;
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (on is null || key.BaseWorld is null || key.Base is not ("L" or "R")) return $"invalid clamp state on {on}";
            var root = key.Base == "L" ? K.Gripper.L : K.Gripper.R;
            var startFrame = active;
            var startParked = parked;
            if (key.ReleasedMember is { } release)
            {
                if (release == id)
                {
                    active = after;
                    installedFinal = true;
                }
                else if (BambooTrussLayout.IsRelay(release) && BambooTrussLayout.Def(release) is { } def)
                {
                    parked = release;
                    active = ParkedFrame(graph, placed, def, s);
                    if (active.Status != FrameStatus.Success) return active.Note;
                    peaks?.Observe(active.SelfWeight);
                    if (!StructureMountedRobot.CheckLimits(active.SelfWeight!, limits, diagnostics))
                        return $"relay {release}: {string.Join("; ", diagnostics)}";
                }
                else return $"unexpected release of {release}";
            }
            else if (parked is not null && key.Hold == 1)
            {
                parked = null;
                active = before;
            }

            var samples = BambooTrussPlanner.SegmentSamples(previous.Q, key.Q, previous.GR, key.GR,
                previous.GL, key.GL, previous.Hold, key.Hold, p.VerifyStepDeg, p.Constraints);
            samples.Insert(0, (0, previous.Hold));
            // Include the loaded side of release at the exact installation pose.
            if (key.ReleasedMember is not null) samples.Add((1, previous.Hold));
            var sourceMount = Attachment(startFrame, on, key.BaseWorld);
            var targetMount = active == startFrame ? sourceMount : Attachment(active, on, key.BaseWorld);
            foreach (var (u, hold) in samples)
            {
                var source = hold != key.Hold;
                var frame = source ? startFrame : active;
                var mount = source ? sourceMount : targetMount;
                var state = source ? previous : key;
                var fit = id is not null && key.ReleasedMember == id && source && u == 1 && s.FitToleranceM.HasValue;
                if (mount is null && (graph.Edges.Any(e => e.Id == on) || BambooTrussLayout.IsRelay(on)))
                    return $"clamp on inactive member {on}";
                if (mount is null && s.ClampCapacity is null && !s.CheckDeformedCollisions && !fit)
                {
                    RecordSample(ref peak, frame?.SelfWeight, i, u, on, hold, false, s);
                    continue;
                }
                var q = previous.Q.Select((v, j) => v + (key.Q[j] - v) * u).ToArray();
                var sample = new Key { Q = q, Base = key.Base, BaseWorld = key.BaseWorld,
                    BaseOn = key.BaseOn, Hold = hold, GR = previous.GR + u * (key.GR - previous.GR),
                    GL = previous.GL + u * (key.GL - previous.GL), Label = key.Label, LOn = key.LOn, ROn = key.ROn };
                var pose = key.BaseWorld;
                var solution = frame?.SelfWeight;
                var com = s.RobotComInBase?.Invoke(sample) ?? K.UniformCom(root, q);
                var masses = new List<LinkMass> { new("body", s.RobotMassKg, com.X, com.Y, com.Z) };
                if (payload > 0 && hold == 1)
                {
                    if (state.PayloadInRight is not { } held) return $"missing payload transform at {key.Label}";
                    var jaw = K.Grippers(root, K.Identity(), q).R;
                    var center = K.Pos(K.Mul(jaw, Transforms.FromFrame(held)));
                    masses.Add(new LinkMass("body", payload, center.X, center.Y, center.Z));
                }
                if (mount is not null)
                {
                    var result = StructureMountedRobot.Evaluate(frame!, body, masses, Array.Empty<double>(), mount, limits);
                    if (!result.WithinLimits) return $"{key.Label} on {on}: {string.Join("; ", result.Diagnostics)}";
                    peaks?.Observe(result.Solution);
                    pose = result.RobotBase!;
                    solution = result.Solution!;
                }
                RecordSample(ref peak, solution, i, u, on, hold, mount is not null, s);
                s.ClampCapacity?.Check(0, ClampWrench(on, pose, masses), diagnostics);
                if (diagnostics.Count > 0) return $"{key.Label}: {string.Join("; ", diagnostics)}";
                if (fit && solution is not null)
                {
                    var mismatch = StagedFrame.InstallationMismatch(model, model.Members.Single(m => m.Id == id), solution);
                    if (Math.Abs(mismatch) > s.FitToleranceM!.Value)
                        return $"{id}: loaded length mismatch {mismatch:G6} m exceeds clearance";
                }
                if (s.CheckDeformedCollisions && frame is not null &&
                    DeformedContact(p, state, sample, frame, solution!, pose, s, id, source ? startParked : parked))
                    return $"deformed collision at {key.Label} on {on}";
            }
        }
        return installedFinal ? null : $"no release event for {id}";
    }

    /// <summary>Reuse the prepared stage frame across pose checks of one confirmation.</summary>
    internal sealed class StructuralPoseCache
    {
        internal string? Key;
        internal PreparedFrame? Frame;
    }

    static int poseScreenFails;

    /// <summary>True when this pose stays inside the enabled deflection, stress and related limits.</summary>
    internal static bool PoseWithinStructuralLimits(BambooStructureGraph graph, List<string> placed, string? id,
        BambooTrussPlanner p, double[] q, int hold, BambooFrameStability.Settings s, StructuralPoseCache? cache = null)
    {
        // The cane being placed is not a frame member until it is released.
        var released = id is not null && p.ActiveReleasedNow;
        var installed = released ? placed.Append(id!).ToList() : placed;
        if (installed.Count == 0) return true;
        var key = string.Join('\n', installed);
        PreparedFrame? frame = cache is not null && cache.Key == key ? cache.Frame : null;
        if (frame is null)
        {
            var model = BambooFrameStability.Model(graph, installed.Select(graph.EdgeOf).ToArray(), s);
            var (stages, beforeIndex, afterIndex) = BambooFrameStability.BuildStages(placed, released ? id : null, s);
            if (stages.Length == 0) frame = PreparedFrame.Prepare(model);
            else
            {
                var staged = StagedFrame.Prepare(model, stages);
                if (staged.Status != FrameStatus.Success) return false;
                frame = released ? staged.Stage(afterIndex) : staged.Stage(Math.Max(0, beforeIndex < 0 ? afterIndex : beforeIndex));
            }
            if (cache is not null) { cache.Key = key; cache.Frame = frame; }
        }
        if (frame.Status != FrameStatus.Success) return false;
        var limits = new CouplingOptions { SpanDivisor = s.SpanDivisor, MaxStressPa = s.MaxStressPa, MaxTranslationM = s.MaxDeflectionM,
            MinBucklingFactor = s.MinBucklingFactor, MaxShearPa = s.MaxShearPa, CheckSecondOrderDrift = s.CheckSecondOrderDrift };
        var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
        var mount = Attachment(frame, on, p.ClampWorld);
        if (mount is null)
        {
            var diagnostics = new List<string>();
            var selfOk = frame.SelfWeight is not null && StructureMountedRobot.CheckLimits(frame.SelfWeight, limits, diagnostics);
            if (!selfOk) Console.WriteLine($"  pose-screen self-weight fail clamp={p.ClampOn} id={id} {string.Join("; ", diagnostics)}");
            return selfOk;
        }
        var root = p.ClampGripper == "L" ? K.Gripper.L : K.Gripper.R;
        var sample = new Key { Q = q, Base = p.ClampGripper, BaseWorld = p.ClampWorld, Hold = hold };
        var com = s.RobotComInBase?.Invoke(sample) ?? K.UniformCom(root, q);
        var masses = new List<LinkMass> { new("body", s.RobotMassKg, com.X, com.Y, com.Z) };
        var payload = id is null ? 0 : s.MassPerMetre * BambooTrussLayout.LengthOf(id);
        if (payload > 0 && hold == 1)
        {
            if (p.HeldPayload is not { } held) return false;
            var jaw = K.Grippers(root, K.Identity(), q).R;
            var center = K.Pos(K.Mul(jaw, Transforms.FromFrame(held)));
            masses.Add(new LinkMass("body", payload, center.X, center.Y, center.Z));
        }
        var body = new TreeForwardKinematics(new KinematicTree("body", new[] { new KinematicLink("body") },
            Array.Empty<KinematicJoint>(), 0, Array.Empty<int>()));
        var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount, limits);
        if (!eval.WithinLimits && poseScreenFails++ < 400)
            Console.WriteLine($"  pose-screen fail clamp={on} t={mount.T:F3} hold={hold} id={id} u={eval.Solution?.MaxTranslationM * 1000:F3} mm stress={eval.Solution?.MaxStressPa / 1e6:F3} MPa member={eval.Solution?.MaxStressMember} {string.Join("; ", eval.Diagnostics)}");
        return eval.WithinLimits;
    }

    internal static bool PlateOverlap(double axial, double radial, double halfChord, double radius, double plateHalfLength)
        => Math.Abs(axial) <= halfChord + plateHalfLength + K.GripPosTolM && radial <= radius;

    static bool DeformedContact(BambooTrussPlanner planner, Key state, Key sample, PreparedFrame frame,
        FrameSolution solution, double[] pose, BambooFrameStability.Settings settings, string? id, string? parked)
    {
        if (state.StructuralEnvironment is null) return true;
        var proxies = frame.Model.Members.Select(m => "placed-" + m.Id).ToHashSet(StringComparer.Ordinal);
        // During retrieval the parked cane changes its collision name to the stock name.
        var retrieving = parked is not null && !state.StructuralEnvironment.Any(o => o.Name == "placed-" + parked);
        if (retrieving) proxies.Add(BambooIcdCell.Strut);
        var env = state.StructuralEnvironment.Where(o => !proxies.Contains(o.Name)).ToList();
        var scene = StructureTrajectoryValidator.DeformedScene(frame, solution, new TrajectoryCheckOptions {
            MemberRadiusM = settings.OuterRadiusM, CapsulesPerMember = settings.ElementsPerMember });
        var jaws = K.Grippers(sample.Base == "L" ? K.Gripper.L : K.Gripper.R, pose, sample.Q);
        var left = sample.LOn?.Split('|').ToList() ?? new List<string>();
        var right = sample.ROn?.Split('|').ToList() ?? new List<string>();
        double Footprint(string[] plates) => planner.StructuralCell.Parts.Where(part => plates.Contains(part.Name))
            .Select(part => Math.Abs(part.Pos[2]) + part.Size[2] / 2).DefaultIfEmpty().Max();
        var leftHalf = Footprint(BambooIcdCell.LGripPlates);
        var rightHalf = Footprint(BambooIcdCell.RGripPlates);
        foreach (var cap in scene.Objects)
        {
            var m = Transforms.FromFrame(cap.Pose);
            var member = cap.Name["structure:".Length..cap.Name.LastIndexOf(':')];
            var name = retrieving && member == parked ? BambooIcdCell.Strut : "placed-" + member;
            void Permit(List<string> contacts, double[] jaw, double half)
            {
                if (!contacts.Contains(name)) return;
                var local = K.Pos(K.Mul(K.Inv(m), jaw));
                if (PlateOverlap(local.Z, double.Hypot(local.X, local.Y), cap.ExtentY, cap.ExtentX, half))
                    contacts.Add(cap.Name);
            }
            Permit(left, jaws.L, leftHalf);
            Permit(right, jaws.R, rightHalf);
            env.Add(CollisionObject.Capsule(cap.Name, Transforms.ToFrame(BambooTrussPlanner.ToMotus(m)), cap.ExtentX, cap.ExtentY));
        }
        return BambooTrussCollision.Contacts(planner.StructuralCell, sample.Base, pose, sample.Q, sample.GR, sample.GL,
            state.PayloadInRight, env, string.Join("|", left), string.Join("|", right), 1,
            planner.Constraints.ClearanceMarginM, BambooTrussLayout.LengthOf(id)).Count != 0;
    }
}
