using Motus.Core;

namespace Motus.Geometry;

/// <summary>FK from URDF-style joint origins (xyz + rpy) and revolute axes.</summary>
public sealed class SerialForwardKinematics : IFkSolver
{
    private readonly SerialJointChain _chain;
    internal int JointCount => _chain.Joints.Length;

    public SerialForwardKinematics(SerialJointChain chain) => _chain = chain;

    public double[] LinkRadiiMeters => _chain.LinkRadiiMeters;

    public CartesianPose ComputeTcp(JointState state, BaseFrame baseFrame, ToolFrame toolFrame) =>
        new(Transforms.ToFrame(ComputeTcpTransform(state.Positions, baseFrame.Frame, toolFrame.Frame)));

    public double[] ComputeFlangeTransform(IReadOnlyList<double> joints)
    {
        if (joints.Count != _chain.Joints.Length)
            throw new ArgumentException($"Expected {_chain.Joints.Length} joints, got {joints.Count}.");

        var cumulative = Transforms.Identity();
        for (var i = 0; i < joints.Count; i++)
        {
            var j = _chain.Joints[i];
            var origin = Transforms.FromRpy(j.OriginX, j.OriginY, j.OriginZ, j.Roll, j.Pitch, j.Yaw);
            var motion = j.Motion == JointMotionType.Prismatic
                ? Transforms.FromPrismatic(j.AxisX, j.AxisY, j.AxisZ, joints[i] + j.ThetaOffset)
                : Transforms.FromAxisAngle(j.AxisX, j.AxisY, j.AxisZ, joints[i] + j.ThetaOffset);
            cumulative = Transforms.Multiply(cumulative, Transforms.Multiply(origin, motion));
        }
        return cumulative;
    }

    public double[] ComputeTcpTransform(IReadOnlyList<double> joints, Frame baseFrame, Frame toolFrame) =>
        Transforms.Multiply(
            Transforms.Multiply(Transforms.FromFrame(baseFrame), ComputeFlangeTransform(joints)),
            Transforms.FromFrame(toolFrame));

    public IReadOnlyList<Frame> ComputeLinkOrigins(IReadOnlyList<double> joints, Frame baseFrame)
    {
        var mats = ComputeLinkTransforms(joints);
        var baseM = Transforms.FromFrame(baseFrame);
        var frames = new Frame[mats.Count];
        for (var i = 0; i < mats.Count; i++)
            frames[i] = Transforms.ToFrame(Transforms.Multiply(baseM, mats[i]));
        return frames;
    }

    public IReadOnlyList<double[]> ComputeLinkTransforms(IReadOnlyList<double> joints)
    {
        var mats = new double[joints.Count][];
        for (var i = 0; i < mats.Length; i++)
            mats[i] = new double[16];
        ComputeLinkTransformsInto(joints, mats);
        return mats;
    }

    public void ComputeLinkTransformsInto(IReadOnlyList<double> joints, double[][] mats) =>
        ComputeLinkTransformsInto(joints, mats, new LinkTransformScratch());

    // A caller can reuse buffers across its own sequential queries. Keep scratch out of
    // the solver itself so independent callers can still share this FK instance.
    internal sealed class LinkTransformScratch
    {
        internal readonly double[] First = new double[16];
        internal readonly double[] Second = new double[16];
        internal readonly double[] Origin = new double[16];
        internal readonly double[] Motion = new double[16];
        internal readonly double[] Joint = new double[16];
    }

    internal void ComputeLinkTransformsInto(IReadOnlyList<double> joints, double[][] mats, LinkTransformScratch scratch)
    {
        if (joints.Count != _chain.Joints.Length)
            throw new ArgumentException($"Expected {_chain.Joints.Length} joints, got {joints.Count}.");
        if (mats.Length < joints.Count)
            throw new ArgumentException($"Expected at least {joints.Count} matrix slots, got {mats.Length}.");

        var cumulative = scratch.First;
        var next = scratch.Second;
        Transforms.IdentityInto(cumulative);
        for (var i = 0; i < joints.Count; i++)
        {
            var j = _chain.Joints[i];
            Transforms.FromRpyInto(scratch.Origin, j.OriginX, j.OriginY, j.OriginZ, j.Roll, j.Pitch, j.Yaw);
            if (j.Motion == JointMotionType.Prismatic)
                Transforms.FromPrismaticInto(scratch.Motion, j.AxisX, j.AxisY, j.AxisZ, joints[i] + j.ThetaOffset);
            else
                Transforms.FromAxisAngleInto(scratch.Motion, j.AxisX, j.AxisY, j.AxisZ, joints[i] + j.ThetaOffset);
            Transforms.MultiplyInto(scratch.Joint, scratch.Origin, scratch.Motion);
            Transforms.MultiplyInto(next, cumulative, scratch.Joint);
            Array.Copy(next, mats[i], 16);
            (cumulative, next) = (next, cumulative);
        }
    }
}
