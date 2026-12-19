using System.Xml.Linq;
using Motus.Geometry;
using Motus.Presets;

namespace Motus.Viewer;

// One fixed, downward-facing transfer for the bundled meshless fixture.
// All lengths are metres, angles radians and elapsed times seconds.
internal sealed class UrTransfer
{
    internal const double Duration = 10;
    private const double StationX = 0.72, Offset = 0.38, Low = 0.26, Lift = 0.28;
    // The fixture's zero knuckle angle would over-open our illustrative pads.
    private const double Open = 0.12, Closed = 0.35;
    private readonly TreeForwardKinematics _fk;
    private readonly double[][] _world;
    private readonly int[] _drivers;
    private readonly int _tool, _left, _right;
    private readonly double[] _q = new double[7];
    internal string[] Names { get; }
    internal double PadInset { get; }

    internal UrTransfer()
    {
        using var stream = typeof(UrTransfer).Assembly.GetManifestResourceStream("UrTransfer.urdf")
            ?? throw new InvalidOperationException("UR10e fixture missing.");
        var tree = UrdfRobotLoader.LoadTree(XDocument.Load(stream));
        _fk = new TreeForwardKinematics(tree);
        Names = tree.Links.Select(l => l.Name).ToArray();
        _world = Names.Select(_ => new double[16]).ToArray();
        string[] names = { "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint", "robotiq_left_knuckle" };
        _drivers = tree.DriverJointIndices.Select(i => Array.IndexOf(names, tree.Joints[i].Name)).ToArray();
        if (_drivers.Length != 7 || _drivers.Any(i => i < 0))
            throw new InvalidOperationException("Unexpected UR10e driver layout.");
        _tool = tree.IndexOfLink("tool0");
        _left = tree.IndexOfLink("robotiq_left_finger_tip");
        _right = tree.IndexOfLink("robotiq_right_finger_tip");
        Solve(-Offset, Low, Closed);
        // Position the flat visual pads so their inside faces touch a 60 mm block.
        PadInset = TipSpan() / 2 - 0.03;
    }

    private double TipSpan() => Math.Abs(_world[_left][7] - _world[_right][7]);

    private void Solve(double y, double height, double grip)
    {
        // Remove the lateral wrist offset, then solve the two-link triangle
        // on the positive-elbow branch. Wrist roll cancels base yaw.
        const double a = 0.6127, b = 0.57155, lateral = 0.17415;
        double radial = Math.Sqrt(StationX * StationX + y * y - lateral * lateral);
        double pan = Math.Atan2(y, StationX) - Math.Atan2(lateral, radial);
        double u = radial - 0.11985, v = height + 0.11655 - 0.1807;
        double elbow = Math.Acos((u*u + v*v - a*a - b*b) / (2*a*b));
        double shoulder = -Math.Atan2(v, u) - Math.Atan2(b*Math.Sin(elbow), a+b*Math.Cos(elbow));
        double[] joints = { pan, shoulder, elbow, -Math.PI/2 - shoulder - elbow, -Math.PI/2, pan, grip };
        for (int i = 0; i < _q.Length; i++) _q[i] = joints[_drivers[i]];
        _fk.ComputeLinkTransformsInto(_q, _world);
        var tool = _world[_tool];
        double error = Math.Abs(tool[3]-StationX) + Math.Abs(tool[7]-y) + Math.Abs(tool[11]-height)
            + Math.Abs(tool[10]+1) + Math.Abs(tool[4]+1);
        if (!double.IsFinite(error) || error > 1e-6)
            throw new InvalidOperationException("Tool pose disagrees with the UR10e fixture.");
    }

    internal sealed record Frame(double[][] Links, double[] Block, string Phase, bool Held, int GapMm);

    internal Frame At(double time)
    {
        double Ease(double start, double end)
        {
            double t = Math.Clamp((time - start) / (end - start), 0, 1);
            return t*t*(3 - 2*t);
        }
        var y = Offset * (2 * Ease(4, 6) - 1);
        var height = Low + Lift * (1 - Ease(0, 1.4) + Ease(2.6, 4) - Ease(6, 7.4) + Ease(8.6, 10));
        var grip = Open + (Closed - Open) * (Ease(1.4, 2.6) - Ease(7.4, 8.6));
        Solve(y, height, grip);
        var held = time is >= 2.6 and < 7.4;
        var phase = time switch
        {
            < 1.4 => "Approach", < 2.6 => "Close jaws", < 4 => "Lift",
            < 6 => "Transfer", < 7.4 => "Lower", < 8.6 => "Release",
            < Duration => "Retract", _ => "Placed"
        };
        // Reconstruct from time so seeking backwards never leaves the block attached.
        var tool = _world[_tool];
        double[] block = held
            ? new[] { tool[3], tool[7], tool[11] - Low + 0.0925 }
            : new[] { StationX, time < 2.6 ? -Offset : Offset, 0.0925 };
        double gap = TipSpan() - 2*PadInset;
        if (!double.IsFinite(gap) || gap < 0.06 - 1e-6 || gap > 0.085 || (held && Math.Abs(gap - 0.06) > 1e-6))
            throw new InvalidOperationException("Gripper opening disagrees with the transfer.");
        return new Frame(_world, block, phase, held, (int)Math.Round(gap*1000));
    }
}
