using Motus.Geometry;

namespace Motus.Construction.Structures;

/// <summary>Rated resultant load limits. Directional contact laws need a separate contact model.</summary>
public sealed record GripCapacity(double MaxForceN, double MaxMomentNm)
{
    internal void Check(int index, GripLoad load, List<string> failures)
    {
        var (x, y, z) = load.Force;
        var (a, b, c) = load.Moment;
        if (!(FrameSolution.Norm(x, y, z) <= MaxForceN)) failures.Add($"grip {index} exceeds {MaxForceN:G6} N");
        if (!(FrameSolution.Norm(a, b, c) <= MaxMomentNm)) failures.Add($"grip {index} exceeds {MaxMomentNm:G6} Nm");
    }
}

internal static class StaticEffort
{
    // Virtual work at a fixed floating-base pose. Perturbing driver coordinates
    // through FK includes mimic joints. Grip loads act on the frame, so subtract
    // them from the robot gravity work. A root attachment does no driver work.
    internal static void Check(TreeForwardKinematics fk, IReadOnlyList<double> q, IReadOnlyList<LinkMass> masses,
        (double X, double Y, double Z) gravity, double[] root, IReadOnlyList<RobotGrip>? grips,
        IReadOnlyList<GripLoad> loads, IReadOnlyList<double> limits, List<string> failures)
    {
        const double h = 1e-6;
        var values = q.ToArray();
        double[][] World()
        {
            var links = Enumerable.Range(0, fk.LinkCount).Select(_ => new double[16]).ToArray();
            fk.ComputeLinkTransformsInto(values, links);
            return links.Select(m => Transforms.Multiply(root, m)).ToArray();
        }
        for (var i = 0; i < values.Length; i++)
        {
            values[i] = q[i] + h;
            var plus = World();
            values[i] = q[i] - h;
            var minus = World();
            values[i] = q[i];
            double work = 0;
            foreach (var m in masses)
            {
                var link = fk.Tree.IndexOfLink(m.Link);
                Transforms.TransformPointInto(plus[link], m.ComX, m.ComY, m.ComZ, out var x, out var y, out var z);
                Transforms.TransformPointInto(minus[link], m.ComX, m.ComY, m.ComZ, out var a, out var b, out var c);
                work += m.MassKg * ((x - a) * gravity.X + (y - b) * gravity.Y + (z - c) * gravity.Z);
            }
            if (grips is not null)
                for (var j = 0; j < grips.Count; j++)
                {
                    var link = fk.Tree.IndexOfLink(grips[j].Link);
                    var p = Transforms.Multiply(plus[link], grips[j].GripInLink);
                    var m = Transforms.Multiply(minus[link], grips[j].GripInLink);
                    var r = Transforms.Multiply(p, Transforms.Inverse(m));
                    var f = loads[j].Force;
                    var moment = loads[j].Moment;
                    work -= (p[3] - m[3]) * f.X + (p[7] - m[7]) * f.Y + (p[11] - m[11]) * f.Z
                        + 0.5 * ((r[9] - r[6]) * moment.X + (r[2] - r[8]) * moment.Y + (r[4] - r[1]) * moment.Z);
                }
            var value = Math.Abs(work / (2 * h));
            if (!(value <= limits[i])) failures.Add($"driver {i} static effort {value:G6} exceeds {limits[i]:G6}");
        }
    }
}
