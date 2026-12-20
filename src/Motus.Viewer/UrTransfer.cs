namespace Motus.Viewer;

// The viewer only selects a rendered sample. Motus owns the complete robot state.
internal sealed class UrTransfer(UrTransfer.Cycle plan)
{
    internal sealed record Frame(double Time, double[][] Links, double[] Block, string Phase, bool Held, int GapMm);
    internal sealed record Box(string Name, double[] Size, double[] Position);
    internal sealed record Cycle(Box[] Boxes, string[] Names, Frame[] Frames, double Grasp, double Carry, double Place);
    internal Cycle Plan => plan;
    internal string[] Names => plan.Names;
    internal double Duration => plan.Frames[^1].Time;
    internal double Carry => plan.Carry;
    internal int GraspGapMm => At(plan.Grasp).GapMm;

    internal Frame At(double time)
    {
        int lo = 0, hi = plan.Frames.Length;
        while (lo + 1 < hi)
        {
            int mid = (lo + hi) / 2;
            if (plan.Frames[mid].Time <= time) lo = mid;
            else hi = mid;
        }
        return plan.Frames[lo];
    }
}
