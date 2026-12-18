using System.Xml.Linq;

namespace Motus.Construction.Structures;

/// <summary>Oblique engineering projection of reference and displaced centrelines. Scale affects display only.</summary>
public static class FrameSvg
{
    readonly record struct Point(double X, double Y, double Delta);

    public static string Render(FrameSolution solution, double amplification = 1, int segments = 32)
    {
        ArgumentNullException.ThrowIfNull(solution);
        StructuralInputs.Limit(amplification, nameof(amplification), true);
        if (segments is < 2 or > 1024) throw new ArgumentOutOfRangeException(nameof(segments));
        var frame = solution.Frame;
        if (frame.Model.Members.Count == 0) throw new ArgumentException("Empty frame.");
        var lines = new List<(string Name, Point[] Original, Point[] Moved)>();
        foreach (var member in frame.Model.Members)
        {
            var original = new Point[segments + 1];
            var moved = new Point[segments + 1];
            for (var k = 0; k <= segments; k++)
            {
                var point = frame.EvaluateMember(solution, member.Id, (double)k / segments);
                var a = point.ReferenceFrame;
                var (x, y, z) = point.Displacement;
                Point Project(double scale)
                {
                    var depth = a[11] + scale * z;
                    return new(a[3] + scale * x - .45 * depth, -a[7] - scale * y + .32 * depth,
                        FrameSolution.Norm(x, y, z));
                }
                original[k] = Project(0);
                moved[k] = Project(amplification);
            }
            lines.Add((member.Id, original, moved));
        }
        var all = lines.SelectMany(l => l.Original.Concat(l.Moved)).ToArray();
        var left = all.Min(p => p.X);
        var top = all.Min(p => p.Y);
        var w = all.Max(p => p.X) - left;
        var h = all.Max(p => p.Y) - top;
        var zoom = Math.Min(872 / Math.Max(1e-12, w), 376 / Math.Max(1e-12, h));
        if (!(zoom > 0) || Math.Max(w,h) == 0) throw new ArgumentException("Degenerate projection.");
        string XY(Point p) => FormattableString.Invariant($"{480 + (p.X-left-w/2)*zoom:F3},{265 + (p.Y-top-h/2)*zoom:F3}");
        XNamespace ns = "http://www.w3.org/2000/svg";
        var root = new XElement(ns + "svg", new XAttribute("viewBox", "0 0 960 540"),
            new XAttribute("font-family", "system-ui,sans-serif"),
            new XElement(ns + "rect", new XAttribute("width",960), new XAttribute("height",540), new XAttribute("fill","#101e31")));
        void Label(int x, int y, string text, string colour, int size) =>
            root.Add(new XElement(ns + "text", new XAttribute("x",x), new XAttribute("y",y),
                new XAttribute("fill",colour), new XAttribute("font-size",size), text));
        var peak = solution.MaxTranslationM;
        Label(36, 40, "MOTUS   /   Frame displacement", "#f0f6ff", 22);
        Label(610, 40, FormattableString.Invariant($"Peak {peak*1000:G5} mm    ×{amplification:G4} display"), "#ffcc7c", 17);
        string[] palette = { "#54cde5", "#5bdbad", "#f0d978", "#f6a049", "#ff7359" };
        foreach (var line in lines)
        {
            var group = new XElement(ns + "g", new XElement(ns + "title", line.Name));
            group.Add(new XElement(ns + "polyline", new XAttribute("points",string.Join(" ", line.Original.Select(XY))),
                new XAttribute("fill","none"), new XAttribute("stroke","#899eb4"), new XAttribute("stroke-width",2),
                new XAttribute("stroke-dasharray","6 5")));
            for (var i = 1; i <= segments; i++)
            {
                var a = line.Moved[i-1];
                var b = line.Moved[i];
                var fraction = peak > 0 ? Math.Max(a.Delta,b.Delta)/peak : 0;
                group.Add(new XElement(ns + "polyline", new XAttribute("points",XY(a)+" "+XY(b)),
                    new XAttribute("stroke",palette[Math.Clamp((int)(5*fraction),0,4)]),
                    new XAttribute("stroke-width",5), new XAttribute("stroke-linecap","round"),
                    new XElement(ns + "title",FormattableString.Invariant($"{line.Name} · t={i/(double)segments:F3} · {b.Delta*1000:G5} mm"))));
            }
            root.Add(group);
        }
        Label(36, 507, "Dashed   Reference", "#adc1d4", 15);
        Label(357, 507, "Translation   /   % of peak", "#adc1d4", 15);
        for (var i = 0; i < 5; i++) Label(570+i*72,507,$"{20*i}–{20*i+20}",palette[i],14);
        return root.ToString();
    }
}
