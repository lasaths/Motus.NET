using System.Xml.Linq;
using Motus.Construction.Structures;

namespace Motus.Construction;

/// <summary>Standalone view of the accepted first-order samples. All geometry comes from FrameSvg.</summary>
public static class BambooPeakReport
{
    /// <summary>Render the structural samples of a completed search with RetainPeakFields enabled.</summary>
    public static string Render(IReadOnlyList<BambooBuildSearch.StagePeak> peaks, double amplification = 1)
    {
        ArgumentNullException.ThrowIfNull(peaks);
        if (peaks.Count == 0) throw new ArgumentException("No accepted structural samples.", nameof(peaks));
        var governing = peaks.MaxBy(p => p.TranslationM)!;
        var body = new XElement("body",
            new XElement("header", "MOTUS  /  STRUCTURES"),
            new XElement("h1", "Warren truss · sampled displacement"),
            new XElement("p", "Each placement shows its largest sampled first-order translation bound. The dashed line is the reference geometry. Playback is normalised, not elapsed time."),
            new XElement("p", "The self-weight comparison uses the same active members. It can include a parked relay. This report does not verify continuous clearance or structural resistance."));
        foreach (var peak in peaks)
        {
            var solution = peak.Solution ?? throw new ArgumentException("Enable RetainPeakFields before search.", nameof(peaks));
            if (solution.MaxTranslationM != peak.TranslationM)
                throw new ArgumentException("Peak magnitude does not match the retained solution.", nameof(peaks));
            var selected = ReferenceEquals(peak, governing);
            var view = new XElement("details",
                selected ? new XAttribute("open", "open") : null,
                new XElement("summary", FormattableString.Invariant(
                    $"{peak.Placement} · {peak.TranslationM * 1000:G5} mm") + (selected ? " · governing" : "")),
                new XElement("p", FormattableString.Invariant(
                    $"Key {peak.KeyIndex} · {peak.Label} · segment {peak.SegmentFraction:G6} · playback {peak.PlaybackFraction:P3}")),
                new XElement("p", FormattableString.Invariant(
                    $"Assumed robot mass {peak.RobotMassKg:G5} kg (cane separate) · clamp {peak.Clamp} · load state {peak.LoadState} (0 empty, 1 held, 2 released) · robot on frame {peak.RobotOnFrame} · self-weight peak {peak.SelfWeightTranslationM * 1000:G5} mm")),
                XElement.Parse(FrameSvg.Render(solution, amplification)));
            body.Add(view);
        }

        const string style = """
            body { max-width: 960px; margin: auto; padding: 4vw; background: #070d15; color: #eef5fb; font: 16px/1.5 system-ui,sans-serif }
            header { color: #54cde5; letter-spacing: .14em; font-weight: 650; font-size: .8rem }
            h1 { font-size: clamp(1.6rem,4vw,2.4rem); line-height: 1.2 }
            p { color: #b7c8db; max-width: 78ch }
            details { border-top: 1px solid #354354; padding: .5rem 0 }
            summary { cursor: pointer; padding: .65rem 0; font-weight: 600 }
            details[open] summary { color: #ffcc7c }
            svg { display: block; width: 100%; margin-bottom: 1rem }
            """;
        var head = new XElement("head", new XElement("meta", new XAttribute("charset", "utf-8")),
            new XElement("meta", new XAttribute("name", "viewport"), new XAttribute("content", "width=device-width, initial-scale=1")),
            new XElement("title", "Motus · Warren displacement"), new XElement("style", style));
        return "<!DOCTYPE html>\n" + new XElement("html", new XAttribute("lang", "en"), head, body);
    }
}
