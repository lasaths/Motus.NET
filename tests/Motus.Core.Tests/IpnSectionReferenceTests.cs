using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class IpnSectionReferenceTests
{
    // ArcelorMittal V2026-1 IPN tables, independently normalised to SI.
    [Theory]
    [InlineData("IPN 120", 11.1, .00142, 3.28e-6, 2.15e-7, 54.7e-6, 7.41e-6, 2.71e-8, 690e-12)]
    [InlineData("IPN 140", 14.3, .00182, 5.73e-6, 3.52e-7, 81.9e-6, 10.7e-6, 4.32e-8, 1540e-12)]
    [InlineData("IPN 160", 17.9, .00228, 9.35e-6, 5.47e-7, 117e-6, 14.8e-6, 6.57e-8, 3140e-12)]
    public void PublishedPropertiesReachTheFrameSectionInSi(string id, double publishedKgM, double areaM2,
        double majorIM4, double minorIM4, double majorWM3, double minorWM3, double torsionM4, double warpingM6)
    {
        var section = Assert.Single(IpnSections.All, s => s.Id == id);
        Assert.Equal(Evidence.Manufacturer, section.Source.Evidence);
        Assert.DoesNotContain(EuropeanSections.All, other => other.Id == id); // No change to the original catalogue.
        EqualWithinRoundoff(publishedKgM, section.CatalogueSteelKgM ?? double.NaN, nameof(section.CatalogueSteelKgM));
        EqualWithinRoundoff(areaM2, section.AreaM2, nameof(section.AreaM2));
        EqualWithinRoundoff(majorIM4, section.IyM4, nameof(section.IyM4));
        EqualWithinRoundoff(minorIM4, section.IzM4, nameof(section.IzM4));
        EqualWithinRoundoff(majorWM3, section.WyM3, nameof(section.WyM3));
        EqualWithinRoundoff(minorWM3, section.WzM3, nameof(section.WzM3));
        EqualWithinRoundoff(torsionM4, section.JM4, nameof(section.JM4));
        EqualWithinRoundoff(warpingM6, section.WarpingM6 ?? double.NaN, nameof(section.WarpingM6));

        var steel = ElasticMaterial.StructuralSteel;
        var frame = section.WithMaterial(steel);
        EqualWithinRoundoff(steel.YoungPa * areaM2, frame.EA, nameof(frame.EA));
        EqualWithinRoundoff(steel.YoungPa * majorIM4, frame.EIy, nameof(frame.EIy));
        EqualWithinRoundoff(steel.YoungPa * minorIM4, frame.EIz, nameof(frame.EIz));
        EqualWithinRoundoff(steel.ShearPa * torsionM4, frame.GJ, nameof(frame.GJ));
        EqualWithinRoundoff(steel.DensityKgM3 * areaM2, frame.MassPerMetre, nameof(frame.MassPerMetre));
        EqualWithinRoundoff(majorWM3, frame.Wy, nameof(frame.Wy));
        EqualWithinRoundoff(minorWM3, frame.Wz, nameof(frame.Wz));
    }

    private static void EqualWithinRoundoff(double expected, double actual, string field)
    {
        Assert.True(Math.Abs(actual - expected) <= Math.Abs(expected) * 1e-12,
            $"{field}: expected {expected:G17}, got {actual:G17}");
    }
}
