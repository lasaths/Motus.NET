using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class HeSectionCatalogueReferenceTests
{
    // ArcelorMittal Orange Book, HE section properties, HE 100 A/B:
    // https://orangebook.arcelormittal.com/node/234
    // SI reference values are transcribed from the published geometry/section rows.
    // The table's steel grade is not an input to this check.
    [Theory]
    [InlineData("HE 100 A", .096, .100, 16.7, .00212, 3.49e-6, 1.34e-6, 5.28e-8, 2.58e-9)]
    [InlineData("HE 100 B", .100, .100, 20.4, .00260, 4.50e-6, 1.67e-6, 9.33e-8, 3.38e-9)]
    public void OrangeBookPropertiesReachFrameWithTheCorrectUnitsAndAxes(
        string id, double depthM, double widthM, double catalogueKgPerM,
        double areaM2, double majorIM4, double minorIM4, double torsionM4, double warpingM6)
    {
        var profile = Assert.Single(EuropeanSections.All, section => section.Id == id);
        Assert.Equal(Evidence.Manufacturer, profile.Source.Evidence);
        CloseTo(areaM2, profile.AreaM2, nameof(profile.AreaM2));
        // Orange Book y-y is the major axis; z-z is the minor axis.
        CloseTo(majorIM4, profile.IyM4, nameof(profile.IyM4));
        CloseTo(minorIM4, profile.IzM4, nameof(profile.IzM4));
        CloseTo(torsionM4, profile.JM4, nameof(profile.JM4));
        CloseTo(warpingM6, profile.WarpingM6 ?? double.NaN, nameof(profile.WarpingM6));
        CloseTo(catalogueKgPerM, profile.CatalogueSteelKgM ?? double.NaN, nameof(profile.CatalogueSteelKgM));

        // Use the rounded table inertias and dimensions, not the separately rounded W columns.
        double majorWM3 = majorIM4 / (depthM / 2);
        double minorWM3 = minorIM4 / (widthM / 2);
        CloseTo(majorWM3, profile.WyM3, nameof(profile.WyM3));
        CloseTo(minorWM3, profile.WzM3, nameof(profile.WzM3));

        var steel = ElasticMaterial.StructuralSteel;
        var frame = profile.WithMaterial(steel);
        CloseTo(areaM2, frame.AreaM2, nameof(frame.AreaM2));
        CloseTo(steel.YoungPa * areaM2, frame.EA, nameof(frame.EA));
        CloseTo(steel.YoungPa * majorIM4, frame.EIy, nameof(frame.EIy));
        CloseTo(steel.YoungPa * minorIM4, frame.EIz, nameof(frame.EIz));
        CloseTo(steel.ShearPa * torsionM4, frame.GJ, nameof(frame.GJ));
        CloseTo(majorWM3, frame.Wy, nameof(frame.Wy));
        CloseTo(minorWM3, frame.Wz, nameof(frame.Wz));
        // Solver self-weight uses density × area, not the rounded catalogue mass.
        CloseTo(steel.DensityKgM3 * areaM2, frame.MassPerMetre, nameof(frame.MassPerMetre));
    }

    private static void CloseTo(double expected, double actual, string field)
    {
        // Only allow floating-point roundoff; all expected values use the same published precision.
        Assert.True(Math.Abs(actual - expected) <= Math.Abs(expected) * 1e-12,
            $"{field}: expected {expected:G17}, got {actual:G17}");
    }
}
