namespace Motus.Construction.Structures;

public enum CheckStatus { Unsupported, Passed, Failed, InsufficientData, NumericalFailure }

public sealed record DesignCheck(string Criterion, CheckStatus Status, double? Demand, double? Limit,
    string? MemberId = null, string? Note = null)
{
    public double? Utilisation => Limit is > 0 ? Demand / Limit : null;
}

public sealed record DesignCriteria(double? MaxTranslationM = null, double? SpanDivisor = null,
    double? MaxStressPa = null, double? MaxShearPa = null, double? MaxRotationRad = null,
    bool RequireEurocodeResistance = false)
{
    internal void Validate()
    {
        StructuralInputs.Limit(MaxTranslationM, nameof(MaxTranslationM), true);
        StructuralInputs.Limit(SpanDivisor, nameof(SpanDivisor), true);
        StructuralInputs.Limit(MaxStressPa, nameof(MaxStressPa), true);
        StructuralInputs.Limit(MaxShearPa, nameof(MaxShearPa), true);
        StructuralInputs.Limit(MaxRotationRad, nameof(MaxRotationRad), true);
    }
}

public static class FrameVerification
{
    static DesignCheck Compare(string name, double value, double limit, string? member = null) =>
        new(name, !double.IsFinite(value) ? CheckStatus.NumericalFailure :
            value <= limit ? CheckStatus.Passed : CheckStatus.Failed,
            double.IsFinite(value) ? value : null, limit, member);

    public static DesignCheck MemberDeflection(FrameSolution solution, string memberId, double divisor)
    {
        StructuralInputs.Limit(divisor, nameof(divisor), true);
        var frame = solution.Frame;
        var a = frame.EvaluateMember(solution, memberId, 0);
        var b = frame.EvaluateMember(solution, memberId, 1);
        var x = a.ReferenceFrame;
        var y = b.ReferenceFrame;
        var length = FrameSolution.Norm(x[3]-y[3], x[7]-y[7], x[11]-y[11]);
        var delta = frame.ChordDeviation(solution, memberId, 0, 1, a, b);
        return Compare("Chord deviation (m)", delta, length / divisor, memberId);
    }

    public static IReadOnlyList<DesignCheck> Evaluate(FrameSolution solution, DesignCriteria criteria)
    {
        ArgumentNullException.ThrowIfNull(solution);
        ArgumentNullException.ThrowIfNull(criteria);
        criteria.Validate();
        var checks = new List<DesignCheck>();
        if (criteria.MaxTranslationM is double d) checks.Add(Compare("Translation (m)", solution.MaxTranslationM, d));
        if (criteria.MaxRotationRad is double r) checks.Add(Compare("Rotation (rad)", solution.MaxRotationRad, r));
        if (criteria.SpanDivisor is double n)
            foreach (var m in solution.Frame.Model.Members) checks.Add(MemberDeflection(solution, m.Id, n));
        if (criteria.MaxStressPa is double s)
            checks.Add(double.IsNaN(solution.MaxStressPa)
                ? new("Normal stress (Pa)", CheckStatus.InsufficientData, null, s, solution.MaxStressMember, "Missing section properties")
                : Compare("Normal stress (Pa)", solution.MaxStressPa, s, solution.MaxStressMember));
        if (criteria.MaxShearPa is double t)
        {
            var shear = solution.MaxShearPa;
            checks.Add(double.IsNaN(shear)
                ? new("Shear (Pa)", CheckStatus.Unsupported, null, t, Note: "Requires circular section properties")
                : Compare("Shear (Pa)", shear, t));
        }
        if (criteria.RequireEurocodeResistance)
            checks.Add(new("Eurocode resistance", CheckStatus.Unsupported, null, null, Note: "No code resistance model"));
        if (checks.Count == 0) checks.Add(new("Criteria", CheckStatus.InsufficientData, null, null, Note: "No checks requested"));
        return checks;
    }
}
