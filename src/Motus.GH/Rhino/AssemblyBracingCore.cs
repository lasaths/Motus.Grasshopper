#if MOTUS_CONSTRUCTION
using System.Globalization;
using System.Text;
using Motus.Construction;

namespace Motus.GH.Rhino;

/// <summary>Result of evaluating or optimising temporary joint supports on an assembly motion.</summary>
public sealed record AssemblyBracingResult(
    TemporarySupportOptimiser.MotionEvaluation Evaluation,
    IReadOnlyList<BambooFrameStability.TemporaryJointSupport> Supports,
    bool Optimised,
    string Summary,
    IReadOnlyList<string> ReactionLines,
    IReadOnlyList<string> Warnings);

/// <summary>
/// RhinoCommon-free temporary-support evaluation, formatting and stability-key helpers shared by GH1, GH2 and unit tests.
/// All structural solving delegates to <see cref="TemporarySupportOptimiser"/> in Motus.NET.
/// </summary>
public static class AssemblyBracingCore
{
    /// <summary>Default robot mass (kg) for structural stability checks, matching Motus.NET.</summary>
    public const double DefaultRobotMassKg = 15.0;

    /// <summary>Default displacement screen limit (m), matching Motus.NET (5 mm).</summary>
    public const double DefaultMaxDeflectionM = 0.005;

    /// <summary>Default reference temporary-prop stiffness (N/m).</summary>
    public const double DefaultStiffnessNPerM = 1e6;

    /// <summary>
    /// Build validated <see cref="BambooFrameStability.TemporaryJointSupport"/> entries from node names, stiffness and
    /// optional release-after placement ids. Empty <paramref name="nodes"/> returns an empty list (unbraced baseline).
    /// </summary>
    public static IReadOnlyList<BambooFrameStability.TemporaryJointSupport> BuildSupports(
        IReadOnlyList<string>? nodes, double stiffnessNPerM, IReadOnlyList<string>? releaseAfter = null)
    {
        var cleaned = new List<string>();
        if (nodes is not null)
        {
            foreach (var raw in nodes)
            {
                var n = raw?.Trim() ?? "";
                if (n.Length > 0) cleaned.Add(n);
            }
        }
        if (cleaned.Count == 0) return Array.Empty<BambooFrameStability.TemporaryJointSupport>();

        if (!double.IsFinite(stiffnessNPerM) || stiffnessNPerM <= 0)
            throw new ArgumentException("Stiffness must be a finite value > 0 N/m when bracing nodes.");
        if (cleaned.Distinct(StringComparer.Ordinal).Count() != cleaned.Count)
            throw new ArgumentException("Braced node names must be unique.");

        var releases = releaseAfter is null ? new List<string?>() : releaseAfter.Select(r => string.IsNullOrWhiteSpace(r) ? null : r.Trim()).ToList();
        if (releases.Count > 0 && releases.Count != cleaned.Count)
            throw new ArgumentException($"ReleaseAfter: {releases.Count} given for {cleaned.Count} braced nodes.");

        var result = new BambooFrameStability.TemporaryJointSupport[cleaned.Count];
        for (var i = 0; i < cleaned.Count; i++)
            result[i] = new BambooFrameStability.TemporaryJointSupport(cleaned[i], stiffnessNPerM, releases.Count > 0 ? releases[i] : null);
        return result;
    }

    /// <summary>
    /// Stable cache-key fragment for <see cref="BambooFrameStability.Settings"/>, covering mass, limits, uniform joint
    /// bracing and explicit temporary supports.
    /// </summary>
    public static string StabilityKey(BambooFrameStability.Settings? stability)
    {
        if (stability is null) return "-";
        static string F(double v) => v.ToString("R", CultureInfo.InvariantCulture);
        var sb = new StringBuilder();
        sb.Append(F(stability.RobotMassKg))
          .Append(',').Append(F(stability.MaxDeflectionM))
          .Append(',').Append(F(stability.MaxStressPa))
          .Append(',').Append(F(stability.JointBraceNPerM));
        if (stability.TemporarySupports is { Count: > 0 } supports)
        {
            sb.Append('[');
            foreach (var s in supports.OrderBy(x => x.NodeId, StringComparer.Ordinal))
                sb.Append(s.NodeId).Append('@').Append(F(s.StiffnessNPerM))
                  .Append('/').Append(s.ReleaseAfterPlacement ?? "-").Append(';');
            sb.Append(']');
        }
        return sb.ToString();
    }

    /// <summary>
    /// Evaluate explicit temporary joint supports (or enumerate subsets when <paramref name="optimise"/> is true)
    /// against a planned assembly motion. Serialises process-wide <see cref="BambooTrussLayout"/> state via <paramref name="syncLock"/>.
    /// </summary>
    public static AssemblyBracingResult Evaluate(
        AssemblyPlanRequest request,
        BambooTrussMotion.TrussBuild build,
        IReadOnlyList<string>? nodes,
        double stiffnessNPerM,
        IReadOnlyList<string>? releaseAfter,
        double robotMassKg,
        double maxDeflectionM,
        bool optimise,
        object? syncLock = null)
    {
        if (build.Error.Length > 0 || build.Keys.Count == 0)
            throw new ArgumentException("Plan has no valid motion to evaluate.");
        if (!double.IsFinite(robotMassKg) || robotMassKg < 0)
            throw new ArgumentException("Robot mass must be a finite value ≥ 0 kg.");
        if (!double.IsFinite(maxDeflectionM) || maxDeflectionM <= 0)
            throw new ArgumentException("Max deflection must be a finite value > 0 m.");
        if (optimise && (!double.IsFinite(stiffnessNPerM) || stiffnessNPerM <= 0))
            throw new ArgumentException("Stiffness must be a finite value > 0 N/m when Optimise is true.");

        var explicitSupports = optimise ? Array.Empty<BambooFrameStability.TemporaryJointSupport>() : BuildSupports(nodes, stiffnessNPerM, releaseAfter);
        var baseSettings = new BambooFrameStability.Settings
        {
            RobotMassKg = robotMassKg,
            MaxDeflectionM = maxDeflectionM,
            JointBraceNPerM = 0,
            TemporarySupports = explicitSupports.Count > 0 ? explicitSupports : null
        };

        TemporarySupportOptimiser.MotionEvaluation eval;
        IReadOnlyList<BambooFrameStability.TemporaryJointSupport> chosenSupports;

        var gate = syncLock ?? new object();
        lock (gate)
        {
            var oldSite = BambooTrussLayout.Current;
            var oldConstraints = MotionConstraints.Current;
            try
            {
                if (request.Site is not null) BambooTrussLayout.Use(request.Site);
                if (request.Settings is not null) MotionConstraints.Current = request.Settings;

                var graph = BambooStructureGraph.FromLayout();
                var validJoints = TemporarySupportOptimiser.PermanentNonAnchorJoints(graph).ToHashSet(StringComparer.Ordinal);
                foreach (var sup in explicitSupports)
                {
                    if (!validJoints.Contains(sup.NodeId))
                        throw new ArgumentException($"Node '{sup.NodeId}' is not a permanent non-anchor joint (valid: {string.Join(", ", validJoints.OrderBy(x => x, StringComparer.Ordinal))}).");
                }

                TemporarySupportOptimiser.PreparedMotion prepared;
                try
                {
                    prepared = TemporarySupportOptimiser.PreparedMotion.Prepare(build, baseSettings);
                }
                catch (InvalidDataException ex) when (ex.Message.Contains("missing payload transform", StringComparison.OrdinalIgnoreCase))
                {
                    throw new InvalidDataException("Plan is missing per-key payload transforms (e.g. from the cached Shipped plan). Re-run Motus Assembly Plan with Shipped = false.", ex);
                }
                if (optimise)
                {
                    var enumerated = TemporarySupportOptimiser.EnumerateSubsets(graph, prepared, baseSettings, stiffnessNPerM, collectAllSamples: false);
                    eval = enumerated.RankedFeasible.FirstOrDefault()
                        ?? enumerated.Infeasible.OrderBy(e => e.WorstTranslationM).FirstOrDefault()
                        ?? enumerated.Unresolved.FirstOrDefault()
                        ?? throw new InvalidOperationException("No temporary-support candidates were evaluated.");
                    chosenSupports = eval.SupportedNodes
                        .Select(id => new BambooFrameStability.TemporaryJointSupport(id, eval.CommonStiffnessNPerM))
                        .ToArray();
                }
                else
                {
                    eval = TemporarySupportOptimiser.EvaluateMotion(graph, prepared, baseSettings);
                    chosenSupports = explicitSupports;
                }
            }
            finally
            {
                BambooTrussLayout.Use(oldSite);
                MotionConstraints.Current = oldConstraints;
            }
        }

        return FormatEvaluation(eval, chosenSupports, optimise);
    }

    /// <summary>
    /// Format a <see cref="TemporarySupportOptimiser.MotionEvaluation"/> into user-facing summary, reaction lines and
    /// explicit warnings so neither displacement failures nor engineering-limit exceedances are ever hidden.
    /// </summary>
    public static AssemblyBracingResult FormatEvaluation(
        TemporarySupportOptimiser.MotionEvaluation eval,
        IReadOnlyList<BambooFrameStability.TemporaryJointSupport> supports,
        bool optimised)
    {
        var ic = CultureInfo.InvariantCulture;
        var warnings = new List<string>();
        if (!eval.Resolved)
            warnings.Add(string.IsNullOrWhiteSpace(eval.FailureNote) ? "Temporary-support evaluation did not resolve." : eval.FailureNote);
        else if (!eval.PassesDisplacementScreen)
            warnings.Add(string.IsNullOrWhiteSpace(eval.FailureNote)
                ? string.Format(ic, "Displacement screen failed: worst translation {0:F3} mm.", eval.WorstTranslationM * 1000.0)
                : eval.FailureNote);

        if (!eval.PassesEngineeringLimits)
        {
            var note = string.IsNullOrWhiteSpace(eval.OtherLimitFailureNote)
                ? "Engineering limits failed (stress, shear, buckling or drift)."
                : eval.OtherLimitFailureNote;
            warnings.Add(eval.PassesDisplacementScreen
                ? $"Displacement screen passed, but engineering limits failed: {note}"
                : $"Engineering limits failed: {note}");
        }

        var reactionLines = eval.PropReactions
            .Select(r => string.Format(ic, "{0}: peak {1:F2} N, Fy [{2:F2}, {3:F2}] N (tension={4}, liftoff={5})",
                r.NodeId, r.PeakResultantN, r.MinFyN, r.MaxFyN, r.TensionYSamples, r.LiftedOffSamples))
            .ToArray();

        var mode = optimised ? "optimised" : "evaluated";
        var summary = string.Format(ic,
            "{0} [{1}] @ {2:G3} N/m | worst {3:F3} mm | disp={4} | limits={5} | released={6:F3} mm{7}",
            mode,
            eval.SubsetKey,
            eval.CommonStiffnessNPerM,
            eval.WorstTranslationM * 1000.0,
            eval.PassesDisplacementScreen ? "PASS" : "FAIL",
            eval.PassesEngineeringLimits ? "PASS" : "FAIL",
            eval.FinalReleasedSelfWeightM * 1000.0,
            string.IsNullOrWhiteSpace(eval.OtherLimitFailureNote) ? "" : " | " + eval.OtherLimitFailureNote);

        return new AssemblyBracingResult(eval, supports, optimised, summary, reactionLines, warnings);
    }
}
#endif
