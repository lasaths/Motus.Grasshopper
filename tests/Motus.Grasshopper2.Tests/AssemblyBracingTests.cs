using System.Text.RegularExpressions;
#if MOTUS_CONSTRUCTION
using Motus.Construction;
using Motus.GH.Rhino;
#endif

namespace Motus.Grasshopper2.Tests;

public class AssemblyBracingTests
{
    private static readonly string RepoRoot = FindRepoRoot();

    [Fact]
    public void RobotMassDefault_Is15Kg_InGh1AndGh2PlanComponents()
    {
        var gh1 = File.ReadAllText(Path.Combine(RepoRoot, "src", "Motus.GH", "Components", "MotusAssemblyComponents.cs"));
        var gh2 = File.ReadAllText(Path.Combine(RepoRoot, "src", "Motus.Grasshopper2", "Components", "Assembly", "AssemblyPlanComponent.cs"));
        var core = File.ReadAllText(Path.Combine(RepoRoot, "src", "Motus.GH", "Rhino", "AssemblyBracingCore.cs"));

        Assert.Contains("DefaultRobotMassKg = 15.0;", core);
        Assert.Contains("AddNumberParameter(\"RobotMass\", \"Kg\"", gh1);
        Assert.Contains("AssemblyBracingCore.DefaultRobotMassKg", gh1);
        Assert.DoesNotContain("double robotMass = 1.0;", gh1);
        Assert.Contains("AddNumber(\"RobotMass\", \"Kg\"", gh2);
        Assert.Contains(".Set(AssemblyBracingCore.DefaultRobotMassKg)", gh2);
    }

    [Fact]
    public void Gh1Migration_AssemblyBracing_HasExactPinParity()
    {
        var mig = File.ReadAllText(Path.Combine(RepoRoot, "src", "Motus.Grasshopper2", "Migration", "Gh1Migrations.cs"));
        var gh1 = File.ReadAllText(Path.Combine(RepoRoot, "src", "Motus.GH", "Components", "MotusAssemblyComponents.cs"));
        var gh2 = File.ReadAllText(Path.Combine(RepoRoot, "src", "Motus.Grasshopper2", "Components", "Assembly", "AssemblyBracingComponent.cs"));

        Assert.Contains("(\"cb74724b-20f3-4e11-9cc0-9dc8fdb4a89d\", \"16fd3718-40db-4748-a7b7-3ac1c611883c\", 7, 8)", mig);

        var gh1Block = gh1[gh1.IndexOf("class MotusAssemblyBracingComponent", StringComparison.Ordinal)..];
        var gh1InSec = gh1Block[..gh1Block.IndexOf("RegisterOutputParams", StringComparison.Ordinal)];
        var gh1OutSec = gh1Block[gh1Block.IndexOf("RegisterOutputParams", StringComparison.Ordinal)..gh1Block.IndexOf("SolveInstance", StringComparison.Ordinal)];
        Assert.Equal(7, Regex.Matches(gh1InSec, @"p\.Add\w+Parameter\(").Count);
        Assert.Equal(8, Regex.Matches(gh1OutSec, @"p\.Add\w+Parameter\(").Count);

        var gh2InSec = gh2[..gh2.IndexOf("AddOutputs", StringComparison.Ordinal)];
        var gh2OutSec = gh2[gh2.IndexOf("AddOutputs", StringComparison.Ordinal)..gh2.IndexOf("Process(", StringComparison.Ordinal)];
        Assert.Equal(7, Regex.Matches(gh2InSec, @"inputs\.Add\w+\(").Count);
        Assert.Equal(8, Regex.Matches(gh2OutSec, @"outputs\.Add\w+\(").Count);
    }

#if MOTUS_CONSTRUCTION
    [Fact]
    public void BuildSupports_ValidatesNodesStiffnessAndReleaseAlignment()
    {
        Assert.Empty(AssemblyBracingCore.BuildSupports(null, 0));
        Assert.Empty(AssemblyBracingCore.BuildSupports(new[] { " ", "" }, 0));

        var built = AssemblyBracingCore.BuildSupports(new[] { "J1", " J2 " }, 1e6, new[] { "M3", "" });
        Assert.Equal(2, built.Count);
        Assert.Equal("J1", built[0].NodeId);
        Assert.Equal(1e6, built[0].StiffnessNPerM);
        Assert.Equal("M3", built[0].ReleaseAfterPlacement);
        Assert.Equal("J2", built[1].NodeId);
        Assert.Null(built[1].ReleaseAfterPlacement);

        Assert.Throws<ArgumentException>(() => AssemblyBracingCore.BuildSupports(new[] { "J1" }, 0));
        Assert.Throws<ArgumentException>(() => AssemblyBracingCore.BuildSupports(new[] { "J1", "J1" }, 1e6));
        Assert.Throws<ArgumentException>(() => AssemblyBracingCore.BuildSupports(new[] { "J1", "J2" }, 1e6, new[] { "M3" }));
    }

    [Fact]
    public void FormatEvaluation_SurfacesEngineeringLimitFailureEvenWhenDisplacementPasses()
    {
        var eval = new TemporarySupportOptimiser.MotionEvaluation(
            SupportedNodes: new[] { "J2" },
            CommonStiffnessNPerM: 1e6,
            Model: TemporarySupportOptimiser.CompressionModel.BilateralAllAxes,
            Resolved: true,
            PassesDisplacementScreen: true,
            PassesEngineeringLimits: false,
            FailureNote: null,
            OtherLimitFailureNote: "AT1: stress 50.027 MPa exceeds 50.000 MPa",
            WorstTranslationM: 0.0031,
            GoverningPeak: null,
            PlacementPeaks: Array.Empty<BambooBuildSearch.StagePeak>(),
            FinalBracedSelfWeightM: 0.0008,
            FinalReleasedSelfWeightM: 0.0011,
            FinalReleasedRelativeResidual: 0,
            MaxForceBalanceResidualN: 1e-9,
            MaxMomentBalanceResidualNm: 1e-9,
            FinalReleaseForceBalanceResidualN: 1e-9,
            FinalReleaseMomentBalanceResidualNm: 1e-9,
            AnyUnintendedReactivation: false,
            TotalSamplesEvaluated: 42,
            PropReactions: Array.Empty<TemporarySupportOptimiser.PropReactionSummary>(),
            AllPropSamples: Array.Empty<TemporarySupportOptimiser.PropReactionSample>());

        var supports = new[] { new BambooFrameStability.TemporaryJointSupport("J2", 1e6) };
        var res = AssemblyBracingCore.FormatEvaluation(eval, supports, optimised: false);

        Assert.True(res.Evaluation.PassesDisplacementScreen);
        Assert.False(res.Evaluation.PassesEngineeringLimits);
        Assert.Contains("50.027 MPa", res.Evaluation.OtherLimitFailureNote);
        Assert.Contains("disp=PASS", res.Summary);
        Assert.Contains("limits=FAIL", res.Summary);
        Assert.Contains("50.027 MPa", res.Summary);
        Assert.Single(res.Warnings);
        Assert.Contains("Displacement screen passed, but engineering limits failed", res.Warnings[0]);
        Assert.Contains("50.027 MPa", res.Warnings[0]);
    }

    [Fact]
    public void StabilityKey_InvalidatesOnMassBraceAndTemporarySupportChanges()
    {
        var baseSettings = new BambooFrameStability.Settings { RobotMassKg = AssemblyBracingCore.DefaultRobotMassKg };
        var kNone = AssemblyBracingCore.StabilityKey(null);
        var kBase = AssemblyBracingCore.StabilityKey(baseSettings);
        var kMass = AssemblyBracingCore.StabilityKey(baseSettings with { RobotMassKg = 30.0 });
        var kBrace = AssemblyBracingCore.StabilityKey(baseSettings with { JointBraceNPerM = 1e6 });
        var kSupA = AssemblyBracingCore.StabilityKey(baseSettings with
        {
            TemporarySupports = new[] { new BambooFrameStability.TemporaryJointSupport("J1", 1e6) }
        });
        var kSupStiff = AssemblyBracingCore.StabilityKey(baseSettings with
        {
            TemporarySupports = new[] { new BambooFrameStability.TemporaryJointSupport("J1", 2e6) }
        });
        var kSupRelease = AssemblyBracingCore.StabilityKey(baseSettings with
        {
            TemporarySupports = new[] { new BambooFrameStability.TemporaryJointSupport("J1", 1e6, "M4") }
        });

        var distinct = new[] { kNone, kBase, kMass, kBrace, kSupA, kSupStiff, kSupRelease }.Distinct().Count();
        Assert.Equal(7, distinct);
    }

    [Fact]
    public void Evaluate_WarrenTruss_RunsTemporarySupportOptimiserEndToEnd()
    {
        var urdfPath = Path.GetFullPath(Path.Combine(RepoRoot, "..", "Motus.NET", "tests", "fixtures", "bamboo_icd", "bamboo_icd.urdf"));
        Assert.True(File.Exists(urdfPath), "Expected sibling Motus.NET URDF fixture at " + urdfPath);

        var oldSite = BambooTrussLayout.Current;
        BambooTrussMotion.TrussBuild build;
        try
        {
            var cell = BambooIcdCell.LoadFile(urdfPath, BambooTrussLayout.StrutLength);
            BambooTrussLayout.Configure(cell);
            BambooTrussLayout.Use(BambooTrussLayout.Default);
            BambooTrussMotion.UseCell(cell);
            build = BambooTrussMotion.Build(BambooTrussMotion.ShippedTasks().Take(2).ToList(), useCache: false);
        }
        finally
        {
            BambooTrussLayout.Use(oldSite);
        }
        Assert.Empty(build.Error);

        var req = new AssemblyPlanRequest { Site = BambooTrussLayout.Default, Settings = MotionConstraints.Current };

        var unbraced = AssemblyBracingCore.Evaluate(
            req, build, nodes: null, stiffnessNPerM: 1e6, releaseAfter: null,
            robotMassKg: AssemblyBracingCore.DefaultRobotMassKg,
            maxDeflectionM: AssemblyBracingCore.DefaultMaxDeflectionM,
            optimise: false);

        Assert.True(unbraced.Evaluation.Resolved);
        Assert.Empty(unbraced.Evaluation.SupportedNodes);
        Assert.True(unbraced.Evaluation.WorstTranslationM > 0);

        var optimised = AssemblyBracingCore.Evaluate(
            req, build, nodes: null, stiffnessNPerM: 1e6, releaseAfter: null,
            robotMassKg: AssemblyBracingCore.DefaultRobotMassKg,
            maxDeflectionM: AssemblyBracingCore.DefaultMaxDeflectionM,
            optimise: true);

        Assert.True(optimised.Evaluation.Resolved);
        Assert.True(optimised.Evaluation.PassesDisplacementScreen);
        Assert.True(optimised.Evaluation.WorstTranslationM <= unbraced.Evaluation.WorstTranslationM);
        Assert.Equal(optimised.Evaluation.SupportedNodes.Count, optimised.Supports.Count);
        Assert.Equal(optimised.Evaluation.SupportedNodes.Count, optimised.ReactionLines.Count);
        // If engineering limits fail while displacement passes (e.g. AT1 stress > 50 MPa), it must be surfaced in Warnings + LimitsNote.
        if (!optimised.Evaluation.PassesEngineeringLimits)
        {
            Assert.False(string.IsNullOrWhiteSpace(optimised.Evaluation.OtherLimitFailureNote));
            Assert.Contains(optimised.Warnings, w => w.Contains("engineering limits failed", StringComparison.OrdinalIgnoreCase));
        }
    }
#endif

    private static string FindRepoRoot()
    {
        for (var d = new DirectoryInfo(AppContext.BaseDirectory); d is not null; d = d.Parent)
            if (Directory.Exists(Path.Combine(d.FullName, "src", "Motus.Grasshopper2"))) return d.FullName;
        throw new DirectoryNotFoundException("Repo root not found from " + AppContext.BaseDirectory);
    }
}
