using System.Text.RegularExpressions;

namespace Motus.Grasshopper2.Tests;

/// <summary>
/// Guards the GH1 files the GH2 plug-in compiles as links, and the GH2 copies of the GH1 carriers.
/// </summary>
public class SharedSourceTests
{
    private static readonly string RepoRoot = FindRepoRoot();
    private static readonly string Gh2Dir = Path.Combine(RepoRoot, "src", "Motus.Grasshopper2");
    private static readonly string Gh1Dir = Path.Combine(RepoRoot, "src", "Motus.GH");

    [Fact]
    public void LinkedGh1Files_DoNotUseTheGrasshopper1Api()
    {
        var csproj = File.ReadAllText(Path.Combine(Gh2Dir, "Motus.Grasshopper2.csproj"));
        var links = Regex.Matches(csproj, @"<Compile Include=""\.\.\\Motus\.GH\\([^""]+)""")
            .Select(m => m.Groups[1].Value)
            .SelectMany(pattern => Directory.EnumerateFiles(
                Path.Combine(Gh1Dir, Path.GetDirectoryName(pattern) ?? ""), Path.GetFileName(pattern)))
            .ToList();
        Assert.NotEmpty(links);
        Assert.All(links, file =>
        {
            // Comments may name GH1 types (doc crefs); only code counts.
            var text = Regex.Replace(File.ReadAllText(file), @"//.*", "");
            Assert.DoesNotMatch(@"using\s+Grasshopper\b|\bGH_\w+|\bIGH_\w+|Grasshopper\.Instances", text);
        });
    }

    [Fact]
    public void Gh2RobotCarrier_HasEveryGh1Member()
    {
        static HashSet<string> PublicMembers(string file) => Regex
            .Matches(File.ReadAllText(file), @"public\s+(?:static\s+|override\s+)?[\w<>\[\]?,.]+\s+(\w+)\s*(?:\(|\{|=>)")
            .Select(m => m.Groups[1].Value)
            .ToHashSet();

        var gh1 = PublicMembers(Path.Combine(Gh1Dir, "Data", "RobotModelGoo.cs"));
        var gh2 = PublicMembers(Path.Combine(Gh2Dir, "Support", "RobotModelGoo.cs"));
        gh1.ExceptWith(["Write", "Read"]); // GH_IO persistence, GH1 only.
        Assert.True(gh1.Count > 10, "GH1 member scan found too few members; the regex no longer matches.");
        Assert.Empty(gh1.Except(gh2));
    }

    [Theory]
    [InlineData("TrajectoryGoo", "TrajectoryGoo.cs")]
    [InlineData("AttachPreviewSpan", "TrajectoryGoo.cs")]
    [InlineData("TrajectorySequenceAgent", "TrajectoryGoo.cs")]
    [InlineData("ToolGoo", "ToolGoo.cs")]
    [InlineData("LeggedBodyGoo", "LeggedGoo.cs")]
    [InlineData("LeggedMechanismGoo", "LeggedGoo.cs")]
    public void Gh2Carriers_HaveEveryGh1Member(string type, string gh2File)
    {
        var gh1 = PublicMembers(ClassBody(File.ReadAllText(Path.Combine(Gh1Dir, "Data", "MotusGoo.cs")), type));
        var gh2 = PublicMembers(ClassBody(File.ReadAllText(Path.Combine(Gh2Dir, "Support", gh2File)), type));
        gh1.ExceptWith(["Write", "Read"]); // GH_IO persistence, GH1 only.
        Assert.NotEmpty(gh1);
        Assert.Empty(gh1.Except(gh2));
    }

    private static HashSet<string> PublicMembers(string text) => Regex
        .Matches(text, @"public\s+(?:static\s+|override\s+)?[\w<>\[\]?,.]+\s+(\w+)\s*(?:\(|\{|=>)")
        .Select(m => m.Groups[1].Value)
        .ToHashSet();

    /// <summary>Text of one class, from its declaration to the matching closing brace.</summary>
    private static string ClassBody(string text, string type)
    {
        var start = Regex.Match(text, $@"class\s+{type}\b").Index;
        var open = text.IndexOf('{', start);
        var depth = 0;
        for (var i = open; i < text.Length; i++)
        {
            if (text[i] == '{') depth++;
            else if (text[i] == '}' && --depth == 0) return text[start..(i + 1)];
        }
        throw new InvalidOperationException($"class {type} not closed");
    }

    private static string FindRepoRoot()
    {
        var dir = AppContext.BaseDirectory;
        while (dir is not null && !File.Exists(Path.Combine(dir, "Motus.Grasshopper.slnx")))
            dir = Directory.GetParent(dir)?.FullName;
        return dir ?? throw new InvalidOperationException("Motus.Grasshopper.slnx not found above the test output.");
    }
}
