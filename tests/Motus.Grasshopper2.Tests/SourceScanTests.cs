using System.Text.RegularExpressions;

namespace Motus.Grasshopper2.Tests;

/// <summary>
/// Checks GH2 needs that compile fine but fail inside Rhino: unique IoIds, the IReader constructor,
/// an existing icon, and migration rules that point at real GH1 and GH2 ids.
/// </summary>
public class SourceScanTests
{
    private static readonly string RepoRoot = FindRepoRoot();
    private static readonly string Gh2Dir = Path.Combine(RepoRoot, "src", "Motus.Grasshopper2");
    private static readonly string Gh1Dir = Path.Combine(RepoRoot, "src", "Motus.GH");

    private sealed record ComponentSource(string File, string Class, string IoId, string Text);

    private static readonly List<ComponentSource> Components = Directory
        .EnumerateFiles(Path.Combine(Gh2Dir, "Components"), "*.cs", SearchOption.AllDirectories)
        .Select(f => (File: f, Text: File.ReadAllText(f)))
        .Select(x => (x.File, x.Text,
            Id: Regex.Match(x.Text, @"\[IoId\(""([0-9a-fA-F-]{36})""\)\]"),
            Cls: Regex.Match(x.Text, @"class\s+(\w+)\s*:\s*MotusComponent\b")))
        .Where(x => x.Cls.Success)
        .Select(x => new ComponentSource(x.File, x.Cls.Groups[1].Value, x.Id.Groups[1].Value, x.Text))
        .ToList();

    [Fact]
    public void EveryComponent_HasUniqueIoId()
    {
        Assert.NotEmpty(Components);
        Assert.All(Components, c => Assert.True(Guid.TryParse(c.IoId, out _), $"{c.Class} has no [IoId]."));
        var duplicates = Components.GroupBy(c => c.IoId.ToLowerInvariant()).Where(g => g.Count() > 1).Select(g => g.Key);
        Assert.Empty(duplicates);
    }

    [Fact]
    public void EveryComponent_HasParameterlessAndReaderConstructors()
    {
        Assert.All(Components, c =>
        {
            Assert.Matches($@"public\s+{c.Class}\(\)", c.Text);
            Assert.Matches($@"public\s+{c.Class}\(IReader\s+\w+\)\s*:\s*base\(\w+\)", c.Text);
        });
    }

    [Fact]
    public void EveryComponent_HasAnExistingIcon()
    {
        Assert.All(Components, c =>
        {
            var icon = Regex.Match(c.Text, @"IconName\s*=>\s*""([^""]+)""");
            Assert.True(icon.Success, $"{c.Class} has no IconName.");
            var png = Path.Combine(Gh1Dir, "Resources", "icons", icon.Groups[1].Value + "-duotone.png");
            Assert.True(File.Exists(png), $"{c.Class}: missing icon {png}");
        });
    }

    [Fact]
    public void MigrationRules_PointAtRealIds()
    {
        var table = File.ReadAllText(Path.Combine(Gh2Dir, "Migration", "Gh1Migrations.cs"));
        var rules = Regex.Matches(table, @"\(""([0-9a-f-]{36})"",\s*""([0-9a-f-]{36})"",\s*(\d+),\s*(\d+)\)");
        Assert.NotEmpty(rules);

        var gh1Sources = string.Join("\n", Directory.EnumerateFiles(Gh1Dir, "*.cs", SearchOption.AllDirectories)
            .Where(f => !f.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}"))
            .Select(File.ReadAllText));
        var gh2Ids = Components.Select(c => c.IoId.ToLowerInvariant()).ToHashSet();

        foreach (Match rule in rules)
        {
            Assert.Contains($"\"{rule.Groups[1].Value}\"", gh1Sources, StringComparison.OrdinalIgnoreCase);
            Assert.Contains(rule.Groups[2].Value, gh2Ids);
        }
        Assert.Equal(rules.Count, rules.Select(r => r.Groups[1].Value).Distinct().Count());
    }

    private static string FindRepoRoot()
    {
        var dir = AppContext.BaseDirectory;
        while (dir is not null && !File.Exists(Path.Combine(dir, "Motus.Grasshopper.slnx")))
            dir = Directory.GetParent(dir)?.FullName;
        return dir ?? throw new InvalidOperationException("Motus.Grasshopper.slnx not found above the test output.");
    }
}
