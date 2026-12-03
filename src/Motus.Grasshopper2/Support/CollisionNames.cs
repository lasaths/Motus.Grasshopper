namespace Motus.Gh2.Support;

/// <summary>Default obstacle names, unique per component instance (GH1 CollisionNameUtil semantics).</summary>
public static class CollisionNames
{
    /// <summary>
    /// A missing, blank or default name becomes <c>default_xxxx</c> (first 4 hex digits of the instance id),
    /// so two obstacles dropped with defaults do not collide by name.
    /// </summary>
    public static string Resolve(string? name, string defaultName, Guid instanceId) =>
        string.IsNullOrWhiteSpace(name) || string.Equals(name, defaultName, StringComparison.Ordinal)
            ? $"{defaultName}_{instanceId.ToString("N")[..4]}"
            : name;
}
