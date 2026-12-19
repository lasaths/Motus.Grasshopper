using Motus.Core;

namespace Motus.GH.Preview;

/// <summary>Resolve by scene identity, independent of scrub direction or the order in which spans closed.</summary>
internal static class AttachmentPlayback
{
    internal static IEnumerable<(int Span, int Body, bool Released)> At<T>(IReadOnlyList<T> spans,
        double seconds, Func<T, double> start, Func<T, double> end, Func<T, bool> hasRelease,
        Func<T, IReadOnlyList<AttachedBody>> bodies)
    {
        const double epsilon = 1e-9;
        var latest = new Dictionary<string, (int Span, int Body)>(StringComparer.OrdinalIgnoreCase);
        for (int i = 0; i < spans.Count; i++)
        {
            var span = spans[i];
            if (seconds < start(span) - epsilon) continue;
            var parts = bodies(span);
            for (int j = 0; j < parts.Count; j++)
            {
                var id = parts[j].SourceSceneObjectName ?? parts[j].Name;
                if (!latest.TryGetValue(id, out var previous) || start(span) >= start(spans[previous.Span]))
                    latest[id] = (i, j);
            }
        }
        foreach (var (i, j) in latest.Values)
            yield return (i, j, hasRelease(spans[i]) && seconds >= end(spans[i]) - epsilon);
    }
}
