using System.Collections.Concurrent;
using Motus.GH.Loaders;

namespace Motus.GH.Urdf;

// GH1-only members of UrdfPathResolver; the Grasshopper-free part is in UrdfPathResolver.cs.
internal static partial class UrdfPathResolver
{
    private static partial string? TryResolveBesideGrasshopperDocument(string normalized)
    {
        try
        {
            var filePath = Grasshopper.Instances.ActiveCanvas?.Document?.FilePath;
            if (string.IsNullOrWhiteSpace(filePath))
                return null;

            var docDir = Path.GetDirectoryName(filePath);
            if (string.IsNullOrWhiteSpace(docDir))
                return null;

            for (var i = 0; i < 8 && docDir is not null; i++)
            {
                var candidate = Path.GetFullPath(Path.Combine(docDir, normalized));
                if (File.Exists(candidate))
                    return candidate;
                docDir = Directory.GetParent(docDir)?.FullName;
            }
        }
        catch
        {
            // Grasshopper not ready / headless.
        }

        return null;
    }
}
