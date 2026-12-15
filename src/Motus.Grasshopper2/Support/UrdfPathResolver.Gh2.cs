namespace Motus.GH.Urdf;

// GH2 half of the GH1 UrdfPathResolver partial: the document lookup reads the GH2 editor instead of the GH1 canvas.
internal static partial class UrdfPathResolver
{
    private static partial string? TryResolveBesideGrasshopperDocument(string normalized)
    {
        try
        {
            var file = Grasshopper2.UI.Editor.Instance?.Canvas?.Document?.File;
            if (file is null || !file.HasPath)
                return null;

            var docDir = Path.GetDirectoryName(file.Path);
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
            // Editor not ready / headless.
        }

        return null;
    }
}
