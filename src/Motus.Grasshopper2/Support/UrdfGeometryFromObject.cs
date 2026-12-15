using Grasshopper2.Parameters.Standard;
using Motus.Geometry;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Support;

/// <summary>
/// Rhino geometry to <see cref="UrdfGeometry"/> (meters). GH2 counterpart of GH1 UrdfGeometryFromGoo, which takes
/// GH1 goo; the mesh-to-URDF part is the same.
/// </summary>
internal static class UrdfGeometryFromObject
{
    public static bool TryConvert(object? value, out UrdfGeometry? geometry, out string? error)
    {
        geometry = null;
        error = null;
        if (value is null)
        {
            error = "Geometry item is empty.";
            return false;
        }

        if (value is Box { IsValid: true } box)
        {
            var sx = box.X.Length;
            var sy = box.Y.Length;
            var sz = box.Z.Length;
            if (sx <= 0 || sy <= 0 || sz <= 0)
            {
                error = "Box extents must be > 0.";
                return false;
            }

            geometry = UrdfGeometry.Box(sx, sy, sz, FrameConversion.FromPlane(box.Plane));
            return true;
        }

        if (ToMesh(value) is not { IsValid: true } mesh || mesh.Faces.Count == 0)
        {
            error = "Could not mesh geometry. Wire a Box, Mesh, Brep, Surface, Extrusion or SubD (meters).";
            return false;
        }

        var vertices = new List<double[]>(mesh.Vertices.Count);
        foreach (var v in mesh.Vertices)
            vertices.Add([v.X, v.Y, v.Z]);

        var indices = new List<int>(mesh.Faces.Count * 3);
        foreach (var face in mesh.Faces)
        {
            indices.Add(face.A);
            indices.Add(face.B);
            indices.Add(face.C);
            if (!face.IsTriangle)
            {
                indices.Add(face.A);
                indices.Add(face.C);
                indices.Add(face.D);
            }
        }

        geometry = UrdfGeometry.Mesh(vertices, indices);
        return true;
    }

    public static bool TryConvertAll(IReadOnlyList<object> values, out List<UrdfGeometry> result, out string? error)
    {
        result = new List<UrdfGeometry>(values.Count);
        error = null;
        foreach (var value in values)
        {
            if (!TryConvert(value, out var urdf, out error) || urdf is null)
                return false;
            result.Add(urdf);
        }

        return result.Count > 0;
    }

    private static Mesh? ToMesh(object value) => value switch
    {
        Mesh m when m.IsValid && m.Faces.Count > 0 => m,
        SubD subd => Mesh.CreateFromSubD(subd, 2),
        Extrusion extrusion => Join(Mesh.CreateFromBrep(extrusion.ToBrep(), MeshingParameters.Default)),
        _ => SurfaceBroker.ToBrep(value) is { IsValid: true } brep
            ? Join(Mesh.CreateFromBrep(brep, MeshingParameters.Default))
            : null,
    };

    private static Mesh? Join(Mesh[]? parts)
    {
        if (parts is not { Length: > 0 }) return null;
        var mesh = new Mesh();
        foreach (var part in parts)
            mesh.Append(part);
        return mesh.Faces.Count > 0 ? mesh : null;
    }
}
