using System.Numerics;
using DotRecast.Recast;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Ground.Enums;

namespace Navex.Core.Build.Ground;

/// <summary>
///     Gives ground that forbids mounts from landing its own build-time area, so polygons never mix both kinds.
/// </summary>
internal static class UnlandableGroundClassifier
{
    public const int UNLANDABLE_AREA = 40;

    private const float SURFACE_MAX_DY = 0.6f;

    private const PrimitiveFlags NON_GROUND_FLAGS = PrimitiveFlags.Ignore       |
                                                    PrimitiveFlags.VolumeOnly   |
                                                    PrimitiveFlags.WaterSurface |
                                                    PrimitiveFlags.ForceUnwalkable;

    /// <summary>
    ///     Moves unlandable ground spans to <see cref="UNLANDABLE_AREA" />. Undo with <see cref="RestoreAreas" /> once polygons exist.
    /// </summary>
    public static void MarkAreas
    (
        ReadOnlySpan<GroundRasterizer.TileJob> jobs,
        RcCompactHeightfield                   chf
    )
    {
        if (!HasUnlandable(jobs))
            return;

        // Distance from each span to its closest surface; the closest one decides.
        var closest = new float[chf.spanCount];
        Array.Fill(closest, SURFACE_MAX_DY);

        foreach (ref readonly var job in jobs)
        {
            if (!job.HasWalkableCandidate)
                continue;

            var vertices       = job.Part.VertexSpan;
            var pretransformed = job.PretransformedVertices;
            var transform      = job.Instance.WorldTransform;
            var isIdentity     = transform.IsIdentity;

            foreach (ref readonly var prim in job.Part.PrimitiveSpan)
            {
                var flags = job.Instance.GetPrimitiveFlags(prim);

                if ((flags & NON_GROUND_FLAGS) != 0)
                    continue;

                MarkTriangle
                (
                    chf,
                    closest,
                    Resolve(prim.V1, vertices),
                    Resolve(prim.V2, vertices),
                    Resolve(prim.V3, vertices),
                    (flags & PrimitiveFlags.Unlandable) != 0 ?
                        UNLANDABLE_AREA :
                        (int)NavmeshArea.Ground
                );
            }

            Vector3 Resolve(int index, ReadOnlySpan<Vector3> local) =>
                pretransformed != null ?
                    pretransformed[index] :
                    isIdentity ?
                        local[index] :
                        transform.TransformCoordinate(local[index]);
        }
    }

    public static void RestoreAreas
    (
        RcCompactHeightfield chf
    ) =>
        chf.areas.AsSpan(0, chf.spanCount).Replace(UNLANDABLE_AREA, (int)NavmeshArea.Ground);

    private static bool HasUnlandable
    (
        ReadOnlySpan<GroundRasterizer.TileJob> jobs
    )
    {
        foreach (ref readonly var job in jobs)
        {
            if (!job.HasWalkableCandidate)
                continue;

            foreach (ref readonly var prim in job.Part.PrimitiveSpan)
            {
                if ((job.Instance.GetPrimitiveFlags(prim) & (PrimitiveFlags.Unlandable | NON_GROUND_FLAGS)) == PrimitiveFlags.Unlandable)
                    return true;
            }
        }

        return false;
    }

    private static void MarkTriangle
    (
        RcCompactHeightfield chf,
        float[]              closest,
        Vector3              a,
        Vector3              b,
        Vector3              c,
        int                  area
    )
    {
        // Twice the signed XZ area; only upward faces can be stood on.
        var det = ((b.Z - a.Z) * (c.X - a.X)) - ((b.X - a.X) * (c.Z - a.Z));

        if (det <= 1e-6f)
            return;

        var minX = Math.Max(0,              ToCell(MathF.Min(a.X, MathF.Min(b.X, c.X)) - chf.bmin.X));
        var maxX = Math.Min(chf.width  - 1, ToCell(MathF.Max(a.X, MathF.Max(b.X, c.X)) - chf.bmin.X));
        var minZ = Math.Max(0,              ToCell(MathF.Min(a.Z, MathF.Min(b.Z, c.Z)) - chf.bmin.Z));
        var maxZ = Math.Min(chf.height - 1, ToCell(MathF.Max(a.Z, MathF.Max(b.Z, c.Z)) - chf.bmin.Z));

        for (var z = minZ; z <= maxZ; ++z)
        for (var x = minX; x <= maxX; ++x)
        {
            var px = chf.bmin.X + ((x + 0.5f) * chf.cs) - a.X;
            var pz = chf.bmin.Z + ((z + 0.5f) * chf.cs) - a.Z;
            var u  = ((pz * (c.X - a.X)) - (px * (c.Z - a.Z))) / det;
            var v  = ((px * (b.Z - a.Z)) - (pz * (b.X - a.X))) / det;

            if (u < -1e-3f || v < -1e-3f || u + v > 1.001f)
                continue;

            var              height = a.Y + (u * (b.Y - a.Y)) + (v * (c.Y - a.Y));
            ref readonly var cell   = ref chf.cells[(z * chf.width) + x];

            for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
            {
                if (chf.areas[i] is not ((int)NavmeshArea.Ground or UNLANDABLE_AREA))
                    continue;

                var dy = MathF.Abs(chf.bmin.Y + (chf.spans[i].y * chf.ch) - height);

                if (dy >= closest[i])
                    continue;

                closest[i]   = dy;
                chf.areas[i] = area;
            }
        }

        int ToCell(float offset) =>
            (int)MathF.Floor(offset / chf.cs);
    }
}
