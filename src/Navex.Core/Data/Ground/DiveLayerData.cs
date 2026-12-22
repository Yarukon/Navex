using System.Numerics;

namespace Navex.Core.Data.Ground;

public sealed class DiveLayerData
{
    public const float DEFAULT_CELL_SIZE = 2f;

    private const float UNDERWATER_MARGIN = 0.5f;

    public const float SURFACE_FLIGHT_CLEARANCE = 0.25f;

    public static DiveLayerData Empty { get; } = new(0f, 0f, DEFAULT_CELL_SIZE, 0, 0, [], []);

    public float OriginX { get; }

    public float OriginZ { get; }

    public float CellSize { get; }

    public int CountX { get; }

    public int CountZ { get; }

    public float[] EntryHeights { get; }

    public float[] ExitHeights { get; }

    public bool HasDiveZones =>
        CountX             > 0 &&
        CountZ             > 0 &&
        ExitHeights.Length > 0;

    public DiveLayerData
    (
        float   originX,
        float   originZ,
        float   cellSize,
        int     countX,
        int     countZ,
        float[] entryHeights,
        float[] exitHeights
    )
    {
        OriginX      = originX;
        OriginZ      = originZ;
        CellSize     = cellSize;
        CountX       = countX;
        CountZ       = countZ;
        EntryHeights = entryHeights;
        ExitHeights  = exitHeights;
    }

    public bool IsUnderwater
    (
        Vector3 position
    )
    {
        if (!TrySampleCell(position.X, position.Z, out _, out var exitY) ||
            float.IsNaN(exitY))
            return false;

        return position.Y <= exitY + UNDERWATER_MARGIN;
    }

    public bool TryGetDiveSurfaceY
    (
        float     x,
        float     z,
        out float surfaceY
    )
    {
        if (!TrySampleCell(x, z, out var entryY, out var exitY))
        {
            surfaceY = float.NaN;
            return false;
        }

        if (!float.IsNaN(entryY) &&
            !float.IsNaN(exitY)  &&
            entryY > exitY)
        {
            surfaceY = entryY + SURFACE_FLIGHT_CLEARANCE;
            return true;
        }

        if (!float.IsNaN(exitY))
        {
            surfaceY = exitY + UNDERWATER_MARGIN;
            return true;
        }

        surfaceY = float.NaN;
        return false;
    }

    public bool IsAtOrBelowDiveSurface
    (
        Vector3 position,
        float   extraClearance = 0f
    ) =>
        TryGetDiveSurfaceY(position.X, position.Z, out var surfaceY) &&
        position.Y <= surfaceY + extraClearance;

    public bool TryGetTransitionAt
    (
        float     x,
        float     z,
        out float entryY,
        out float exitY
    )
    {
        if (!TrySampleCell(x, z, out entryY, out exitY) ||
            float.IsNaN(entryY)                         ||
            float.IsNaN(exitY)                          ||
            entryY <= exitY)
        {
            entryY = float.NaN;
            exitY  = float.NaN;
            return false;
        }

        return true;
    }

    public bool TryFindNearestTransition
    (
        Vector3     referencePosition,
        float       maxSearchRadius,
        out Vector3 entryPoint,
        out Vector3 exitPoint
    )
    {
        entryPoint = default;
        exitPoint  = default;

        if (!HasDiveZones)
            return false;

        if (TryGetTransitionAt(referencePosition.X, referencePosition.Z, out var directEntryY, out var directExitY))
        {
            entryPoint = referencePosition with
            {
                Y = directEntryY
            };
            exitPoint = referencePosition with
            {
                Y = directExitY
            };
            return true;
        }

        var invCell = 1f / CellSize;
        var centerX = (int)MathF.Floor((referencePosition.X - OriginX) * invCell);
        var centerZ = (int)MathF.Floor((referencePosition.Z - OriginZ) * invCell);
        var maxRing = Math.Max(1, (int)MathF.Ceiling(maxSearchRadius * invCell));

        var bestDistSq = float.MaxValue;
        var found      = false;

        for (var ring = 1; ring <= maxRing; ++ring)
        {
            var minX = Math.Max(0, centerX - ring);
            var maxX = Math.Min(CountX     - 1, centerX + ring);
            var minZ = Math.Max(0, centerZ - ring);
            var maxZ = Math.Min(CountZ     - 1, centerZ + ring);

            if (minX > maxX ||
                minZ > maxZ)
                continue;

            for (var gz = minZ; gz <= maxZ; ++gz)
            {
                var rowBase = gz * CountX;
                var worldZ  = OriginZ + ((gz + 0.5f) * CellSize);
                var dz      = worldZ  - referencePosition.Z;
                var dzSq    = dz * dz;

                for (var gx = minX; gx <= maxX; ++gx)
                {
                    if (gz != centerZ - ring &&
                        gz != centerZ + ring &&
                        gx != centerX - ring &&
                        gx != centerX + ring)
                        continue;

                    var idx    = rowBase + gx;
                    var entryY = EntryHeights[idx];
                    var exitY  = ExitHeights[idx];

                    if (float.IsNaN(entryY) ||
                        float.IsNaN(exitY)  ||
                        entryY <= exitY)
                        continue;

                    var worldX = OriginX   + ((gx + 0.5f) * CellSize);
                    var dx     = worldX    - referencePosition.X;
                    var distSq = (dx * dx) + dzSq;

                    if (distSq >= bestDistSq)
                        continue;

                    bestDistSq = distSq;
                    entryPoint = new(worldX, entryY, worldZ);
                    exitPoint  = new(worldX, exitY, worldZ);
                    found      = true;
                }
            }

            if (found &&
                bestDistSq <= ring * CellSize * ring * CellSize)
                break;
        }

        return found;
    }

    private bool TrySampleCell
    (
        float     x,
        float     z,
        out float entryY,
        out float exitY
    )
    {
        entryY = float.NaN;
        exitY  = float.NaN;

        if (!HasDiveZones)
            return false;

        var gx = (int)MathF.Floor((x - OriginX) / CellSize);
        var gz = (int)MathF.Floor((z - OriginZ) / CellSize);

        if ((uint)gx >= (uint)CountX ||
            (uint)gz >= (uint)CountZ)
            return false;

        var idx = (gz * CountX) + gx;
        entryY = EntryHeights[idx];
        exitY  = ExitHeights[idx];
        return true;
    }
}
