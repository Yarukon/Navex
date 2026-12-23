using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;

namespace Navex.Core.Data.Ground;

using static DtDetour;

public sealed class GroundConnectivityIndex
{
    private readonly Dictionary<long, int> polyComponents;

    private readonly float[] componentAreas;

    private readonly int[] componentPolyCounts;

    private GroundConnectivityIndex
    (
        Dictionary<long, int> polyComponents,
        float[]               componentAreas,
        int[]                 componentPolyCounts
    )
    {
        this.polyComponents      = polyComponents;
        this.componentAreas      = componentAreas;
        this.componentPolyCounts = componentPolyCounts;
    }

    public int ComponentCount =>
        componentAreas.Length;

    public static GroundConnectivityIndex Build
    (
        DtNavMesh mesh
    )
    {
        ArgumentNullException.ThrowIfNull(mesh);

        var polyComponents = new Dictionary<long, int>();
        var areas          = new List<float>();
        var polyCounts     = new List<int>();
        var queue          = new Queue<long>(256);
        var maxTiles       = mesh.GetMaxTiles();

        for (var tileIdx = 0; tileIdx < maxTiles; ++tileIdx)
        {
            var tile = mesh.GetTile(tileIdx);

            if (tile?.data?.header == null)
                continue;

            var polyCount = tile.data.header.polyCount;
            var polyBase  = mesh.GetPolyRefBase(tile);

            for (var polyIdx = 0; polyIdx < polyCount; ++polyIdx)
            {
                var poly = tile.data.polys[polyIdx];

                if (!IsTraversable(poly))
                    continue;

                var startRef = polyBase | (uint)polyIdx;

                if (polyComponents.ContainsKey(startRef))
                    continue;

                var componentID = areas.Count;
                var totalArea   = 0f;
                var count       = 0;

                polyComponents[startRef] = componentID;
                queue.Enqueue(startRef);

                while (queue.Count > 0)
                {
                    var currentRef = queue.Dequeue();
                    mesh.GetTileAndPolyByRefUnsafe(currentRef, out var currTile, out var currPoly);

                    count++;

                    if (currPoly.GetPolyType() != DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION)
                        totalArea += ComputePolyAreaXZ(currTile.data.verts, currPoly);

                    for (var linkIdx = currPoly.firstLink; linkIdx != DT_NULL_LINK; linkIdx = currTile.links[linkIdx].next)
                    {
                        var neighborRef = currTile.links[linkIdx].refs;

                        if (neighborRef == 0 ||
                            polyComponents.ContainsKey(neighborRef))
                            continue;

                        mesh.GetTileAndPolyByRefUnsafe(neighborRef, out _, out var neighborPoly);

                        if (!IsTraversable(neighborPoly))
                            continue;

                        polyComponents[neighborRef] = componentID;
                        queue.Enqueue(neighborRef);
                    }
                }

                areas.Add(totalArea);
                polyCounts.Add(count);
            }
        }

        return new(polyComponents, [.. areas], [.. polyCounts]);
    }

    public bool TryGetComponent
    (
        long      polyRef,
        out int   componentID,
        out float area,
        out int   polyCount
    )
    {
        if (!polyComponents.TryGetValue(polyRef, out componentID))
        {
            area      = 0f;
            polyCount = 0;
            return false;
        }

        area      = componentAreas[componentID];
        polyCount = componentPolyCounts[componentID];
        return true;
    }

    public bool AreConnected
    (
        long polyRefA,
        long polyRefB
    ) =>
        polyComponents.TryGetValue(polyRefA, out var compA) &&
        polyComponents.TryGetValue(polyRefB, out var compB) &&
        compA == compB;

    private static bool IsTraversable
    (
        DtPoly poly
    )
    {
        var flags = (NavmeshPolyFlags)poly.flags;
        return (flags & NavmeshPolyFlags.AllTraversable) != 0 &&
               (flags & NavmeshPolyFlags.Unreachable)    == 0;
    }

    internal static float ComputePolyAreaXZ
    (
        float[] verts,
        DtPoly  poly
    )
    {
        var count = poly.vertCount;

        if (count < 3)
            return 0f;

        var sum = 0f;

        for (var i = 0; i < count; ++i)
        {
            var idxA = poly.verts[i]               * 3;
            var idxB = poly.verts[(i + 1) % count] * 3;
            sum += (verts[idxA]                    * verts[idxB + 2]) - (verts[idxB] * verts[idxA + 2]);
        }

        return MathF.Abs(sum) * 0.5f;
    }
}
