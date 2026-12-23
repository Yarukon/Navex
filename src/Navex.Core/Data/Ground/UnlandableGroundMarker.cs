using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Extensions;

namespace Navex.Core.Data.Ground;

using static DtDetour;

/// <summary>
///     Marks unlandable ground as unreachable unless it can be walked, jumped or dropped to from landable ground.
/// </summary>
public static class UnlandableGroundMarker
{
    // Smaller landable patches are props a mount cannot settle on.
    private const float MIN_LANDING_AREA = 5f;

    private static readonly DtQueryDefaultFilter GroundFilter = new
    (
        (int)NavmeshPolyFlags.Ground,
        0,
        []
    );

    /// <summary>
    ///     Recomputes the marks and returns the number of unreachable polygons. Call before the mesh is shared with queries.
    /// </summary>
    public static int Apply
    (
        DtNavMesh      mesh,
        LogicalLinkSet links
    )
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(links);

        var landable      = new HashSet<long>();
        var visited       = new HashSet<long>();
        var queue         = new Queue<long>();
        var hasUnlandable = false;

        for (var i = 0; i < mesh.GetMaxTiles(); ++i)
        {
            var tile = mesh.GetTile(i);

            if (tile?.data?.header == null)
                continue;

            var polyBase = mesh.GetPolyRefBase(tile);

            for (var p = 0; p < tile.data.header.polyCount; ++p)
            {
                ref var poly = ref tile.data.polys[p];

                if (poly.GetPolyType() == DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION)
                    continue;

                if ((poly.flags & (int)NavmeshPolyFlags.Unlandable) == 0)
                {
                    landable.Add(polyBase | (uint)p);
                    continue;
                }

                hasUnlandable =  true;
                poly.flags    &= ~(int)NavmeshPolyFlags.Unreachable;
            }
        }

        if (!hasUnlandable)
            return 0;

        VisitLandingAreas(mesh, landable, Visit);

        // Teleports and scripted moves live outside the mesh; whatever they lead to is reachable.
        var query = new DtNavMeshQuery(mesh);

        foreach (var link in links.Links)
        {
            VisitNearest(link.End);

            if (link.Bidirectional)
                VisitNearest(link.Start);
        }

        while (queue.TryDequeue(out var polyRef))
        {
            mesh.GetTileAndPolyByRefUnsafe(polyRef, out var tile, out var poly);

            for (var link = poly.firstLink; link != DT_NULL_LINK; link = tile.links[link].next)
            {
                if (tile.links[link].refs != 0)
                    Visit(tile.links[link].refs);
            }
        }

        return MarkUnvisited(mesh, visited);

        void Visit(long polyRef)
        {
            if (visited.Add(polyRef))
                queue.Enqueue(polyRef);
        }

        void VisitNearest(System.Numerics.Vector3 point)
        {
            if (query.FindNearestPoly(point.ToRecast(), new(2f, 5f, 2f), GroundFilter, out var polyRef, out _, out _).Succeeded() &&
                polyRef != 0)
                Visit(polyRef);
        }
    }

    private static void VisitLandingAreas
    (
        DtNavMesh     mesh,
        HashSet<long> landable,
        Action<long>  visit
    )
    {
        var grouped = new HashSet<long>(landable.Count);
        var group   = new List<long>();

        foreach (var seed in landable)
        {
            if (!grouped.Add(seed))
                continue;

            group.Clear();
            group.Add(seed);
            var area = 0f;

            for (var i = 0; i < group.Count; ++i)
            {
                mesh.GetTileAndPolyByRefUnsafe(group[i], out var tile, out var poly);
                area += GroundConnectivityIndex.ComputePolyAreaXZ(tile.data.verts, poly);

                for (var link = poly.firstLink; link != DT_NULL_LINK; link = tile.links[link].next)
                {
                    var neighbour = tile.links[link].refs;

                    if (landable.Contains(neighbour) && grouped.Add(neighbour))
                        group.Add(neighbour);
                }
            }

            if (area >= MIN_LANDING_AREA)
                group.ForEach(visit);
        }
    }

    private static int MarkUnvisited
    (
        DtNavMesh     mesh,
        HashSet<long> visited
    )
    {
        var marked = 0;

        for (var i = 0; i < mesh.GetMaxTiles(); ++i)
        {
            var tile = mesh.GetTile(i);

            if (tile?.data?.header == null)
                continue;

            var polyBase = mesh.GetPolyRefBase(tile);

            for (var p = 0; p < tile.data.header.polyCount; ++p)
            {
                ref var poly = ref tile.data.polys[p];

                if ((poly.flags & (int)NavmeshPolyFlags.Unlandable) == 0 ||
                    visited.Contains(polyBase | (uint)p))
                    continue;

                poly.flags |= (int)NavmeshPolyFlags.Unreachable;
                marked++;
            }
        }

        return marked;
    }
}
