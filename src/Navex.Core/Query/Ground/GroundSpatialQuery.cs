using System.Numerics;
using DotRecast.Core;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Data;
using Navex.Core.Extensions;

namespace Navex.Core.Query.Ground;

public sealed class GroundSpatialQuery : IGroundSpatialQuery
{
    private static readonly DtQueryDefaultFilter GroundAndWaterFilter = new
    (
        (int)(NavmeshPolyFlags.Ground | NavmeshPolyFlags.Water),
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    public Vector3? FindNearestPoint
    (
        GroundNavData data,
        Vector3       point,
        Vector3       halfExtents
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        var query = new DtNavMeshQuery(data.Mesh);
        var status = query.FindNearestPoly
        (
            point.ToRecast(),
            halfExtents.ToRecast(),
            GroundAndWaterFilter,
            out var nearestRef,
            out var nearestPt,
            out _
        );

        return status.Succeeded() && nearestRef != 0 ?
                   nearestPt.ToSystem() :
                   null;
    }

    public Vector3? FindRandomPointAroundCircle
    (
        GroundNavData data,
        Vector3       center,
        float         maxRadius
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        var query = new DtNavMeshQuery(data.Mesh);
        var findCenter = query.FindNearestPoly
        (
            center.ToRecast(),
            new(5f, 10f, 5f),
            GroundAndWaterFilter,
            out var startRef,
            out var startPos,
            out _
        );

        if (findCenter.Failed() ||
            startRef == 0)
            return null;

        var rand = new RcRand();
        var status = query.FindRandomPointAroundCircle
        (
            startRef,
            startPos,
            MathF.Max(0.1f, maxRadius),
            GroundAndWaterFilter,
            rand,
            out var randomRef,
            out var randomPt
        );

        return status.Succeeded() && randomRef != 0 ?
                   randomPt.ToSystem() :
                   null;
    }

    public bool IsPointOnMesh
    (
        GroundNavData data,
        Vector3       point,
        float         halfExtentY = 5f
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        var query = new DtNavMeshQuery(data.Mesh);
        var status = query.FindNearestPoly
        (
            point.ToRecast(),
            new(0.25f, halfExtentY, 0.25f),
            GroundAndWaterFilter,
            out var polyRef,
            out var nearestPt,
            out _
        );

        if (status.Failed() ||
            polyRef == 0)
            return false;

        var nearest = nearestPt.ToSystem();
        var dx      = nearest.X - point.X;
        var dz      = nearest.Z - point.Z;
        return (dx * dx) + (dz * dz)          <= 0.35f * 0.35f &&
               MathF.Abs(nearest.Y - point.Y) <= halfExtentY;
    }

    public bool IsConnected
    (
        GroundNavData data,
        Vector3       from,
        Vector3       to
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        if (!from.IsFinite() ||
            !to.IsFinite())
            return false;

        var query         = new DtNavMeshQuery(data.Mesh);
        var searchExtents = new RcVec3f(2f, 5f, 2f);

        var fromStatus = query.FindNearestPoly
        (
            from.ToRecast(),
            searchExtents,
            GroundAndWaterFilter,
            out var fromRef,
            out _,
            out _
        );

        if (fromStatus.Failed() ||
            fromRef == 0)
            return false;

        var toStatus = query.FindNearestPoly
        (
            to.ToRecast(),
            searchExtents,
            GroundAndWaterFilter,
            out var toRef,
            out _,
            out _
        );

        if (toStatus.Failed() ||
            toRef == 0)
            return false;

        return fromRef == toRef ||
               data.Connectivity.AreConnected(fromRef, toRef);
    }

    public bool HasLineOfSight
    (
        GroundNavData data,
        Vector3       from,
        Vector3       to
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        if (!from.IsFinite() ||
            !to.IsFinite())
            return false;

        var query         = new DtNavMeshQuery(data.Mesh);
        var searchExtents = new RcVec3f(1f, 5f, 1f);

        var fromStatus = query.FindNearestPoly
        (
            from.ToRecast(),
            searchExtents,
            GroundAndWaterFilter,
            out var fromRef,
            out var startPos,
            out _
        );

        if (fromStatus.Failed() ||
            fromRef == 0)
            return false;

        var toStatus = query.FindNearestPoly
        (
            to.ToRecast(),
            searchExtents,
            GroundAndWaterFilter,
            out var toRef,
            out var endPos,
            out _
        );

        if (toStatus.Failed() ||
            toRef == 0)
            return false;

        if (fromRef == toRef)
            return true;

        Span<long> path = stackalloc long[256];
        var rayStatus = query.Raycast
        (
            fromRef,
            startPos,
            endPos,
            GroundAndWaterFilter,
            out var t,
            out _,
            path,
            out var pathCount,
            path.Length
        );

        if (rayStatus.Failed() ||
            t         < 1f     ||
            pathCount <= 0)
            return false;

        if (path[pathCount - 1] == toRef)
            return true;

        // A target on a shared edge can resolve to the polygon on the other side.
        return query.ClosestPointOnPoly(path[pathCount - 1], endPos, out var closest, out _).Succeeded() &&
               Vector3.DistanceSquared(closest.ToSystem(), endPos.ToSystem()) <= 0.1f * 0.1f;
    }
}
