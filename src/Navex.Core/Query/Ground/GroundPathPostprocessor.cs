using System.Numerics;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Extensions;
using Navex.Core.Plan;

namespace Navex.Core.Query.Ground;

internal static class GroundPathPostprocessor
{
    private const int MAX_STRAIGHT_PATH_POINTS = 16384;
    private const int BASE_STRAIGHT_PATH_POINTS = 2048;

    private const float DUPLICATE_WAYPOINT_DISTANCE_SQ = 0.000001f;
    private const float GROUND_SEGMENT_CLEARANCE       = 1.35f;
    private const float GROUND_SEGMENT_TRIGGER_CLEARANCE = 1.10f;
    private const float GROUND_SEGMENT_MIN_IMPROVEMENT = 0.30f;
    private const int   GROUND_SEGMENT_MAX_DEPTH       = 2;
    private const float GROUND_SEGMENT_MIN_SPLIT_LENGTH = 6f;
    private const float GROUND_SEGMENT_MAX_LATERAL_FACTOR = 0.22f;
    private const float CLEARANCE_SAMPLE_SPACING       = 2f;
    private const float SURFACE_HEIGHT_TOLERANCE       = 0.5f;

    private const float CORRIDOR_SHORTCUT_MAX_LENGTH       = 192f;
    private const float WATER_CORRIDOR_SHORTCUT_MAX_LENGTH = 512f;
    private const float CORRIDOR_SHORTCUT_MIN_GAIN         = 0.01f;
    private const float SHORTCUT_HEIGHT_ENVELOPE_MARGIN = 1.5f;

    private const int   SIMPLIFY_MAX_LOOKAHEAD          = 4;
    private const float SIMPLIFY_CLEARANCE_SAMPLE_SPACING = 0.85f;
    private const float SIMPLIFY_HEIGHT_SAMPLE_SPACING  = 4f;
    private const float SIMPLIFY_CLEARANCE_PROBE_RADIUS = 1.10f;
    private const float SIMPLIFY_SAFE_CLEARANCE         = 0.85f;
    private const float SIMPLIFY_CLEARANCE_TOLERANCE    = 0.08f;
    private const float SIMPLIFY_AVOIDANCE_TOLERANCE    = 0.05f;

    private const float CORNER_CLUSTER_RADIUS         = 1.5f;
    private const float CORNER_RELAX_TARGET_CLEARANCE = 1.10f;
    private const float CORNER_RELAX_TOLERANCE        = 0.03f;
    private const float CORNER_RELAX_MAX_STEP         = 0.50f;
    private const float CORNER_RELAX_MIN_STEP         = 0.06f;
    private const float CORNER_RELAX_MIN_GAIN         = 0.04f;
    private const int   CORNER_RELAX_MAX_PASSES       = 3;
    private const int   CORNER_RELAX_MAX_MOVES        = 4;

    private const int   WALL_SCAN_DIRECTION_COUNT                                = 24;
    private const float WALL_SCAN_RADIUS                                         = 2.2f;
    private const float WALL_PUSH_TARGET_CLEARANCE                               = 0.90f;
    private const float WALL_PUSH_BASE_MAX_DISTANCE                              = 0.75f;
    private const float WALL_PUSH_MIN_DISTANCE                                   = 0.02f;
    private const float WALL_PUSH_MIN_ASYMMETRY                                  = 0.05f;
    private const float WALL_PUSH_CLEARANCE_FRACTION                             = 0.65f;
    private const float WALL_PUSH_DYNAMIC_WIDTH_NARROW                           = 0.70f;
    private const float WALL_PUSH_DYNAMIC_WIDTH_WIDE                             = 2.00f;
    private const float WALL_PUSH_DYNAMIC_SCALE_MIN                              = 0.30f;
    private const float WALL_PUSH_DYNAMIC_SCALE_MAX                              = 1.90f;
    private const float WALL_PUSH_DYNAMIC_MAX_DISTANCE_WIDE                      = 1.35f;
    private const float WALL_SCAN_MIN_VECTOR_SQ                                  = 0.0001f;
    private const float WALL_SCAN_ORIGIN_INSET_MIN                               = 0.05f;
    private const float WALL_SCAN_ORIGIN_INSET_MAX                               = 0.45f;
    private const float WALL_ENDPOINT_ADJACENT_SCAN_ORIGIN_SCALE                 = 0.12f;
    private const float WALL_ENDPOINT_ADJACENT_SCAN_ORIGIN_MAX                   = 0.12f;
    private const float WALL_STARTPOINT_SCAN_ORIGIN_SCALE                        = 0.45f;
    private const float WALL_STARTPOINT_SCAN_ORIGIN_MIN                          = 0.35f;
    private const float WALL_STARTPOINT_SCAN_ORIGIN_MAX                          = 0.90f;
    private const float WALL_SCAN_ORIGIN_REPROJECT_MAX_DISTANCE                  = 0.85f;
    private const float WALL_ADJUSTED_POINT_REPROJECT_MAX_DISTANCE               = 0.35f;
    private const float WALL_ADJUSTED_POINT_DIRECT_ACCEPT_PROGRESS_EPSILON       = 0.02f;
    private const float WALL_PUSH_FORWARD_REJECTION                              = 0.10f;
    private const float WALL_PUSH_MIN_CORNER_STRENGTH                            = 0.05f;
    private const float WALL_PUSH_MIN_WALL_PRESSURE                              = 0.03f;
    private const float WALL_STRAIGHT_PUSH_MAX_CORNER_STRENGTH                   = 0.20f;
    private const float WALL_STRAIGHT_PUSH_MIN_BALANCE_DISTANCE                  = 0.10f;
    private const float WALL_STRAIGHT_PUSH_MIN_BALANCE_RATIO                     = 0.10f;
    private const float WALL_STRAIGHT_LOW_CLEARANCE_AVG_THRESHOLD                = 0.55f;
    private const float WALL_STRAIGHT_LOW_CLEARANCE_MIN_THRESHOLD                = 0.20f;
    private const float WALL_STRAIGHT_LOW_CLEARANCE_PUSH_SCALE                   = 0.55f;
    private const float WALL_STRAIGHT_LOW_CLEARANCE_MIN_SIDE_GAP                 = 0.04f;
    private const float WALL_STRAIGHT_RESCAN_AVG_CLEARANCE_THRESHOLD             = 0.65f;
    private const float WALL_STRAIGHT_RESCAN_FORWARD_DISTANCE                    = 0.16f;
    private const float WALL_STRAIGHT_RESCAN_LATERAL_SCALE                       = 0.22f;
    private const float WALL_STRAIGHT_RESCAN_LATERAL_MIN                         = 0.08f;
    private const float WALL_STRAIGHT_RESCAN_LATERAL_MAX                         = 0.30f;
    private const float WALL_STRAIGHT_RESCAN_IMPROVEMENT_THRESHOLD               = 0.04f;
    private const float WALL_STRAIGHT_RESCAN_MIN_CLEARANCE_IMPROVEMENT_THRESHOLD = 0.03f;
    private const float WALL_STRAIGHT_RESCAN_ONE_SIDE_COLLAPSE_THRESHOLD         = 0.05f;
    private const float WALL_STRAIGHT_RESCAN_ONE_SIDE_OPEN_THRESHOLD             = 0.85f;
    private const float WALL_STRAIGHT_RESCAN_EDGE_MIN_CLEARANCE_THRESHOLD        = 0.28f;
    private const float WALL_STRAIGHT_RESCAN_EDGE_IMBALANCE_THRESHOLD            = 0.18f;
    private const float WALL_STRAIGHT_INTERIOR_PUSH_SCALE                        = 0.90f;
    private const float WALL_STRAIGHT_PREFERRED_PUSH_SCALE                       = 0.30f;
    private const float WALL_STRAIGHT_PRESSURE_PUSH_SCALE                        = 0.20f;
    private const float WALL_ENDPOINT_ADJACENT_BALANCE_DISTANCE_SCALE            = 0.60f;
    private const float WALL_ENDPOINT_ADJACENT_BALANCE_RATIO_SCALE               = 0.75f;
    private const float WALL_START_ADJACENT_PRESSURE_PUSH_SCALE                  = 0.90f;
    private const float WALL_START_ADJACENT_RESCAN_AVG_CLEARANCE_THRESHOLD       = 0.55f;
    private const float WALL_START_ADJACENT_RESCAN_FORWARD_SCALE                 = 0.60f;
    private const float WALL_START_ADJACENT_RESCAN_FORWARD_MIN                   = 0.45f;
    private const float WALL_START_ADJACENT_RESCAN_FORWARD_MAX                   = 1.25f;
    private const float WALL_START_ADJACENT_RESCAN_LATERAL_SCALE                 = 0.45f;
    private const float WALL_START_ADJACENT_RESCAN_LATERAL_MIN                   = 0.12f;
    private const float WALL_START_ADJACENT_RESCAN_LATERAL_MAX                   = 0.55f;

    private static readonly DtQueryDefaultFilter GroundOnlyFilter = new
    (
        (int)NavmeshPolyFlags.Ground,
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private static readonly DtQueryDefaultFilter WaterOnlyFilter = new
    (
        (int)NavmeshPolyFlags.Water,
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private readonly record struct GroundCorner
    (
        Vector3     Position,
        long        PolyRef,
        byte        Flags,
        NavmeshArea Area
    );

    private readonly record struct SurfacePoint
    (
        long    Poly,
        RcVec3f Position
    );

    private readonly record struct LocalPolyProjection
    (
        long    PolyRef,
        Vector3 ProjectedPoint,
        bool    IsOverPoly,
        float   HorizontalDistanceSq,
        float   VerticalDistanceAbs
    );

    private readonly record struct ScanSampleResult
    (
        float   MinClearance,
        float   MaxClearance,
        float   TotalClearance,
        float   AverageClearance,
        Vector2 PreferredDirection,
        Vector2 WallPressure
    );

    internal static List<NavigationStep> BuildCorridorSteps
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        Vector3              startPos,
        Vector3              endPos,
        List<long>           corridor,
        float                finalTolerance,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel
    )
    {
        var steps = new List<NavigationStep>();

        if (corridor.Count == 0)
            return steps;

        var startRecast = startPos.ToRecast();
        var endRecast   = endPos.ToRecast();
        var corridorArr = corridor.ToArray();

        // 阶段 1：避让未激活时，使用表面射线替换可视拐角间绕远的多边形带
        if (avoidance is not { IsActive: true } && corridorArr.Length >= 2)
            corridorArr = OptimizeGroundCorridor(mesh, query, startRecast, endRecast, corridorArr, cancel);

        // 阶段 2：生成漏斗路径（仅保留区域边界），对普通地面拐角做 24 方向墙距推出
        var bufferSize = Math.Min(MAX_STRAIGHT_PATH_POINTS, Math.Max(BASE_STRAIGHT_PATH_POINTS, corridorArr.Length * 4));
        var straightPath = new DtStraightPath[bufferSize];
        var status = query.FindStraightPath
        (
            startRecast,
            endRecast,
            corridorArr,
            corridorArr.Length,
            straightPath,
            out var count,
            straightPath.Length,
            DtStraightPathOptions.DT_STRAIGHTPATH_AREA_CROSSINGS
        );

        if (status.Failed() || count <= 0)
        {
            if (Vector3.DistanceSquared(startPos, endPos) > 1e-4f)
                steps.Add(new(NavigationActionKind.Walk, startPos, endPos, finalTolerance));

            return steps;
        }

        var corners = BuildPushedCorners(mesh, query, straightPath, count, corridorArr, avoidance, cancel);

        // 阶段 3：推出后前后双向 3~4 点拉直简化（密采样 + 跳过拐点投影墙距守卫）
        corners = SimplifyGroundCorners(mesh, query, corners, avoidance, cancel);

        // 拐点逐步移离最近边缘，再拉直一次以合并挤在一起的拐点
        corners = RelaxCornerClearance(mesh, query, corners, avoidance, cancel);
        corners = SimplifyGroundCorners(mesh, query, corners, avoidance, cancel);

        // 阶段 4：对拉直后的普通地面长直线段递归采样墙距并向外侧推兜底
        var finalCorners = ImproveGroundSegmentClearance(mesh, query, corners, avoidance, cancel);

        for (var i = 1; i < finalCorners.Count; ++i)
        {
            var prev   = finalCorners[i - 1];
            var curr   = finalCorners[i];
            var isLast = i == finalCorners.Count - 1;

            if (Vector3.DistanceSquared(prev.Position, curr.Position) > 1e-4f)
            {
                var action = ResolveStepAction(mesh, prev.PolyRef);
                steps.Add
                (
                    new
                    (
                        action,
                        prev.Position,
                        curr.Position,
                        isLast ?
                            finalTolerance :
                            0f
                    )
                );
            }
        }

        return steps;
    }

    #region 阶段 1：走廊拉直

    private static long[] OptimizeGroundCorridor
    (
        DtNavMesh         mesh,
        DtNavMeshQuery    query,
        RcVec3f           startPos,
        RcVec3f           endPos,
        long[]            corridor,
        CancellationToken cancel
    )
    {
        var bufferSize = Math.Min(MAX_STRAIGHT_PATH_POINTS, Math.Max(BASE_STRAIGHT_PATH_POINTS, corridor.Length * 4));
        var funnel     = new DtStraightPath[bufferSize];
        var status = query.FindStraightPath
        (
            startPos,
            endPos,
            corridor,
            corridor.Length,
            funnel,
            out var count,
            funnel.Length,
            0
        );

        if (status.Failed() || count < 3)
            return corridor;

        var polyIndices   = new int[count];
        var segmentGroups = new int[corridor.Length];
        var segmentAreas  = new NavmeshArea[corridor.Length];
        var groupId       = 0;

        for (var i = 0; i < corridor.Length; ++i)
        {
            mesh.GetTileAndPolyByRefUnsafe(corridor[i], out _, out var poly);
            var area       = (NavmeshArea)poly.GetArea();
            var isOrdinary = poly.GetPolyType() == DtPolyTypes.DT_POLYTYPE_GROUND &&
                             area is NavmeshArea.Ground or NavmeshArea.Water;

            if (!isOrdinary)
            {
                groupId++;
                segmentGroups[i] = -1;
                segmentAreas[i]  = area;
                continue;
            }

            if (i > 0 && (segmentGroups[i - 1] < 0 || segmentAreas[i - 1] != area))
                groupId++;

            segmentGroups[i] = groupId;
            segmentAreas[i]  = area;
        }

        for (var i = 1; i < count - 1; ++i)
        {
            var index = Array.IndexOf(corridor, funnel[i].refs, polyIndices[i - 1]);

            if (index < 0)
                return corridor;

            polyIndices[i] = index;
        }

        polyIndices[count - 1] = corridor.Length - 1;

        var arcLength = new float[count];

        for (var i = 1; i < count; ++i)
            arcLength[i] = arcLength[i - 1] + RcVec3f.Distance(funnel[i - 1].pos, funnel[i].pos);

        var        optimized = new List<long>(corridor.Length) { corridor[0] };
        Span<long> visited   = stackalloc long[256];
        var        replaced  = false;

        for (var anchor = 0; anchor < count - 1;)
        {
            cancel.ThrowIfCancellationRequested();

            var begin = polyIndices[anchor];
            var next  = anchor + 1;
            var area  = segmentAreas[begin];
            var group = segmentGroups[begin];

            if (group >= 0)
            {
                var maxShortcutLength = area == NavmeshArea.Water ?
                                            WATER_CORRIDOR_SHORTCUT_MAX_LENGTH :
                                            CORRIDOR_SHORTCUT_MAX_LENGTH;
                var filter = GetSurfaceFilter(area);

                for (var i = Math.Min(anchor + 16, count - 1); i > next; --i)
                {
                    var end    = polyIndices[i];
                    var length = arcLength[i] - arcLength[anchor];

                    if (length > maxShortcutLength || segmentGroups[end] != group || end <= begin)
                        continue;

                    var straightDist = RcVec3f.Distance(funnel[anchor].pos, funnel[i].pos);

                    if (length - straightDist < CORRIDOR_SHORTCUT_MIN_GAIN)
                        continue;

                    var minOrigY = float.MaxValue;
                    var maxOrigY = float.MinValue;

                    for (var k = anchor; k <= i; ++k)
                    {
                        var y = funnel[k].pos.Y;
                        minOrigY = MathF.Min(minOrigY, y);
                        maxOrigY = MathF.Max(maxOrigY, y);
                    }

                    var slice        = corridor.AsSpan(begin, end - begin + 1);
                    var visitedCount = FindGroundShortcut(mesh, query, funnel[anchor].pos, funnel[i].pos, minOrigY, maxOrigY, area, filter, slice, visited);

                    if (visitedCount == 0)
                        continue;

                    for (var j = 1; j < visitedCount; ++j)
                        optimized.Add(visited[j]);

                    replaced = true;
                    next     = i;
                    break;
                }
            }

            if (next == anchor + 1)
            {
                for (var i = begin + 1; i <= polyIndices[next]; ++i)
                    optimized.Add(corridor[i]);
            }

            anchor = next;
        }

        return replaced ? optimized.ToArray() : corridor;
    }

    private static int FindGroundShortcut
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        RcVec3f              from,
        RcVec3f              to,
        float                minOrigY,
        float                maxOrigY,
        NavmeshArea          area,
        DtQueryDefaultFilter filter,
        ReadOnlySpan<long>   original,
        Span<long>           visited
    )
    {
        var status = query.Raycast(original[0], from, to, filter, out var t, out _, visited, out var count, visited.Length);

        if (status.Failed() || status.Has(DtStatus.DT_BUFFER_TOO_SMALL) || t < 1f || count == 0)
            return 0;

        var last = visited[count - 1];

        if (query.ClosestPointOnPoly(last, to, out var surface, out _).Failed() || !CoincidesWithSurface(to, surface))
            return 0;

        if (last != original[^1])
        {
            mesh.GetTileAndPolyByRefUnsafe(last, out var tile, out var poly);
            var link = poly.firstLink;

            while (link != DtDetour.DT_NULL_LINK && tile.links[link].refs != original[^1])
                link = tile.links[link].next;

            if (link == DtDetour.DT_NULL_LINK || count == visited.Length)
                return 0;

            visited[count++] = original[^1];
        }

        var path = visited[..count];

        if (path.SequenceEqual(original))
            return 0;

        foreach (var polyRef in path)
        {
            mesh.GetTileAndPolyByRefUnsafe(polyRef, out _, out var poly);

            if (!IsSurfaceArea(poly, area))
                return 0;
        }

        // Detour 射线仅在 XZ 平面检测，采样高度防止跨过山脊或沟壑
        var samples   = (int)MathF.Ceiling(RcVec3f.Distance(from, to) / 6f);
        var polyIndex = 0;

        for (var i = 1; i < samples; ++i)
        {
            var point = RcVec3f.Lerp(from, to, (float)i / samples);

            while (polyIndex < count)
            {
                if (query.GetPolyHeight(path[polyIndex], point, out var y).Succeeded())
                {
                    if (y > maxOrigY + SHORTCUT_HEIGHT_ENVELOPE_MARGIN ||
                        y < minOrigY - SHORTCUT_HEIGHT_ENVELOPE_MARGIN)
                        return 0;

                    break;
                }

                polyIndex++;
            }

            if (polyIndex == count)
                return 0;
        }

        return count;
    }

    #endregion

    #region 阶段 2：拐角 24 方向墙距推出

    private static List<GroundCorner> BuildPushedCorners
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        DtStraightPath[]     straightPath,
        int                  count,
        long[]               corridor,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel
    )
    {
        var areas = new NavmeshArea[count];

        for (var i = 0; i < count; ++i)
            areas[i] = ResolveArea(mesh, corridor, straightPath[i].refs);

        var rawPositions    = new Vector3[count];
        var pushedPositions = new Vector3[count];
        var pushedPolyRefs  = new long[count];
        var wasPushed       = new bool[count];

        for (var i = 0; i < count; ++i)
        {
            cancel.ThrowIfCancellationRequested();

            var rawCorner = straightPath[i];
            var position  = rawCorner.pos.ToSystem();
            var polyRef   = rawCorner.refs;
            var area      = areas[i];

            rawPositions[i]    = position;
            pushedPositions[i] = position;
            pushedPolyRefs[i]  = polyRef;

            if (!CanPushCorner(straightPath, areas, count, i))
                continue;

            var adjusted = AdjustStraightPathPosition(mesh, query, straightPath, count, corridor, i);
            var offset   = adjusted - position;
            var distance = HorizontalLength(offset);

            if (distance > 0f && i > 0 && i + 1 < count)
            {
                var before  = FindClusterNeighbor(straightPath, areas, count, i, -1);
                var after   = FindClusterNeighbor(straightPath, areas, count, i, 1);
                var maxPush = MaxLateralOffset(straightPath[before].pos.ToSystem(), position, straightPath[after].pos.ToSystem());

                if (distance > maxPush)
                {
                    var resolvedRef = ResolveStraightPathPolyRef(straightPath, corridor, i);
                    var corner      = new GroundCorner(position, resolvedRef, rawCorner.flags, area);
                    var limited     = position + (offset * (maxPush / distance));

                    if (TryLocateSurface(query, corner, out var start) &&
                        TraceGround(mesh, query, start, limited.ToRecast(), out var surface))
                    {
                        adjusted = surface.Position.ToSystem();
                    }
                    else if (TryLocateSurface(query, new GroundCorner(limited, resolvedRef, rawCorner.flags, area), out surface) &&
                             HorizontalLength(surface.Position.ToSystem() - limited) <= 0.1f)
                    {
                        adjusted = surface.Position.ToSystem();
                    }
                    else
                    {
                        adjusted = position;
                    }
                }
            }

            if (avoidance is { IsActive: true } avoid)
            {
                var radiusSq   = avoid.Radius * avoid.Radius;
                var adjDistSq  = Vector3.DistanceSquared(adjusted, avoid.Center);
                var origDistSq = Vector3.DistanceSquared(position, avoid.Center);

                if (adjDistSq < radiusSq && adjDistSq < origDistSq)
                    adjusted = position;
            }

            pushedPositions[i] = adjusted;
            wasPushed[i]       = true;
        }

        for (var i = 1; i < count - 1; ++i)
        {
            cancel.ThrowIfCancellationRequested();

            if (!wasPushed[i] ||
                Vector3.DistanceSquared(pushedPositions[i], rawPositions[i]) <= DUPLICATE_WAYPOINT_DISTANCE_SQ)
                continue;

            var resolvedRef = ResolveStraightPathPolyRef(straightPath, corridor, i);
            var prevCorner  = new GroundCorner(pushedPositions[i - 1], pushedPolyRefs[i - 1], straightPath[i - 1].flags, areas[i - 1]);
            var origCorner  = new GroundCorner(rawPositions[i],        resolvedRef,           straightPath[i].flags,     areas[i]);
            var nextCorner  = new GroundCorner(pushedPositions[i + 1], pushedPolyRefs[i + 1], straightPath[i + 1].flags, areas[i + 1]);
            pushedPositions[i] = ValidatePushedCorner(mesh, query, prevCorner, origCorner, nextCorner, pushedPositions[i], out var validatedPolyRef);
            pushedPolyRefs[i]  = validatedPolyRef;
        }

        var result = new List<GroundCorner>(count);

        for (var i = 0; i < count; ++i)
        {
            var outCorner = new GroundCorner(pushedPositions[i], pushedPolyRefs[i], straightPath[i].flags, areas[i]);

            if (result.Count == 0)
            {
                result.Add(outCorner);
                continue;
            }

            var previous = result[^1];

            if (Vector3.DistanceSquared(previous.Position, outCorner.Position) > DUPLICATE_WAYPOINT_DISTANCE_SQ ||
                previous.Area                                                  != outCorner.Area                ||
                previous.Flags                                                 != outCorner.Flags)
                result.Add(outCorner);
        }

        return result;
    }

    private static bool CanPushCorner
    (
        DtStraightPath[] straightPath,
        NavmeshArea[]    areas,
        int              count,
        int              index
    )
    {
        if (count < 3 || index <= 0 || index >= count - 1)
            return false;

        var flags = straightPath[index].flags;

        if ((flags & (DtStraightPathFlags.DT_STRAIGHTPATH_END | DtStraightPathFlags.DT_STRAIGHTPATH_OFFMESH_CONNECTION)) != 0)
            return false;

        if (areas[index] != NavmeshArea.Ground)
            return false;

        // 保护跳跃/落差/水域等非普通地面边界的起跳点与落点
        if (areas[index - 1] != NavmeshArea.Ground ||
            (straightPath[index - 1].flags & DtStraightPathFlags.DT_STRAIGHTPATH_OFFMESH_CONNECTION) != 0)
            return false;

        if (areas[index + 1] != NavmeshArea.Ground ||
            (straightPath[index + 1].flags & DtStraightPathFlags.DT_STRAIGHTPATH_OFFMESH_CONNECTION) != 0)
            return false;

        return true;
    }

    /// <summary>
    ///     沿给定方向跳过同一弯内的密集拐点，返回弯外第一个拐点的索引。
    /// </summary>
    private static int FindClusterNeighbor
    (
        DtStraightPath[] straightPath,
        NavmeshArea[]    areas,
        int              count,
        int              index,
        int              direction
    )
    {
        var position = straightPath[index].pos.ToSystem();
        var neighbor = index + direction;

        while (HorizontalLength(straightPath[neighbor].pos.ToSystem() - position) < CORNER_CLUSTER_RADIUS &&
               CanPushCorner(straightPath, areas, count, neighbor))
            neighbor += direction;

        return neighbor;
    }

    private static Vector3 ValidatePushedCorner
    (
        DtNavMesh      mesh,
        DtNavMeshQuery query,
        GroundCorner   prevCorner,
        GroundCorner   origCorner,
        GroundCorner   nextCorner,
        Vector3        candidate,
        out long       validatedPolyRef
    )
    {
        validatedPolyRef = origCorner.PolyRef;

        if (!TryLocateSurface(query, prevCorner, out var prevSurf) ||
            !TryLocateSurface(query, origCorner, out var origSurf) ||
            !TryLocateSurface(query, nextCorner, out var nextSurf))
            return candidate;

        var hasOrigClearance = query.FindDistanceToWall(origSurf.Poly, origSurf.Position, WALL_PUSH_TARGET_CLEARANCE, GroundOnlyFilter, out var origClearance, out _, out _).Succeeded();

        if (TryAcceptCandidate(candidate, out var acceptedPos, out var acceptedPoly))
        {
            validatedPolyRef = acceptedPoly;
            return acceptedPos;
        }

        var halfCandidate = Vector3.Lerp(origCorner.Position, candidate, 0.5f);

        if (TryAcceptCandidate(halfCandidate, out acceptedPos, out acceptedPoly))
        {
            validatedPolyRef = acceptedPoly;
            return acceptedPos;
        }

        return origCorner.Position;

        bool TryAcceptCandidate(Vector3 testPos, out Vector3 resultPos, out long resultPoly)
        {
            resultPos  = origCorner.Position;
            resultPoly = origCorner.PolyRef;

            SurfacePoint testSurf;

            if (!TraceGround(mesh, query, origSurf, testPos.ToRecast(), out testSurf))
            {
                var probeCorner = new GroundCorner(testPos, origCorner.PolyRef, origCorner.Flags, origCorner.Area);

                if (!TryLocateSurface(query, probeCorner, out testSurf) ||
                    HorizontalLength(testSurf.Position.ToSystem() - testPos) > 0.1f)
                    return false;
            }

            if (!CanWalkBetween(mesh, query, prevSurf, testSurf) ||
                !CanWalkBetween(mesh, query, testSurf, nextSurf))
                return false;

            if (query.FindDistanceToWall(testSurf.Poly, testSurf.Position, WALL_PUSH_TARGET_CLEARANCE, GroundOnlyFilter, out var testClearance, out _, out _).Failed())
                return false;

            if (hasOrigClearance && testClearance < origClearance - 0.02f)
                return false;

            resultPos  = testSurf.Position.ToSystem();
            resultPoly = testSurf.Poly;
            return true;
        }
    }

    private static Vector3 AdjustStraightPathPosition
    (
        DtNavMesh        mesh,
        DtNavMeshQuery   query,
        DtStraightPath[] straightPath,
        int              straightPathCount,
        long[]           corridor,
        int              index
    )
    {
        var point   = straightPath[index].pos.ToSystem();
        var polyRef = ResolveStraightPathPolyRef(straightPath, corridor, index);

        if (polyRef == 0)
            return point;

        var localPolyRefs = CollectLocalPolyRefs(mesh, straightPath, straightPathCount, corridor, index);
        var previous      = straightPath[index - 1].pos.ToSystem();
        var next          = straightPath[index + 1].pos.ToSystem();
        var incoming      = new Vector2(point.X - previous.X, point.Z - previous.Z);
        var outgoing      = new Vector2(next.X  - point.X,    next.Z  - point.Z);

        if (incoming.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ || outgoing.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return point;

        incoming = Vector2.Normalize(incoming);
        outgoing = Vector2.Normalize(outgoing);

        var isStartAdjacent  = index == 1;
        var isEndAdjacent    = index >= straightPathCount - 2;
        var endpointAdjacent = isStartAdjacent || isEndAdjacent;
        var cornerStrength   = Math.Clamp((1f - Vector2.Dot(incoming, outgoing)) * 0.5f, 0f, 1f);
        var bisector         = incoming + outgoing;

        if (!isStartAdjacent && !isEndAdjacent && bisector.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return point;

        var travelDirection = isStartAdjacent ?
                                  outgoing :
                                  isEndAdjacent ?
                                      incoming :
                                      Vector2.Normalize(bisector);
        var preferredDirectionBias = isStartAdjacent ?
                                         outgoing :
                                         isEndAdjacent ?
                                             -incoming :
                                             cornerStrength <= WALL_STRAIGHT_PUSH_MAX_CORNER_STRENGTH ?
                                                 travelDirection :
                                                 -travelDirection;

        var scanOrigin = BuildScanOrigin(query, point, previous, next, polyRef, isStartAdjacent, isEndAdjacent);
        polyRef = ResolveScanPolyRef(query, localPolyRefs, polyRef, scanOrigin, WALL_SCAN_ORIGIN_REPROJECT_MAX_DISTANCE, out scanOrigin);

        var sample = SampleScanClearances(query, localPolyRefs, polyRef, scanOrigin, preferredDirectionBias);

        if (isStartAdjacent &&
            ShouldRescanStartAdjacent(sample.AverageClearance, sample.MinClearance, sample.WallPressure))
        {
            var recenteredOrigin = RecenterStartAdjacentScanOrigin(query, point, next, polyRef, outgoing, sample.WallPressure, sample.AverageClearance);
            var rescannedPolyRef = ResolveScanPolyRef(query, localPolyRefs, polyRef, recenteredOrigin, WALL_SCAN_ORIGIN_REPROJECT_MAX_DISTANCE, out recenteredOrigin);
            var rescannedSample  = SampleScanClearances(query, localPolyRefs, rescannedPolyRef, recenteredOrigin, preferredDirectionBias);

            if (rescannedSample.AverageClearance > sample.AverageClearance + 0.05f ||
                rescannedSample.MinClearance     > sample.MinClearance     + 0.01f)
            {
                scanOrigin = recenteredOrigin;
                polyRef    = rescannedPolyRef;
                sample     = rescannedSample;
            }
        }

        var minClearance       = sample.MinClearance;
        var maxClearance       = sample.MaxClearance;
        var totalClearance     = sample.TotalClearance;
        var averageClearance   = sample.AverageClearance;
        var preferredDirection = sample.PreferredDirection;
        var wallPressure       = sample.WallPressure;

        if (minClearance >= WALL_PUSH_TARGET_CLEARANCE || totalClearance <= 0f)
            return point;

        if (TryAdjustNearStraightPosition
            (
                mesh,
                query,
                polyRef,
                localPolyRefs,
                point,
                scanOrigin,
                travelDirection,
                preferredDirection,
                wallPressure,
                cornerStrength,
                endpointAdjacent,
                minClearance,
                maxClearance,
                averageClearance,
                out var straightAdjusted
            ))
            return straightAdjusted;

        if (isStartAdjacent &&
            TryAdjustStartAdjacentByWallPressure
            (
                query,
                polyRef,
                localPolyRefs,
                point,
                scanOrigin,
                outgoing,
                preferredDirection,
                wallPressure,
                minClearance,
                maxClearance,
                averageClearance,
                out var startAdjusted
            ))
            return startAdjusted;

        if (cornerStrength < WALL_PUSH_MIN_CORNER_STRENGTH || wallPressure.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return point;

        wallPressure = Vector2.Normalize(wallPressure);
        var lateralPush = preferredDirection + (wallPressure * 1.35f);

        if (lateralPush.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return point;

        lateralPush = Vector2.Normalize(lateralPush);
        var forwardComponent = Vector2.Dot(lateralPush, outgoing);
        lateralPush -= outgoing * MathF.Max(0f, forwardComponent - WALL_PUSH_FORWARD_REJECTION);

        if (lateralPush.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return point;

        lateralPush = Vector2.Normalize(lateralPush);
        var asymmetry = (maxClearance - minClearance) / MathF.Max(maxClearance, 0.001f);

        if (asymmetry < WALL_PUSH_MIN_ASYMMETRY)
            return point;

        var wallPressureMagnitude = WALL_SCAN_RADIUS - averageClearance;

        if (wallPressureMagnitude < WALL_PUSH_MIN_WALL_PRESSURE)
            return point;

        var clearanceAlongPush     = MeasureRaycastClearance(query, localPolyRefs, polyRef, scanOrigin, lateralPush, WALL_SCAN_RADIUS, out _);
        var lateralWidth           = maxClearance + minClearance;
        var dynamicPushScale       = ComputeDynamicPushScale(lateralWidth);
        var dynamicPushMaxDistance = ComputeDynamicPushMaxDistance(lateralWidth);
        var rawPushDistance        = (WALL_PUSH_TARGET_CLEARANCE - minClearance) * Math.Clamp(asymmetry * (0.6f + cornerStrength), 0f, 1.5f);
        var desiredPush            = rawPushDistance    * dynamicPushScale;
        var maxPushByClearance     = clearanceAlongPush * WALL_PUSH_CLEARANCE_FRACTION * dynamicPushScale;
        var pushDistance           = MathF.Min(dynamicPushMaxDistance, MathF.Min(desiredPush, maxPushByClearance));

        if (pushDistance < WALL_PUSH_MIN_DISTANCE)
            return point;

        var candidate = point + new Vector3(lateralPush.X * pushDistance, 0f, lateralPush.Y * pushDistance);
        return ResolveAdjustedPoint(query, localPolyRefs, polyRef, point, candidate, lateralPush);
    }

    private static bool TryAdjustNearStraightPosition
    (
        DtNavMesh      mesh,
        DtNavMeshQuery query,
        long           polyRef,
        long[]         localPolyRefs,
        Vector3        point,
        Vector3        scanOrigin,
        Vector2        travelDirection,
        Vector2        preferredDirection,
        Vector2        wallPressure,
        float          cornerStrength,
        bool           endpointAdjacent,
        float          minClearance,
        float          maxClearance,
        float          averageClearance,
        out Vector3    adjustedPoint
    )
    {
        adjustedPoint = point;

        if (cornerStrength > WALL_STRAIGHT_PUSH_MAX_CORNER_STRENGTH || travelDirection.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return false;

        var pathDirection        = Vector2.Normalize(travelDirection);
        var rightNormal          = new Vector2(-pathDirection.Y, pathDirection.X);
        var leftNormal           = -rightNormal;
        var straightScanOrigin   = scanOrigin;
        var leftClearance        = MeasureRaycastClearance(query, localPolyRefs, polyRef, straightScanOrigin, leftNormal,  WALL_SCAN_RADIUS, out _);
        var rightClearance       = MeasureRaycastClearance(query, localPolyRefs, polyRef, straightScanOrigin, rightNormal, WALL_SCAN_RADIUS, out _);
        var lateralPreference    = rightClearance >= leftClearance ? rightNormal : leftNormal;
        var hasInteriorDirection = TryBuildInteriorDirection(mesh, localPolyRefs, point, straightScanOrigin, pathDirection, lateralPreference, out var interiorDirection);

        if (ShouldRescanNearStraight(leftClearance, rightClearance, averageClearance))
        {
            var pressureBias = BuildPathLateralDirection(wallPressure, pathDirection, lateralPreference);
            var rescanBias = hasInteriorDirection ?
                                 interiorDirection :
                                 pressureBias.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ ?
                                     pressureBias :
                                     lateralPreference;
            var rescannedOrigin         = RecenterNearStraightScanOrigin(straightScanOrigin, pathDirection, rescanBias, averageClearance);
            var rescannedPolyRef        = ResolveScanPolyRef(query, localPolyRefs, polyRef, rescannedOrigin, WALL_SCAN_ORIGIN_REPROJECT_MAX_DISTANCE, out rescannedOrigin);
            var rescannedLeftClearance  = MeasureRaycastClearance(query, localPolyRefs, rescannedPolyRef, rescannedOrigin, leftNormal,  WALL_SCAN_RADIUS, out _);
            var rescannedRightClearance = MeasureRaycastClearance(query, localPolyRefs, rescannedPolyRef, rescannedOrigin, rightNormal, WALL_SCAN_RADIUS, out _);

            if (rescannedLeftClearance + rescannedRightClearance > leftClearance + rightClearance + WALL_STRAIGHT_RESCAN_IMPROVEMENT_THRESHOLD ||
                MathF.Min(rescannedLeftClearance, rescannedRightClearance) > MathF.Min(leftClearance, rightClearance) + WALL_STRAIGHT_RESCAN_MIN_CLEARANCE_IMPROVEMENT_THRESHOLD)
            {
                straightScanOrigin   = rescannedOrigin;
                polyRef              = rescannedPolyRef;
                leftClearance        = rescannedLeftClearance;
                rightClearance       = rescannedRightClearance;
                lateralPreference    = rightClearance >= leftClearance ? rightNormal : leftNormal;
                hasInteriorDirection = TryBuildInteriorDirection(mesh, localPolyRefs, point, straightScanOrigin, pathDirection, lateralPreference, out interiorDirection);

                var rescannedSample = SampleScanClearances(query, localPolyRefs, polyRef, straightScanOrigin, hasInteriorDirection ? interiorDirection : lateralPreference);
                minClearance       = rescannedSample.MinClearance;
                maxClearance       = rescannedSample.MaxClearance;
                averageClearance   = rescannedSample.AverageClearance;
                preferredDirection = rescannedSample.PreferredDirection;
                wallPressure       = rescannedSample.WallPressure;
            }
        }

        var sideTotal = leftClearance + rightClearance;

        if (sideTotal <= WALL_SCAN_MIN_VECTOR_SQ)
            return false;

        var sideBalance         = rightClearance - leftClearance;
        var sideBalanceDistance = MathF.Abs(sideBalance);
        var sideBalanceRatio    = sideBalanceDistance / sideTotal;
        var minBalanceDistance = endpointAdjacent ?
                                     WALL_STRAIGHT_PUSH_MIN_BALANCE_DISTANCE * WALL_ENDPOINT_ADJACENT_BALANCE_DISTANCE_SCALE :
                                     WALL_STRAIGHT_PUSH_MIN_BALANCE_DISTANCE;
        var minBalanceRatio = endpointAdjacent ?
                                  WALL_STRAIGHT_PUSH_MIN_BALANCE_RATIO * WALL_ENDPOINT_ADJACENT_BALANCE_RATIO_SCALE :
                                  WALL_STRAIGHT_PUSH_MIN_BALANCE_RATIO;
        var nearClearance    = MathF.Min(leftClearance, rightClearance);
        var farClearance     = MathF.Max(leftClearance, rightClearance);
        var lateralDirection = sideBalance > 0f ? rightNormal : leftNormal;
        var balancedEnough   = sideBalanceDistance >= minBalanceDistance && sideBalanceRatio >= minBalanceRatio;

        if (!balancedEnough)
        {
            var lowClearanceCase =
                averageClearance             < WALL_STRAIGHT_LOW_CLEARANCE_AVG_THRESHOLD &&
                minClearance                 < WALL_STRAIGHT_LOW_CLEARANCE_MIN_THRESHOLD &&
                farClearance - nearClearance >= WALL_STRAIGHT_LOW_CLEARANCE_MIN_SIDE_GAP;

            if (!lowClearanceCase)
                return false;
        }

        var pushDirection = lateralDirection;

        if (hasInteriorDirection)
            pushDirection += interiorDirection * WALL_STRAIGHT_INTERIOR_PUSH_SCALE;

        var preferredLateral = BuildPathLateralDirection(preferredDirection, pathDirection, lateralDirection);

        if (preferredLateral.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ)
            pushDirection += preferredLateral * WALL_STRAIGHT_PREFERRED_PUSH_SCALE;

        var pressureLateral = BuildPathLateralDirection(wallPressure, pathDirection, lateralDirection);

        if (pressureLateral.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ)
            pushDirection += pressureLateral * WALL_STRAIGHT_PRESSURE_PUSH_SCALE;

        if (pushDirection.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            pushDirection = lateralDirection;

        pushDirection = Vector2.Normalize(pushDirection);
        var lateralWidth           = sideTotal;
        var dynamicPushScale       = ComputeDynamicPushScale(lateralWidth);
        var dynamicPushMaxDistance = ComputeDynamicPushMaxDistance(lateralWidth);
        var rawPushDistance        = MathF.Max(sideBalanceDistance * 0.5f, WALL_PUSH_TARGET_CLEARANCE - nearClearance);

        if (!balancedEnough)
            rawPushDistance = MathF.Max(rawPushDistance * WALL_STRAIGHT_LOW_CLEARANCE_PUSH_SCALE, WALL_PUSH_TARGET_CLEARANCE - nearClearance);

        var desiredPush        = rawPushDistance * dynamicPushScale;
        var maxPushByClearance = farClearance    * WALL_PUSH_CLEARANCE_FRACTION * dynamicPushScale;
        var pushDistance       = MathF.Min(dynamicPushMaxDistance, MathF.Min(desiredPush, maxPushByClearance));

        if (pushDistance < WALL_PUSH_MIN_DISTANCE)
            return false;

        adjustedPoint = point + new Vector3(pushDirection.X * pushDistance, 0f, pushDirection.Y * pushDistance);
        adjustedPoint = ResolveAdjustedPoint(query, localPolyRefs, polyRef, point, adjustedPoint, pushDirection);
        return true;
    }

    private static bool TryAdjustStartAdjacentByWallPressure
    (
        DtNavMeshQuery query,
        long           polyRef,
        long[]         localPolyRefs,
        Vector3        point,
        Vector3        scanOrigin,
        Vector2        outgoing,
        Vector2        preferredDirection,
        Vector2        wallPressure,
        float          minClearance,
        float          maxClearance,
        float          averageClearance,
        out Vector3    adjustedPoint
    )
    {
        adjustedPoint = point;

        if (wallPressure.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return false;

        var pressureEscape    = Vector2.Normalize(wallPressure);
        var escapeDirection   = preferredDirection + (pressureEscape * 1.25f);
        var backwardComponent = Vector2.Dot(escapeDirection, -outgoing);

        if (backwardComponent > 0f)
            escapeDirection += outgoing * backwardComponent;

        if (escapeDirection.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return false;

        escapeDirection = Vector2.Normalize(escapeDirection);
        var clearanceAlongPush = MeasureRaycastClearance(query, localPolyRefs, polyRef, scanOrigin, escapeDirection, WALL_SCAN_RADIUS, out _);

        if (clearanceAlongPush < WALL_PUSH_MIN_DISTANCE)
            return false;

        var pressureMagnitude      = MathF.Max(0f, WALL_SCAN_RADIUS - averageClearance);
        var lateralWidth           = maxClearance + minClearance;
        var dynamicPushScale       = ComputeDynamicPushScale(lateralWidth);
        var dynamicPushMaxDistance = ComputeDynamicPushMaxDistance(lateralWidth);
        var rawPushDistance        = MathF.Max(WALL_PUSH_TARGET_CLEARANCE - minClearance, pressureMagnitude * WALL_START_ADJACENT_PRESSURE_PUSH_SCALE);
        var desiredPush            = rawPushDistance    * dynamicPushScale;
        var maxPushByClearance     = clearanceAlongPush * WALL_PUSH_CLEARANCE_FRACTION * dynamicPushScale;
        var pushDistance           = MathF.Min(dynamicPushMaxDistance, MathF.Min(desiredPush, maxPushByClearance));

        if (pushDistance < WALL_PUSH_MIN_DISTANCE)
            return false;

        adjustedPoint = point + new Vector3(escapeDirection.X * pushDistance, 0f, escapeDirection.Y * pushDistance);
        adjustedPoint = ResolveAdjustedPoint(query, localPolyRefs, polyRef, point, adjustedPoint, escapeDirection);
        return true;
    }

    private static ScanSampleResult SampleScanClearances
    (
        DtNavMeshQuery query,
        long[]         localPolyRefs,
        long           fallbackPolyRef,
        Vector3        scanOrigin,
        Vector2        preferredDirectionBias
    )
    {
        var minClearance            = float.MaxValue;
        var maxClearance            = 0f;
        var totalClearance          = 0f;
        var preferredDirection      = preferredDirectionBias;
        var preferredDirectionScore = float.MinValue;
        var wallPressure            = Vector2.Zero;

        for (var sampleIndex = 0; sampleIndex < WALL_SCAN_DIRECTION_COUNT; ++sampleIndex)
        {
            var angle     = MathF.Tau * sampleIndex / WALL_SCAN_DIRECTION_COUNT;
            var direction = new Vector2(MathF.Cos(angle), MathF.Sin(angle));
            var clearance = MeasureRaycastClearance(query, localPolyRefs, fallbackPolyRef, scanOrigin, direction, WALL_SCAN_RADIUS, out _);

            minClearance   =  MathF.Min(minClearance, clearance);
            maxClearance   =  MathF.Max(maxClearance, clearance);
            totalClearance += clearance;
            wallPressure   -= direction * (WALL_SCAN_RADIUS - clearance);

            var directionScore = clearance + (Vector2.Dot(direction, preferredDirectionBias) * 0.35f);

            if (directionScore > preferredDirectionScore)
            {
                preferredDirectionScore = directionScore;
                preferredDirection      = direction;
            }
        }

        return new(minClearance, maxClearance, totalClearance, totalClearance / WALL_SCAN_DIRECTION_COUNT, preferredDirection, wallPressure);
    }

    private static float MeasureRaycastClearance
    (
        DtNavMeshQuery query,
        long[]         localPolyRefs,
        long           fallbackPolyRef,
        Vector3        start,
        Vector2        direction,
        float          maxDistance,
        out long       bestPolyRef
    )
    {
        bestPolyRef = 0L;

        if (direction.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return 0f;

        direction = Vector2.Normalize(direction);

        var rayDelta      = new Vector3(direction.X * maxDistance, 0f, direction.Y * maxDistance);
        var bestClearance = 0f;
        var hasCandidate  = false;
        var bestRefLocal  = 0L;

        TryMeasure(fallbackPolyRef);

        foreach (var candidateRef in localPolyRefs)
        {
            if (bestClearance >= maxDistance)
                break;

            if (candidateRef != fallbackPolyRef)
                TryMeasure(candidateRef);
        }

        bestPolyRef = bestRefLocal;
        return hasCandidate ? bestClearance : 0f;

        void TryMeasure(long candidateRef)
        {
            if (candidateRef == 0 || !TryProjectToPoly(query, candidateRef, start, out var projection))
                return;

            if (projection.HorizontalDistanceSq > 0.001f * 0.001f || projection.VerticalDistanceAbs > 0.05f)
                return;

            var projectedStart = projection.ProjectedPoint;
            var rayStart       = projectedStart.ToRecast();
            var rayEnd         = (projectedStart + rayDelta).ToRecast();

            Span<long> visited = stackalloc long[64];
            var status = query.Raycast(candidateRef, rayStart, rayEnd, GroundOnlyFilter, out var t, out _, visited, out _, visited.Length);

            while (status.Has(DtStatus.DT_BUFFER_TOO_SMALL) && t < 1f)
            {
                visited = new long[checked(visited.Length * 2)];
                status  = query.Raycast(candidateRef, rayStart, rayEnd, GroundOnlyFilter, out t, out _, visited, out _, visited.Length);
            }

            if (status.Failed())
                return;

            var clearance = t == float.MaxValue ? maxDistance : Math.Clamp(t, 0f, 1f) * maxDistance;

            if (!hasCandidate || clearance > bestClearance)
            {
                bestClearance = clearance;
                bestRefLocal  = candidateRef;
                hasCandidate  = true;
            }
        }
    }

    private static long[] CollectLocalPolyRefs
    (
        DtNavMesh        mesh,
        DtStraightPath[] straightPath,
        int              straightPathCount,
        long[]           corridor,
        int              index
    )
    {
        var uniqueRefs = new HashSet<long>();
        var refs       = new List<long>();

        void TryAdd(long candidateRef)
        {
            if (candidateRef == 0 || !uniqueRefs.Add(candidateRef))
                return;

            refs.Add(candidateRef);
        }

        void TryAddNeighbours(long sourceRef)
        {
            if (sourceRef == 0 || mesh.GetTileAndPolyByRef(sourceRef, out var tile, out var poly).Failed() || tile == null)
                return;

            for (var linkIndex = poly.firstLink; linkIndex != DtDetour.DT_NULL_LINK; linkIndex = tile.links[linkIndex].next)
            {
                var neighbourRef = tile.links[linkIndex].refs;

                if (neighbourRef == 0)
                    continue;

                if (mesh.GetTileAndPolyByRef(neighbourRef, out var neighbourTile, out var neighbourPoly).Failed())
                    continue;

                if (neighbourPoly.GetPolyType() == DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION)
                    continue;

                if (!GroundOnlyFilter.PassFilter(neighbourRef, neighbourTile, neighbourPoly))
                    continue;

                TryAdd(neighbourRef);
            }
        }

        var cornerRef = ResolveStraightPathPolyRef(straightPath, corridor, index);
        TryAdd(cornerRef);

        if (index > 0)
            TryAdd(ResolveStraightPathPolyRef(straightPath, corridor, index - 1));

        if (index + 1 < straightPathCount)
            TryAdd(ResolveStraightPathPolyRef(straightPath, corridor, index + 1));

        var corridorIndex = Array.IndexOf(corridor, cornerRef);

        if (corridorIndex >= 0)
        {
            if (corridorIndex > 0)
                TryAdd(corridor[corridorIndex - 1]);

            if (corridorIndex + 1 < corridor.Length)
                TryAdd(corridor[corridorIndex + 1]);
        }

        foreach (var candidateRef in refs.ToArray())
            TryAddNeighbours(candidateRef);

        return [.. refs];
    }

    private static Vector3 BuildScanOrigin
    (
        DtNavMeshQuery query,
        Vector3        point,
        Vector3        previous,
        Vector3        next,
        long           polyRef,
        bool           isStartAdjacent,
        bool           isEndAdjacent
    )
    {
        var delta = isStartAdjacent ?
                        new Vector2(next.X - point.X, next.Z - point.Z) :
                        isEndAdjacent ?
                            new Vector2(previous.X                   - point.X, previous.Z                   - point.Z) :
                            new Vector2((previous.X + next.X) * 0.5f - point.X, (previous.Z + next.Z) * 0.5f - point.Z);
        var lengthSq = delta.LengthSquared();

        if (lengthSq <= WALL_SCAN_MIN_VECTOR_SQ)
            return point;

        var length           = MathF.Sqrt(lengthSq);
        var endpointAdjacent = isStartAdjacent || isEndAdjacent;
        var insetScale       = isStartAdjacent ? WALL_STARTPOINT_SCAN_ORIGIN_SCALE : endpointAdjacent ? WALL_ENDPOINT_ADJACENT_SCAN_ORIGIN_SCALE : 0.35f;
        var insetMin         = isStartAdjacent ? WALL_STARTPOINT_SCAN_ORIGIN_MIN : WALL_SCAN_ORIGIN_INSET_MIN;
        var insetMax         = isStartAdjacent ? WALL_STARTPOINT_SCAN_ORIGIN_MAX : endpointAdjacent ? WALL_ENDPOINT_ADJACENT_SCAN_ORIGIN_MAX : WALL_SCAN_ORIGIN_INSET_MAX;
        var inset            = Math.Clamp(length * insetScale, insetMin, insetMax);
        var insetFactor      = MathF.Min(1f, inset / length);
        var origin           = point + new Vector3(delta.X * insetFactor, 0f, delta.Y * insetFactor);

        if (query.GetPolyHeight(polyRef, origin.ToRecast(), out var height).Succeeded())
            origin.Y = height;

        return origin;
    }

    private static long ResolveScanPolyRef
    (
        DtNavMeshQuery query,
        long[]         localPolyRefs,
        long           fallbackPolyRef,
        Vector3        preferredPosition,
        float          maxHorizontalDistance,
        out Vector3    projectedPosition
    )
    {
        projectedPosition = preferredPosition;
        LocalPolyProjection? bestProjection = null;
        var maxDistSq = maxHorizontalDistance * maxHorizontalDistance;

        foreach (var candidateRef in localPolyRefs)
        {
            if (!TryProjectToPoly(query, candidateRef, preferredPosition, out var candidateProjection))
                continue;

            if (candidateProjection.HorizontalDistanceSq > maxDistSq)
                continue;

            if (bestProjection == null || IsBetterLocalProjection(candidateProjection, bestProjection.Value, fallbackPolyRef))
                bestProjection = candidateProjection;
        }

        if (bestProjection is not { } best)
            return fallbackPolyRef;

        projectedPosition = best.ProjectedPoint;
        return best.PolyRef;
    }

    private static Vector3 ResolveAdjustedPoint
    (
        DtNavMeshQuery query,
        long[]         localPolyRefs,
        long           preferredPolyRef,
        Vector3        originalPoint,
        Vector3        candidate,
        Vector2        pushDirection
    )
    {
        var maxReprojSq = WALL_ADJUSTED_POINT_REPROJECT_MAX_DISTANCE * WALL_ADJUSTED_POINT_REPROJECT_MAX_DISTANCE;

        if (query.GetPolyHeight(preferredPolyRef, candidate.ToRecast(), out var height).Succeeded())
        {
            var directCandidate = candidate with { Y = height };

            if (pushDirection.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
                return directCandidate;

            var normalizedPush = Vector2.Normalize(pushDirection);
            var directDelta    = new Vector2(directCandidate.X - originalPoint.X, directCandidate.Z - originalPoint.Z);
            var directProgress = Vector2.Dot(directDelta, normalizedPush);

            LocalPolyProjection? directBest = null;

            foreach (var candidateRef in localPolyRefs)
            {
                if (!TryProjectToPoly(query, candidateRef, candidate, out var projection))
                    continue;

                if (projection.HorizontalDistanceSq > maxReprojSq)
                    continue;

                if (directBest == null || IsBetterAdjustedProjection(projection, directBest.Value, preferredPolyRef, originalPoint, normalizedPush))
                    directBest = projection;
            }

            if (directBest is not { } best)
                return directCandidate;

            var projectedDelta    = new Vector2(best.ProjectedPoint.X - originalPoint.X, best.ProjectedPoint.Z - originalPoint.Z);
            var projectedProgress = Vector2.Dot(projectedDelta, normalizedPush);
            return projectedProgress > directProgress + WALL_ADJUSTED_POINT_DIRECT_ACCEPT_PROGRESS_EPSILON ?
                       best.ProjectedPoint :
                       directCandidate;
        }

        LocalPolyProjection? bestFallback = null;

        foreach (var candidateRef in localPolyRefs)
        {
            if (!TryProjectToPoly(query, candidateRef, candidate, out var projection))
                continue;

            if (projection.HorizontalDistanceSq > maxReprojSq)
                continue;

            if (bestFallback == null || IsBetterAdjustedProjection(projection, bestFallback.Value, preferredPolyRef, originalPoint, pushDirection))
                bestFallback = projection;
        }

        return bestFallback?.ProjectedPoint ?? candidate;
    }

    private static bool TryProjectToPoly
    (
        DtNavMeshQuery          query,
        long                    polyRef,
        Vector3                 position,
        out LocalPolyProjection projection
    )
    {
        if (query.ClosestPointOnPoly(polyRef, position.ToRecast(), out var closest, out var isOverPoly).Succeeded())
        {
            var projectedPoint = closest.ToSystem();
            var dx             = projectedPoint.X - position.X;
            var dz             = projectedPoint.Z - position.Z;
            projection = new(polyRef, projectedPoint, isOverPoly, (dx * dx) + (dz * dz), MathF.Abs(projectedPoint.Y - position.Y));
            return true;
        }

        projection = default;
        return false;
    }

    private static bool IsBetterLocalProjection
    (
        LocalPolyProjection candidate,
        LocalPolyProjection currentBest,
        long                fallbackPolyRef
    )
    {
        if (candidate.IsOverPoly != currentBest.IsOverPoly)
            return candidate.IsOverPoly;

        if (MathF.Abs(candidate.HorizontalDistanceSq - currentBest.HorizontalDistanceSq) > 0.0001f)
            return candidate.HorizontalDistanceSq < currentBest.HorizontalDistanceSq;

        if (MathF.Abs(candidate.VerticalDistanceAbs - currentBest.VerticalDistanceAbs) > 0.0001f)
            return candidate.VerticalDistanceAbs < currentBest.VerticalDistanceAbs;

        if (candidate.PolyRef == fallbackPolyRef && currentBest.PolyRef != fallbackPolyRef)
            return true;

        return candidate.PolyRef < currentBest.PolyRef;
    }

    private static bool IsBetterAdjustedProjection
    (
        LocalPolyProjection candidate,
        LocalPolyProjection currentBest,
        long                fallbackPolyRef,
        Vector3             originalPoint,
        Vector2             pushDirection
    )
    {
        if (candidate.IsOverPoly != currentBest.IsOverPoly)
            return candidate.IsOverPoly;

        if (pushDirection.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ)
        {
            pushDirection = Vector2.Normalize(pushDirection);
            var candidateDelta    = new Vector2(candidate.ProjectedPoint.X   - originalPoint.X, candidate.ProjectedPoint.Z   - originalPoint.Z);
            var currentDelta      = new Vector2(currentBest.ProjectedPoint.X - originalPoint.X, currentBest.ProjectedPoint.Z - originalPoint.Z);
            var candidateProgress = Vector2.Dot(candidateDelta, pushDirection);
            var currentProgress   = Vector2.Dot(currentDelta,   pushDirection);

            if (MathF.Abs(candidateProgress - currentProgress) > 0.02f)
                return candidateProgress > currentProgress;

            var candidateOffAxis = candidateDelta - (pushDirection * candidateProgress);
            var currentOffAxis   = currentDelta   - (pushDirection * currentProgress);

            if (MathF.Abs(candidateOffAxis.LengthSquared() - currentOffAxis.LengthSquared()) > 0.0001f)
                return candidateOffAxis.LengthSquared() < currentOffAxis.LengthSquared();
        }

        if (MathF.Abs(candidate.HorizontalDistanceSq - currentBest.HorizontalDistanceSq) > 0.0001f)
            return candidate.HorizontalDistanceSq < currentBest.HorizontalDistanceSq;

        if (MathF.Abs(candidate.VerticalDistanceAbs - currentBest.VerticalDistanceAbs) > 0.0001f)
            return candidate.VerticalDistanceAbs < currentBest.VerticalDistanceAbs;

        if (candidate.PolyRef == fallbackPolyRef && currentBest.PolyRef != fallbackPolyRef)
            return true;

        return candidate.PolyRef < currentBest.PolyRef;
    }

    private static bool ShouldRescanStartAdjacent
    (
        float   averageClearance,
        float   minClearance,
        Vector2 wallPressure
    ) =>
        averageClearance             < WALL_START_ADJACENT_RESCAN_AVG_CLEARANCE_THRESHOLD &&
        minClearance                 <= 0.01f                                             &&
        wallPressure.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ;

    private static bool ShouldRescanNearStraight
    (
        float leftClearance,
        float rightClearance,
        float averageClearance
    )
    {
        if (leftClearance + rightClearance <= WALL_SCAN_MIN_VECTOR_SQ)
            return true;

        var nearClearance = MathF.Min(leftClearance, rightClearance);
        var farClearance  = MathF.Max(leftClearance, rightClearance);

        if (nearClearance <= WALL_STRAIGHT_RESCAN_ONE_SIDE_COLLAPSE_THRESHOLD &&
            farClearance  >= WALL_STRAIGHT_RESCAN_ONE_SIDE_OPEN_THRESHOLD)
            return true;

        if (nearClearance                <= WALL_STRAIGHT_RESCAN_EDGE_MIN_CLEARANCE_THRESHOLD &&
            farClearance - nearClearance >= WALL_STRAIGHT_RESCAN_EDGE_IMBALANCE_THRESHOLD)
            return true;

        return averageClearance < WALL_STRAIGHT_RESCAN_AVG_CLEARANCE_THRESHOLD;
    }

    private static Vector3 RecenterStartAdjacentScanOrigin
    (
        DtNavMeshQuery query,
        Vector3        point,
        Vector3        next,
        long           polyRef,
        Vector2        outgoing,
        Vector2        wallPressure,
        float          averageClearance
    )
    {
        var forwardDistance = Vector3.Distance(point, next);
        var forwardInset = Math.Clamp
        (
            forwardDistance * WALL_START_ADJACENT_RESCAN_FORWARD_SCALE,
            WALL_START_ADJACENT_RESCAN_FORWARD_MIN,
            WALL_START_ADJACENT_RESCAN_FORWARD_MAX
        );

        var lateralEscape = Vector2.Normalize(wallPressure);
        lateralEscape -= outgoing * Vector2.Dot(lateralEscape, outgoing);
        lateralEscape =  lateralEscape.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ ? Vector2.Normalize(lateralEscape) : Vector2.Zero;

        var lateralInset = Math.Clamp
        (
            MathF.Max(0f, WALL_SCAN_RADIUS - averageClearance) * WALL_START_ADJACENT_RESCAN_LATERAL_SCALE,
            WALL_START_ADJACENT_RESCAN_LATERAL_MIN,
            WALL_START_ADJACENT_RESCAN_LATERAL_MAX
        );

        var origin = point                                                                           +
                     new Vector3(outgoing.X      * forwardInset, 0f, outgoing.Y      * forwardInset) +
                     new Vector3(lateralEscape.X * lateralInset, 0f, lateralEscape.Y * lateralInset);

        if (query.GetPolyHeight(polyRef, origin.ToRecast(), out var height).Succeeded())
            origin.Y = height;

        return origin;
    }

    private static Vector3 RecenterNearStraightScanOrigin
    (
        Vector3 scanOrigin,
        Vector2 pathDirection,
        Vector2 lateralBias,
        float   averageClearance
    )
    {
        var lateralEscape = BuildPathLateralDirection(lateralBias, pathDirection, Vector2.Zero);
        var lateralInset = Math.Clamp
        (
            MathF.Max(0f, WALL_SCAN_RADIUS - averageClearance) * WALL_STRAIGHT_RESCAN_LATERAL_SCALE,
            WALL_STRAIGHT_RESCAN_LATERAL_MIN,
            WALL_STRAIGHT_RESCAN_LATERAL_MAX
        );

        return scanOrigin                                                                                    +
               new Vector3(pathDirection.X * WALL_STRAIGHT_RESCAN_FORWARD_DISTANCE, 0f, pathDirection.Y * WALL_STRAIGHT_RESCAN_FORWARD_DISTANCE) +
               new Vector3(lateralEscape.X * lateralInset,                          0f, lateralEscape.Y * lateralInset);
    }

    private static bool TryBuildInteriorDirection
    (
        DtNavMesh   mesh,
        long[]      localPolyRefs,
        Vector3     point,
        Vector3     scanOrigin,
        Vector2     pathDirection,
        Vector2     preferredSide,
        out Vector2 interiorDirection
    )
    {
        interiorDirection = Vector2.Zero;

        if (pathDirection.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return false;

        var accumulated = Vector2.Zero;
        AccumulateFromOrigin(point,      1.0f);
        AccumulateFromOrigin(scanOrigin, 0.75f);

        if (accumulated.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return false;

        interiorDirection = Vector2.Normalize(accumulated);

        if (preferredSide.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ && Vector2.Dot(interiorDirection, preferredSide) < 0f)
            interiorDirection = preferredSide;

        return true;

        void AccumulateFromOrigin(Vector3 origin, float originWeight)
        {
            foreach (var candidateRef in localPolyRefs)
            {
                if (candidateRef == 0 || !TryGetPolyCenter(mesh, candidateRef, out var center))
                    continue;

                var lateral = BuildPathLateralDirection
                (
                    new Vector2(center.X - origin.X, center.Z - origin.Z),
                    pathDirection,
                    preferredSide
                );

                if (lateral.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
                    continue;

                var distance = Vector2.Distance(new(origin.X, origin.Z), new(center.X, center.Z));
                accumulated += lateral * (originWeight / MathF.Max(0.35f, distance));
            }
        }
    }

    private static bool TryGetPolyCenter
    (
        DtNavMesh   mesh,
        long        polyRef,
        out Vector3 center
    )
    {
        center = Vector3.Zero;

        if (mesh.GetTileAndPolyByRef(polyRef, out var tile, out var poly).Failed() ||
            tile?.data == null ||
            poly.vertCount <= 0)
            return false;

        var verts = tile.data.verts;
        var sum   = Vector3.Zero;

        for (var i = 0; i < poly.vertCount; ++i)
        {
            var vIdx = poly.verts[i] * 3;
            sum.X += verts[vIdx];
            sum.Y += verts[vIdx + 1];
            sum.Z += verts[vIdx + 2];
        }

        center = sum / poly.vertCount;
        return true;
    }

    private static Vector2 BuildPathLateralDirection
    (
        Vector2 direction,
        Vector2 pathDirection,
        Vector2 preferredSide
    )
    {
        if (direction.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ || pathDirection.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return Vector2.Zero;

        var lateral = direction - (pathDirection * Vector2.Dot(direction, pathDirection));

        if (lateral.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return Vector2.Zero;

        lateral = Vector2.Normalize(lateral);

        if (preferredSide.LengthSquared() > WALL_SCAN_MIN_VECTOR_SQ && Vector2.Dot(lateral, preferredSide) < 0f)
            lateral = -lateral;

        return lateral;
    }

    private static float ComputeDynamicPushWidthT
    (
        float lateralWidth
    ) =>
        Math.Clamp
        (
            (lateralWidth - WALL_PUSH_DYNAMIC_WIDTH_NARROW) /
            MathF.Max(0.001f, WALL_PUSH_DYNAMIC_WIDTH_WIDE - WALL_PUSH_DYNAMIC_WIDTH_NARROW),
            0f,
            1f
        );

    private static float ComputeDynamicPushScale
    (
        float lateralWidth
    )
    {
        var widthT = ComputeDynamicPushWidthT(lateralWidth);
        return WALL_PUSH_DYNAMIC_SCALE_MIN + ((WALL_PUSH_DYNAMIC_SCALE_MAX - WALL_PUSH_DYNAMIC_SCALE_MIN) * widthT);
    }

    private static float ComputeDynamicPushMaxDistance
    (
        float lateralWidth
    )
    {
        var widthT = ComputeDynamicPushWidthT(lateralWidth);
        return WALL_PUSH_BASE_MAX_DISTANCE + ((WALL_PUSH_DYNAMIC_MAX_DISTANCE_WIDE - WALL_PUSH_BASE_MAX_DISTANCE) * widthT);
    }

    #endregion

    #region 阶段 3：长直线段贴墙中段推出

    private static List<GroundCorner> ImproveGroundSegmentClearance
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        List<GroundCorner>   corners,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel
    )
    {
        if (corners.Count < 2)
            return corners;

        var result = new List<GroundCorner>(corners.Count) { corners[0] };

        for (var i = 1; i < corners.Count; ++i)
        {
            cancel.ThrowIfCancellationRequested();

            var from = corners[i - 1];
            var to   = corners[i];

            var prevSafe = i < 2 || IsOrdinaryGroundCorner(corners[i - 2]);
            var nextSafe = i + 1 >= corners.Count || IsOrdinaryGroundCorner(corners[i + 1]);

            if (prevSafe &&
                nextSafe &&
                IsOrdinaryGroundCorner(from) &&
                IsOrdinaryGroundCorner(to)   &&
                TryLocateSurface(query, from, out var start) &&
                TryLocateSurface(query, to,   out var end)   &&
                CanWalkTo(mesh, query, start, end))
            {
                AddClearanceWaypoints(mesh, query, start, end, avoidance, result, 0, cancel);
            }

            result.Add(to);
        }

        return result;
    }

    private static void AddClearanceWaypoints
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         start,
        SurfacePoint         end,
        AvoidanceConstraint? avoidance,
        List<GroundCorner>   points,
        int                  depth,
        CancellationToken    cancel
    )
    {
        var delta  = end.Position - start.Position;
        var length = MathF.Sqrt((delta.X * delta.X) + (delta.Z * delta.Z));

        if (depth >= GROUND_SEGMENT_MAX_DEPTH || length < GROUND_SEGMENT_MIN_SPLIT_LENGTH)
            return;

        var intervals   = Math.Min(64, (int)MathF.Ceiling(length / CLEARANCE_SAMPLE_SPACING));
        var worst       = GROUND_SEGMENT_TRIGGER_CLEARANCE;
        var replacement = default(SurfacePoint);
        var startSys    = start.Position.ToSystem();
        var endSys      = end.Position.ToSystem();
        var hasAvoid    = avoidance is { IsActive: true };
        var avoidCenter = hasAvoid ? avoidance!.Value.Center : Vector3.Zero;
        var avoidRadSq  = hasAvoid ? avoidance!.Value.Radius * avoidance.Value.Radius : 0f;

        for (var i = 1; i < intervals; ++i)
        {
            if ((i & 7) == 0)
                cancel.ThrowIfCancellationRequested();

            if (!TraceGround(mesh, query, start, RcVec3f.Lerp(start.Position, end.Position, (float)i / intervals), out var sample))
                continue;

            var status = query.FindDistanceToWall(sample.Poly, sample.Position, GROUND_SEGMENT_CLEARANCE, GroundOnlyFilter, out var clearance, out var wall, out var normal);

            if (status.Failed() || clearance >= worst)
                continue;

            var away = new Vector2(sample.Position.X - wall.X, sample.Position.Z - wall.Z);
            away = away.LengthSquared() > 0.0001f ? Vector2.Normalize(away) : new Vector2(normal.X, normal.Z);

            var sampleSys = sample.Position.ToSystem();
            var maxOffset = GROUND_SEGMENT_MAX_LATERAL_FACTOR * MathF.Min(HorizontalLength(sampleSys - startSys), HorizontalLength(endSys - sampleSys));
            var offset    = MathF.Min(GROUND_SEGMENT_CLEARANCE - clearance, maxOffset);

            if (offset <= 0f)
                continue;

            var candidate = sample.Position + new RcVec3f(away.X * offset, 0f, away.Y * offset);

            if (!TraceGround(mesh, query, sample, candidate, out var shifted))
                continue;

            if (hasAvoid && Vector3.DistanceSquared(shifted.Position.ToSystem(), avoidCenter) < avoidRadSq)
                continue;

            if (!CanWalkTo(mesh, query, start, shifted) || !CanWalkTo(mesh, query, shifted, end))
                continue;

            if (query.FindDistanceToWall(shifted.Poly, shifted.Position, GROUND_SEGMENT_CLEARANCE, GroundOnlyFilter, out var improved, out _, out _).Failed() ||
                improved < clearance + GROUND_SEGMENT_MIN_IMPROVEMENT)
                continue;

            worst       = clearance;
            replacement = shifted;
        }

        if (replacement.Poly == 0)
            return;

        AddClearanceWaypoints(mesh, query, start, replacement, avoidance, points, depth + 1, cancel);
        points.Add(new(replacement.Position.ToSystem(), replacement.Poly, 0, NavmeshArea.Ground));
        AddClearanceWaypoints(mesh, query, replacement, end, avoidance, points, depth + 1, cancel);
    }

    #endregion

    #region 阶段 3：推出后双向拉直简化

    /// <summary>
    ///     将普通地面拐点逐步移离最近边缘，窄走廊内收敛到大致居中。
    /// </summary>
    private static List<GroundCorner> RelaxCornerClearance
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        List<GroundCorner>   corners,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel
    )
    {
        var result = new List<GroundCorner>(corners);

        for (var pass = 0; pass < CORNER_RELAX_MAX_PASSES; ++pass)
        {
            var moved = false;

            for (var i = 1; i < result.Count - 1; ++i)
            {
                cancel.ThrowIfCancellationRequested();

                if (!IsOrdinaryGroundCorner(result[i - 1])                    ||
                    !IsOrdinaryGroundCorner(result[i])                        ||
                    !IsOrdinaryGroundCorner(result[i + 1])                    ||
                    !TryLocateSurface(query, result[i - 1], out var previous) ||
                    !TryLocateSurface(query, result[i],     out var current)  ||
                    !TryLocateSurface(query, result[i + 1], out var next))
                    continue;

                var relaxed = false;

                for (var move = 0; move < CORNER_RELAX_MAX_MOVES; ++move)
                {
                    if (!TryRelaxCornerOnce(mesh, query, previous, current, next, avoidance, out var shifted))
                        break;

                    current = shifted;
                    relaxed = true;
                }

                if (!relaxed)
                    continue;

                result[i] = result[i] with { Position = current.Position.ToSystem(), PolyRef = current.Poly };
                moved     = true;
            }

            if (!moved)
                break;
        }

        return result;
    }

    private static bool TryRelaxCornerOnce
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         previous,
        SurfacePoint         current,
        SurfacePoint         next,
        AvoidanceConstraint? avoidance,
        out SurfacePoint     shifted
    )
    {
        shifted = current;

        if (query.FindDistanceToWall(current.Poly, current.Position, CORNER_RELAX_TARGET_CLEARANCE, GroundOnlyFilter, out var clearance, out var wall, out _).Failed() ||
            clearance >= CORNER_RELAX_TARGET_CLEARANCE - CORNER_RELAX_TOLERANCE)
            return false;

        var away = new Vector2(current.Position.X - wall.X, current.Position.Z - wall.Z);

        // 拐点正好压在边缘上时没有法向，改为朝弯的外侧移动
        if (away.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
        {
            away = new
            (
                current.Position.X - ((previous.Position.X + next.Position.X) * 0.5f),
                current.Position.Z - ((previous.Position.Z + next.Position.Z) * 0.5f)
            );
        }

        if (away.LengthSquared() <= WALL_SCAN_MIN_VECTOR_SQ)
            return false;

        away = Vector2.Normalize(away);

        for (var step = MathF.Min(CORNER_RELAX_TARGET_CLEARANCE - clearance, CORNER_RELAX_MAX_STEP); step >= CORNER_RELAX_MIN_STEP; step *= 0.5f)
        {
            var candidate = current.Position + new RcVec3f(away.X * step, 0f, away.Y * step);

            if (!TraceGround(mesh, query, current, candidate, out var surface) ||
                IsCloserInsideAvoidance(avoidance, current.Position.ToSystem(), surface.Position.ToSystem()))
                continue;

            if (query.FindDistanceToWall(surface.Poly, surface.Position, CORNER_RELAX_TARGET_CLEARANCE, GroundOnlyFilter, out var improved, out _, out _).Failed() ||
                improved < clearance + CORNER_RELAX_MIN_GAIN)
                continue;

            if (!CanWalkBetween(mesh, query, previous, surface) ||
                !CanWalkBetween(mesh, query, surface,  next))
                continue;

            shifted = surface;
            return true;
        }

        return false;
    }

    private static bool IsCloserInsideAvoidance
    (
        AvoidanceConstraint? avoidance,
        Vector3              from,
        Vector3              to
    )
    {
        if (avoidance is not { IsActive: true } avoid)
            return false;

        var distSq = Vector3.DistanceSquared(to, avoid.Center);
        return distSq < avoid.Radius * avoid.Radius &&
               distSq < Vector3.DistanceSquared(from, avoid.Center);
    }

    private static List<GroundCorner> SimplifyGroundCorners
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        List<GroundCorner>   corners,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel
    )
    {
        if (corners.Count < 3)
            return corners;

        var forward = SimplifyGroundCornersPass(mesh, query, corners, avoidance, cancel);

        if (forward.Count < 3)
            return forward;

        var reversed = new List<GroundCorner>(forward.Count);

        for (var i = forward.Count - 1; i >= 0; --i)
            reversed.Add(forward[i]);

        var backward = SimplifyGroundCornersPass(mesh, query, reversed, avoidance, cancel);
        backward.Reverse();
        return backward;
    }

    private static List<GroundCorner> SimplifyGroundCornersPass
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        List<GroundCorner>   corners,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel
    )
    {
        if (corners.Count < 3)
            return corners;

        var result      = new List<GroundCorner>(corners.Count);
        var hasAvoid    = avoidance is { IsActive: true };
        var avoidCenter = hasAvoid ? avoidance!.Value.Center : Vector3.Zero;
        var avoidRadius = hasAvoid ? avoidance!.Value.Radius : 0f;

        for (var i = 0; i < corners.Count;)
        {
            cancel.ThrowIfCancellationRequested();

            if (!IsOrdinarySurfaceCorner(corners[i]))
            {
                result.Add(corners[i]);
                i++;
                continue;
            }

            var runStart = i;
            var runArea  = corners[i].Area;

            while (i < corners.Count && IsOrdinarySurfaceCorner(corners[i]) && corners[i].Area == runArea)
                i++;

            var runEnd = i - 1;
            var runLen = runEnd - runStart + 1;
            var filter = GetSurfaceFilter(runArea);

            if (runLen < 3)
            {
                for (var k = runStart; k <= runEnd; ++k)
                    result.Add(corners[k]);

                continue;
            }

            var hasSurf         = new bool[runLen];
            var surfs           = new SurfacePoint[runLen];
            var legMinClearance = new float[runLen - 1];
            var legMinAvoidDist = hasAvoid ? new float[runLen - 1] : [];

            for (var k = 0; k < runLen; ++k)
                hasSurf[k] = TryLocateSurface(query, corners[runStart + k], filter, out surfs[k]);

            for (var k = 0; k < runLen - 1; ++k)
            {
                legMinClearance[k] = hasSurf[k] && hasSurf[k + 1] ?
                                         SampleSegmentMinClearance(mesh, query, surfs[k], surfs[k + 1], runArea, filter, SIMPLIFY_CLEARANCE_PROBE_RADIUS, cancel) :
                                         0f;

                if (hasAvoid)
                    legMinAvoidDist[k] = DistancePointToSegment3D(avoidCenter, corners[runStart + k].Position, corners[runStart + k + 1].Position);
            }

            result.Add(corners[runStart]);

            for (var anchor = 0; anchor < runLen - 1;)
            {
                cancel.ThrowIfCancellationRequested();

                var next = anchor + 1;

                for (var target = Math.Min(anchor + SIMPLIFY_MAX_LOOKAHEAD, runLen - 1); target >= anchor + 2; --target)
                {
                    if (!hasSurf[anchor] || !hasSurf[target])
                        continue;

                    if (!CanWalkBetween(mesh, query, surfs[anchor], surfs[target], runArea, filter))
                        continue;

                    var minOrigY = float.MaxValue;
                    var maxOrigY = float.MinValue;

                    for (var k = anchor; k <= target; ++k)
                    {
                        var y = corners[runStart + k].Position.Y;
                        minOrigY = MathF.Min(minOrigY, y);
                        maxOrigY = MathF.Max(maxOrigY, y);
                    }

                    if (!HasSmoothHeightProfile(mesh, query, surfs[anchor], surfs[target], runArea, filter, minOrigY, maxOrigY, cancel))
                        continue;

                    if (hasAvoid)
                    {
                        var shortcutAvoidDist = DistancePointToSegment3D(avoidCenter, corners[runStart + anchor].Position, corners[runStart + target].Position);
                        var origMinAvoidDist  = float.MaxValue;

                        for (var k = anchor; k < target; ++k)
                            origMinAvoidDist = MathF.Min(origMinAvoidDist, legMinAvoidDist[k]);

                        if (shortcutAvoidDist < avoidRadius && shortcutAvoidDist < origMinAvoidDist - SIMPLIFY_AVOIDANCE_TOLERANCE)
                            continue;
                    }

                    var origMinClearance = float.MaxValue;

                    for (var k = anchor; k < target; ++k)
                        origMinClearance = MathF.Min(origMinClearance, legMinClearance[k]);

                    var shortcutClearance = SampleShortcutMinClearance
                    (
                        mesh,
                        query,
                        surfs[anchor],
                        surfs[target],
                        runArea,
                        filter,
                        corners,
                        runStart + anchor + 1,
                        runStart + target - 1,
                        SIMPLIFY_CLEARANCE_PROBE_RADIUS,
                        cancel
                    );

                    if (shortcutClearance < SIMPLIFY_SAFE_CLEARANCE &&
                        shortcutClearance < origMinClearance - SIMPLIFY_CLEARANCE_TOLERANCE)
                        continue;

                    next = target;
                    break;
                }

                result.Add(corners[runStart + next]);
                anchor = next;
            }
        }

        return result;
    }

    private static bool HasSmoothHeightProfile
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         start,
        SurfacePoint         end,
        NavmeshArea          area,
        DtQueryDefaultFilter filter,
        float                minOrigY,
        float                maxOrigY,
        CancellationToken    cancel
    )
    {
        var delta  = end.Position - start.Position;
        var length = MathF.Sqrt((delta.X * delta.X) + (delta.Z * delta.Z));

        if (length < SIMPLIFY_HEIGHT_SAMPLE_SPACING)
            return true;

        var intervals = Math.Min(64, (int)MathF.Ceiling(length / SIMPLIFY_HEIGHT_SAMPLE_SPACING));

        for (var i = 1; i < intervals; ++i)
        {
            if ((i & 7) == 0)
                cancel.ThrowIfCancellationRequested();

            var t        = (float)i / intervals;
            var expected = RcVec3f.Lerp(start.Position, end.Position, t);

            if (!TraceGround(mesh, query, start, expected, area, filter, out var sample))
                return false;

            if (sample.Position.Y > maxOrigY + SHORTCUT_HEIGHT_ENVELOPE_MARGIN ||
                sample.Position.Y < minOrigY - SHORTCUT_HEIGHT_ENVELOPE_MARGIN)
                return false;
        }

        return true;
    }

    private static float SampleShortcutMinClearance
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         start,
        SurfacePoint         end,
        NavmeshArea          area,
        DtQueryDefaultFilter filter,
        List<GroundCorner>   corners,
        int                  skippedStartIdx,
        int                  skippedEndIdx,
        float                probeRadius,
        CancellationToken    cancel
    )
    {
        var minClearance = SampleSegmentMinClearance(mesh, query, start, end, area, filter, probeRadius, cancel);

        if (minClearance <= 0f)
            return 0f;

        var abX     = end.Position.X - start.Position.X;
        var abZ     = end.Position.Z - start.Position.Z;
        var abLenSq = (abX * abX) + (abZ * abZ);

        if (abLenSq <= 1e-6f)
            return minClearance;

        for (var k = skippedStartIdx; k <= skippedEndIdx; ++k)
        {
            cancel.ThrowIfCancellationRequested();

            var pos       = corners[k].Position;
            var t         = Math.Clamp((((pos.X - start.Position.X) * abX) + ((pos.Z - start.Position.Z) * abZ)) / abLenSq, 0.05f, 0.95f);
            var projected = RcVec3f.Lerp(start.Position, end.Position, t);

            if (!TraceGround(mesh, query, start, projected, area, filter, out var sample))
                return 0f;

            if (query.FindDistanceToWall(sample.Poly, sample.Position, probeRadius, filter, out var clearance, out _, out _).Failed())
                return 0f;

            minClearance = MathF.Min(minClearance, clearance);
        }

        return minClearance;
    }

    private static float SampleSegmentMinClearance
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         start,
        SurfacePoint         end,
        NavmeshArea          area,
        DtQueryDefaultFilter filter,
        float                probeRadius,
        CancellationToken    cancel
    )
    {
        var delta  = end.Position - start.Position;
        var length = MathF.Sqrt((delta.X * delta.X) + (delta.Z * delta.Z));

        if (length < 0.05f)
        {
            return query.FindDistanceToWall(start.Poly, start.Position, probeRadius, filter, out var singleClearance, out _, out _).Succeeded() ?
                       singleClearance :
                       0f;
        }

        var intervals    = Math.Clamp((int)MathF.Ceiling(length / SIMPLIFY_CLEARANCE_SAMPLE_SPACING), 2, 128);
        var minClearance = probeRadius;

        for (var i = 1; i < intervals; ++i)
        {
            if ((i & 7) == 0)
                cancel.ThrowIfCancellationRequested();

            if (!TraceGround(mesh, query, start, RcVec3f.Lerp(start.Position, end.Position, (float)i / intervals), area, filter, out var sample))
                return 0f;

            if (query.FindDistanceToWall(sample.Poly, sample.Position, probeRadius, filter, out var clearance, out _, out _).Failed())
                return 0f;

            minClearance = MathF.Min(minClearance, clearance);
        }

        return minClearance;
    }

    private static float DistancePointToSegment3D
    (
        Vector3 point,
        Vector3 a,
        Vector3 b
    )
    {
        var ab    = b - a;
        var lenSq = ab.LengthSquared();
        var t = lenSq > 1e-6f ?
                    Math.Clamp(Vector3.Dot(point - a, ab) / lenSq, 0f, 1f) :
                    0f;
        return Vector3.Distance(point, a + (ab * t));
    }

    #endregion

    #region 辅助函数

    private static DtQueryDefaultFilter GetSurfaceFilter
    (
        NavmeshArea area
    ) =>
        area == NavmeshArea.Water ?
            WaterOnlyFilter :
            GroundOnlyFilter;

    private static bool IsSurfaceArea
    (
        DtPoly      poly,
        NavmeshArea area
    ) =>
        poly.GetPolyType() == DtPolyTypes.DT_POLYTYPE_GROUND &&
        poly.GetArea()     == (int)area;

    private static bool IsOrdinaryGroundCorner
    (
        GroundCorner corner
    ) =>
        corner.Area == NavmeshArea.Ground &&
        (corner.Flags & DtStraightPathFlags.DT_STRAIGHTPATH_OFFMESH_CONNECTION) == 0;

    private static bool IsOrdinarySurfaceCorner
    (
        GroundCorner corner
    ) =>
        corner.Area is NavmeshArea.Ground or NavmeshArea.Water &&
        (corner.Flags & DtStraightPathFlags.DT_STRAIGHTPATH_OFFMESH_CONNECTION) == 0;

    private static bool TryLocateSurface
    (
        DtNavMeshQuery   query,
        GroundCorner     corner,
        out SurfacePoint point
    ) =>
        TryLocateSurface(query, corner, GroundOnlyFilter, out point);

    private static bool TryLocateSurface
    (
        DtNavMeshQuery       query,
        GroundCorner         corner,
        DtQueryDefaultFilter filter,
        out SurfacePoint     point
    )
    {
        var pos = corner.Position.ToRecast();

        if (corner.PolyRef != 0 &&
            query.ClosestPointOnPoly(corner.PolyRef, pos, out var closest, out _).Succeeded() &&
            CoincidesWithSurface(pos, closest))
        {
            point = new(corner.PolyRef, closest);
            return true;
        }

        var status = query.FindNearestPoly(pos, new(0.1f, SURFACE_HEIGHT_TOLERANCE, 0.1f), filter, out var poly, out var nearest, out _);
        point = new(poly, nearest);
        return status.Succeeded() && poly != 0 && CoincidesWithSurface(pos, nearest);
    }

    private static bool CoincidesWithSurface
    (
        RcVec3f position,
        RcVec3f surface
    ) =>
        MathF.Abs(position.X - surface.X) <= 0.001f &&
        MathF.Abs(position.Z - surface.Z) <= 0.001f &&
        MathF.Abs(position.Y - surface.Y) <= SURFACE_HEIGHT_TOLERANCE;

    private static bool TraceGround
    (
        DtNavMesh        mesh,
        DtNavMeshQuery   query,
        SurfacePoint     start,
        RcVec3f          destination,
        out SurfacePoint end
    ) =>
        TraceGround(mesh, query, start, destination, NavmeshArea.Ground, GroundOnlyFilter, out end);

    private static bool TraceGround
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         start,
        RcVec3f              destination,
        NavmeshArea          area,
        DtQueryDefaultFilter filter,
        out SurfacePoint     end
    )
    {
        end = default;
        Span<long> visited = stackalloc long[256];
        var status = query.Raycast(start.Poly, start.Position, destination, filter, out var t, out _, visited, out var count, visited.Length);

        if (status.Failed() || status.Has(DtStatus.DT_BUFFER_TOO_SMALL) || t < 1f || count == 0)
            return false;

        for (var i = 0; i < count; ++i)
        {
            mesh.GetTileAndPolyByRefUnsafe(visited[i], out _, out var visitedPoly);

            if (!IsSurfaceArea(visitedPoly, area))
                return false;
        }

        var poly = visited[count - 1];

        if (query.GetPolyHeight(poly, destination, out var y).Succeeded())
        {
            destination.Y = y;
            end = new(poly, destination);
            return true;
        }

        if (query.ClosestPointOnPoly(poly, destination, out var closest, out _).Succeeded() &&
            MathF.Abs(closest.X - destination.X) <= 0.01f                                 &&
            MathF.Abs(closest.Z - destination.Z) <= 0.01f)
        {
            destination.Y = closest.Y;
            end = new(poly, destination);
            return true;
        }

        return false;
    }

    private static bool CanWalkBetween
    (
        DtNavMesh      mesh,
        DtNavMeshQuery query,
        SurfacePoint   a,
        SurfacePoint   b
    ) =>
        CanWalkBetween(mesh, query, a, b, NavmeshArea.Ground, GroundOnlyFilter);

    private static bool CanWalkBetween
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         a,
        SurfacePoint         b,
        NavmeshArea          area,
        DtQueryDefaultFilter filter
    ) =>
        CanWalkTo(mesh, query, a, b, area, filter) ||
        CanWalkTo(mesh, query, b, a, area, filter);

    private static bool CanWalkTo
    (
        DtNavMesh      mesh,
        DtNavMeshQuery query,
        SurfacePoint   start,
        SurfacePoint   end
    ) =>
        CanWalkTo(mesh, query, start, end, NavmeshArea.Ground, GroundOnlyFilter);

    private static bool CanWalkTo
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        SurfacePoint         start,
        SurfacePoint         end,
        NavmeshArea          area,
        DtQueryDefaultFilter filter
    )
    {
        if (!TraceGround(mesh, query, start, end.Position, area, filter, out var reached) ||
            MathF.Abs(reached.Position.Y - end.Position.Y) > SURFACE_HEIGHT_TOLERANCE)
            return false;

        if (reached.Poly == end.Poly)
            return true;

        mesh.GetTileAndPolyByRefUnsafe(reached.Poly, out var tile, out var poly);

        for (var i = poly.firstLink; i != DtDetour.DT_NULL_LINK; i = tile.links[i].next)
            if (tile.links[i].refs == end.Poly)
                return true;

        return false;
    }

    private static long ResolveStraightPathPolyRef
    (
        DtStraightPath[] straightPath,
        long[]           corridor,
        int              index
    )
    {
        var polyRef = straightPath[index].refs;

        if (polyRef != 0)
            return polyRef;

        if (index > 0 && straightPath[index - 1].refs != 0)
            return straightPath[index - 1].refs;

        if (index + 1 < straightPath.Length && straightPath[index + 1].refs != 0)
            return straightPath[index + 1].refs;

        if (corridor.Length == 0)
            return 0;

        return corridor[Math.Clamp(index, 0, corridor.Length - 1)];
    }

    private static NavmeshArea ResolveArea
    (
        DtNavMesh mesh,
        long[]    corridor,
        long      polyRef
    )
    {
        var resolvedRef = polyRef != 0 ? polyRef : corridor[^1];
        mesh.GetTileAndPolyByRefUnsafe(resolvedRef, out _, out var poly);
        return (NavmeshArea)poly.GetArea();
    }

    private static NavigationActionKind ResolveStepAction
    (
        DtNavMesh mesh,
        long      polyRef
    )
    {
        if (polyRef == 0)
            return NavigationActionKind.Walk;

        mesh.GetTileAndPolyByRefUnsafe(polyRef, out _, out var poly);
        return (NavmeshArea)poly.GetArea() switch
        {
            NavmeshArea.GeneratedUpwardJump => NavigationActionKind.Jump,
            NavmeshArea.GeneratedDropDown   => NavigationActionKind.Drop,
            NavmeshArea.Teleport            => NavigationActionKind.Teleport,
            NavmeshArea.ClientPath          => NavigationActionKind.ClientPath,
            _                               => NavigationActionKind.Walk
        };
    }

    private static float HorizontalLength
    (
        Vector3 v
    ) =>
        MathF.Sqrt((v.X * v.X) + (v.Z * v.Z));

    private static float MaxLateralOffset
    (
        Vector3 from,
        Vector3 point,
        Vector3 to
    ) =>
        0.45f * MathF.Min(HorizontalLength(point - from), HorizontalLength(to - point));

    #endregion
}
