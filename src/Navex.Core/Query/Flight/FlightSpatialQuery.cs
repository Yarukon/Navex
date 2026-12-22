using System.Numerics;
using System.Runtime.CompilerServices;
using Navex.Core.Data;
using Navex.Core.Data.Flight;
using Navex.Core.Data.Ground;
using Navex.Core.Extensions;

namespace Navex.Core.Query.Flight;

public sealed class FlightSpatialQuery : IFlightSpatialQuery
{
    private const float DOWNWARD_SNAP_PENALTY = 1.5f;

    public Vector3? FindNearestOpenPoint
    (
        FlightNavData data,
        Vector3       point,
        Vector3       halfExtents
    )
    {
        ArgumentNullException.ThrowIfNull(data);
        return FindNearestOpenPoint(data.Volume, point, halfExtents);
    }

    public bool HasLineOfSight
    (
        FlightNavData data,
        Vector3       from,
        Vector3       to
    )
    {
        ArgumentNullException.ThrowIfNull(data);
        return HasLineOfSight(data.Volume, from, to, null);
    }

    public bool IsConnected
    (
        FlightNavData data,
        Vector3       from,
        Vector3       to
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        return data.Graph.TryFindNode(data.Volume, from, out var nodeA) &&
               data.Graph.TryFindNode(data.Volume, to,   out var nodeB) &&
               data.Graph.AreConnected(nodeA, nodeB);
    }

    public bool IsPointInOpenSpace
    (
        FlightNavData data,
        Vector3       point
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        if (!point.IsFinite())
            return false;

        return data.Volume.TryWorldToVoxel(point, out var vx, out var vy, out var vz) &&
               !data.Volume.IsSolidVoxel(vx, vy, vz);
    }

    public Vector3? FindRandomPointAroundSphere
    (
        FlightNavData data,
        Vector3       center,
        float         maxRadius
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        if (!center.IsFinite() ||
            !float.IsFinite(maxRadius))
            return null;

        var radius = MathF.Max(0.1f, maxRadius);
        var volume = data.Volume;
        var graph  = data.Graph;

        var anchor = FindNearestOpenPoint(volume, center, new(5f, 10f, 5f));

        if (anchor is not { } validCenter)
            return null;

        var hasComponent = graph.TryFindNode(volume, validCenter, out var anchorNode);
        var componentID = hasComponent ?
                              graph.Nodes[anchorNode].ComponentId :
                              -1;

        var random = Random.Shared;

        for (var attempt = 0; attempt < 64; ++attempt)
        {
            var u         = (random.NextSingle() * 2f) - 1f;
            var theta     = random.NextSingle()             * MathF.Tau;
            var radial    = MathF.Cbrt(random.NextSingle()) * radius;
            var sinPhi    = MathF.Sqrt(MathF.Max(0f, 1f - (u * u)));
            var offset    = new Vector3(sinPhi * MathF.Cos(theta), u, sinPhi * MathF.Sin(theta)) * radial;
            var candidate = validCenter + offset;

            if (!volume.TryWorldToVoxel(candidate, out var vx, out var vy, out var vz))
                continue;

            if (!IsMatchingOpenVoxel
                (
                    volume,
                    hasComponent ?
                        graph :
                        null,
                    vx,
                    vy,
                    vz,
                    componentID
                ))
                continue;

            return candidate;
        }

        return validCenter;
    }

    public bool IsOpenSky
    (
        FlightNavData data,
        Vector3       point
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        if (!point.IsFinite())
            return false;

        const float OPEN_SKY_START_OFFSET_Y = 2f;
        const float OPEN_SKY_CHECK_HEIGHT   = 24f;

        var volume = data.Volume;
        var start  = point + new Vector3(0f, OPEN_SKY_START_OFFSET_Y, 0f);

        if (!volume.TryWorldToVoxel(start, out var vx, out var startVy, out var vz))
            return false;

        var maxCheckY = MathF.Min(volume.BoundsMax.Y - 0.1f, point.Y + OPEN_SKY_CHECK_HEIGHT);
        var endVy = Math.Clamp
        (
            (int)MathF.Floor((maxCheckY - volume.BoundsMin.Y) * volume.InvLeafCellHeight),
            startVy,
            volume.TotalVoxelsY - 1
        );

        for (var vy = startVy; vy <= endVy; ++vy)
            if (volume.IsSolidVoxel(vx, vy, vz))
                return false;

        return true;
    }

    internal static Vector3? FindNearestOpenPoint
    (
        FlightVolume      volume,
        Vector3           point,
        Vector3           halfExtents,
        CancellationToken cancel       = default,
        DiveLayerData?    surfaceFloor = null
    ) =>
        FindNearestOpenPointCore(volume, null, point, halfExtents, -1, cancel, surfaceFloor);

    internal static Vector3? FindNearestOpenPointInComponent
    (
        FlightVolume      volume,
        FlightGraph       graph,
        Vector3           point,
        Vector3           halfExtents,
        int               requiredComponentId,
        CancellationToken cancel       = default,
        DiveLayerData?    surfaceFloor = null
    ) =>
        FindNearestOpenPointCore(volume, graph, point, halfExtents, requiredComponentId, cancel, surfaceFloor);

    private static Vector3? FindNearestOpenPointCore
    (
        FlightVolume      volume,
        FlightGraph?      graph,
        Vector3           point,
        Vector3           halfExtents,
        int               requiredComponentId,
        CancellationToken cancel,
        DiveLayerData?    surfaceFloor
    )
    {
        if (!point.IsFinite() ||
            !halfExtents.IsFinite())
            return null;

        var floor = surfaceFloor is { HasDiveZones: true } f ?
                        f :
                        null;

        if (volume.TryWorldToVoxel(point, out var cx, out var cy, out var cz) &&
            IsMatchingOpenVoxel(volume, graph, cx, cy, cz, requiredComponentId) &&
            (floor == null || !floor.IsAtOrBelowDiveSurface(point)))
            return point;

        var clampedX = Math.Clamp(point.X, volume.BoundsMin.X, volume.BoundsMax.X);
        var clampedY = Math.Clamp(point.Y, volume.BoundsMin.Y, volume.BoundsMax.Y);
        var clampedZ = Math.Clamp(point.Z, volume.BoundsMin.Z, volume.BoundsMax.Z);
        cx = Math.Clamp((int)MathF.Floor((clampedX - volume.BoundsMin.X) * volume.InvLeafCellSize),   0, volume.TotalVoxelsX - 1);
        cy = Math.Clamp((int)MathF.Floor((clampedY - volume.BoundsMin.Y) * volume.InvLeafCellHeight), 0, volume.TotalVoxelsY - 1);
        cz = Math.Clamp((int)MathF.Floor((clampedZ - volume.BoundsMin.Z) * volume.InvLeafCellSize),   0, volume.TotalVoxelsZ - 1);

        if (IsMatchingOpenVoxel(volume, graph, cx, cy, cz, requiredComponentId))
        {
            var centerCandidate = volume.VoxelToWorldCenter(cx, cy, cz);

            if (floor == null ||
                !floor.IsAtOrBelowDiveSurface(centerCandidate))
                return centerCandidate;
        }

        var maxRx       = Math.Max(0,     (int)MathF.Ceiling(halfExtents.X * volume.InvLeafCellSize));
        var maxRy       = Math.Max(0,     (int)MathF.Ceiling(halfExtents.Y * volume.InvLeafCellHeight));
        var maxRz       = Math.Max(0,     (int)MathF.Ceiling(halfExtents.Z * volume.InvLeafCellSize));
        var maxR        = Math.Max(maxRx, Math.Max(maxRy, maxRz));
        var minCellSize = MathF.Min(volume.LeafCellSize, volume.LeafCellHeight);

        var found     = false;
        var bestScore = float.MaxValue;
        var bestPoint = Vector3.Zero;

        for (var r = 1; r <= maxR; ++r)
        {
            cancel.ThrowIfCancellationRequested();

            if (found &&
                (r - 1) * minCellSize >= bestScore)
                break;

            var minX = Math.Max(0, cx               - Math.Min(r,         maxRx));
            var maxX = Math.Min(volume.TotalVoxelsX - 1, cx + Math.Min(r, maxRx));
            var minY = Math.Max(0, cy               - Math.Min(r,         maxRy));
            var maxY = Math.Min(volume.TotalVoxelsY - 1, cy + Math.Min(r, maxRy));
            var minZ = Math.Max(0, cz               - Math.Min(r,         maxRz));
            var maxZ = Math.Min(volume.TotalVoxelsZ - 1, cz + Math.Min(r, maxRz));

            for (var y = minY; y <= maxY; ++y)
            {
                var onYBorder = Math.Abs(y - cy) == r;

                for (var z = minZ; z <= maxZ; ++z)
                {
                    var onZBorder = Math.Abs(z - cz) == r;

                    if (onYBorder ||
                        onZBorder)
                    {
                        for (var x = minX; x <= maxX; ++x)
                        {
                            if (!IsMatchingOpenVoxel(volume, graph, x, y, z, requiredComponentId))
                                continue;

                            var candidate = volume.VoxelToWorldCenter(x, y, z);

                            if (floor != null &&
                                floor.IsAtOrBelowDiveSurface(candidate))
                                continue;

                            var score = ComputeSnapScore(point, candidate);

                            if (score < bestScore)
                            {
                                bestScore = score;
                                bestPoint = candidate;
                                found     = true;
                            }
                        }
                    }
                    else if (r <= maxRx)
                    {
                        var leftX = cx - r;

                        if (leftX >= minX &&
                            IsMatchingOpenVoxel(volume, graph, leftX, y, z, requiredComponentId))
                        {
                            var candidate = volume.VoxelToWorldCenter(leftX, y, z);

                            if (floor == null ||
                                !floor.IsAtOrBelowDiveSurface(candidate))
                            {
                                var score = ComputeSnapScore(point, candidate);

                                if (score < bestScore)
                                {
                                    bestScore = score;
                                    bestPoint = candidate;
                                    found     = true;
                                }
                            }
                        }

                        var rightX = cx + r;

                        if (rightX <= maxX &&
                            IsMatchingOpenVoxel(volume, graph, rightX, y, z, requiredComponentId))
                        {
                            var candidate = volume.VoxelToWorldCenter(rightX, y, z);

                            if (floor == null ||
                                !floor.IsAtOrBelowDiveSurface(candidate))
                            {
                                var score = ComputeSnapScore(point, candidate);

                                if (score < bestScore)
                                {
                                    bestScore = score;
                                    bestPoint = candidate;
                                    found     = true;
                                }
                            }
                        }
                    }
                }
            }
        }

        return found ?
                   bestPoint :
                   null;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float ComputeSnapScore
    (
        Vector3 origin,
        Vector3 candidate
    )
    {
        var dist = Vector3.Distance(origin, candidate);
        return candidate.Y < origin.Y ?
                   dist + DOWNWARD_SNAP_PENALTY :
                   dist;
    }

    internal static bool CanExitSolidToPoint
    (
        FlightVolume volume,
        Vector3      from,
        Vector3      to
    )
    {
        if (!from.IsFinite() ||
            !to.IsFinite()   ||
            volume.IsSolidWorld(to))
            return false;

        var delta    = to - from;
        var dist     = delta.Length();
        var stepSize = MathF.Min(volume.LeafCellSize, volume.LeafCellHeight) * 0.5f;
        var steps    = Math.Max(1, (int)MathF.Ceiling(dist / stepSize));
        var seenOpen = !volume.IsSolidWorld(from);

        for (var i = 1; i <= steps; ++i)
        {
            var sample = Vector3.Lerp(from, to, i / (float)steps);

            if (!volume.IsSolidWorld(sample))
                seenOpen = true;
            else if (seenOpen)
                return false;
        }

        return seenOpen;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsMatchingOpenVoxel
    (
        FlightVolume volume,
        FlightGraph? graph,
        int          vx,
        int          vy,
        int          vz,
        int          requiredComponentId
    )
    {
        if (volume.IsSolidVoxel(vx, vy, vz))
            return false;

        if (graph == null)
            return true;

        return graph.TryFindNodeAtVoxel(volume, vx, vy, vz, out var nodeIndex) &&
               graph.Nodes[nodeIndex].ComponentId == requiredComponentId;
    }

    internal static bool HasLineOfSight
    (
        FlightVolume         volume,
        Vector3              from,
        Vector3              to,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel       = default,
        DiveLayerData?       surfaceFloor = null
    )
    {
        if (!from.IsFinite() ||
            !to.IsFinite())
            return false;

        if (surfaceFloor is { HasDiveZones: true } floor &&
            !IsAboveDiveSurfaceSegment(from, to, floor))
            return false;

        if (avoidance is { IsActive: true } avoid &&
            SegmentIntersectsSphere(from, to, avoid.Center, avoid.Radius))
            return false;

        if (!volume.TryWorldToVoxel(from, out var vx,   out var vy,   out var vz) ||
            !volume.TryWorldToVoxel(to,   out var endX, out var endY, out var endZ))
            return false;

        if (volume.IsSolidVoxel(vx,   vy,   vz) ||
            volume.IsSolidVoxel(endX, endY, endZ))
            return false;

        if (vx == endX &&
            vy == endY &&
            vz == endZ)
            return true;

        var delta = to - from;
        var sx = MathF.Abs(delta.X) > 1e-12f ?
                     MathF.Sign(delta.X) :
                     0;
        var sy = MathF.Abs(delta.Y) > 1e-12f ?
                     MathF.Sign(delta.Y) :
                     0;
        var sz = MathF.Abs(delta.Z) > 1e-12f ?
                     MathF.Sign(delta.Z) :
                     0;

        if (sx == 0 &&
            sy == 0 &&
            sz == 0)
            return true;
        var invDeltaX = sx != 0 ?
                            1f / delta.X :
                            0f;
        var invDeltaY = sy != 0 ?
                            1f / delta.Y :
                            0f;
        var invDeltaZ = sz != 0 ?
                            1f / delta.Z :
                            0f;

        var cellSize   = volume.LeafCellSize;
        var cellHeight = volume.LeafCellHeight;
        var invDx = sx != 0 ?
                        MathF.Abs(cellSize * invDeltaX) :
                        float.PositiveInfinity;
        var invDy = sy != 0 ?
                        MathF.Abs(cellHeight * invDeltaY) :
                        float.PositiveInfinity;
        var invDz = sz != 0 ?
                        MathF.Abs(cellSize * invDeltaZ) :
                        float.PositiveInfinity;

        var boundsMinX = volume.BoundsMin.X;
        var boundsMinY = volume.BoundsMin.Y;
        var boundsMinZ = volume.BoundsMin.Z;
        var l0Cells    = volume.L0Cells;
        var l1Cells    = volume.L1Cells;
        var l2Bits     = volume.L2Bits;
        var l0CountX   = volume.L0CountX;
        var l0CountZ   = volume.L0CountZ;
        var totalX     = (uint)volume.TotalVoxelsX;
        var totalY     = (uint)volume.TotalVoxelsY;
        var totalZ     = (uint)volume.TotalVoxelsZ;
        var l0SizeX    = FlightVolume.REGION_VOXEL_DIM * cellSize;
        var l0SizeY    = FlightVolume.REGION_VOXEL_DIM * cellHeight;
        var l0SizeZ    = FlightVolume.REGION_VOXEL_DIM * cellSize;
        var l1SizeX    = FlightVolume.BLOCK_DIM        * cellSize;
        var l1SizeY    = FlightVolume.BLOCK_DIM        * cellHeight;
        var l1SizeZ    = FlightVolume.BLOCK_DIM        * cellSize;
        var endL0X     = endX >> FlightVolume.REGION_VOXEL_SHIFT;
        var endL0Y     = endY >> FlightVolume.REGION_VOXEL_SHIFT;
        var endL0Z     = endZ >> FlightVolume.REGION_VOXEL_SHIFT;
        var endG1X     = endX >> FlightVolume.BLOCK_SHIFT;
        var endG1Y     = endY >> FlightVolume.BLOCK_SHIFT;
        var endG1Z     = endZ >> FlightVolume.BLOCK_SHIFT;

        var t              = 0f;
        var ddaInitialized = false;
        var nextTx         = 0f;
        var nextTy         = 0f;
        var nextTz         = 0f;
        var maxOuterSteps  = ((volume.TotalVoxelsX + volume.TotalVoxelsY + volume.TotalVoxelsZ) * 2) + 64;
        var outerSteps     = 0;

        while (t < 1f)
        {
            if (float.IsNaN(t) ||
                ++outerSteps > maxOuterSteps)
                return false;

            if ((outerSteps & 63) == 0)
                cancel.ThrowIfCancellationRequested();
            var l0X   = vx >> FlightVolume.REGION_VOXEL_SHIFT;
            var l0Y   = vy >> FlightVolume.REGION_VOXEL_SHIFT;
            var l0Z   = vz >> FlightVolume.REGION_VOXEL_SHIFT;
            var l0Val = l0Cells[(((l0Y * l0CountZ) + l0Z) * l0CountX) + l0X];

            switch (l0Val)
            {
                case FlightVolume.CELL_SOLID:
                    return false;

                case FlightVolume.CELL_EMPTY:
                {
                    if (l0X == endL0X &&
                        l0Y == endL0Y &&
                        l0Z == endL0Z)
                        return true;

                    t = AdvanceToBlockExit
                    (
                        from,
                        invDeltaX,
                        invDeltaY,
                        invDeltaZ,
                        boundsMinX,
                        boundsMinY,
                        boundsMinZ,
                        l0SizeX,
                        l0SizeY,
                        l0SizeZ,
                        l0X,
                        l0Y,
                        l0Z,
                        sx,
                        sy,
                        sz,
                        t
                    );

                    if (t >= 1f)
                        return true;

                    var nextPos = from + (delta * t);

                    if (!volume.TryWorldToVoxel(nextPos, out vx, out vy, out vz))
                        return false;

                    ddaInitialized = false;
                    continue;
                }
            }

            var l1X     = (vx >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK;
            var l1Y     = (vy >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK;
            var l1Z     = (vz >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK;
            var l1Local = FlightVolume.GetLocalIndex(l1X, l1Y, l1Z);
            var l1Val   = l1Cells[((l0Val - 1) * FlightVolume.BLOCK_CELL_COUNT) + l1Local];
            var g1X     = (l0X * FlightVolume.BLOCK_DIM) + l1X;
            var g1Y     = (l0Y * FlightVolume.BLOCK_DIM) + l1Y;
            var g1Z     = (l0Z * FlightVolume.BLOCK_DIM) + l1Z;

            switch (l1Val)
            {
                case FlightVolume.CELL_SOLID:
                    return false;

                case FlightVolume.CELL_EMPTY:
                {
                    if (g1X == endG1X &&
                        g1Y == endG1Y &&
                        g1Z == endG1Z)
                        return true;

                    t = AdvanceToBlockExit
                    (
                        from,
                        invDeltaX,
                        invDeltaY,
                        invDeltaZ,
                        boundsMinX,
                        boundsMinY,
                        boundsMinZ,
                        l1SizeX,
                        l1SizeY,
                        l1SizeZ,
                        g1X,
                        g1Y,
                        g1Z,
                        sx,
                        sy,
                        sz,
                        t
                    );

                    if (t >= 1f)
                        return true;

                    var nextPos = from + (delta * t);

                    if (!volume.TryWorldToVoxel(nextPos, out vx, out vy, out vz))
                        return false;

                    ddaInitialized = false;
                    continue;
                }
            }

            var wordBase = (l1Val - 1) * FlightVolume.LEAF_WORDS_PER_BRICK;

            if (!ddaInitialized)
            {
                nextTx         = ComputeAxisT(from.X, invDeltaX, boundsMinX, cellSize,   vx, sx);
                nextTy         = ComputeAxisT(from.Y, invDeltaY, boundsMinY, cellHeight, vy, sy);
                nextTz         = ComputeAxisT(from.Z, invDeltaZ, boundsMinZ, cellSize,   vz, sz);
                ddaInitialized = true;
            }

            const int MAX_BLOCK_DDA_STEPS = (FlightVolume.BLOCK_DIM * 3) + 4;
            var       innerSteps          = 0;

            while (true)
            {
                if (++innerSteps > MAX_BLOCK_DDA_STEPS)
                    return false;

                var bitIndex = FlightVolume.GetLocalIndex(vx & FlightVolume.BLOCK_MASK, vy & FlightVolume.BLOCK_MASK, vz & FlightVolume.BLOCK_MASK);

                if ((l2Bits[wordBase + (bitIndex >> 6)] & (1UL << (bitIndex & 63))) != 0UL)
                    return false;

                if (vx == endX &&
                    vy == endY &&
                    vz == endZ)
                    return true;

                if (nextTx <= nextTy &&
                    nextTx <= nextTz)
                {
                    vx     += sx;
                    t      =  nextTx;
                    nextTx += invDx;
                }
                else if (nextTy <= nextTz)
                {
                    vy     += sy;
                    t      =  nextTy;
                    nextTy += invDy;
                }
                else
                {
                    vz     += sz;
                    t      =  nextTz;
                    nextTz += invDz;
                }

                if (t >= 1f)
                    return true;

                if ((uint)vx >= totalX ||
                    (uint)vy >= totalY ||
                    (uint)vz >= totalZ)
                    return false;

                if (vx >> FlightVolume.BLOCK_SHIFT != g1X ||
                    vy >> FlightVolume.BLOCK_SHIFT != g1Y ||
                    vz >> FlightVolume.BLOCK_SHIFT != g1Z)
                    break;
            }
        }

        return true;
    }

    private static bool IsAboveDiveSurfaceSegment
    (
        Vector3       from,
        Vector3       to,
        DiveLayerData floor
    )
    {
        if (floor.IsAtOrBelowDiveSurface(from) ||
            floor.IsAtOrBelowDiveSurface(to))
            return false;

        var step  = MathF.Max(0.5f, floor.CellSize);
        var dist  = Vector3.Distance(from, to);
        var count = Math.Max(1, (int)MathF.Ceiling(dist / step));

        for (var i = 1; i < count; ++i)
        {
            if (floor.IsAtOrBelowDiveSurface(Vector3.Lerp(from, to, i / (float)count)))
                return false;
        }

        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool SegmentIntersectsSphere
    (
        Vector3 a,
        Vector3 b,
        Vector3 center,
        float   radius
    )
    {
        var ab    = b - a;
        var lenSq = ab.LengthSquared();
        var t = lenSq > 1e-6f ?
                    Math.Clamp(Vector3.Dot(center - a, ab) / lenSq, 0f, 1f) :
                    0f;
        var closest = a + (ab * t);
        return Vector3.DistanceSquared(closest, center) < radius * radius;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float AdvanceToBlockExit
    (
        Vector3 from,
        float   invDeltaX,
        float   invDeltaY,
        float   invDeltaZ,
        float   boundsMinX,
        float   boundsMinY,
        float   boundsMinZ,
        float   sizeX,
        float   sizeY,
        float   sizeZ,
        int     blockX,
        int     blockY,
        int     blockZ,
        int     sx,
        int     sy,
        int     sz,
        float   currentT
    )
    {
        var tx    = ComputeAxisT(from.X, invDeltaX, boundsMinX, sizeX, blockX, sx);
        var ty    = ComputeAxisT(from.Y, invDeltaY, boundsMinY, sizeY, blockY, sy);
        var tz    = ComputeAxisT(from.Z, invDeltaZ, boundsMinZ, sizeZ, blockZ, sz);
        var exitT = MathF.Min(tx, MathF.Min(ty, tz));
        return MathF.Max(exitT + 1e-5f, currentT + 1e-5f);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float ComputeAxisT
    (
        float origin,
        float invDir,
        float boundsMin,
        float cellSize,
        int   index,
        int   step
    )
    {
        if (step == 0)
            return float.PositiveInfinity;

        var boundary = step > 0 ?
                           boundsMin + ((index + 1) * cellSize) :
                           boundsMin + (index       * cellSize);
        var axisT = (boundary - origin) * invDir;
        return float.IsFinite(axisT) ?
                   axisT :
                   float.PositiveInfinity;
    }
}
