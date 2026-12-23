using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Ground;
using Navex.Core.Build.Models;
using Navex.Core.Data.Flight;
using Navex.Core.Data.Ground;
using Navex.Core.Geometry;
using Navex.Core.World;

namespace Navex.Core.Build.Flight;

internal static class FlightVoxelizer
{
    private const float LEAF_CELL_SIZE = 0.5f;

    private const float LEAF_CELL_HEIGHT = 0.5f;

    private const float VERTICAL_PADDING = 4f;

    private const float SWIM_BARRIER_DROP = WorldCharacterPhysics.FLIGHT_SWIM_DEPTH + WorldCharacterPhysics.FLIGHT_GROUND_CLEARANCE;

    internal readonly record struct RegionJob
    (
        MeshPart     Part,
        MeshInstance Instance,
        AABB         WorldBounds,
        Vector3[]?   PretransformedVertices = null,
        bool         HasWaterSurface        = false
    );

    private enum WaterSurfaceKind
    {
        None,
        SwimOnly,
        DiveEntry
    }

    private const int DIVE_CELL_VOXELS = (int)(DiveLayerData.DEFAULT_CELL_SIZE / LEAF_CELL_SIZE);

    private readonly struct PrecomputedEdge
    {
        public readonly Vector3 P;
        public readonly float   Dx;
        public readonly float   Dy;
        public readonly float   Dz;
        public readonly float   InvDy;
        public readonly bool    HasDy;
        public readonly float   HorizSq;
        public readonly float   InvHorizSq;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public PrecomputedEdge(Vector3 p, Vector3 q)
        {
            P       = p;
            Dx      = q.X - p.X;
            Dy      = q.Y - p.Y;
            Dz      = q.Z - p.Z;
            HasDy   = MathF.Abs(Dy) > 1e-8f;
            InvDy   = HasDy ? 1f / Dy : 0f;
            HorizSq = (Dx * Dx) + (Dz * Dz);
            InvHorizSq = HorizSq > 1e-8f ? 1f / HorizSq : 0f;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool NearVerticalSegment
        (
            float x,
            float yBottom,
            float yTop,
            float z,
            float radiusSq
        )
        {
            float tMin;
            float tMax;

            if (!HasDy)
            {
                if (P.Y < yBottom ||
                    P.Y > yTop)
                    return false;

                tMin = 0f;
                tMax = 1f;
            }
            else
            {
                var t0 = (yBottom - P.Y) * InvDy;
                var t1 = (yTop    - P.Y) * InvDy;

                if (t0 > t1)
                    (t0, t1) = (t1, t0);

                tMin = MathF.Max(0f, t0);
                tMax = MathF.Min(1f, t1);

                if (tMin > tMax)
                    return false;
            }

            var t = InvHorizSq > 0f ?
                        Math.Clamp((((x - P.X) * Dx) + ((z - P.Z) * Dz)) * InvHorizSq, tMin, tMax) :
                        tMin;

            var closestX = P.X + (Dx * t) - x;
            var closestZ = P.Z + (Dz * t) - z;
            return (closestX * closestX) + (closestZ * closestZ) <= radiusSq;
        }
    }

    private sealed class RegionBuildResult
    (
        int      l0Value,
        int[]?   l1Cells,
        ulong[]? l2Bits
    )
    {
        public int L0Value { get; } = l0Value;

        public int[]? L1Cells { get; } = l1Cells;

        public ulong[]? L2Bits { get; } = l2Bits;
    }

    internal readonly record struct GridSpec
    (
        Vector3 BoundsMin,
        float   LeafCellSize,
        float   LeafCellHeight,
        float   InvLeafCellSize,
        float   InvLeafCellHeight,
        float   CapsuleRadius,
        float   CapsuleBottomCenterY,
        float   CapsuleTopCenterY,
        float   CapsuleMidCenterY,
        float   CapsuleHalfSegmentY,
        float   CapsuleBottomOffset,
        float   CapsuleTopOffset,
        float   RegionSizeX,
        float   RegionSizeY,
        float   RegionSizeZ,
        int     L0CountX,
        int     L0CountY,
        int     L0CountZ
    );

    public static FlightVolume Build
    (
        BuildScene              scene,
        IBuildProgressReporter? progress,
        CancellationToken       cancel,
        int                     maxDegreeOfParallelism = 0,
        SemaphoreSlim?          concurrencySlots       = null
    ) =>
        Build(scene, progress, cancel, maxDegreeOfParallelism, concurrencySlots, null, null, out _, out _, out _);

    public static FlightVolume Build
    (
        BuildScene              scene,
        IBuildProgressReporter? progress,
        CancellationToken       cancel,
        int                     maxDegreeOfParallelism,
        SemaphoreSlim?          concurrencySlots,
        FlightVolume?           baseVolume,
        FlightSceneFingerprint? baseFingerprint,
        out FlightSceneFingerprint fingerprint,
        out int                 reusedRegions,
        out int                 totalActiveRegions
    )
    {
        var spec    = CreateGridSpec();
        var l0Total = spec.L0CountX * spec.L0CountY * spec.L0CountZ;
        var buckets = BucketScene(scene, spec, l0Total);
        fingerprint        = SceneGeometryHasher.ComputeFlightFingerprint(buckets, spec.L0CountX, spec.L0CountY, spec.L0CountZ);
        var activeCount    = fingerprint.ActiveRegions.Length;
        totalActiveRegions = activeCount;

        var canReuse = baseVolume != null &&
                       baseFingerprint != null &&
                       baseVolume.L0CountX == spec.L0CountX &&
                       baseVolume.L0CountY == spec.L0CountY &&
                       baseVolume.L0CountZ == spec.L0CountZ &&
                       baseFingerprint.L0CountX == spec.L0CountX &&
                       baseFingerprint.L0CountY == spec.L0CountY &&
                       baseFingerprint.L0CountZ == spec.L0CountZ;

        Dictionary<int, GeometryHash128>? baseHashMap = null;

        if (canReuse)
        {
            baseHashMap = new(baseFingerprint!.ActiveRegions.Length);

            foreach (var r in baseFingerprint.ActiveRegions)
                baseHashMap[r.L0Index] = r.Hash;
        }

        var reusedList   = new List<int>();
        var dirtyRegions = new List<int>(activeCount);

        foreach (var r in fingerprint.ActiveRegions)
        {
            if (baseHashMap != null &&
                baseHashMap.TryGetValue(r.L0Index, out var baseHash) &&
                baseHash == r.Hash)
                reusedList.Add(r.L0Index);
            else
                dirtyRegions.Add(r.L0Index);
        }

        reusedRegions = reusedList.Count;
        dirtyRegions.Sort((lhs, rhs) => buckets[rhs]!.Count.CompareTo(buckets[lhs]!.Count));

        var results   = new RegionBuildResult?[dirtyRegions.Count];
        var completed = reusedRegions;

        if (dirtyRegions.Count > 0)
        {
            var nextRegion = -1;
            var maxParallelism = maxDegreeOfParallelism > 0 ?
                                     maxDegreeOfParallelism :
                                     Math.Max(1, Environment.ProcessorCount);
            var parallelOptions = new ParallelOptions
            {
                MaxDegreeOfParallelism = maxParallelism,
                CancellationToken      = cancel
            };

            Parallel.For
            (
                0,
                Math.Min(dirtyRegions.Count, maxParallelism),
                parallelOptions,
                (_, state) =>
                {
                    concurrencySlots?.Wait(cancel);

                    try
                    {
                        if (Volatile.Read(ref nextRegion) >= dirtyRegions.Count - 1)
                            return;

                        var bricks     = new ulong[FlightVolume.BLOCK_CELL_COUNT * FlightVolume.LEAF_WORDS_PER_BRICK];
                        var worldVerts = Array.Empty<Vector3>();

                        while (!state.ShouldExitCurrentIteration)
                        {
                            var index = Interlocked.Increment(ref nextRegion);

                            if (index >= dirtyRegions.Count)
                                break;

                            cancel.ThrowIfCancellationRequested();
                            var l0Index = dirtyRegions[index];
                            DecodeL0Index(l0Index, spec.L0CountX, spec.L0CountZ, out var l0X, out var l0Y, out var l0Z);
                            results[index] = BuildRegion(l0X, l0Y, l0Z, buckets[l0Index]!, spec, bricks, ref worldVerts);

                            var done = Interlocked.Increment(ref completed);
                            progress?.Report(done / (double)activeCount * 0.75d);
                        }
                    }
                    finally
                    {
                        concurrencySlots?.Release();
                    }
                }
            );
        }
        else
            progress?.Report(0.75d);

        var l0Cells      = new int[l0Total];
        var l1BlockCount = 0;
        var l2WordCount  = 0;

        if (canReuse)
        {
            foreach (var l0Index in reusedList)
            {
                var baseL0 = baseVolume!.L0Cells[l0Index];

                if (baseL0 <= 0)
                {
                    l0Cells[l0Index] = baseL0;
                    continue;
                }

                l0Cells[l0Index] = ++l1BlockCount;
                var srcL1Base = (baseL0 - 1) * FlightVolume.BLOCK_CELL_COUNT;

                for (var local = 0; local < FlightVolume.BLOCK_CELL_COUNT; ++local)
                    if (baseVolume.L1Cells[srcL1Base + local] > 0)
                        l2WordCount += FlightVolume.LEAF_WORDS_PER_BRICK;
            }
        }

        for (var i = 0; i < dirtyRegions.Count; ++i)
        {
            var region = results[i];

            if (region == null)
                continue;

            var l0Index = dirtyRegions[i];

            if (region.L1Cells == null)
            {
                l0Cells[l0Index] = region.L0Value;
                continue;
            }

            l0Cells[l0Index] = ++l1BlockCount;

            if (region.L2Bits != null)
                l2WordCount += region.L2Bits.Length;
        }

        var l1Cells      = new int[l1BlockCount * FlightVolume.BLOCK_CELL_COUNT];
        var l2Bits       = new ulong[l2WordCount];
        var l2BrickCount = 0;

        if (canReuse)
        {
            foreach (var l0Index in reusedList)
            {
                var baseL0 = baseVolume!.L0Cells[l0Index];

                if (baseL0 <= 0)
                    continue;

                var dstL1Base = (l0Cells[l0Index] - 1) * FlightVolume.BLOCK_CELL_COUNT;
                var srcL1Base = (baseL0 - 1)           * FlightVolume.BLOCK_CELL_COUNT;

                for (var local = 0; local < FlightVolume.BLOCK_CELL_COUNT; ++local)
                {
                    var val = baseVolume.L1Cells[srcL1Base + local];

                    if (val > 0)
                    {
                        var srcWordOffset = (val - 1)    * FlightVolume.LEAF_WORDS_PER_BRICK;
                        var dstWordOffset = l2BrickCount * FlightVolume.LEAF_WORDS_PER_BRICK;
                        Array.Copy(baseVolume.L2Bits, srcWordOffset, l2Bits, dstWordOffset, FlightVolume.LEAF_WORDS_PER_BRICK);
                        l1Cells[dstL1Base + local] = ++l2BrickCount;
                    }
                    else
                        l1Cells[dstL1Base + local] = val;
                }
            }
        }

        for (var i = 0; i < dirtyRegions.Count; ++i)
        {
            var region = results[i];

            if (region?.L1Cells == null)
                continue;

            var l0Index      = dirtyRegions[i];
            var l1BlockIndex = l0Cells[l0Index] - 1;
            var l1Base       = l1BlockIndex * FlightVolume.BLOCK_CELL_COUNT;
            var srcL1        = region.L1Cells;

            for (var local = 0; local < FlightVolume.BLOCK_CELL_COUNT; ++local)
            {
                var val = srcL1[local];
                l1Cells[l1Base + local] = val > 0 ?
                                              val + l2BrickCount :
                                              val;
            }

            if (region.L2Bits is { Length: > 0 } srcL2)
            {
                Array.Copy(srcL2, 0, l2Bits, l2BrickCount * FlightVolume.LEAF_WORDS_PER_BRICK, srcL2.Length);
                l2BrickCount += srcL2.Length / FlightVolume.LEAF_WORDS_PER_BRICK;
            }
        }

        return new
        (
            spec.BoundsMin,
            spec.LeafCellSize,
            spec.LeafCellHeight,
            spec.L0CountX,
            spec.L0CountY,
            spec.L0CountZ,
            l0Cells,
            l1Cells,
            l2Bits
        );
    }

    internal static GridSpec CreateGridSpec()
    {
        const float EXTENT_Y      = WorldBounds.EXTENT + (2f * VERTICAL_PADDING);
        const float REGION_SIZE_X = LEAF_CELL_SIZE   * FlightVolume.REGION_VOXEL_DIM;
        const float REGION_SIZE_Y = LEAF_CELL_HEIGHT * FlightVolume.REGION_VOXEL_DIM;
        const float REGION_SIZE_Z = LEAF_CELL_SIZE   * FlightVolume.REGION_VOXEL_DIM;

        var boundsMin = new Vector3(WorldBounds.MIN, WorldBounds.MIN - VERTICAL_PADDING, WorldBounds.MIN);
        var l0CountX  = Math.Max(1, (int)MathF.Ceiling(WorldBounds.EXTENT / REGION_SIZE_X));
        var l0CountY  = Math.Max(1, (int)MathF.Ceiling(EXTENT_Y           / REGION_SIZE_Y));
        var l0CountZ  = Math.Max(1, (int)MathF.Ceiling(WorldBounds.EXTENT / REGION_SIZE_Z));

        return new
        (
            boundsMin,
            LEAF_CELL_SIZE,
            LEAF_CELL_HEIGHT,
            1f / LEAF_CELL_SIZE,
            1f / LEAF_CELL_HEIGHT,
            WorldCharacterPhysics.FLIGHT_CAPSULE_RADIUS,
            WorldCharacterPhysics.FLIGHT_CAPSULE_BOTTOM_CENTER_Y,
            WorldCharacterPhysics.FLIGHT_CAPSULE_TOP_CENTER_Y,
            WorldCharacterPhysics.FLIGHT_CAPSULE_MID_CENTER_Y,
            WorldCharacterPhysics.FLIGHT_CAPSULE_HALF_SEGMENT_Y,
            -WorldCharacterPhysics.FLIGHT_GROUND_CLEARANCE,
            WorldCharacterPhysics.FLIGHT_HEAD_CLEARANCE,
            REGION_SIZE_X,
            REGION_SIZE_Y,
            REGION_SIZE_Z,
            l0CountX,
            l0CountY,
            l0CountZ
        );
    }

    internal static List<RegionJob>?[] BucketScene
    (
        BuildScene scene,
        GridSpec   spec,
        int        l0Total
    )
    {
        var buckets = new List<RegionJob>?[l0Total];
        var invX    = 1f / spec.RegionSizeX;
        var invY    = 1f / spec.RegionSizeY;
        var invZ    = 1f / spec.RegionSizeZ;
        var maxPosX = spec.BoundsMin.X + (spec.L0CountX * spec.RegionSizeX);
        var maxPosY = spec.BoundsMin.Y + (spec.L0CountY * spec.RegionSizeY);
        var maxPosZ = spec.BoundsMin.Z + (spec.L0CountZ * spec.RegionSizeZ);

        foreach (var mesh in scene.Meshes.Values)
        {
            foreach (var instance in mesh.Instances)
            {
                foreach (var part in mesh.Parts)
                {
                    if (part.Vertices.Count   == 0 ||
                        part.Primitives.Count == 0)
                        continue;

                    var rawBounds = GroundRasterizer.TransformBounds(instance.WorldTransform, part.LocalBounds);
                    var worldBounds = new AABB
                    (
                        new(rawBounds.Min.X - spec.CapsuleRadius, rawBounds.Min.Y - spec.CapsuleTopOffset, rawBounds.Min.Z    - spec.CapsuleRadius),
                        new(rawBounds.Max.X + spec.CapsuleRadius, rawBounds.Max.Y - spec.CapsuleBottomOffset, rawBounds.Max.Z + spec.CapsuleRadius)
                    );

                    if (worldBounds.Max.X < spec.BoundsMin.X ||
                        worldBounds.Min.X > maxPosX          ||
                        worldBounds.Max.Y < spec.BoundsMin.Y ||
                        worldBounds.Min.Y > maxPosY          ||
                        worldBounds.Max.Z < spec.BoundsMin.Z ||
                        worldBounds.Min.Z > maxPosZ)
                        continue;

                    var hasWaterSurface = HasWaterSurface(part, instance);

                    if (!hasWaterSurface && !HasSolidCandidate(part, instance))
                        continue;

                    if (hasWaterSurface)
                        worldBounds = new(worldBounds.Min - new Vector3(0f, SWIM_BARRIER_DROP, 0f), worldBounds.Max);

                    var minX = Math.Clamp((int)MathF.Floor((worldBounds.Min.X - spec.BoundsMin.X) * invX), 0, spec.L0CountX - 1);
                    var maxX = Math.Clamp((int)MathF.Floor((worldBounds.Max.X - spec.BoundsMin.X) * invX), 0, spec.L0CountX - 1);
                    var minY = Math.Clamp((int)MathF.Floor((worldBounds.Min.Y - spec.BoundsMin.Y) * invY), 0, spec.L0CountY - 1);
                    var maxY = Math.Clamp((int)MathF.Floor((worldBounds.Max.Y - spec.BoundsMin.Y) * invY), 0, spec.L0CountY - 1);
                    var minZ = Math.Clamp((int)MathF.Floor((worldBounds.Min.Z - spec.BoundsMin.Z) * invZ), 0, spec.L0CountZ - 1);
                    var maxZ = Math.Clamp((int)MathF.Floor((worldBounds.Max.Z - spec.BoundsMin.Z) * invZ), 0, spec.L0CountZ - 1);

                    var        regionSpanCount = (maxX - minX + 1) * (maxY - minY + 1) * (maxZ - minZ + 1);
                    Vector3[]? pretransformed  = null;

                    if (regionSpanCount > 1 && !instance.WorldTransform.IsIdentity)
                    {
                        var srcVerts  = part.VertexSpan;
                        var transform = instance.WorldTransform;
                        pretransformed = new Vector3[srcVerts.Length];

                        for (var i = 0; i < srcVerts.Length; ++i)
                            pretransformed[i] = transform.TransformCoordinate(srcVerts[i]);
                    }

                    var job = new RegionJob(part, instance, worldBounds, pretransformed, hasWaterSurface);

                    for (var y = minY; y <= maxY; ++y)
                    {
                        var yBase = y * spec.L0CountZ;

                        for (var z = minZ; z <= maxZ; ++z)
                        {
                            var rowBase = (yBase + z) * spec.L0CountX;

                            for (var x = minX; x <= maxX; ++x)
                            {
                                var idx = rowBase + x;
                                buckets[idx] ??= [];
                                buckets[idx]!.Add(job);
                            }
                        }
                    }
                }
            }
        }

        return buckets;
    }

    private static bool HasSolidCandidate
    (
        MeshPart     part,
        MeshInstance instance
    )
    {
        var hasMaterialMask = instance.MaterialMask != 0;
        var forceClear      = instance.ForceClearPrimFlags;
        var forceSet        = instance.ForceSetPrimFlags;

        foreach (ref readonly var prim in part.PrimitiveSpan)
        {
            var flags = hasMaterialMask ?
                            instance.GetPrimitiveFlags(prim) :
                            (prim.Flags & ~forceClear) | forceSet;

            if ((flags & (PrimitiveFlags.Ignore | PrimitiveFlags.FlyThrough)) == 0)
                return true;
        }

        return false;
    }

    private static bool HasWaterSurface
    (
        MeshPart     part,
        MeshInstance instance
    )
    {
        foreach (ref readonly var prim in part.PrimitiveSpan)
        {
            if (GetWaterSurfaceKind(prim, instance) != WaterSurfaceKind.None)
                return true;
        }

        return false;
    }

    private static WaterSurfaceKind GetWaterSurfaceKind
    (
        in Primitive prim,
        MeshInstance instance
    )
    {
        if ((instance.GetPrimitiveFlags(prim) & (PrimitiveFlags.WaterSurface | PrimitiveFlags.Ignore)) != PrimitiveFlags.WaterSurface)
            return WaterSurfaceKind.None;

        var material = (CollisionMaterialFlags)instance.GetEffectiveMaterial(prim);

        if ((material & CollisionMaterialFlags.DiveEntry) != 0)
            return WaterSurfaceKind.DiveEntry;

        return (material & (CollisionMaterialFlags.SwimSurface | CollisionMaterialFlags.DiveExit)) == CollisionMaterialFlags.SwimSurface ?
                   WaterSurfaceKind.SwimOnly :
                   WaterSurfaceKind.None;
    }

    private static ReadOnlySpan<Vector3> GetWorldVertices
    (
        in RegionJob  job,
        ref Vector3[] buffer
    )
    {
        var vertices = job.Part.VertexSpan;

        if (job.PretransformedVertices != null)
            return job.PretransformedVertices;

        if (job.Instance.WorldTransform.IsIdentity)
            return vertices;

        if (buffer.Length < vertices.Length)
            buffer = new Vector3[Math.Max(vertices.Length, buffer.Length * 2)];

        var transform = job.Instance.WorldTransform;

        for (var i = 0; i < vertices.Length; ++i)
            buffer[i] = transform.TransformCoordinate(vertices[i]);

        return buffer.AsSpan(0, vertices.Length);
    }

    /// <summary>
    ///     Returns one bit per region column inside a dive cell, using the same grid as <see cref="DiveLayerData" />, or null when there are none.
    /// </summary>
    private static ulong[]? CollectDiveColumns
    (
        ReadOnlySpan<RegionJob> jobs,
        Vector3                 origin,
        ref Vector3[]           worldVertsBuffer
    )
    {
        const float CELL_SIZE  = DiveLayerData.DEFAULT_CELL_SIZE;
        const int   CELL_COUNT = FlightVolume.REGION_VOXEL_DIM / DIVE_CELL_VOXELS;
        const ulong CELL_BITS  = (1UL << DIVE_CELL_VOXELS) - 1;

        ulong[]? columns = null;

        foreach (ref readonly var job in jobs)
        {
            if (!job.HasWaterSurface)
                continue;

            var worldVerts = GetWorldVertices(job, ref worldVertsBuffer);

            foreach (ref readonly var prim in job.Part.PrimitiveSpan)
            {
                if (GetWaterSurfaceKind(prim, job.Instance) != WaterSurfaceKind.DiveEntry)
                    continue;

                var v0   = worldVerts[prim.V1];
                var v1   = worldVerts[prim.V2];
                var v2   = worldVerts[prim.V3];
                var min  = (Vector3.Min(v0, Vector3.Min(v1, v2)) - origin) / CELL_SIZE;
                var max  = (Vector3.Max(v0, Vector3.Max(v1, v2)) - origin) / CELL_SIZE;
                var minX = Math.Max(0,              (int)MathF.Floor(min.X));
                var maxX = Math.Min(CELL_COUNT - 1, (int)MathF.Floor(max.X));
                var minZ = Math.Max(0,              (int)MathF.Floor(min.Z));
                var maxZ = Math.Min(CELL_COUNT - 1, (int)MathF.Floor(max.Z));

                for (var z = minZ; z <= maxZ; ++z)
                for (var x = minX; x <= maxX; ++x)
                {
                    var distSq = EvaluatePointToTriangle2D
                    (
                        v0.X, v0.Z,
                        v1.X, v1.Z,
                        v2.X, v2.Z,
                        origin.X + ((x + 0.5f) * CELL_SIZE),
                        origin.Z + ((z + 0.5f) * CELL_SIZE),
                        out _,
                        out _,
                        out _
                    );

                    if (distSq > 1e-6f)
                        continue;

                    columns ??= new ulong[FlightVolume.REGION_VOXEL_DIM];

                    for (var row = 0; row < DIVE_CELL_VOXELS; ++row)
                        columns[(z * DIVE_CELL_VOXELS) + row] |= CELL_BITS << (x * DIVE_CELL_VOXELS);
                }
            }
        }

        return columns;
    }

    private static RegionBuildResult BuildRegion
    (
        int             l0X,
        int             l0Y,
        int             l0Z,
        List<RegionJob> jobs,
        GridSpec        spec,
        Span<ulong>     bricks,
        ref Vector3[]   worldVertsBuffer
    )
    {
        var regMinX = spec.BoundsMin.X + (l0X * spec.RegionSizeX);
        var regMinY = spec.BoundsMin.Y + (l0Y * spec.RegionSizeY);
        var regMinZ = spec.BoundsMin.Z + (l0Z * spec.RegionSizeZ);
        var regMaxX = regMinX          + spec.RegionSizeX;
        var regMaxY = regMinY          + spec.RegionSizeY;
        var regMaxZ = regMinZ          + spec.RegionSizeZ;

        bricks.Clear();

        var origin    = new Vector3(regMinX,           regMinY,             regMinZ);
        var cellSize  = new Vector3(spec.LeafCellSize, spec.LeafCellHeight, spec.LeafCellSize);
        var brickSize = cellSize * FlightVolume.BLOCK_DIM;
        var brickSweepSize = brickSize with
        {
            Y = brickSize.Y + (2f * spec.CapsuleHalfSegmentY)
        };
        var firstCenter     = origin + (brickSize * 0.5f) + new Vector3(0f, spec.CapsuleMidCenterY, 0f);
        var capsuleRadius   = spec.CapsuleRadius;
        var capsuleRadiusSq = capsuleRadius * capsuleRadius;
        var jobSpan         = CollectionsMarshal.AsSpan(jobs);
        var diveColumns     = CollectDiveColumns(jobSpan, origin, ref worldVertsBuffer);

        foreach (ref readonly var job in jobSpan)
        {
            if (job.WorldBounds.Max.X < regMinX ||
                job.WorldBounds.Min.X > regMaxX ||
                job.WorldBounds.Max.Y < regMinY ||
                job.WorldBounds.Min.Y > regMaxY ||
                job.WorldBounds.Max.Z < regMinZ ||
                job.WorldBounds.Min.Z > regMaxZ)
                continue;

            var vertices   = job.Part.VertexSpan;
            var primitives = job.Part.PrimitiveSpan;

            if (vertices.IsEmpty ||
                primitives.IsEmpty)
                continue;

            var worldVerts = GetWorldVertices(job, ref worldVertsBuffer);

            var hasMaterialMask = job.Instance.MaterialMask != 0;
            var forceClear      = job.Instance.ForceClearPrimFlags;
            var forceSet        = job.Instance.ForceSetPrimFlags;

            foreach (ref readonly var prim in primitives)
            {
                var v0 = worldVerts[prim.V1];
                var v1 = worldVerts[prim.V2];
                var v2 = worldVerts[prim.V3];

                // Mounts cannot descend through water outside the dive cells.
                var isSwimBarrier = job.HasWaterSurface && GetWaterSurfaceKind(prim, job.Instance) != WaterSurfaceKind.None;

                if (isSwimBarrier)
                {
                    v0.Y -= SWIM_BARRIER_DROP;
                    v1.Y -= SWIM_BARRIER_DROP;
                    v2.Y -= SWIM_BARRIER_DROP;
                }

                var triMin = Vector3.Min(v0, Vector3.Min(v1, v2));
                var triMax = Vector3.Max(v0, Vector3.Max(v1, v2));

                if (triMax.X + capsuleRadius            < regMinX ||
                    triMin.X - capsuleRadius            > regMaxX ||
                    triMax.Y - spec.CapsuleBottomOffset < regMinY ||
                    triMin.Y - spec.CapsuleTopOffset    > regMaxY ||
                    triMax.Z + capsuleRadius            < regMinZ ||
                    triMin.Z - capsuleRadius            > regMaxZ)
                    continue;

                var flags = hasMaterialMask ?
                                job.Instance.GetPrimitiveFlags(prim) :
                                (prim.Flags & ~forceClear) | forceSet;

                if (!isSwimBarrier && (flags & (PrimitiveFlags.Ignore | PrimitiveFlags.FlyThrough)) != 0)
                    continue;

                var minVx = Math.Clamp
                    ((int)MathF.Floor((triMin.X - capsuleRadius - regMinX) * spec.InvLeafCellSize), 0, FlightVolume.REGION_VOXEL_DIM - 1);
                var maxVx = Math.Clamp
                    ((int)MathF.Floor((triMax.X + capsuleRadius - regMinX) * spec.InvLeafCellSize), 0, FlightVolume.REGION_VOXEL_DIM - 1);
                var minVy = Math.Clamp
                    ((int)MathF.Floor((triMin.Y - spec.CapsuleTopOffset - regMinY) * spec.InvLeafCellHeight), 0, FlightVolume.REGION_VOXEL_DIM - 1);
                var maxVy = Math.Clamp
                    ((int)MathF.Floor((triMax.Y - spec.CapsuleBottomOffset - regMinY) * spec.InvLeafCellHeight), 0, FlightVolume.REGION_VOXEL_DIM - 1);
                var minVz = Math.Clamp
                    ((int)MathF.Floor((triMin.Z - capsuleRadius - regMinZ) * spec.InvLeafCellSize), 0, FlightVolume.REGION_VOXEL_DIM - 1);
                var maxVz = Math.Clamp
                    ((int)MathF.Floor((triMax.Z + capsuleRadius - regMinZ) * spec.InvLeafCellSize), 0, FlightVolume.REGION_VOXEL_DIM - 1);

                var minBx      = minVx >> FlightVolume.BLOCK_SHIFT;
                var maxBx      = maxVx >> FlightVolume.BLOCK_SHIFT;
                var minBy      = minVy >> FlightVolume.BLOCK_SHIFT;
                var maxBy      = maxVy >> FlightVolume.BLOCK_SHIFT;
                var minBz      = minVz >> FlightVolume.BLOCK_SHIFT;
                var maxBz      = maxVz >> FlightVolume.BLOCK_SHIFT;
                var multiBrick = minBx != maxBx || minBy != maxBy || minBz != maxBz;

                var ab          = v1 - v0;
                var ac          = v2 - v0;
                var normal      = Vector3.Cross(ab, ac);
                var normalLenSq = normal.LengthSquared();
                var hasPlane    = normalLenSq > 1e-12f;
                var unitNormal = hasPlane ?
                                     normal * (1f / MathF.Sqrt(normalLenSq)) :
                                     Vector3.Zero;
                var planeD = hasPlane ?
                                 Vector3.Dot(unitNormal, v0) :
                                 0f;
                var hasSlopeY  = hasPlane && MathF.Abs(unitNormal.Y) > 1e-4f;
                var invNy      = hasSlopeY ? 1f / unitNormal.Y : 0f;
                var ySlabPad   = hasSlopeY ? (capsuleRadius * MathF.Abs(invNy)) + 1e-4f : 0f;
                var planeStepY = hasPlane ? unitNormal.Y * (spec.CapsuleTopCenterY - spec.CapsuleBottomCenterY) : 0f;
                var isFlat     = triMax.Y - triMin.Y <= 1e-5f;

                var bounds = multiBrick ?
                                 new TriangleProjections(v0, v1, v2, brickSweepSize, capsuleRadius) :
                                 default;

                var edge0 = isFlat ? default : new PrecomputedEdge(v0, v1);
                var edge1 = isFlat ? default : new PrecomputedEdge(v1, v2);
                var edge2 = isFlat ? default : new PrecomputedEdge(v2, v0);

                for (var bz = minBz; bz <= maxBz; ++bz)
                {
                    var baseZ   = bz << FlightVolume.BLOCK_SHIFT;
                    var centerZ = firstCenter.Z + (bz * brickSize.Z);
                    var firstZ  = Math.Max(minVz - baseZ, 0);
                    var lastZ   = Math.Min(maxVz - baseZ, FlightVolume.BLOCK_MASK);
                    var rows = (ulong.MaxValue << (firstZ                            * FlightVolume.BLOCK_DIM)) &
                               (ulong.MaxValue >> ((FlightVolume.BLOCK_MASK - lastZ) * FlightVolume.BLOCK_DIM));

                    for (var bx = minBx; bx <= maxBx; ++bx)
                    {
                        var centerX = firstCenter.X + (bx * brickSize.X);
                        var baseX   = bx << FlightVolume.BLOCK_SHIFT;
                        var firstX  = Math.Max(minVx - baseX, 0);
                        var lastX   = Math.Min(maxVx - baseX, FlightVolume.BLOCK_MASK);
                        var rowMask = (1UL << (lastX + 1)) - (1UL << firstX);
                        var layerMask = (rowMask * 0x0101010101010101UL) & rows;

                        var  colCandidates = 0UL;
                        uint activeByMask  = 0U;

                        for (var by = minBy; by <= maxBy; ++by)
                        {
                            var centerY = firstCenter.Y + (by * brickSize.Y);

                            if (multiBrick && !bounds.Overlaps(new(centerX, centerY, centerZ)))
                                continue;

                            var baseY    = by << FlightVolume.BLOCK_SHIFT;
                            var firstY   = Math.Max(minVy, baseY);
                            var lastY    = Math.Min(maxVy, baseY + FlightVolume.BLOCK_MASK);
                            var wordBase = FlightVolume.GetLocalIndex(bx, by, bz) * FlightVolume.LEAF_WORDS_PER_BRICK;
                            var brickC   = 0UL;

                            for (var vy = firstY; vy <= lastY; ++vy)
                                brickC |= ~bricks[wordBase + vy - baseY] & layerMask;

                            if (brickC != 0UL)
                            {
                                colCandidates |= brickC;
                                activeByMask  |= 1U << by;
                            }
                        }

                        if (colCandidates == 0UL)
                            continue;

                        while (colCandidates != 0UL)
                        {
                            var bit = BitOperations.TrailingZeroCount(colCandidates);
                            colCandidates &= colCandidates - 1;

                            var bitMask  = 1UL << bit;
                            var vx       = baseX   + (bit & FlightVolume.BLOCK_MASK);
                            var vz       = baseZ   + (bit >> FlightVolume.BLOCK_SHIFT);
                            var capsuleX = regMinX + ((vx + 0.5f) * spec.LeafCellSize);
                            var capsuleZ = regMinZ + ((vz + 0.5f) * spec.LeafCellSize);

                            var distSqXZ = EvaluatePointToTriangle2D
                            (
                                v0.X, v0.Z,
                                v1.X, v1.Z,
                                v2.X, v2.Z,
                                capsuleX, capsuleZ,
                                out var inside2D,
                                out var vBary,
                                out var wBary
                            );

                            if (distSqXZ > capsuleRadiusSq)
                                continue;

                            if (isSwimBarrier && diveColumns != null && (diveColumns[vz] & (1UL << vx)) != 0)
                                continue;

                            if (isFlat)
                            {
                                var capY     = MathF.Sqrt(MathF.Max(0f, capsuleRadiusSq - distSqXZ));
                                var colMinVy = Math.Max(minVy, (int)MathF.Floor(((triMin.Y - spec.CapsuleTopCenterY - capY - regMinY) * spec.InvLeafCellHeight) - 0.5f));
                                var colMaxVy = Math.Min(maxVy, (int)MathF.Ceiling(((triMax.Y - spec.CapsuleBottomCenterY + capY - regMinY) * spec.InvLeafCellHeight) - 0.5f));

                                if (colMinVy > colMaxVy)
                                    continue;

                                var hitY = inside2D ? v0.Y + (vBary * ab.Y) + (wBary * ac.Y) : 0f;

                                for (var vy = colMinVy; vy <= colMaxVy; ++vy)
                                {
                                    var by = vy >> FlightVolume.BLOCK_SHIFT;

                                    if ((activeByMask & (1U << by)) == 0U)
                                    {
                                        vy = ((by + 1) << FlightVolume.BLOCK_SHIFT) - 1;
                                        continue;
                                    }

                                    ref var layer = ref bricks[(FlightVolume.GetLocalIndex(bx, by, bz) * FlightVolume.LEAF_WORDS_PER_BRICK) + (vy & FlightVolume.BLOCK_MASK)];

                                    if ((layer & bitMask) != 0UL)
                                        continue;

                                    var voxelY         = regMinY + ((vy + 0.5f) * spec.LeafCellHeight);
                                    var capsuleBottomY = voxelY  + spec.CapsuleBottomCenterY;
                                    var capsuleTopY    = voxelY  + spec.CapsuleTopCenterY;

                                    if (inside2D &&
                                        hitY >= capsuleBottomY &&
                                        hitY <= capsuleTopY)
                                    {
                                        layer |= bitMask;
                                        continue;
                                    }

                                    var dy = triMax.Y < capsuleBottomY ?
                                                 capsuleBottomY - triMax.Y :
                                                 triMin.Y > capsuleTopY ?
                                                     triMin.Y - capsuleTopY :
                                                     0f;

                                    if (distSqXZ + (dy * dy) <= capsuleRadiusSq ||
                                        (triMin.Y != triMax.Y &&
                                         (TriangleIntersectsSphere(v0, v1, v2, ab, ac, new(capsuleX, capsuleBottomY, capsuleZ), capsuleRadiusSq) ||
                                          TriangleIntersectsSphere(v0, v1, v2, ab, ac, new(capsuleX, capsuleTopY,    capsuleZ), capsuleRadiusSq))))
                                        layer |= bitMask;
                                }

                                continue;
                            }

                            var gMinVy = minVy;
                            var gMaxVy = maxVy;

                            if (hasPlane)
                            {
                                if (hasSlopeY)
                                {
                                    var yPlane = (planeD - (unitNormal.X * capsuleX) - (unitNormal.Z * capsuleZ)) * invNy;
                                    gMinVy = Math.Max(minVy, (int)MathF.Floor(((yPlane - ySlabPad - spec.CapsuleTopCenterY - regMinY) * spec.InvLeafCellHeight) - 0.5f));
                                    gMaxVy = Math.Min(maxVy, (int)MathF.Ceiling(((yPlane + ySlabPad - spec.CapsuleBottomCenterY - regMinY) * spec.InvLeafCellHeight) - 0.5f));

                                    if (gMinVy > gMaxVy)
                                        continue;
                                }
                                else if (MathF.Abs((unitNormal.X * capsuleX) + (unitNormal.Z * capsuleZ) - planeD) > capsuleRadius)
                                    continue;
                            }

                            var hitY3D       = inside2D ? v0.Y + (vBary * ab.Y) + (wBary * ac.Y) : 0f;
                            var dBaseXZ      = hasPlane ? (unitNormal.X * capsuleX) + (unitNormal.Z * capsuleZ) - planeD : 0f;
                            var edgeNearMask = -1;

                            for (var vy = gMinVy; vy <= gMaxVy; ++vy)
                            {
                                var by = vy >> FlightVolume.BLOCK_SHIFT;

                                if ((activeByMask & (1U << by)) == 0U)
                                {
                                    vy = ((by + 1) << FlightVolume.BLOCK_SHIFT) - 1;
                                    continue;
                                }

                                ref var layer = ref bricks[(FlightVolume.GetLocalIndex(bx, by, bz) * FlightVolume.LEAF_WORDS_PER_BRICK) + (vy & FlightVolume.BLOCK_MASK)];

                                if ((layer & bitMask) != 0UL)
                                    continue;

                                var voxelY         = regMinY + ((vy + 0.5f) * spec.LeafCellHeight);
                                var capsuleBottomY = voxelY  + spec.CapsuleBottomCenterY;
                                var capsuleTopY    = voxelY  + spec.CapsuleTopCenterY;

                                if (inside2D &&
                                    hitY3D >= capsuleBottomY &&
                                    hitY3D <= capsuleTopY)
                                {
                                    layer |= bitMask;
                                    continue;
                                }

                                if (hasPlane)
                                {
                                    var dBot = dBaseXZ + (unitNormal.Y * capsuleBottomY);
                                    var dTop = dBot    + planeStepY;

                                    if ((dBot > capsuleRadius  && dTop > capsuleRadius) ||
                                        (dBot < -capsuleRadius && dTop < -capsuleRadius))
                                        continue;

                                    if ((MathF.Abs(dBot) <= capsuleRadius && TriangleIntersectsSphere(v0, v1, v2, ab, ac, new(capsuleX, capsuleBottomY, capsuleZ), capsuleRadiusSq)) ||
                                        (MathF.Abs(dTop) <= capsuleRadius && TriangleIntersectsSphere(v0, v1, v2, ab, ac, new(capsuleX, capsuleTopY,    capsuleZ), capsuleRadiusSq)))
                                    {
                                        layer |= bitMask;
                                        continue;
                                    }
                                }
                                else if (TriangleIntersectsSphere(v0, v1, v2, ab, ac, new(capsuleX, capsuleBottomY, capsuleZ), capsuleRadiusSq) ||
                                         TriangleIntersectsSphere(v0, v1, v2, ab, ac, new(capsuleX, capsuleTopY,    capsuleZ), capsuleRadiusSq))
                                {
                                    layer |= bitMask;
                                    continue;
                                }

                                if (capsuleTopY >= triMin.Y &&
                                    capsuleBottomY <= triMax.Y)
                                {
                                    if (edgeNearMask < 0)
                                    {
                                        edgeNearMask = 0;

                                        if (DistSqPointToSegment2D(capsuleX, capsuleZ, v0.X, v0.Z, v1.X, v1.Z) <= capsuleRadiusSq)
                                            edgeNearMask |= 1;

                                        if (DistSqPointToSegment2D(capsuleX, capsuleZ, v1.X, v1.Z, v2.X, v2.Z) <= capsuleRadiusSq)
                                            edgeNearMask |= 2;

                                        if (DistSqPointToSegment2D(capsuleX, capsuleZ, v2.X, v2.Z, v0.X, v0.Z) <= capsuleRadiusSq)
                                            edgeNearMask |= 4;
                                    }

                                    if (((edgeNearMask & 1) != 0 && edge0.NearVerticalSegment(capsuleX, capsuleBottomY, capsuleTopY, capsuleZ, capsuleRadiusSq)) ||
                                        ((edgeNearMask & 2) != 0 && edge1.NearVerticalSegment(capsuleX, capsuleBottomY, capsuleTopY, capsuleZ, capsuleRadiusSq)) ||
                                        ((edgeNearMask & 4) != 0 && edge2.NearVerticalSegment(capsuleX, capsuleBottomY, capsuleTopY, capsuleZ, capsuleRadiusSq)))
                                        layer |= bitMask;
                                }
                            }
                        }
                    }
                }
            }
        }

        var l1Cells    = new int[FlightVolume.BLOCK_CELL_COUNT];
        var solidCount = 0;
        var mixedCount = 0;

        for (var local = 0; local < l1Cells.Length; ++local)
        {
            var brick = bricks.Slice(local * FlightVolume.LEAF_WORDS_PER_BRICK, FlightVolume.LEAF_WORDS_PER_BRICK);

            if (!brick.ContainsAnyExcept(0UL))
                continue;

            if (!brick.ContainsAnyExcept(ulong.MaxValue))
            {
                l1Cells[local] = FlightVolume.CELL_SOLID;
                ++solidCount;
                continue;
            }

            brick.CopyTo(bricks[(mixedCount * FlightVolume.LEAF_WORDS_PER_BRICK)..]);
            l1Cells[local] = ++mixedCount;
        }

        if (solidCount == FlightVolume.BLOCK_CELL_COUNT)
            return new(FlightVolume.CELL_SOLID, null, null);

        if (mixedCount == 0 &&
            solidCount == 0)
            return new(FlightVolume.CELL_EMPTY, null, null);

        var bits = bricks[..(mixedCount * FlightVolume.LEAF_WORDS_PER_BRICK)].ToArray();
        return new(1, l1Cells, bits);
    }

    private readonly struct TriangleProjections
    {
        private readonly Vector4 axisX;
        private readonly Vector4 axisY;
        private readonly Vector4 axisZ;

        private readonly Vector4 min;
        private readonly Vector4 max;

        public TriangleProjections(Vector3 a, Vector3 b, Vector3 c, Vector3 brickSize, float radius)
        {
            // 同时投影到面法线和三条边的面内法线，整块分离时跳过精确碰撞检测。
            var normal = Vector3.Cross(b - a,  c - a);
            var ab     = Vector3.Cross(normal, b - a);
            var bc     = Vector3.Cross(normal, c - b);
            var ca     = Vector3.Cross(normal, a - c);
            axisX = new(normal.X, ab.X, bc.X, ca.X);
            axisY = new(normal.Y, ab.Y, bc.Y, ca.Y);
            axisZ = new(normal.Z, ab.Z, bc.Z, ca.Z);

            var extent = (Vector4.Abs(axisX) * brickSize.X) +
                         (Vector4.Abs(axisY) * brickSize.Y) +
                         (Vector4.Abs(axisZ) * brickSize.Z);
            var lengths = Vector4.SquareRoot((axisX * axisX) + (axisY * axisY) + (axisZ * axisZ));
            var padding = (extent * 0.5f) + (lengths * radius);
            var pa      = Project(a);
            var pb      = Project(b);
            var pc      = Project(c);
            min = Vector4.Min(pa, Vector4.Min(pb, pc)) - padding;
            max = Vector4.Max(pa, Vector4.Max(pb, pc)) + padding;
        }

        public bool Overlaps(Vector3 center)
        {
            var projection = Project(center);
            return !Vector4.LessThanAny(projection, min) &&
                   !Vector4.GreaterThanAny(projection, max);
        }

        private Vector4 Project(Vector3 point) =>
            (axisX * point.X) + (axisY * point.Y) + (axisZ * point.Z);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float EvaluatePointToTriangle2D
    (
        float     ax,
        float     az,
        float     bx,
        float     bz,
        float     cx,
        float     cz,
        float     px,
        float     pz,
        out bool  inside,
        out float vBary,
        out float wBary
    )
    {
        var abX = bx - ax;
        var abZ = bz - az;
        var acX = cx - ax;
        var acZ = cz - az;
        var apX = px - ax;
        var apZ = pz - az;

        var d1 = (abX * apX) + (abZ * apZ);
        var d2 = (acX * apX) + (acZ * apZ);

        if (d1 <= 0f && d2 <= 0f)
        {
            inside = false;
            vBary  = 0f;
            wBary  = 0f;
            return (apX * apX) + (apZ * apZ);
        }

        var bpX = px - bx;
        var bpZ = pz - bz;
        var d3  = (abX * bpX) + (abZ * bpZ);
        var d4  = (acX * bpX) + (acZ * bpZ);

        if (d3 >= 0f && d4 <= d3)
        {
            inside = false;
            vBary  = 0f;
            wBary  = 0f;
            return (bpX * bpX) + (bpZ * bpZ);
        }

        var vc = (d1 * d4) - (d3 * d2);

        if (vc <= 0f && d1 >= 0f && d3 <= 0f)
        {
            var t  = d1 / (d1 - d3);
            var dx = apX - (abX * t);
            var dz = apZ - (abZ * t);
            inside = false;
            vBary  = 0f;
            wBary  = 0f;
            return (dx * dx) + (dz * dz);
        }

        var cpX = px - cx;
        var cpZ = pz - cz;
        var d5  = (abX * cpX) + (abZ * cpZ);
        var d6  = (acX * cpX) + (acZ * cpZ);

        if (d6 >= 0f && d5 <= d6)
        {
            inside = false;
            vBary  = 0f;
            wBary  = 0f;
            return (cpX * cpX) + (cpZ * cpZ);
        }

        var vb = (d5 * d2) - (d1 * d6);

        if (vb <= 0f && d2 >= 0f && d6 <= 0f)
        {
            var t  = d2 / (d2 - d6);
            var dx = apX - (acX * t);
            var dz = apZ - (acZ * t);
            inside = false;
            vBary  = 0f;
            wBary  = 0f;
            return (dx * dx) + (dz * dz);
        }

        var va = (d3 * d6) - (d5 * d4);

        if (va <= 0f && d4 - d3 >= 0f && d5 - d6 >= 0f)
        {
            var t   = (d4 - d3) / (d4 - d3 + d5 - d6);
            var bcX = cx - bx;
            var bcZ = cz - bz;
            var dx  = bpX - (bcX * t);
            var dz  = bpZ - (bcZ * t);
            inside = false;
            vBary  = 0f;
            wBary  = 0f;
            return (dx * dx) + (dz * dz);
        }

        var sum = va + vb + vc;

        if (sum <= 1e-12f)
        {
            inside = false;
            vBary  = 0f;
            wBary  = 0f;
            var dAB = DistSqPointToSegment2D(px, pz, ax, az, bx, bz);
            var dBC = DistSqPointToSegment2D(px, pz, bx, bz, cx, cz);
            var dCA = DistSqPointToSegment2D(px, pz, cx, cz, ax, az);
            return MathF.Min(dAB, MathF.Min(dBC, dCA));
        }

        var denom = 1f / sum;
        inside = true;
        vBary  = vb * denom;
        wBary  = vc * denom;
        return 0f;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float DistSqPointToSegment2D
    (
        float px,
        float pz,
        float ax,
        float az,
        float bx,
        float bz
    )
    {
        var dx    = bx - ax;
        var dz    = bz - az;
        var lenSq = (dx * dx) + (dz * dz);
        var t = lenSq > 1e-12f ?
                    Math.Clamp((((px - ax) * dx) + ((pz - az) * dz)) / lenSq, 0f, 1f) :
                    0f;
        var ex = ax + (dx * t) - px;
        var ez = az + (dz * t) - pz;
        return (ex * ex) + (ez * ez);
    }

    private static bool TriangleIntersectsSphere
    (
        Vector3 a,
        Vector3 b,
        Vector3 c,
        Vector3 ab,
        Vector3 ac,
        Vector3 center,
        float   radiusSq
    )
    {
        var ap = center - a;

        var d1 = Vector3.Dot(ab, ap);
        var d2 = Vector3.Dot(ac, ap);

        if (d1 <= 0f &&
            d2 <= 0f)
            return Vector3.DistanceSquared(center, a) <= radiusSq;

        var bp = center - b;
        var d3 = Vector3.Dot(ab, bp);
        var d4 = Vector3.Dot(ac, bp);

        if (d3 >= 0f &&
            d4 <= d3)
            return Vector3.DistanceSquared(center, b) <= radiusSq;

        var vc = (d1 * d4) - (d3 * d2);

        if (vc <= 0f &&
            d1 >= 0f &&
            d3 <= 0f)
        {
            var v = d1 / (d1 - d3);
            return Vector3.DistanceSquared(center, a + (ab * v)) <= radiusSq;
        }

        var cp = center - c;
        var d5 = Vector3.Dot(ab, cp);
        var d6 = Vector3.Dot(ac, cp);

        if (d6 >= 0f &&
            d5 <= d6)
            return Vector3.DistanceSquared(center, c) <= radiusSq;

        var vb = (d5 * d2) - (d1 * d6);

        if (vb <= 0f &&
            d2 >= 0f &&
            d6 <= 0f)
        {
            var w = d2 / (d2 - d6);
            return Vector3.DistanceSquared(center, a + (ac * w)) <= radiusSq;
        }

        var va = (d3 * d6) - (d5 * d4);

        if (va      <= 0f &&
            d4 - d3 >= 0f &&
            d5 - d6 >= 0f)
        {
            var w = (d4 - d3) / (d4 - d3 + d5 - d6);
            return Vector3.DistanceSquared(center, b + ((c - b) * w)) <= radiusSq;
        }

        var denom   = 1f / (va + vb + vc);
        var vCoord  = vb * denom;
        var wCoord  = vc * denom;
        var closest = a + (ab * vCoord) + (ac * wCoord);
        return Vector3.DistanceSquared(center, closest) <= radiusSq;
    }

    private static void DecodeL0Index
    (
        int     index,
        int     countX,
        int     countZ,
        out int l0X,
        out int l0Y,
        out int l0Z
    )
    {
        l0X = index % countX;
        var rem = index / countX;
        l0Z = rem % countZ;
        l0Y = rem / countZ;
    }
}
