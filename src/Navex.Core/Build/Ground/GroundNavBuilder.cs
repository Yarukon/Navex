using System.Numerics;
using System.Runtime.InteropServices;
using DotRecast.Core;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using DotRecast.Detour.Extras.Jumplink;
using DotRecast.Recast;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Codec;
using Navex.Core.Data;
using Navex.Core.Extensions;
using Navex.Core.World;

namespace Navex.Core.Build.Ground;

using static DtDetour;

public sealed class GroundNavBuilder : IGroundBuilder
{
    private const float CELL_SIZE = 0.2f;

    private const float CELL_HEIGHT = 0.1f;

    private const float TILE_WORLD_SIZE = 64f;

    private const int REGION_MIN_AREA = 64;

    private const int REGION_MERGE_AREA = 625;

    private const float POLY_MAX_EDGE_LEN = 12f;

    private const float POLY_MAX_SIMPLIFICATION_ERROR = 1.5f;

    private const int POLY_MAX_VERTS = 6;

    private const float DETAIL_SAMPLE_DIST = 6f;

    private const float DETAIL_MAX_SAMPLE_ERROR = 2.5f;

    private const float DROP_DOWN_MIN_HEIGHT = 0.55f;

    private const float DROP_DOWN_MAX_HEIGHT = 8f;

    private const float GROUND_TOLERANCE = 0.3f;

    private sealed class TileBuildResult
    (
        DtMeshData? meshData,
        int         dropDownLinks,
        int         upwardJumpLinks
    )
    {
        public DtMeshData? MeshData { get; } = meshData;

        public int DropDownLinks { get; } = dropDownLinks;

        public int UpwardJumpLinks { get; } = upwardJumpLinks;
    }

    private sealed class ThreadScratch
    (
        int cellCount
    )
    {
        public RcContext Telemetry { get; } = new()
        {
            TimersEnabled = false
        };

        public RcSpanPool SpanPool { get; } = new();

        public RcRegions.WatershedWorkspace WatershedWorkspace { get; } = new();

        public uint[] SpanBuffer { get; } = new uint[cellCount];

        public Vector3[] VertexBuffer { get; private set; } = [];

        public Vector3[] EnsureVertexBuffer
        (
            int count
        )
        {
            if (VertexBuffer.Length < count)
                VertexBuffer = new Vector3[Math.Max(count, VertexBuffer.Length * 2)];

            return VertexBuffer;
        }

        public void Reset() =>
            SpanPool.Reset();
    }

    private readonly record struct LinkDedupeKey
    (
        int Kind,
        int StartX,
        int StartY,
        int StartZ,
        int EndX,
        int EndY,
        int EndZ
    );

    private readonly record struct TileGridSpec
    (
        int   TilesPerAxis,
        float TileWorldSize,
        float InvTileWorldSize,
        int   WalkableClimbVoxels,
        int   WalkableHeightVoxels,
        int   WalkableRadiusVoxels,
        int   MaxSmoothSlopeStepVoxels,
        float WalkableNormalThresholdSq,
        int   BorderSizeVoxels,
        float BorderSizeWorld,
        int   TileSizeXVoxels,
        int   TileSizeZVoxels
    );

    public int MaxDegreeOfParallelism { get; init; }

    public SemaphoreSlim? ConcurrencySlots { get; init; }

    public GroundNavData Build
    (
        string                  cacheKey,
        BuildScene              scene,
        GroundBuildOptions      options,
        IBuildProgressReporter? progress = null,
        CancellationToken       cancel   = default
    )
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(options);

        var spec = CreateGridSpec();
        var meshParams = new DtNavMeshParams
        {
            orig       = WorldBounds.MinVector.ToRecast(),
            tileWidth  = spec.TileWorldSize,
            tileHeight = spec.TileWorldSize,
            maxTiles   = spec.TilesPerAxis * spec.TilesPerAxis,
            maxPolys   = 1 << DT_POLY_BITS
        };

        var navMesh = new DtNavMesh();
        navMesh.Init(meshParams, POLY_MAX_VERTS);

        var tileJobs       = BucketScene(scene, spec);
        var nonEmptyTiles  = CollectNonEmptyTiles(tileJobs);
        var totalTiles     = nonEmptyTiles.Count;
        var builtResults   = new TileBuildResult?[totalTiles];
        var completedTiles = 0;

        progress?.Report(0d);

        if (totalTiles > 0)
        {
            var nextTile = -1;
            var maxParallelism = MaxDegreeOfParallelism > 0 ?
                                     MaxDegreeOfParallelism :
                                     Math.Max(1, Environment.ProcessorCount);
            var parallelOptions = new ParallelOptions
            {
                MaxDegreeOfParallelism = maxParallelism,
                CancellationToken      = cancel
            };

            Parallel.For
            (
                0,
                Math.Min(totalTiles, maxParallelism),
                parallelOptions,
                (_, state) =>
                {
                    ConcurrencySlots?.Wait(cancel);

                    try
                    {
                        if (Volatile.Read(ref nextTile) >= totalTiles - 1)
                            return;

                        var scratch = new ThreadScratch(spec.TileSizeXVoxels * spec.TileSizeZVoxels);

                        while (!state.ShouldExitCurrentIteration)
                        {
                            var index = Interlocked.Increment(ref nextTile);

                            if (index >= totalTiles)
                                break;

                            cancel.ThrowIfCancellationRequested();
                            var tileIndex = nonEmptyTiles[index];
                            var tileX     = tileIndex % spec.TilesPerAxis;
                            var tileZ     = tileIndex / spec.TilesPerAxis;
                            scratch.Reset();

                            builtResults[index] = BuildTile(tileX, tileZ, tileJobs[tileIndex]!, options, spec, scratch);

                            var done = Interlocked.Increment(ref completedTiles);
                            progress?.Report(done / (double)totalTiles);
                        }
                    }
                    finally
                    {
                        ConcurrencySlots?.Release();
                    }
                }
            );
        }
        else
            progress?.Report(1d);

        var totalDropDown   = 0;
        var totalUpwardJump = 0;

        foreach (var built in builtResults)
        {
            if (built == null)
                continue;

            totalDropDown   += built.DropDownLinks;
            totalUpwardJump += built.UpwardJumpLinks;

            if (built.MeshData != null)
                navMesh.AddTile(built.MeshData, 0, 0, out _);
        }

        var diveLayer = DiveLayerBuilder.Build(scene, cancel);
        var metadata = new NavDataMetadata
        (
            cacheKey,
            GroundNavCodec.FORMAT_VERSION,
            options.CustomizationVersion,
            options.ComputeBuildSignature()
        );

        return new(metadata, navMesh, totalDropDown, totalUpwardJump, diveLayer);
    }

    private static TileGridSpec CreateGridSpec()
    {
        var tilesPerAxis         = Math.Max(1, (int)MathF.Ceiling(WorldBounds.EXTENT / TILE_WORLD_SIZE));
        var tileWorldSize        = WorldBounds.EXTENT / tilesPerAxis;
        var walkableClimbVoxels  = (int)MathF.Floor(WorldCharacterPhysics.MAX_CLIMB_HEIGHT          / CELL_HEIGHT);
        var walkableHeightVoxels = (int)MathF.Ceiling(WorldCharacterPhysics.CHARACTER_HEIGHT        / CELL_HEIGHT);
        var walkableRadiusVoxels     = (int)MathF.Floor(WorldCharacterPhysics.COLLISION_SPHERE_RADIUS / CELL_SIZE);
        var maxSmoothSlopeStepVoxels = (int)MathF.Ceiling(CELL_SIZE * MathF.Tan(WorldCharacterPhysics.MAX_WALKABLE_SLOPE_DEG * (MathF.PI / 180f)) / CELL_HEIGHT);
        var normalCos                = MathF.Cos(WorldCharacterPhysics.MAX_WALKABLE_SLOPE_DEG * (MathF.PI / 180f));
        var borderSizeVoxels         = 3 + walkableRadiusVoxels;
        var borderSizeWorld          = borderSizeVoxels * CELL_SIZE;
        var tileSizeVoxels           = (int)MathF.Ceiling(tileWorldSize / CELL_SIZE) + (2 * borderSizeVoxels);

        return new
        (
            tilesPerAxis,
            tileWorldSize,
            1.0f / tileWorldSize,
            walkableClimbVoxels,
            walkableHeightVoxels,
            walkableRadiusVoxels,
            maxSmoothSlopeStepVoxels,
            normalCos * normalCos,
            borderSizeVoxels,
            borderSizeWorld,
            tileSizeVoxels,
            tileSizeVoxels
        );
    }

    private static List<GroundRasterizer.TileJob>?[] BucketScene
    (
        BuildScene   scene,
        TileGridSpec spec
    )
    {
        var tileCount = spec.TilesPerAxis * spec.TilesPerAxis;
        var buckets   = new List<GroundRasterizer.TileJob>?[tileCount];

        foreach (var mesh in scene.Meshes.Values)
        {
            foreach (var instance in mesh.Instances)
            {
                foreach (var part in mesh.Parts)
                {
                    if (part.Vertices.Count   == 0 ||
                        part.Primitives.Count == 0)
                        continue;

                    var worldBounds = GroundRasterizer.TransformBounds(instance.WorldTransform, part.LocalBounds);

                    if (worldBounds.Max.X < WorldBounds.MIN ||
                        worldBounds.Min.X > WorldBounds.MAX ||
                        worldBounds.Max.Z < WorldBounds.MIN ||
                        worldBounds.Min.Z > WorldBounds.MAX)
                        continue;

                    var minX = Math.Clamp
                    (
                        (int)MathF.Floor((worldBounds.Min.X - spec.BorderSizeWorld - WorldBounds.MIN) * spec.InvTileWorldSize),
                        0,
                        spec.TilesPerAxis - 1
                    );
                    var maxX = Math.Clamp
                    (
                        (int)MathF.Floor((worldBounds.Max.X + spec.BorderSizeWorld - WorldBounds.MIN) * spec.InvTileWorldSize),
                        0,
                        spec.TilesPerAxis - 1
                    );
                    var minZ = Math.Clamp
                    (
                        (int)MathF.Floor((worldBounds.Min.Z - spec.BorderSizeWorld - WorldBounds.MIN) * spec.InvTileWorldSize),
                        0,
                        spec.TilesPerAxis - 1
                    );
                    var maxZ = Math.Clamp
                    (
                        (int)MathF.Floor((worldBounds.Max.Z + spec.BorderSizeWorld - WorldBounds.MIN) * spec.InvTileWorldSize),
                        0,
                        spec.TilesPerAxis - 1
                    );

                    var job = new GroundRasterizer.TileJob(part, instance, worldBounds);

                    for (var z = minZ; z <= maxZ; ++z)
                    {
                        var rowBase = z * spec.TilesPerAxis;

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

        return buckets;
    }

    private static List<int> CollectNonEmptyTiles
    (
        List<GroundRasterizer.TileJob>?[] buckets
    )
    {
        var nonEmpty = new List<int>();

        for (var i = 0; i < buckets.Length; ++i)
            if (buckets[i] is { Count: > 0 })
                nonEmpty.Add(i);

        nonEmpty.Sort((lhs, rhs) => buckets[rhs]!.Count.CompareTo(buckets[lhs]!.Count));
        return nonEmpty;
    }

    private static TileBuildResult BuildTile
    (
        int                            tileX,
        int                            tileZ,
        List<GroundRasterizer.TileJob> jobs,
        GroundBuildOptions             options,
        TileGridSpec                   spec,
        ThreadScratch                  scratch
    )
    {
        var telemetry = scratch.Telemetry;
        var tileMin = new Vector3
        (
            WorldBounds.MIN + (tileX * spec.TileWorldSize) - spec.BorderSizeWorld,
            WorldBounds.MIN,
            WorldBounds.MIN + (tileZ * spec.TileWorldSize) - spec.BorderSizeWorld
        );
        var tileMax = new Vector3
        (
            WorldBounds.MIN + ((tileX + 1) * spec.TileWorldSize) + spec.BorderSizeWorld,
            WorldBounds.MAX,
            WorldBounds.MIN + ((tileZ + 1) * spec.TileWorldSize) + spec.BorderSizeWorld
        );

        var shf = new RcHeightfield
        (
            spec.TileSizeXVoxels,
            spec.TileSizeZVoxels,
            tileMin.ToRecast(),
            tileMax.ToRecast(),
            CELL_SIZE,
            CELL_HEIGHT,
            spec.BorderSizeVoxels,
            scratch.SpanPool,
            scratch.SpanBuffer
        );

        GroundRasterizer.RasterizeJobs
        (
            CollectionsMarshal.AsSpan(jobs),
            shf,
            spec.WalkableNormalThresholdSq,
            spec.WalkableClimbVoxels,
            spec.WalkableHeightVoxels,
            scratch.EnsureVertexBuffer
        );

        RcFilters.FilterLowHangingWalkableObstacles(telemetry, spec.WalkableClimbVoxels, shf);
        FilterSlopeAwareLedgeSpans(spec.WalkableHeightVoxels, spec.WalkableClimbVoxels, spec.MaxSmoothSlopeStepVoxels, shf);
        RcFilters.FilterWalkableLowHeightSpans(telemetry, spec.WalkableHeightVoxels, shf);

        var chf = RcCompacts.BuildCompactHeightfield(telemetry, spec.WalkableHeightVoxels, spec.WalkableClimbVoxels, shf);

        if (chf.spanCount == 0)
            return new(null, 0, 0);

        RcAreas.ErodeWalkableArea(telemetry, spec.WalkableRadiusVoxels, chf);
        RcAreas.MedianFilterWalkableArea(telemetry, chf);

        RcRegions.BuildDistanceField(telemetry, chf);
        RcRegions.BuildRegions(telemetry, chf, REGION_MIN_AREA, REGION_MERGE_AREA, scratch.WatershedWorkspace);

        const int POLY_MAX_EDGE_LEN_VOXELS = (int)(POLY_MAX_EDGE_LEN / CELL_SIZE);
        var cset = RcContours.BuildContours
        (
            telemetry,
            chf,
            POLY_MAX_SIMPLIFICATION_ERROR,
            POLY_MAX_EDGE_LEN_VOXELS,
            RcBuildContoursFlags.RC_CONTOUR_TESS_WALL_EDGES
        );

        var pmesh = RcMeshs.BuildPolyMesh(telemetry, cset, POLY_MAX_VERTS);

        if (pmesh.npolys == 0)
            return new(null, 0, 0);

        for (var i = 0; i < pmesh.npolys; ++i)
        {
            var (area, flags) = pmesh.areas[i] switch
            {
                0                      => (NavmeshArea.Null, NavmeshPolyFlags.None),
                (int)NavmeshArea.Water => (NavmeshArea.Water, NavmeshPolyFlags.Water),
                _                      => (NavmeshArea.Ground, NavmeshPolyFlags.Ground)
            };
            pmesh.areas[i] = (int)area;
            pmesh.flags[i] = (int)flags;
        }

        var dmesh = RcMeshDetails.BuildPolyMeshDetail
        (
            telemetry,
            pmesh,
            chf,
            CELL_SIZE   * DETAIL_SAMPLE_DIST,
            CELL_HEIGHT * DETAIL_MAX_SAMPLE_ERROR
        );

        var createParams = new DtNavMeshCreateParams
        {
            verts            = pmesh.verts,
            vertCount        = pmesh.nverts,
            polys            = pmesh.polys,
            polyFlags        = pmesh.flags,
            polyAreas        = pmesh.areas,
            polyCount        = pmesh.npolys,
            nvp              = pmesh.nvp,
            detailMeshes     = dmesh.meshes,
            detailVerts      = dmesh.verts,
            detailVertsCount = dmesh.nverts,
            detailTris       = dmesh.tris,
            detailTriCount   = dmesh.ntris,
            tileX            = tileX,
            tileZ            = tileZ,
            tileLayer        = 0,
            bmin             = pmesh.bmin,
            bmax             = pmesh.bmax,
            walkableHeight   = WorldCharacterPhysics.CHARACTER_HEIGHT,
            walkableRadius   = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
            walkableClimb    = WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
            cs               = CELL_SIZE,
            ch               = CELL_HEIGHT,
            buildBvTree      = true
        };

        var dropDownCount   = 0;
        var upwardJumpCount = 0;
        var acceptedLinks   = new HashSet<LinkDedupeKey>();

        if (options.GenerateDropDownLinks)
        {
            var builderResult   = new RcBuilderResult(tileX, tileZ, shf, chf, cset, pmesh, dmesh, telemetry);
            var jumpLinkBuilder = new DtJumpLinkBuilder([builderResult]);
            var cfg = new DtJumpLinkBuilderConfig
            (
                CELL_SIZE,
                CELL_HEIGHT,
                WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
                WorldCharacterPhysics.CHARACTER_HEIGHT,
                WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
                GROUND_TOLERANCE,
                -WorldCharacterPhysics.COLLISION_SPHERE_RADIUS * 0.2f,
                WorldCharacterPhysics.MOVE_SPEED,
                WorldCharacterPhysics.MOVE_SPEED,
                0f,
                WorldCharacterPhysics.GRAVITY,
                -DROP_DOWN_MAX_HEIGHT,
                -DROP_DOWN_MIN_HEIGHT
            );
            dropDownCount = AddJumpLinks
            (
                createParams,
                jumpLinkBuilder.Build(cfg, DtJumpLinkType.EDGE_CLIMB_DOWN),
                NavmeshArea.GeneratedDropDown,
                NavmeshPolyFlags.GeneratedDropDown,
                NavmeshOffMeshKind.GeneratedDropDown,
                acceptedLinks
            );
        }

        if (options.GenerateUpwardJumpLinks)
        {
            var upwardLinks = UpwardJumpLinkGenerator.Generate(chf);

            foreach (var link in upwardLinks)
            {
                var key = new LinkDedupeKey
                (
                    (int)NavmeshOffMeshKind.GeneratedUpwardJump,
                    Quantize(link.Start.X),
                    Quantize(link.Start.Y),
                    Quantize(link.Start.Z),
                    Quantize(link.End.X),
                    Quantize(link.End.Y),
                    Quantize(link.End.Z)
                );

                if (!acceptedLinks.Add(key))
                    continue;

                createParams.AddOffMeshConnection
                (
                    link.Start,
                    link.End,
                    WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
                    false,
                    0,
                    NavmeshArea.GeneratedUpwardJump,
                    NavmeshPolyFlags.GeneratedUpwardJump,
                    NavmeshOffMeshKind.GeneratedUpwardJump
                );
                upwardJumpCount++;
            }
        }

        var meshData = DtNavMeshBuilder.CreateNavMeshData(createParams);
        return new(meshData, dropDownCount, upwardJumpCount);
    }

    private static int AddJumpLinks
    (
        DtNavMeshCreateParams  createParams,
        List<DtJumpLink>       links,
        NavmeshArea            area,
        NavmeshPolyFlags       flags,
        NavmeshOffMeshKind     kind,
        HashSet<LinkDedupeKey> acceptedLinks
    )
    {
        var acceptedCount = 0;

        foreach (var link in links)
        {
            RcVec3f prev = default;

            for (var i = 0; i < link.startSamples.Length; ++i)
            {
                var p = link.startSamples[i].p;
                var q = link.endSamples[i].p;

                if (i                     != 0 &&
                    RcVec.Dist2D(prev, p) <= WorldCharacterPhysics.COLLISION_SPHERE_RADIUS)
                    continue;

                var start                = p.ToSystem();
                var end                  = q.ToSystem();
                var delta                = end                 - start;
                var horizontalDistanceSq = (delta.X * delta.X) + (delta.Z * delta.Z);
                var verticalDistanceAbs  = MathF.Abs(delta.Y);

                if (horizontalDistanceSq <= WorldCharacterPhysics.COLLISION_SPHERE_RADIUS * WorldCharacterPhysics.COLLISION_SPHERE_RADIUS &&
                    verticalDistanceAbs  <= WorldCharacterPhysics.MAX_CLIMB_HEIGHT        * 1.25f)
                    continue;

                if (verticalDistanceAbs > DROP_DOWN_MAX_HEIGHT + WorldCharacterPhysics.CHARACTER_HEIGHT)
                    continue;

                var key = new LinkDedupeKey
                (
                    (int)kind,
                    Quantize(start.X),
                    Quantize(start.Y),
                    Quantize(start.Z),
                    Quantize(end.X),
                    Quantize(end.Y),
                    Quantize(end.Z)
                );

                if (!acceptedLinks.Add(key))
                    continue;

                createParams.AddOffMeshConnection(start, end, WorldCharacterPhysics.COLLISION_SPHERE_RADIUS, false, 0, area, flags, kind);
                prev = p;
                acceptedCount++;
            }
        }

        return acceptedCount;
    }

    private static int Quantize
    (
        float value
    ) =>
        (int)MathF.Round(value * 4f);

    private static void FilterSlopeAwareLedgeSpans
    (
        int           walkableHeight,
        int           walkableClimb,
        int           maxSmoothSlopeStep,
        RcHeightfield heightfield
    )
    {
        var xSize = heightfield.width;
        var zSize = heightfield.height;
        var spans = heightfield.spans;
        var pool  = heightfield.spanPool;

        for (var z = 0; z < zSize; ++z)
        {
            var rowBase = z * xSize;

            for (var x = 0; x < xSize; ++x)
            for (var spanIndex = spans[x + rowBase]; spanIndex != 0; spanIndex = pool.Span(spanIndex).next)
            {
                ref var span = ref pool.Span(spanIndex);

                if (span.area == RcRecast.RC_NULL_AREA)
                    continue;

                var floor = span.smax;
                var ceiling = span.next != 0 ?
                                  pool.Span(span.next).smin :
                                  RcRecast.RC_SPAN_MAX_HEIGHT;

                var lowestNeighborFloorDifference   = RcRecast.RC_SPAN_MAX_HEIGHT;
                var lowestTraversableNeighborFloor  = floor;
                var highestTraversableNeighborFloor = floor;
                var maxAbsTraversableDifference     = 0;

                for (var direction = 0; direction < 4; ++direction)
                {
                    var neighborX = x + RcRecast.GetDirOffsetX(direction);
                    var neighborZ = z + RcRecast.GetDirOffsetY(direction);

                    if (neighborX < 0      ||
                        neighborZ < 0      ||
                        neighborX >= xSize ||
                        neighborZ >= zSize)
                    {
                        lowestNeighborFloorDifference = -walkableClimb - 1;
                        break;
                    }

                    var neighborSpanIndex = spans[neighborX + (neighborZ * xSize)];
                    var neighborCeiling = neighborSpanIndex != 0 ?
                                              pool.Span(neighborSpanIndex).smin :
                                              RcRecast.RC_SPAN_MAX_HEIGHT;

                    if (Math.Min(ceiling, neighborCeiling) - floor >= walkableHeight)
                    {
                        lowestNeighborFloorDifference = -walkableClimb - 1;
                        break;
                    }

                    for (; neighborSpanIndex != 0; neighborSpanIndex = pool.Span(neighborSpanIndex).next)
                    {
                        ref var neighborSpan  = ref pool.Span(neighborSpanIndex);
                        var     neighborFloor = neighborSpan.smax;

                        if (neighborFloor >= ceiling)
                            break;

                        neighborCeiling = neighborSpan.next != 0 ?
                                              pool.Span(neighborSpan.next).smin :
                                              RcRecast.RC_SPAN_MAX_HEIGHT;

                        if (Math.Min(ceiling, neighborCeiling) - Math.Max(floor, neighborFloor) < walkableHeight)
                            continue;

                        var neighborFloorDifference = neighborFloor - floor;
                        lowestNeighborFloorDifference = Math.Min(lowestNeighborFloorDifference, neighborFloorDifference);

                        if (Math.Abs(neighborFloorDifference) <= walkableClimb)
                        {
                            lowestTraversableNeighborFloor  = Math.Min(lowestTraversableNeighborFloor, neighborFloor);
                            highestTraversableNeighborFloor = Math.Max(highestTraversableNeighborFloor, neighborFloor);
                            maxAbsTraversableDifference     = Math.Max(maxAbsTraversableDifference, Math.Abs(neighborFloorDifference));
                        }
                        else if (neighborFloorDifference < -walkableClimb)
                            break;
                    }

                    if (lowestNeighborFloorDifference < -walkableClimb)
                        break;
                }

                if (lowestNeighborFloorDifference < -walkableClimb ||
                    (highestTraversableNeighborFloor - lowestTraversableNeighborFloor > walkableClimb &&
                     maxAbsTraversableDifference > maxSmoothSlopeStep))
                    span.area = RcRecast.RC_NULL_AREA;
            }
        }
    }
}
