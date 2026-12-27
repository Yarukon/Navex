using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Runtime.InteropServices;
using DotRecast.Core;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using DotRecast.Recast;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Build.Models;
using Navex.Core.Codec;
using Navex.Core.Data;
using Navex.Core.Data.Ground;
using Navex.Core.Extensions;
using Navex.Core.World;
using ZstdSharp;

namespace Navex.Core.Build.Ground;

using static DtDetour;

public sealed record GroundBuildProfile
(
    double WallMs,
    double BucketMs,
    double AddTileMs,
    double DiveLayerMs,
    int    NonEmptyTiles,
    int    TotalJobs,
    int    TotalPolys,
    int    TotalDropDownLinks,
    int    TotalUpwardJumpLinks,
    double RasterizeCpuMs,
    double FilterCpuMs,
    double CompactCpuMs,
    double RegionsCpuMs,
    double MeshCpuMs,
    double DropDownCpuMs,
    double UpwardJumpCpuMs,
    double DetourCpuMs,
    string SlowestTilesSummary,
    int    ReusedTiles = 0
)
{
    public string FormatSummary()
    {
        var reusePart = ReusedTiles > 0 ?
                            $" Reused={ReusedTiles}/{NonEmptyTiles}" :
                            string.Empty;
        return string.Create
        (
            CultureInfo.InvariantCulture,
            $"Wall={WallMs:F0}ms (Bucket={BucketMs:F0}, AddTile={AddTileMs:F0}, Dive={DiveLayerMs:F0}) | Tiles={NonEmptyTiles}{reusePart} Jobs={TotalJobs} Polys={TotalPolys} Links=D{TotalDropDownLinks}/U{TotalUpwardJumpLinks} | TileCPU(ms): Rast={RasterizeCpuMs:F0}, Filt={FilterCpuMs:F0}, Comp={CompactCpuMs:F0}, Reg={RegionsCpuMs:F0}, Mesh={MeshCpuMs:F0}, Drop={DropDownCpuMs:F0}, Up={UpwardJumpCpuMs:F0}, Detour={DetourCpuMs:F0} | SlowTiles=[{SlowestTilesSummary}]"
        );
    }
}

public sealed class GroundNavBuilder : IGroundBuilder
{
    private const float CELL_SIZE = 0.25f;

    private const float CELL_HEIGHT = 0.05f;

    private const float TILE_WORLD_SIZE = 64f;

    // Links may land in the neighbouring tile, so each tile also rasterises this far beyond its own area.
    private const float LINK_BORDER_WORLD_SIZE = 3.5f;

    // Half cells always kept clear of ledges, where the collision sphere alone would allow standing on the rim.
    private const int EROSION_EDGE_MARGIN = 3;

    private const int REGION_MIN_AREA = 48;

    private const int REGION_MERGE_AREA = 400;

    private const float POLY_MAX_EDGE_LEN = 12f;

    private const float POLY_MAX_SIMPLIFICATION_ERROR = 1.5f;

    private const int POLY_MAX_VERTS = 6;

    private const float DETAIL_SAMPLE_DIST = 6f;

    private const float DETAIL_MAX_SAMPLE_ERROR = 5f;

    private readonly record struct TileTimings
    (
        int  TileX,
        int  TileZ,
        int  Jobs,
        long TotalTicks,
        long RasterizeTicks,
        long FilterTicks,
        long CompactTicks,
        long RegionsTicks,
        long MeshTicks,
        long DropDownTicks,
        long UpwardJumpTicks,
        long DetourTicks,
        int  PolyCount
    );

    private sealed class TileBuildResult
    (
        DtMeshData? meshData,
        int         dropDownLinks,
        int         upwardJumpLinks,
        TileTimings timings
    )
    {
        public DtMeshData? MeshData { get; } = meshData;

        public int DropDownLinks { get; } = dropDownLinks;

        public int UpwardJumpLinks { get; } = upwardJumpLinks;

        public TileTimings Timings { get; } = timings;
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

    internal readonly record struct TileGridSpec
    (
        int   TilesPerAxis,
        float TileWorldSize,
        float InvTileWorldSize,
        int   WalkableClimbVoxels,
        int   WalkableHeightVoxels,
        int   WalkableRadiusVoxels,
        int   MaxSmoothSlopeStepVoxels,
        int   MaxGentleRampStepVoxels,
        float WalkableNormalThresholdSq,
        int   BorderSizeVoxels,
        float BorderSizeWorld,
        int   TileSizeXVoxels,
        int   TileSizeZVoxels
    );

    public int MaxDegreeOfParallelism { get; init; }

    public SemaphoreSlim? ConcurrencySlots { get; init; }

    public GroundBuildProfile? LastBuildProfile { get; private set; }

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

        var buildStartTicks = Stopwatch.GetTimestamp();
        var spec            = CreateGridSpec();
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

        var bucketStartTicks = Stopwatch.GetTimestamp();
        var tileJobs         = BucketScene(scene, spec);
        var nonEmptyTiles    = CollectNonEmptyTiles(tileJobs);
        var fingerprint      = SceneGeometryHasher.ComputeGroundFingerprint(scene, tileJobs, spec.TilesPerAxis);
        var bucketMs         = Stopwatch.GetElapsedTime(bucketStartTicks).TotalMilliseconds;
        var totalTiles       = nonEmptyTiles.Count;
        var builtResults     = new TileBuildResult?[totalTiles];
        var completedTiles   = 0;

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

        var addTileStartTicks = Stopwatch.GetTimestamp();
        var totalDropDown     = 0;
        var totalUpwardJump   = 0;
        var totalJobs         = 0;
        var totalPolys        = 0;
        var rastTicks         = 0L;
        var filterTicks       = 0L;
        var compactTicks      = 0L;
        var regionsTicks      = 0L;
        var meshTicks         = 0L;
        var dropDownTicks     = 0L;
        var upwardJumpTicks   = 0L;
        var detourTicks       = 0L;
        var tileTimings       = new List<TileTimings>(totalTiles);

        foreach (var built in builtResults)
        {
            if (built == null)
                continue;

            totalDropDown   += built.DropDownLinks;
            totalUpwardJump += built.UpwardJumpLinks;

            var t = built.Timings;
            totalJobs       += t.Jobs;
            totalPolys      += t.PolyCount;
            rastTicks       += t.RasterizeTicks;
            filterTicks     += t.FilterTicks;
            compactTicks    += t.CompactTicks;
            regionsTicks    += t.RegionsTicks;
            meshTicks       += t.MeshTicks;
            dropDownTicks   += t.DropDownTicks;
            upwardJumpTicks += t.UpwardJumpTicks;
            detourTicks     += t.DetourTicks;
            tileTimings.Add(t);

            if (built.MeshData != null)
                navMesh.AddTile(built.MeshData, 0, 0, out _);
        }

        UnlandableGroundMarker.Apply(navMesh, LogicalLinkSet.Empty);

        var addTileMs = Stopwatch.GetElapsedTime(addTileStartTicks).TotalMilliseconds;

        var diveStartTicks = Stopwatch.GetTimestamp();
        var diveLayer      = DiveLayerBuilder.Build(scene, cancel);
        var diveLayerMs    = Stopwatch.GetElapsedTime(diveStartTicks).TotalMilliseconds;
        var wallMs         = Stopwatch.GetElapsedTime(buildStartTicks).TotalMilliseconds;

        LastBuildProfile = new
        (
            wallMs,
            bucketMs,
            addTileMs,
            diveLayerMs,
            totalTiles,
            totalJobs,
            totalPolys,
            totalDropDown,
            totalUpwardJump,
            TicksToMs(rastTicks),
            TicksToMs(filterTicks),
            TicksToMs(compactTicks),
            TicksToMs(regionsTicks),
            TicksToMs(meshTicks),
            TicksToMs(dropDownTicks),
            TicksToMs(upwardJumpTicks),
            TicksToMs(detourTicks),
            FormatSlowestTiles(tileTimings)
        );

        var metadata = new NavDataMetadata
        (
            cacheKey,
            GroundNavCodec.FORMAT_VERSION,
            options.CustomizationVersion,
            options.ComputeBuildSignature()
        );

        return new(metadata, navMesh, totalDropDown, totalUpwardJump, diveLayer)
        {
            Fingerprint = fingerprint
        };
    }

    public void BuildIncrementalToFile
    (
        string                  cacheKey,
        BuildScene              scene,
        GroundBuildOptions      options,
        string                  outputPath,
        string?                 baseGroundPath = null,
        IBuildProgressReporter? progress       = null,
        CancellationToken       cancel         = default
    )
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(options);
        ArgumentException.ThrowIfNullOrWhiteSpace(outputPath);

        var buildStartTicks = Stopwatch.GetTimestamp();
        var spec            = CreateGridSpec();
        var meshParams = new DtNavMeshParams
        {
            orig       = WorldBounds.MinVector.ToRecast(),
            tileWidth  = spec.TileWorldSize,
            tileHeight = spec.TileWorldSize,
            maxTiles   = spec.TilesPerAxis * spec.TilesPerAxis,
            maxPolys   = 1 << DT_POLY_BITS
        };
        var buildSignature = options.ComputeBuildSignature();

        var bucketStartTicks = Stopwatch.GetTimestamp();
        var tileJobs         = BucketScene(scene, spec);
        var nonEmptyTiles    = CollectNonEmptyTiles(tileJobs);
        var fingerprint      = SceneGeometryHasher.ComputeGroundFingerprint(scene, tileJobs, spec.TilesPerAxis);
        var bucketMs         = Stopwatch.GetElapsedTime(bucketStartTicks).TotalMilliseconds;

        var totalTiles = nonEmptyTiles.Count;

        GroundReuseSource?                    reuseSource = null;
        Dictionary<int, GroundReuseTileEntry>? reuseMap   = null;
        var                                   reusedChunks = new List<GroundCompressedTileChunk>();
        byte[]?                               rawDiveBytes = null;

        if (!string.IsNullOrWhiteSpace(baseGroundPath) && File.Exists(baseGroundPath))
        {
            try
            {
                using var baseStream = new FileStream(baseGroundPath, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
                var       candidate  = GroundNavCodec.TryReadReuseSource(baseStream, options.CustomizationVersion, buildSignature);

                if (candidate != null &&
                    candidate.Fingerprint.TilesPerAxis == spec.TilesPerAxis &&
                    candidate.MaxVertsPerPoly == POLY_MAX_VERTS)
                {
                    reuseSource = candidate;
                    reuseMap    = new(candidate.Tiles.Length);

                    foreach (var entry in candidate.Tiles)
                        reuseMap[(entry.TileZ * spec.TilesPerAxis) + entry.TileX] = entry;

                    var tilesToCopy = new List<GroundReuseTileEntry>();

                    foreach (var tileIndex in nonEmptyTiles)
                    {
                        var hash = fingerprint.TileHashes[tileIndex];

                        if (!hash.IsZero &&
                            candidate.Fingerprint.TileHashes[tileIndex] == hash &&
                            reuseMap.TryGetValue(tileIndex, out var entry))
                            tilesToCopy.Add(entry);
                    }

                    tilesToCopy.Sort((a, b) => a.Offset.CompareTo(b.Offset));

                    foreach (var entry in tilesToCopy)
                    {
                        cancel.ThrowIfCancellationRequested();
                        var buf = GC.AllocateUninitializedArray<byte>(entry.CompressedBytes);
                        baseStream.Position = entry.Offset;
                        baseStream.ReadExactly(buf.AsSpan());
                        reusedChunks.Add(new(entry.TileX, entry.TileZ, buf, entry.CompressedBytes, entry.UncompressedBytes, entry.DropDownLinks, entry.UpwardJumpLinks));
                    }

                    if (candidate.Fingerprint.DiveHash == fingerprint.DiveHash &&
                        candidate.DiveLayerLength > 0)
                    {
                        rawDiveBytes        = GC.AllocateUninitializedArray<byte>(candidate.DiveLayerLength);
                        baseStream.Position = candidate.DiveLayerOffset;
                        baseStream.ReadExactly(rawDiveBytes.AsSpan());
                    }
                }
            }
            catch (OperationCanceledException)
            {
                throw;
            }
            catch
            {
                reuseSource = null;
                reuseMap    = null;
                reusedChunks.Clear();
                rawDiveBytes = null;
            }
        }

        var dirtyTiles      = new List<int>(totalTiles);
        var reusedTileCount = 0;

        foreach (var tileIndex in nonEmptyTiles)
        {
            var hash = fingerprint.TileHashes[tileIndex];

            if (reuseSource != null &&
                !hash.IsZero &&
                reuseSource.Fingerprint.TileHashes[tileIndex] == hash)
            {
                reusedTileCount++;
                continue;
            }

            dirtyTiles.Add(tileIndex);
        }

        var builtChunks    = new GroundCompressedTileChunk?[dirtyTiles.Count];
        var builtTimings   = new TileTimings?[dirtyTiles.Count];
        var completedTiles = reusedTileCount;

        progress?.Report(totalTiles > 0 ? completedTiles / (double)totalTiles : 0d);

        if (dirtyTiles.Count > 0)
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
                Math.Min(dirtyTiles.Count, maxParallelism),
                parallelOptions,
                (_, state) =>
                {
                    ConcurrencySlots?.Wait(cancel);

                    try
                    {
                        if (Volatile.Read(ref nextTile) >= dirtyTiles.Count - 1)
                            return;

                        var scratch = new ThreadScratch(spec.TileSizeXVoxels * spec.TileSizeZVoxels);
                        using var compressor = new Compressor(2);

                        while (!state.ShouldExitCurrentIteration)
                        {
                            var index = Interlocked.Increment(ref nextTile);

                            if (index >= dirtyTiles.Count)
                                break;

                            cancel.ThrowIfCancellationRequested();
                            var tileIndex = dirtyTiles[index];
                            var tileX     = tileIndex % spec.TilesPerAxis;
                            var tileZ     = tileIndex / spec.TilesPerAxis;
                            scratch.Reset();

                            var built = BuildTile(tileX, tileZ, tileJobs[tileIndex]!, options, spec, scratch);
                            builtTimings[index] = built.Timings;

                            if (built.MeshData != null)
                                builtChunks[index] = GroundNavCodec.CompressTile(built.MeshData, built.DropDownLinks, built.UpwardJumpLinks, compressor);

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

        var finalChunks = new List<GroundCompressedTileChunk>(reusedChunks.Count + dirtyTiles.Count);
        finalChunks.AddRange(reusedChunks);

        foreach (var chunk in builtChunks)
            if (chunk != null)
                finalChunks.Add(chunk);

        finalChunks.Sort((a, b) =>
        {
            var cmp = a.TileZ.CompareTo(b.TileZ);
            return cmp != 0 ? cmp : a.TileX.CompareTo(b.TileX);
        });

        var totalDropDown   = 0;
        var totalUpwardJump = 0;

        foreach (var chunk in finalChunks)
        {
            totalDropDown   += chunk.DropDownLinks;
            totalUpwardJump += chunk.UpwardJumpLinks;
        }

        var totalJobs       = 0;
        var totalPolys      = 0;
        var rastTicks       = 0L;
        var filterTicks     = 0L;
        var compactTicks    = 0L;
        var regionsTicks    = 0L;
        var meshTicks       = 0L;
        var dropDownTicks   = 0L;
        var upwardJumpTicks = 0L;
        var detourTicks     = 0L;
        var tileTimings     = new List<TileTimings>(dirtyTiles.Count);

        foreach (var maybeTiming in builtTimings)
        {
            if (maybeTiming is not { } t)
                continue;

            totalJobs       += t.Jobs;
            totalPolys      += t.PolyCount;
            rastTicks       += t.RasterizeTicks;
            filterTicks     += t.FilterTicks;
            compactTicks    += t.CompactTicks;
            regionsTicks    += t.RegionsTicks;
            meshTicks       += t.MeshTicks;
            dropDownTicks   += t.DropDownTicks;
            upwardJumpTicks += t.UpwardJumpTicks;
            detourTicks     += t.DetourTicks;
            tileTimings.Add(t);
        }

        var diveStartTicks = Stopwatch.GetTimestamp();
        var builtDiveLayer = rawDiveBytes == null ?
                                 DiveLayerBuilder.Build(scene, cancel) :
                                 null;
        var diveLayerMs = Stopwatch.GetElapsedTime(diveStartTicks).TotalMilliseconds;

        var encodeStartTicks = Stopwatch.GetTimestamp();
        Directory.CreateDirectory(Path.GetDirectoryName(outputPath) ?? ".");
        var metadata = new NavDataMetadata
        (
            cacheKey,
            GroundNavCodec.FORMAT_VERSION,
            options.CustomizationVersion,
            buildSignature
        );
        var codec = new GroundNavCodec();

        using (var stream = new FileStream(outputPath, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 22, FileOptions.SequentialScan))
        using (var writer = new BinaryWriter(stream, System.Text.Encoding.UTF8, true))
        {
            codec.WriteFromChunks
            (
                writer,
                metadata,
                meshParams,
                POLY_MAX_VERTS,
                totalDropDown,
                totalUpwardJump,
                fingerprint,
                finalChunks,
                w =>
                {
                    if (rawDiveBytes != null)
                        w.BaseStream.Write(rawDiveBytes, 0, rawDiveBytes.Length);
                    else
                        GroundNavCodec.WriteDiveLayer(w, builtDiveLayer!);
                }
            );
            writer.Flush();
            stream.Flush();
        }

        var writeMs = Stopwatch.GetElapsedTime(encodeStartTicks).TotalMilliseconds;
        var wallMs  = Stopwatch.GetElapsedTime(buildStartTicks).TotalMilliseconds;

        LastBuildProfile = new
        (
            wallMs,
            bucketMs,
            writeMs,
            diveLayerMs,
            totalTiles,
            totalJobs,
            totalPolys,
            totalDropDown,
            totalUpwardJump,
            TicksToMs(rastTicks),
            TicksToMs(filterTicks),
            TicksToMs(compactTicks),
            TicksToMs(regionsTicks),
            TicksToMs(meshTicks),
            TicksToMs(dropDownTicks),
            TicksToMs(upwardJumpTicks),
            TicksToMs(detourTicks),
            FormatSlowestTiles(tileTimings),
            reusedTileCount
        );
    }

    /// <summary>
    ///     Detour budgets two links per off-mesh start, but one landing in another tile needs a third.
    /// </summary>
    private static void ReserveCrossTileLinks
    (
        DtMeshData? meshData
    )
    {
        if (meshData?.offMeshCons == null)
            return;

        for (var i = 0; i < meshData.header.offMeshConCount; ++i)
        {
            if (meshData.offMeshCons[i].side != 0xff)
                meshData.header.maxLinkCount++;
        }
    }

    internal static TileGridSpec CreateGridSpec()
    {
        var tilesPerAxis         = Math.Max(1, (int)MathF.Ceiling(WorldBounds.EXTENT / TILE_WORLD_SIZE));
        var tileWorldSize        = WorldBounds.EXTENT / tilesPerAxis;
        var walkableClimbVoxels  = (int)MathF.Floor(WorldCharacterPhysics.MAX_CLIMB_HEIGHT          / CELL_HEIGHT);
        var walkableHeightVoxels = (int)MathF.Ceiling(WorldCharacterPhysics.CHARACTER_HEIGHT        / CELL_HEIGHT);
        var walkableRadiusVoxels     = (int)MathF.Floor(WorldCharacterPhysics.COLLISION_SPHERE_RADIUS / CELL_SIZE);
        var maxSmoothSlopeStepVoxels = (int)MathF.Ceiling(CELL_SIZE * MathF.Tan(WorldCharacterPhysics.MAX_WALKABLE_SLOPE_DEG * (MathF.PI / 180f)) / CELL_HEIGHT);
        var maxGentleRampStepVoxels  = (int)MathF.Ceiling(CELL_SIZE * MathF.Tan(38f * (MathF.PI / 180f)) / CELL_HEIGHT);
        var normalCos                = MathF.Cos(WorldCharacterPhysics.MAX_WALKABLE_SLOPE_DEG * (MathF.PI / 180f));
        var borderSizeVoxels         = Math.Max(3 + walkableRadiusVoxels, (int)MathF.Ceiling(LINK_BORDER_WORLD_SIZE / CELL_SIZE));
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
            maxGentleRampStepVoxels,
            normalCos * normalCos,
            borderSizeVoxels,
            borderSizeWorld,
            tileSizeVoxels,
            tileSizeVoxels
        );
    }

    internal static List<GroundRasterizer.TileJob>?[] BucketScene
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

                    var tileSpanCount = (maxX - minX + 1) * (maxZ - minZ + 1);
                    Vector3[]? pretransformed = null;

                    if (tileSpanCount > 1 && !instance.WorldTransform.IsIdentity)
                    {
                        var srcVerts  = part.VertexSpan;
                        var transform = instance.WorldTransform;
                        pretransformed = new Vector3[srcVerts.Length];

                        for (var i = 0; i < srcVerts.Length; ++i)
                            pretransformed[i] = transform.TransformCoordinate(srcVerts[i]);
                    }

                    var hasWalkableCandidate = HasWalkableCandidate(part, instance, pretransformed, spec.WalkableNormalThresholdSq);
                    var job                  = new GroundRasterizer.TileJob(part, instance, worldBounds, pretransformed, hasWalkableCandidate, mesh.MeshType);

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
        {
            var jobs = buckets[i];

            if (jobs is not { Count: > 0 })
                continue;

            var hasWalkable = false;

            foreach (var job in jobs)
            {
                if (job.HasWalkableCandidate)
                {
                    hasWalkable = true;
                    break;
                }
            }

            if (hasWalkable)
                nonEmpty.Add(i);
        }

        nonEmpty.Sort((lhs, rhs) => buckets[rhs]!.Count.CompareTo(buckets[lhs]!.Count));
        return nonEmpty;
    }

    private static bool HasWalkableCandidate
    (
        MeshPart     part,
        MeshInstance instance,
        Vector3[]?   pretransformed,
        float        walkableNormalThresholdSq
    )
    {
        var hasMaterialMask = instance.MaterialMask != 0;
        var forceClear      = instance.ForceClearPrimFlags;
        var forceSet        = instance.ForceSetPrimFlags;
        var hasWorldVerts   = pretransformed != null || instance.WorldTransform.IsIdentity;
        var worldVerts      = pretransformed != null ?
                                  pretransformed.AsSpan() :
                                  part.VertexSpan;

        foreach (ref readonly var prim in part.PrimitiveSpan)
        {
            var flags = hasMaterialMask ?
                            instance.GetPrimitiveFlags(prim) :
                            (prim.Flags & ~forceClear) | forceSet;

            if ((flags & (PrimitiveFlags.Ignore | PrimitiveFlags.VolumeOnly | PrimitiveFlags.ForceUnwalkable)) != 0)
                continue;

            if (flags.HasFlag(PrimitiveFlags.ForceWalkable))
                return true;

            if (!hasWorldVerts)
                return true;

            var v1    = worldVerts[prim.V1];
            var v2    = worldVerts[prim.V2];
            var v3    = worldVerts[prim.V3];
            var cross = Vector3.Cross(v2 - v1, v3 - v1);
            var lenSq = cross.LengthSquared();

            if (lenSq <= 0f || cross.Y <= 0f)
                continue;

            if (flags.HasFlag(PrimitiveFlags.WaterSurface) ||
                cross.Y * cross.Y >= walkableNormalThresholdSq * lenSq)
                return true;
        }

        return false;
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
        var tileStartTicks = Stopwatch.GetTimestamp();
        var telemetry      = scratch.Telemetry;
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

        var t0 = Stopwatch.GetTimestamp();
        GroundRasterizer.RasterizeJobs
        (
            CollectionsMarshal.AsSpan(jobs),
            shf,
            spec.WalkableNormalThresholdSq,
            spec.WalkableClimbVoxels,
            spec.WalkableHeightVoxels,
            scratch.EnsureVertexBuffer
        );
        var t1             = Stopwatch.GetTimestamp();
        var rasterizeTicks = t1 - t0;

        GroundRasterizer.ClearStandaloneSteepWalls(shf);
        RcFilters.FilterLowHangingWalkableObstacles(telemetry, spec.WalkableClimbVoxels, shf);
        FilterSlopeAwareLedgeSpans(spec.WalkableHeightVoxels, spec.WalkableClimbVoxels, spec.MaxSmoothSlopeStepVoxels, spec.MaxGentleRampStepVoxels, shf);
        RcFilters.FilterWalkableLowHeightSpans(telemetry, spec.WalkableHeightVoxels, shf);
        var t2          = Stopwatch.GetTimestamp();
        var filterTicks = t2 - t1;

        var chf = RcCompacts.BuildCompactHeightfield(telemetry, spec.WalkableHeightVoxels, spec.WalkableClimbVoxels, shf);

        if (chf.spanCount == 0)
        {
            var compactOnlyTicks = Stopwatch.GetTimestamp() - t2;
            return new
            (
                null,
                0,
                0,
                new(tileX, tileZ, jobs.Count, Stopwatch.GetTimestamp() - tileStartTicks, rasterizeTicks, filterTicks, compactOnlyTicks, 0, 0, 0, 0, 0, 0)
            );
        }

        var forceWalkableSpans = CollectForceWalkableSpans(chf);

        RcAreas.ErodeWalkableAreaWithSphere
        (
            telemetry,
            shf,
            spec.WalkableRadiusVoxels,
            EROSION_EDGE_MARGIN,
            WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y,
            WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
            chf
        );

        if (forceWalkableSpans != null)
        {
            for (var i = 0; i < forceWalkableSpans.Count; ++i)
                chf.areas[forceWalkableSpans[i].SpanIndex] = (int)NavmeshArea.Ground;
        }

        if (options.ClassifyUnlandableGround)
            UnlandableGroundClassifier.MarkAreas(CollectionsMarshal.AsSpan(jobs), chf);

        MedianFilterWalkableArea(chf);
        var t3           = Stopwatch.GetTimestamp();
        var compactTicks = t3 - t2;

        RcRegions.BuildDistanceField(telemetry, chf);
        RcRegions.BuildRegions(telemetry, chf, REGION_MIN_AREA, REGION_MERGE_AREA, scratch.WatershedWorkspace);

        HashSet<int>? protectedRegions = null;

        if (forceWalkableSpans != null)
        {
            RestoreSmallForceWalkableRegions(chf, forceWalkableSpans);
            protectedRegions = [];

            for (var i = 0; i < forceWalkableSpans.Count; ++i)
            {
                var reg = chf.spans[forceWalkableSpans[i].SpanIndex].reg;

                if (reg != 0)
                    protectedRegions.Add(reg);
            }
        }

        GroundInsideSolidFilter.DropRegionsInsideSolids
        (
            CollectionsMarshal.AsSpan(jobs),
            chf,
            protectedRegions,
            scratch.EnsureVertexBuffer
        );
        var t4           = Stopwatch.GetTimestamp();
        var regionsTicks = t4 - t3;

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
        {
            var meshOnlyTicks = Stopwatch.GetTimestamp() - t4;
            return new
            (
                null,
                0,
                0,
                new(tileX, tileZ, jobs.Count, Stopwatch.GetTimestamp() - tileStartTicks, rasterizeTicks, filterTicks, compactTicks, regionsTicks, meshOnlyTicks, 0, 0, 0, 0)
            );
        }

        for (var i = 0; i < pmesh.npolys; ++i)
        {
            var (area, flags) = pmesh.areas[i] switch
            {
                0                      => (NavmeshArea.Null, NavmeshPolyFlags.None),
                (int)NavmeshArea.Water => (NavmeshArea.Water, NavmeshPolyFlags.Water),
                UnlandableGroundClassifier.UNLANDABLE_AREA
                                       => (NavmeshArea.Ground, NavmeshPolyFlags.Ground | NavmeshPolyFlags.Unlandable),
                _                      => (NavmeshArea.Ground, NavmeshPolyFlags.Ground)
            };
            pmesh.areas[i] = (int)area;
            pmesh.flags[i] = (int)flags;
        }

        UnlandableGroundClassifier.RestoreAreas(chf);

        var dmesh = RcMeshDetails.BuildPolyMeshDetail
        (
            telemetry,
            pmesh,
            chf,
            CELL_SIZE   * DETAIL_SAMPLE_DIST,
            CELL_HEIGHT * DETAIL_MAX_SAMPLE_ERROR
        );
        var t5        = Stopwatch.GetTimestamp();
        var meshTicks = t5 - t4;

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
        var dropDownTicks   = 0L;
        var upwardJumpTicks = 0L;
        var acceptedLinks   = new HashSet<LinkDedupeKey>();

        List<DropDownLinkGenerator.DropDownLink>?    dropDownLinks = null;
        List<UpwardJumpLinkGenerator.UpwardJumpLink>? upwardLinks   = null;

        if (options.GenerateDropDownLinks)
        {
            var linkStart = Stopwatch.GetTimestamp();
            dropDownLinks = DropDownLinkGenerator.Generate(shf, chf, pmesh);
            dropDownTicks = Stopwatch.GetTimestamp() - linkStart;
        }

        if (options.GenerateUpwardJumpLinks)
        {
            var linkStart   = Stopwatch.GetTimestamp();
            upwardLinks     = UpwardJumpLinkGenerator.Generate(shf, chf, pmesh);
            upwardJumpTicks = Stopwatch.GetTimestamp() - linkStart;
        }

        if (dropDownLinks is { Count: > 0 } || upwardLinks is { Count: > 0 })
        {
            GroundPerchPruner.Prune
            (
                pmesh,
                protectedRegions,
                dropDownLinks ?? [],
                upwardLinks   ?? []
            );
        }

        if (dropDownLinks != null)
        {
            foreach (var link in dropDownLinks)
            {
                var key = new LinkDedupeKey
                (
                    (int)NavmeshOffMeshKind.GeneratedDropDown,
                    Quantize(link.Start.X),
                    Quantize(link.Start.Y),
                    Quantize(link.Start.Z),
                    Quantize(link.End.X),
                    Quantize(link.End.Y),
                    Quantize(link.End.Z)
                );

                if (!acceptedLinks.Add(key))
                    continue;

                if (createParams.AddOffMeshConnection
                    (
                        link.Start,
                        link.End,
                        WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
                        false,
                        0,
                        NavmeshArea.GeneratedDropDown,
                        NavmeshPolyFlags.GeneratedDropDown,
                        NavmeshOffMeshKind.GeneratedDropDown
                    ))
                    dropDownCount++;
            }
        }

        if (upwardLinks != null)
        {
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

                if (createParams.AddOffMeshConnection
                    (
                        link.Start,
                        link.End,
                        WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
                        false,
                        0,
                        NavmeshArea.GeneratedUpwardJump,
                        NavmeshPolyFlags.GeneratedUpwardJump,
                        NavmeshOffMeshKind.GeneratedUpwardJump
                    ))
                    upwardJumpCount++;
            }
        }

        var detourStart = Stopwatch.GetTimestamp();
        var meshData    = DtNavMeshBuilder.CreateNavMeshData(createParams);
        ReserveCrossTileLinks(meshData);
        var detourEnd   = Stopwatch.GetTimestamp();
        var timings = new TileTimings
        (
            tileX,
            tileZ,
            jobs.Count,
            detourEnd - tileStartTicks,
            rasterizeTicks,
            filterTicks,
            compactTicks,
            regionsTicks,
            meshTicks,
            dropDownTicks,
            upwardJumpTicks,
            detourEnd - detourStart,
            pmesh.npolys
        );
        return new(meshData, dropDownCount, upwardJumpCount, timings);
    }

    private static double TicksToMs
    (
        long ticks
    ) =>
        ticks * 1000d / Stopwatch.Frequency;

    private static string FormatSlowestTiles
    (
        List<TileTimings> timings
    )
    {
        if (timings.Count == 0)
            return "none";

        timings.Sort((lhs, rhs) => rhs.TotalTicks.CompareTo(lhs.TotalTicks));
        var count = Math.Min(3, timings.Count);
        var parts = new string[count];

        for (var i = 0; i < count; ++i)
        {
            var t = timings[i];
            var (topStage, topTicks) = GetDominantStage(t);
            parts[i] = string.Create
            (
                CultureInfo.InvariantCulture,
                $"({t.TileX},{t.TileZ}) {TicksToMs(t.TotalTicks):F0}ms/j{t.Jobs}/{topStage}={TicksToMs(topTicks):F0}"
            );
        }

        return string.Join("; ", parts);
    }

    private static (string Stage, long Ticks) GetDominantStage
    (
        TileTimings t
    )
    {
        var bestStage = "Rast";
        var bestTicks = t.RasterizeTicks;

        if (t.FilterTicks     > bestTicks) { bestStage = "Filt";   bestTicks = t.FilterTicks; }
        if (t.CompactTicks    > bestTicks) { bestStage = "Comp";   bestTicks = t.CompactTicks; }
        if (t.RegionsTicks    > bestTicks) { bestStage = "Reg";    bestTicks = t.RegionsTicks; }
        if (t.MeshTicks       > bestTicks) { bestStage = "Mesh";   bestTicks = t.MeshTicks; }
        if (t.DropDownTicks   > bestTicks) { bestStage = "Drop";   bestTicks = t.DropDownTicks; }
        if (t.UpwardJumpTicks > bestTicks) { bestStage = "Up";     bestTicks = t.UpwardJumpTicks; }
        if (t.DetourTicks     > bestTicks) { bestStage = "Detour"; bestTicks = t.DetourTicks; }

        return (bestStage, bestTicks);
    }

    private static int Quantize
    (
        float value
    ) =>
        (int)MathF.Round(value * 4f);

    private static void MedianFilterWalkableArea
    (
        RcCompactHeightfield chf
    )
    {
        var spanCount      = chf.spanCount;
        var srcAreas       = chf.areas;
        var firstArea      = RcRecast.RC_NULL_AREA;
        var hasMultiple    = false;

        for (var i = 0; i < spanCount; ++i)
        {
            var area = srcAreas[i];

            if (area == RcRecast.RC_NULL_AREA)
                continue;

            if (firstArea == RcRecast.RC_NULL_AREA)
                firstArea = area;
            else if (area != firstArea)
            {
                hasMultiple = true;
                break;
            }
        }

        if (!hasMultiple)
            return;

        var xSize = chf.width;
        var zSize = chf.height;
        var cells = chf.cells;
        var spans = chf.spans;
        var areas = new int[spanCount];
        Span<int> neighborAreas = stackalloc int[9];

        for (var z = 0; z < zSize; ++z)
        {
            var rowBase = z * xSize;

            for (var x = 0; x < xSize; ++x)
            {
                ref readonly var cell         = ref cells[rowBase + x];
                var              maxSpanIndex = cell.index + cell.count;

                for (var spanIndex = cell.index; spanIndex < maxSpanIndex; ++spanIndex)
                {
                    var currentArea = srcAreas[spanIndex];

                    if (currentArea == RcRecast.RC_NULL_AREA)
                    {
                        areas[spanIndex] = currentArea;
                        continue;
                    }

                    neighborAreas.Fill(currentArea);
                    ref readonly var span = ref spans[spanIndex];

                    for (var dir = 0; dir < 4; ++dir)
                    {
                        var con = RcRecast.GetCon(in span, dir);

                        if (con == RcRecast.RC_NOT_CONNECTED)
                            continue;

                        var (dx, dz) = dir switch
                        {
                            0 => (-1, 0),
                            1 => (0, 1),
                            2 => (1, 0),
                            _ => (0, -1)
                        };
                        var aX     = x + dx;
                        var aZ     = z + dz;
                        var aIndex = cells[aX + (aZ * xSize)].index + con;
                        var aArea  = srcAreas[aIndex];

                        if (aArea != RcRecast.RC_NULL_AREA)
                            neighborAreas[dir * 2] = aArea;

                        ref readonly var aSpan = ref spans[aIndex];
                        var              dir2  = (dir + 1) & 0x3;
                        var              con2  = RcRecast.GetCon(in aSpan, dir2);

                        if (con2 != RcRecast.RC_NOT_CONNECTED)
                        {
                            var (dx2, dz2) = dir2 switch
                            {
                                0 => (-1, 0),
                                1 => (0, 1),
                                2 => (1, 0),
                                _ => (0, -1)
                            };
                            var bX     = aX + dx2;
                            var bZ     = aZ + dz2;
                            var bIndex = cells[bX + (bZ * xSize)].index + con2;
                            var bArea  = srcAreas[bIndex];

                            if (bArea != RcRecast.RC_NULL_AREA)
                                neighborAreas[(dir * 2) + 1] = bArea;
                        }
                    }

                    for (var i = 1; i < 9; ++i)
                    {
                        var value = neighborAreas[i];
                        var j     = i - 1;

                        while (j >= 0 && neighborAreas[j] > value)
                        {
                            neighborAreas[j + 1] = neighborAreas[j];
                            j--;
                        }

                        neighborAreas[j + 1] = value;
                    }

                    areas[spanIndex] = neighborAreas[4];
                }
            }
        }

        chf.areas = areas;
    }

    private static List<(int X, int Z, int SpanIndex)>? CollectForceWalkableSpans
    (
        RcCompactHeightfield chf
    )
    {
        List<(int X, int Z, int SpanIndex)>? list  = null;
        var                                  w     = chf.width;
        var                                  h     = chf.height;
        var                                  cells = chf.cells;
        var                                  areas = chf.areas;

        for (var z = 0; z < h; ++z)
        {
            var rowBase = z * w;

            for (var x = 0; x < w; ++x)
            {
                ref readonly var cell         = ref cells[rowBase + x];
                var              maxSpanIndex = cell.index + cell.count;

                for (var spanIndex = cell.index; spanIndex < maxSpanIndex; ++spanIndex)
                {
                    if (areas[spanIndex] != GroundRasterizer.FORCE_WALKABLE_AREA)
                        continue;

                    list ??= [];
                    list.Add((x, z, spanIndex));
                }
            }
        }

        return list;
    }

    private static void RestoreSmallForceWalkableRegions
    (
        RcCompactHeightfield               chf,
        List<(int X, int Z, int SpanIndex)> seeds
    )
    {
        var                                  w            = chf.width;
        var                                  h            = chf.height;
        var                                  border       = chf.borderSize;
        var                                  nextRegionId = chf.maxRegions;
        var                                  cells        = chf.cells;
        var                                  spans        = chf.spans;
        var                                  areas        = chf.areas;
        Queue<(int X, int Z, int SpanIndex)>? queue       = null;
        HashSet<int>?                        usedColumns  = null;

        for (var i = 0; i < seeds.Count; ++i)
        {
            var (sx, sz, sIdx) = seeds[i];

            if (sx < border || sx >= w - border || sz < border || sz >= h - border)
                continue;

            if (spans[sIdx].reg != 0)
                continue;

            var targetArea = areas[sIdx];

            if (targetArea == RcRecast.RC_NULL_AREA)
                continue;

            var regId = ++nextRegionId;
            queue       ??= new();
            usedColumns ??= new();
            queue.Clear();
            usedColumns.Clear();

            SetRegion(spans, sIdx, regId);
            usedColumns.Add(sx + (sz * w));
            queue.Enqueue((sx, sz, sIdx));

            while (queue.Count > 0)
            {
                var (x, z, spanIdx) = queue.Dequeue();
                ref readonly var span = ref spans[spanIdx];

                for (var dir = 0; dir < 4; ++dir)
                {
                    var con = RcRecast.GetCon(in span, dir);

                    if (con == RcRecast.RC_NOT_CONNECTED)
                        continue;

                    var (dx, dz) = dir switch
                    {
                        0 => (-1, 0),
                        1 => (0, 1),
                        2 => (1, 0),
                        _ => (0, -1)
                    };
                    var nx = x + dx;
                    var nz = z + dz;

                    if (nx < border || nx >= w - border || nz < border || nz >= h - border)
                        continue;

                    var col  = nx + (nz * w);
                    var nIdx = cells[col].index + con;

                    if (spans[nIdx].reg != 0 || areas[nIdx] != targetArea || !usedColumns.Add(col))
                        continue;

                    SetRegion(spans, nIdx, regId);
                    queue.Enqueue((nx, nz, nIdx));
                }
            }
        }

        chf.maxRegions = nextRegionId;

        static void SetRegion(RcCompactSpan[] spans, int index, int reg)
        {
            ref readonly var current = ref spans[index];
            var builder = new RcCompactSpanBuilder
            {
                y   = current.y,
                reg = reg,
                con = current.con,
                h   = current.h
            };
            spans[index] = new(in builder);
        }
    }

    private static void FilterSlopeAwareLedgeSpans
    (
        int           walkableHeight,
        int           walkableClimb,
        int           maxSmoothSlopeStep,
        int           maxGentleRampStep,
        RcHeightfield heightfield
    )
    {
        var xSize = heightfield.width;
        var zSize = heightfield.height;
        var spans = heightfield.spans;
        var pool  = heightfield.spanPool;

        List<(int X, int Z, uint SpanIndex)>? wallAboveSpans = null;

        // Pass 1：先过滤普通可行走面与齐平陡边（GROUND_WITH_WALL_AREA），保留 WALL_ABOVE_GROUND_AREA 留待第二遍
        for (var z = 0; z < zSize; ++z)
        {
            var rowBase = z * xSize;

            for (var x = 0; x < xSize; ++x)
            for (var spanIndex = spans[x + rowBase]; spanIndex != 0; spanIndex = pool.Span(spanIndex).next)
            {
                ref var span = ref pool.Span(spanIndex);

                if (span.area is RcRecast.RC_NULL_AREA or GroundRasterizer.FORCE_WALKABLE_AREA)
                    continue;

                if (span.area == GroundRasterizer.WALL_ABOVE_GROUND_AREA)
                {
                    wallAboveSpans ??= [];
                    wallAboveSpans.Add((x, z, spanIndex));
                    continue;
                }

                var isWallFlush = span.area == GroundRasterizer.GROUND_WITH_WALL_AREA;
                EvaluateLedgeNeighbors
                (
                    x,
                    z,
                    spanIndex,
                    xSize,
                    zSize,
                    walkableHeight,
                    walkableClimb,
                    spans,
                    pool,
                    checkWalkableTopNeighbor: false,
                    out var lowestNeighborFloorDifference,
                    out var lowestTraversableNeighborFloor,
                    out var highestTraversableNeighborFloor,
                    out _
                );

                var floor         = span.smax;
                var lowerStep     = floor - lowestTraversableNeighborFloor;
                var upperStep     = highestTraversableNeighborFloor - floor;
                var isSmoothSlope = !isWallFlush &&
                                    lowerStep <= maxSmoothSlopeStep &&
                                    upperStep <= maxSmoothSlopeStep;
                var isStepOntoGentleRamp = Math.Min(lowerStep, upperStep) <= maxGentleRampStep;

                if (lowestNeighborFloorDifference < -walkableClimb ||
                    (highestTraversableNeighborFloor - lowestTraversableNeighborFloor > walkableClimb &&
                     !isSmoothSlope &&
                     !isStepOntoGentleRamp))
                    span.area = RcRecast.RC_NULL_AREA;
                else if (isWallFlush)
                    span.area = (int)NavmeshArea.Ground;
            }
        }

        if (wallAboveSpans is not { Count: > 0 })
            return;

        // Pass 2：高出底面的陡墙（WALL_ABOVE_GROUND_AREA）仅当它紧贴相邻有效可行走顶面（例如可跨越台阶立面）时才保留；
        // 独立突起的矮陡障碍/桶沿/石棱没有邻接高处可行走地面支撑，直接标为不可行走，且禁止陡墙之间链式爬升。
        List<uint>? promotedWallAbove = null;

        for (var i = 0; i < wallAboveSpans.Count; ++i)
        {
            var (x, z, spanIndex) = wallAboveSpans[i];
            ref var span = ref pool.Span(spanIndex);

            EvaluateLedgeNeighbors
            (
                x,
                z,
                spanIndex,
                xSize,
                zSize,
                walkableHeight,
                walkableClimb,
                spans,
                pool,
                checkWalkableTopNeighbor: true,
                out var lowestNeighborFloorDifference,
                out var lowestTraversableNeighborFloor,
                out var highestTraversableNeighborFloor,
                out var hasWalkableTopNeighbor
            );

            if (!hasWalkableTopNeighbor ||
                lowestNeighborFloorDifference < -walkableClimb ||
                highestTraversableNeighborFloor - lowestTraversableNeighborFloor > walkableClimb)
                span.area = RcRecast.RC_NULL_AREA;
            else
            {
                promotedWallAbove ??= [];
                promotedWallAbove.Add(spanIndex);
            }
        }

        if (promotedWallAbove != null)
        {
            for (var i = 0; i < promotedWallAbove.Count; ++i)
                pool.Span(promotedWallAbove[i]).area = (int)NavmeshArea.Ground;
        }
    }

    private static void EvaluateLedgeNeighbors
    (
        int        x,
        int        z,
        uint       spanIndex,
        int        xSize,
        int        zSize,
        int        walkableHeight,
        int        walkableClimb,
        uint[]     spans,
        RcSpanPool pool,
        bool       checkWalkableTopNeighbor,
        out int    lowestNeighborFloorDifference,
        out int    lowestTraversableNeighborFloor,
        out int    highestTraversableNeighborFloor,
        out bool   hasWalkableTopNeighbor
    )
    {
        ref readonly var span = ref pool.Span(spanIndex);
        var              floor = span.smax;
        var ceiling = span.next != 0 ?
                          pool.Span(span.next).smin :
                          RcRecast.RC_SPAN_MAX_HEIGHT;

        lowestNeighborFloorDifference   = RcRecast.RC_SPAN_MAX_HEIGHT;
        lowestTraversableNeighborFloor  = floor;
        highestTraversableNeighborFloor = floor;
        hasWalkableTopNeighbor          = false;

        for (var direction = 0; direction < 4; ++direction)
        {
            var neighborX = x + direction switch
            {
                0 => -1,
                2 => 1,
                _ => 0
            };
            var neighborZ = z + direction switch
            {
                1 => 1,
                3 => -1,
                _ => 0
            };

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
                ref readonly var neighborSpan  = ref pool.Span(neighborSpanIndex);
                var              neighborFloor = neighborSpan.smax;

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

                    if (checkWalkableTopNeighbor &&
                        neighborFloor >= floor - 1 &&
                        neighborSpan.area is (int)NavmeshArea.Ground or GroundRasterizer.FORCE_WALKABLE_AREA)
                        hasWalkableTopNeighbor = true;
                }
                else if (neighborFloorDifference < -walkableClimb)
                    break;
            }

            if (lowestNeighborFloorDifference < -walkableClimb)
                break;
        }
    }
}
