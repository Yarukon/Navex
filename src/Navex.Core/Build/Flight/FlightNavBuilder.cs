using System.Diagnostics;
using System.Globalization;
using Navex.Core.Build.Abstractions;
using Navex.Core.Codec;
using Navex.Core.Data;
using Navex.Core.Data.Flight;

namespace Navex.Core.Build.Flight;

public sealed record FlightBuildProfile
(
    double WallMs,
    double VoxelizeMs,
    double GraphMs,
    double GraphMixedMs,
    double GraphPortalsMs,
    double GraphFinalizeMs,
    int    ReusedRegions      = 0,
    int    TotalActiveRegions = 0
)
{
    public string FormatSummary()
    {
        var reusePart = TotalActiveRegions > 0 && ReusedRegions > 0 ?
                            $" Reused={ReusedRegions}/{TotalActiveRegions}" :
                            string.Empty;
        return string.Create
        (
            CultureInfo.InvariantCulture,
            $"Wall={WallMs:F0}ms (Voxelize={VoxelizeMs:F0}{reusePart}, Graph={GraphMs:F0} [Mixed={GraphMixedMs:F0}, Portals={GraphPortalsMs:F0}, Final={GraphFinalizeMs:F0}])"
        );
    }
}

public sealed class FlightNavBuilder : IFlightBuilder
{
    public int MaxDegreeOfParallelism { get; init; }

    public SemaphoreSlim? ConcurrencySlots { get; init; }

    public FlightBuildProfile? LastBuildProfile { get; private set; }

    public FlightNavData Build
    (
        string                  cacheKey,
        BuildScene              scene,
        FlightBuildOptions      options,
        IBuildProgressReporter? progress = null,
        CancellationToken       cancel   = default
    ) =>
        Build(cacheKey, scene, options, null, null, progress, cancel);

    public FlightNavData Build
    (
        string                  cacheKey,
        BuildScene              scene,
        FlightBuildOptions      options,
        FlightVolume?           baseVolume,
        FlightSceneFingerprint? baseFingerprint,
        IBuildProgressReporter? progress = null,
        CancellationToken       cancel   = default
    )
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(options);

        var startTicks = Stopwatch.GetTimestamp();
        progress?.Report(0d);
        var volume = FlightVoxelizer.Build
        (
            scene,
            progress,
            cancel,
            MaxDegreeOfParallelism,
            ConcurrencySlots,
            baseVolume,
            baseFingerprint,
            out var fingerprint,
            out var reusedRegions,
            out var totalActiveRegions
        );
        var voxelizeMs = Stopwatch.GetElapsedTime(startTicks).TotalMilliseconds;

        var graphStart = Stopwatch.GetTimestamp();
        var graph      = FlightGraphBuilder.Build(volume, progress, cancel, out var graphTimings, MaxDegreeOfParallelism, ConcurrencySlots);
        var graphMs    = Stopwatch.GetElapsedTime(graphStart).TotalMilliseconds;
        var wallMs     = Stopwatch.GetElapsedTime(startTicks).TotalMilliseconds;

        LastBuildProfile = new(wallMs, voxelizeMs, graphMs, graphTimings.MixedMs, graphTimings.PortalsMs, graphTimings.FinalizeMs, reusedRegions, totalActiveRegions);

        var metadata = new NavDataMetadata
        (
            cacheKey,
            FlightNavCodec.FORMAT_VERSION,
            options.CustomizationVersion,
            FlightBuildOptions.ComputeBuildSignature()
        );

        return new(metadata, volume, graph)
        {
            Fingerprint = fingerprint
        };
    }
}
