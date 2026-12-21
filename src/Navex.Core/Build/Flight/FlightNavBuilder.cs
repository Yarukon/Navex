using System.Diagnostics;
using System.Globalization;
using Navex.Core.Build.Abstractions;
using Navex.Core.Codec;
using Navex.Core.Data;

namespace Navex.Core.Build.Flight;

public sealed record FlightBuildProfile
(
    double WallMs,
    double VoxelizeMs,
    double GraphMs,
    double GraphMixedMs,
    double GraphPortalsMs,
    double GraphFinalizeMs
)
{
    public string FormatSummary() =>
        string.Create
        (
            CultureInfo.InvariantCulture,
            $"Wall={WallMs:F0}ms (Voxelize={VoxelizeMs:F0}, Graph={GraphMs:F0} [Mixed={GraphMixedMs:F0}, Portals={GraphPortalsMs:F0}, Final={GraphFinalizeMs:F0}])"
        );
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
    )
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(options);

        var startTicks = Stopwatch.GetTimestamp();
        progress?.Report(0d);
        var volume     = FlightVoxelizer.Build(scene, progress, cancel, MaxDegreeOfParallelism, ConcurrencySlots);
        var voxelizeMs = Stopwatch.GetElapsedTime(startTicks).TotalMilliseconds;

        var graphStart = Stopwatch.GetTimestamp();
        var graph      = FlightGraphBuilder.Build(volume, progress, cancel, out var graphTimings, MaxDegreeOfParallelism, ConcurrencySlots);
        var graphMs    = Stopwatch.GetElapsedTime(graphStart).TotalMilliseconds;
        var wallMs     = Stopwatch.GetElapsedTime(startTicks).TotalMilliseconds;

        LastBuildProfile = new(wallMs, voxelizeMs, graphMs, graphTimings.MixedMs, graphTimings.PortalsMs, graphTimings.FinalizeMs);

        var metadata = new NavDataMetadata
        (
            cacheKey,
            FlightNavCodec.FORMAT_VERSION,
            options.CustomizationVersion,
            FlightBuildOptions.ComputeBuildSignature()
        );

        return new(metadata, volume, graph);
    }
}
