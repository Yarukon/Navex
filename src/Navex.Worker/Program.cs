using System.Diagnostics;
using System.Globalization;
using System.IO.Pipes;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using Navex.Core.Build;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Flight;
using Navex.Core.Build.Ground;
using Navex.Core.Build.Worker;
using Navex.Core.Codec;
using Navex.Worker;

var pipeName     = ReadOption(args, "--pipe");
var manifestPath = ReadOption(args, "--manifest");
var targetOption = ReadOption(args, "--target");

var jsonOptions = new JsonSerializerOptions
{
    IncludeFields = true,
    Converters =
    {
        new JsonStringEnumConverter()
    }
};

if (string.IsNullOrWhiteSpace(pipeName) ||
    string.IsNullOrWhiteSpace(manifestPath))
{
    Console.Error.WriteLine("Usage: Navex.Worker --pipe <name> --manifest <path> [--target ground|flight|all]");
    return 2;
}

var pipe = new NamedPipeClientStream(".", pipeName, PipeDirection.Out, PipeOptions.Asynchronous);
await pipe.ConnectAsync(30000);
await using var channel = new WorkerPipeChannel(pipe, jsonOptions);

var timer = Stopwatch.StartNew();

try
{
    var manifestJson = await File.ReadAllTextAsync(manifestPath, Encoding.UTF8);
    var manifest = JsonSerializer.Deserialize<WorkerBuildManifest>(manifestJson, jsonOptions) ??
                   throw new InvalidOperationException("构建清单为空");

    var target = ResolveTarget(targetOption, manifest.Target);

    var sceneReadStart = Stopwatch.GetTimestamp();
    BuildScene scene;

    await using (var sceneStream = new FileStream(manifest.ScenePath, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 22, FileOptions.SequentialScan))
    using (var sceneReader = new BinaryReader(sceneStream, Encoding.UTF8, true))
        scene = BuildScene.Read(sceneReader);

    var sceneReadMs = Stopwatch.GetElapsedTime(sceneReadStart).TotalMilliseconds;
    var sceneStats  = SummarizeScene(scene);

    channel.StartProgressLoop();

    string? builtGroundPath = null;
    string? builtFlightPath = null;
    string? profileSummary  = null;

    switch (target)
    {
        case BuildTargetKind.All:
        {
            var       totalSlots       = Math.Max(1, Environment.ProcessorCount);
            using var concurrencySlots = new SemaphoreSlim(totalSlots, totalSlots);
            using var cancelSource     = new CancellationTokenSource();
            (builtGroundPath, builtFlightPath, profileSummary) = await BuildAllAsync(manifest, scene, sceneReadMs, sceneStats, channel, totalSlots, concurrencySlots, cancelSource);
            break;
        }

        case BuildTargetKind.Ground:
        {
            var outputPath = manifest.GroundOutputPath ??
                             throw new InvalidOperationException("缺少地面缓存输出路径");
            var options = manifest.GroundOptions ?? new GroundBuildOptions();

            channel.SetActiveStage(BuildTargetKind.Ground);
            channel.SetProgress(BuildTargetKind.Ground, 0d);
            var reporter = new ScaledProgressReporter(channel.SetProgress, BuildTargetKind.Ground, 0d, 0.99d);
            string groundProfile;
            (builtGroundPath, groundProfile) = await BuildAndWriteGroundAsync
                                               (
                                                   manifest.CacheKey,
                                                   scene,
                                                   options,
                                                   outputPath,
                                                   manifest.BaseGroundPath,
                                                   reporter,
                                                   0,
                                                   null,
                                                   CancellationToken.None
                                               );
            profileSummary = string.Create(CultureInfo.InvariantCulture, $"SceneRead={sceneReadMs:F0}ms ({sceneStats}) | Ground: {groundProfile}");
            break;
        }

        case BuildTargetKind.Flight:
        {
            var outputPath = manifest.FlightOutputPath ??
                             throw new InvalidOperationException("缺少飞行缓存输出路径");
            var options = manifest.FlightOptions ?? new FlightBuildOptions();

            channel.SetActiveStage(BuildTargetKind.Flight);
            channel.SetProgress(BuildTargetKind.Flight, 0d);
            string flightProfile;
            (builtFlightPath, flightProfile) = await BuildAndWriteFlightAsync
                                               (
                                                   manifest.CacheKey,
                                                   scene,
                                                   options,
                                                   outputPath,
                                                   manifest.BaseFlightPath,
                                                   channel,
                                                   0,
                                                   null,
                                                   CancellationToken.None
                                               );
            profileSummary = string.Create(CultureInfo.InvariantCulture, $"SceneRead={sceneReadMs:F0}ms ({sceneStats}) | Flight: {flightProfile}");
            break;
        }
    }

    await channel.StopProgressLoopAsync();

    await channel.WriteMessageAsync
    (
        new
        (
            "final",
            null,
            null,
            new(true, builtGroundPath, builtFlightPath, null, timer.Elapsed.TotalMilliseconds, profileSummary)
        )
    );
    return 0;
}
catch (Exception ex)
{
    await channel.StopProgressLoopAsync();
    await channel.WriteMessageAsync
    (
        new
        (
            "final",
            null,
            null,
            new(false, null, null, ex.ToString(), timer.Elapsed.TotalMilliseconds)
        )
    );
    return 1;
}

static async Task<(string GroundPath, string FlightPath, string ProfileSummary)> BuildAllAsync
(
    WorkerBuildManifest     manifest,
    BuildScene              scene,
    double                  sceneReadMs,
    string                  sceneStats,
    WorkerPipeChannel       channel,
    int                     totalSlots,
    SemaphoreSlim           concurrencySlots,
    CancellationTokenSource cancelSource
)
{
    var groundOutputPath = manifest.GroundOutputPath ??
                           throw new InvalidOperationException("缺少地面缓存输出路径");
    var flightOutputPath = manifest.FlightOutputPath ??
                           throw new InvalidOperationException("缺少飞行缓存输出路径");
    var groundOptions = manifest.GroundOptions ?? new GroundBuildOptions();
    var flightOptions = manifest.FlightOptions ?? new FlightBuildOptions();

    var groundMaxConcurrency = totalSlots > 20 ?
                                   Math.Max(20, totalSlots - 6) :
                                   totalSlots;
    var flightStartThreshold = groundMaxConcurrency < totalSlots ?
                                   0.001d :
                                   0.80d;

    ThreadPool.GetMinThreads(out var minWorkerThreads, out var minIoThreads);
    var desiredWorkerThreads = (totalSlots * 2) + 4;

    if (minWorkerThreads < desiredWorkerThreads)
        ThreadPool.SetMinThreads(desiredWorkerThreads, minIoThreads);

    var flightToken = cancelSource.Token;
    var flightTaskLazy = new Lazy<Task<(string OutputPath, string ProfileSummary)>>
    (
        () => Task.Run
        (
            () => BuildAndWriteFlightAsync
            (
                manifest.CacheKey,
                scene,
                flightOptions,
                flightOutputPath,
                manifest.BaseFlightPath,
                channel,
                totalSlots,
                concurrencySlots,
                flightToken
            ),
            flightToken
        ),
        LazyThreadSafetyMode.ExecutionAndPublication
    );

    try
    {
        channel.SetActiveStage(BuildTargetKind.Ground);
        channel.SetProgress(BuildTargetKind.Ground, 0d);
        channel.SetProgress(BuildTargetKind.Flight, 0d);

        var groundReporter = new ScaledProgressReporter
        (
            (stage, progress) =>
            {
                channel.SetProgress(stage, progress);

                if (progress >= flightStartThreshold)
                    _ = flightTaskLazy.Value;
            },
            BuildTargetKind.Ground,
            0d,
            0.99d
        );

        var (builtGroundPath, groundProfile) = await BuildAndWriteGroundAsync
                                               (
                                                   manifest.CacheKey,
                                                   scene,
                                                   groundOptions,
                                                   groundOutputPath,
                                                   manifest.BaseGroundPath,
                                                   groundReporter,
                                                   groundMaxConcurrency,
                                                   concurrencySlots,
                                                   flightToken
                                               );

        var flightTask = flightTaskLazy.Value;
        await channel.CompleteStageAsync(BuildTargetKind.Ground, builtGroundPath, BuildTargetKind.Flight, groundProfile);

        var (builtFlightPath, flightProfile) = await flightTask;
        var summary = string.Create
        (
            CultureInfo.InvariantCulture,
            $"SceneRead={sceneReadMs:F0}ms ({sceneStats}) | Slots={totalSlots} (GroundMax={groundMaxConcurrency}, FlightStart={flightStartThreshold:P0}) | Flight: {flightProfile}"
        );
        return (builtGroundPath, builtFlightPath, summary);
    }
    catch
    {
        await cancelSource.CancelAsync();

        if (flightTaskLazy.IsValueCreated)
        {
            try
            {
                await flightTaskLazy.Value;
            }
            catch
            {
                // ignored
            }
        }

        throw;
    }
}

static Task<(string OutputPath, string ProfileSummary)> BuildAndWriteGroundAsync
(
    string                 cacheKey,
    BuildScene             scene,
    GroundBuildOptions     options,
    string                 outputPath,
    string?                baseGroundPath,
    IBuildProgressReporter reporter,
    int                    maxDegreeOfParallelism,
    SemaphoreSlim?         concurrencySlots,
    CancellationToken      cancel
)
{
    var groundBuilder = new GroundNavBuilder
    {
        MaxDegreeOfParallelism = maxDegreeOfParallelism,
        ConcurrencySlots       = concurrencySlots
    };

    var writeStart = Stopwatch.GetTimestamp();
    groundBuilder.BuildIncrementalToFile(cacheKey, scene, options, outputPath, baseGroundPath, reporter, cancel);
    var totalBuildMs = Stopwatch.GetElapsedTime(writeStart).TotalMilliseconds;
    _ = totalBuildMs;

    var fileSizeMB = new FileInfo(outputPath).Length / (1024d * 1024d);
    var buildText  = groundBuilder.LastBuildProfile?.FormatSummary() ?? "n/a";
    var writeMs    = groundBuilder.LastBuildProfile?.AddTileMs ?? 0d;
    var summary    = string.Create(CultureInfo.InvariantCulture, $"{buildText} | Encode={writeMs:F0}ms ({fileSizeMB:F2}MB)");
    return Task.FromResult((outputPath, summary));
}

static async Task<(string OutputPath, string ProfileSummary)> BuildAndWriteFlightAsync
(
    string             cacheKey,
    BuildScene         scene,
    FlightBuildOptions options,
    string             outputPath,
    string?            baseFlightPath,
    WorkerPipeChannel  channel,
    int                maxDegreeOfParallelism,
    SemaphoreSlim?     concurrencySlots,
    CancellationToken  cancel
)
{
    var reporter = new ScaledProgressReporter(channel.SetProgress, BuildTargetKind.Flight, 0d, 0.99d);
    var flightBuilder = new FlightNavBuilder
    {
        MaxDegreeOfParallelism = maxDegreeOfParallelism,
        ConcurrencySlots       = concurrencySlots
    };

    Navex.Core.Data.Flight.FlightVolume? baseVolume      = null;
    FlightSceneFingerprint?              baseFingerprint = null;

    if (!string.IsNullOrWhiteSpace(baseFlightPath) && File.Exists(baseFlightPath))
    {
        try
        {
            var sig = FlightBuildOptions.ComputeBuildSignature();
            await using var baseStream = new FileStream(baseFlightPath, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
            var reused = FlightNavCodec.TryReadVolumeForReuse(baseStream, options.CustomizationVersion, sig, cancel);

            if (reused != null)
            {
                baseVolume      = reused.Value.Volume;
                baseFingerprint = reused.Value.Fingerprint;
            }
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch
        {
            baseVolume      = null;
            baseFingerprint = null;
        }
    }

    var flightData = flightBuilder.Build(cacheKey, scene, options, baseVolume, baseFingerprint, reporter, cancel);

    var encodeStart = Stopwatch.GetTimestamp();
    Directory.CreateDirectory(Path.GetDirectoryName(outputPath) ?? ".");
    var codec = new FlightNavCodec();

    await using var stream = new FileStream(outputPath, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 22, FileOptions.SequentialScan);
    await using var writer = new BinaryWriter(stream, Encoding.UTF8, true);
    codec.Write(writer, flightData);
    writer.Flush();
    await stream.FlushAsync(cancel);
    var encodeMs = Stopwatch.GetElapsedTime(encodeStart).TotalMilliseconds;

    var fileSizeMB = new FileInfo(outputPath).Length / (1024d * 1024d);
    var buildText  = flightBuilder.LastBuildProfile?.FormatSummary() ?? "n/a";
    var summary    = string.Create(CultureInfo.InvariantCulture, $"{buildText} | Encode={encodeMs:F0}ms ({fileSizeMB:F2}MB)");
    return (outputPath, summary);
}

static string SummarizeScene
(
    BuildScene scene
)
{
    var meshCount     = scene.Meshes.Count;
    var instanceCount = 0;
    var triCount      = 0L;

    foreach (var mesh in scene.Meshes.Values)
    {
        var partTris = 0L;

        foreach (var part in mesh.Parts)
            partTris += part.Primitives.Count;

        instanceCount += mesh.Instances.Count;
        triCount      += partTris * mesh.Instances.Count;
    }

    return string.Create(CultureInfo.InvariantCulture, $"Meshes={meshCount}, Inst={instanceCount}, Tris={triCount}");
}

static BuildTargetKind ResolveTarget
(
    string?         option,
    BuildTargetKind fallback
)
{
    if (string.IsNullOrWhiteSpace(option))
        return fallback;

    return Enum.TryParse<BuildTargetKind>(option, true, out var parsed) ?
               parsed :
               throw new ArgumentOutOfRangeException(nameof(option), option, "无效构建目标，仅支持 ground / flight / all");
}

static string? ReadOption
(
    string[] args,
    string   name
)
{
    for (var i = 0; i < args.Length - 1; ++i)
        if (string.Equals(args[i], name, StringComparison.OrdinalIgnoreCase))
            return args[i + 1];

    return null;
}
