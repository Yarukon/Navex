using System.Diagnostics;
using Dalamud.Plugin.Services;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Data;
using Navex.Customization;
using Navex.Customization.Abstractions;
using Navex.Game;
using Navex.Game.Scene;
using Navex.Hosting;

namespace Navex.Runtime;

public sealed class NavDataLoader
(
    PluginConfigStore           configStore,
    GameLayoutService           layoutService,
    GameWorldState              worldState,
    NavDataStore                dataStore,
    NavCacheStore               cacheStore,
    WorkerBuildClient           workerClient,
    NavigationService           navigationService,
    INavmeshCustomizationSource customizationSource,
    IFramework                  framework,
    IDataManager                dataManager,
    IPluginLog                  log
) : IDisposable
{
    private readonly Lock stateLock = new();

    private CancellationTokenSource? loadCancelSource;

    private float groundProgress = -1f;

    private float flightProgress = -1f;

    private bool isFlightSupported;

    public float GroundLoadProgress =>
        Volatile.Read(ref groundProgress);

    public float FlightLoadProgress =>
        Volatile.Read(ref flightProgress);

    public bool IsReady =>
        IsGroundReady &&
        (!Volatile.Read(ref isFlightSupported) ||
         IsFlightReady);

    public bool IsGroundReady =>
        dataStore.Current?.HasGround == true;

    public bool IsFlightReady =>
        dataStore.Current?.HasFlight == true;

    public bool IsFlightSupported =>
        Volatile.Read(ref isFlightSupported);

    public bool IsBuilding =>
        GroundLoadProgress >= 0f ||
        FlightLoadProgress >= 0f;

    public string ActiveLayoutKey { get; private set; } = string.Empty;

    public void Dispose() =>
        CancelAndClear();

    public void ClearForSceneChange()
    {
        ActiveLayoutKey = string.Empty;
        CancelAndClear();
    }

    public void Update()
    {
        var currentKey = layoutService.GetCurrentLayoutKey();

        if (string.Equals(currentKey, ActiveLayoutKey, StringComparison.Ordinal))
            return;

        if (!configStore.Current.AutoLoadNavmesh)
        {
            if (ActiveLayoutKey.Length == 0)
                return;

            currentKey = string.Empty;
        }

        ActiveLayoutKey = currentKey;
        Reload(true);
    }

    public bool Reload
    (
        bool allowCache
    )
    {
        CancelAndClear();

        if (ActiveLayoutKey.Length == 0)
            return false;

        var cts = new CancellationTokenSource();

        lock (stateLock)
        {
            loadCancelSource = cts;
        }

        _ = Task.Run(() => RunTwoStageLoadAsync(allowCache, cts.Token), cts.Token);
        return true;
    }

    private async Task RunTwoStageLoadAsync
    (
        bool              allowCache,
        CancellationToken cancel
    )
    {
        Volatile.Write(ref groundProgress, 0f);
        Volatile.Write(ref flightProgress, -1f);

        try
        {
            while (worldState.IsInCutscene ||
                   !worldState.IsTerritoryFullyLoaded)
                await Task.Delay(100, cancel);

            var loadStartTicks = Stopwatch.GetTimestamp();
            var captureStart   = Stopwatch.GetTimestamp();
            var (cacheKey, scene) = await framework.Run
                                    (
                                        () =>
                                        {
                                            var captured = layoutService.CaptureActiveScene();
                                            return (layoutService.GetCacheKey(captured), captured);
                                        },
                                        cancel
                                    );
            var captureMs = Stopwatch.GetElapsedTime(captureStart).TotalMilliseconds;

            var customization   = customizationSource.ResolveForScene(scene);
            var groundOptions   = CreateGroundOptions(scene, customization);
            var groundSig       = groundOptions.ComputeBuildSignature();
            var links           = BuildLogicalLinks(customization);
            var groundFile      = cacheStore.GetGroundCacheFile(cacheKey);
            var flightSupported = customization.IsFlyingSupported(scene);

            var cacheProbeStart = Stopwatch.GetTimestamp();
            var groundResult = allowCache ?
                                   cacheStore.TryReadGround(groundFile, groundOptions.CustomizationVersion, groundSig, cancel) :
                                   null;

            var flightOptions = flightSupported ?
                                    new FlightBuildOptions
                                    {
                                        CustomizationVersion = customization.Version
                                    } :
                                    null;
            var flightSig = flightSupported ?
                                FlightBuildOptions.ComputeBuildSignature() :
                                null;
            var flightFile = flightSupported ?
                                 cacheStore.GetFlightCacheFile(cacheKey) :
                                 null;
            var flightResult = flightSupported &&
                               allowCache ?
                                   cacheStore.TryReadFlight(flightFile!, flightOptions!.CustomizationVersion, flightSig!, cancel) :
                                   null;
            var cacheProbeMs = Stopwatch.GetElapsedTime(cacheProbeStart).TotalMilliseconds;

            if (flightSupported      &&
                groundResult == null &&
                flightResult == null)
            {
                var extractStart   = Stopwatch.GetTimestamp();
                var extractedScene = ExtractBuildScene(scene, customization, cancel);
                var extractMs      = Stopwatch.GetElapsedTime(extractStart).TotalMilliseconds;
                var builtFlightFile = await workerClient.BuildAllAsync
                                      (
                                          cacheKey,
                                          extractedScene,
                                          groundOptions,
                                          flightOptions!,
                                          p => Volatile.Write(ref groundProgress, (float)p),
                                          builtGroundFile =>
                                          {
                                              cancel.ThrowIfCancellationRequested();
                                              cacheStore.MoveToCache(builtGroundFile, groundFile);
                                              var readStart   = Stopwatch.GetTimestamp();
                                              var builtGround = cacheStore.TryReadGround(groundFile, groundOptions.CustomizationVersion, groundSig, cancel) ??
                                                                throw new InvalidOperationException("地面缓存写入后读取失败");
                                              var readBuiltMs = Stopwatch.GetElapsedTime(readStart).TotalMilliseconds;
                                              Volatile.Write(ref isFlightSupported, true);
                                              dataStore.PublishGround(cacheKey, builtGround.Data, links);
                                              Volatile.Write(ref groundProgress, -1f);
                                              Volatile.Write(ref flightProgress, 0f);
                                              var wallMs = Stopwatch.GetElapsedTime(loadStartTicks).TotalMilliseconds;
                                              log.Information($"[NavDataLoader] 地面构建就绪: {cacheKey} | Wall={wallMs:F0}ms (Capture={captureMs:F0}, CacheProbe={cacheProbeMs:F0}, Extract={extractMs:F0}, ReadBuilt={readBuiltMs:F0})");
                                          },
                                          p => Volatile.Write(ref flightProgress, (float)p),
                                          cancel
                                      );

                cacheStore.MoveToCache(builtFlightFile, flightFile!);
                var readFlightStart = Stopwatch.GetTimestamp();
                flightResult = cacheStore.TryReadFlight(flightFile!, flightOptions!.CustomizationVersion, flightSig!, cancel) ??
                               throw new InvalidOperationException("飞行缓存写入后读取失败");
                var readFlightMs = Stopwatch.GetElapsedTime(readFlightStart).TotalMilliseconds;

                cancel.ThrowIfCancellationRequested();
                dataStore.TryAttachFlight(cacheKey, flightResult.Data);
                var flightWallMs = Stopwatch.GetElapsedTime(loadStartTicks).TotalMilliseconds;
                log.Information($"[NavDataLoader] 飞行构建挂接: {cacheKey} | Wall={flightWallMs:F0}ms (ReadBuilt={readFlightMs:F0})");
                return;
            }

            var groundBuilt     = groundResult == null;
            var groundExtractMs = 0d;
            var groundReadMs    = 0d;

            if (groundResult == null)
            {
                var extractStart   = Stopwatch.GetTimestamp();
                var extractedScene = ExtractBuildScene(scene, customization, cancel);
                groundExtractMs    = Stopwatch.GetElapsedTime(extractStart).TotalMilliseconds;
                var builtFile = await workerClient.BuildGroundAsync
                                (
                                    cacheKey,
                                    extractedScene,
                                    groundOptions,
                                    p => Volatile.Write(ref groundProgress, (float)p),
                                    cancel
                                );
                cacheStore.MoveToCache(builtFile, groundFile);
                var readStart = Stopwatch.GetTimestamp();
                groundResult = cacheStore.TryReadGround(groundFile, groundOptions.CustomizationVersion, groundSig, cancel) ??
                               throw new InvalidOperationException("地面缓存写入后读取失败");
                groundReadMs = Stopwatch.GetElapsedTime(readStart).TotalMilliseconds;
            }

            cancel.ThrowIfCancellationRequested();
            Volatile.Write(ref isFlightSupported, flightSupported);
            dataStore.PublishGround(cacheKey, groundResult.Data, links);
            Volatile.Write(ref groundProgress, -1f);

            if (groundBuilt)
            {
                var groundWallMs = Stopwatch.GetElapsedTime(loadStartTicks).TotalMilliseconds;
                log.Information($"[NavDataLoader] 地面构建就绪: {cacheKey} | Wall={groundWallMs:F0}ms (Capture={captureMs:F0}, CacheProbe={cacheProbeMs:F0}, Extract={groundExtractMs:F0}, ReadBuilt={groundReadMs:F0})");
            }
            else
                log.Debug($"[NavDataLoader] 地面导航已就绪: {cacheKey}");

            if (!flightSupported)
            {
                log.Debug($"[NavDataLoader] 当前区域不支持飞行，跳过飞行导航构建: {cacheKey}, IntendedUse={scene.TerritoryIntendedUse}");
                return;
            }

            Volatile.Write(ref flightProgress, 0f);
            var flightBuilt  = flightResult == null;
            var flightReadMs = 0d;

            if (flightResult == null)
            {
                var extractedScene = ExtractBuildScene(scene, customization, cancel);
                var builtFile = await workerClient.BuildFlightAsync
                                (
                                    cacheKey,
                                    extractedScene,
                                    flightOptions!,
                                    p => Volatile.Write(ref flightProgress, (float)p),
                                    cancel
                                );
                cacheStore.MoveToCache(builtFile, flightFile!);
                var readStart = Stopwatch.GetTimestamp();
                flightResult = cacheStore.TryReadFlight(flightFile!, flightOptions!.CustomizationVersion, flightSig!, cancel) ??
                               throw new InvalidOperationException("飞行缓存写入后读取失败");
                flightReadMs = Stopwatch.GetElapsedTime(readStart).TotalMilliseconds;
            }

            cancel.ThrowIfCancellationRequested();
            dataStore.TryAttachFlight(cacheKey, flightResult.Data);

            if (flightBuilt)
            {
                var flightWallMs = Stopwatch.GetElapsedTime(loadStartTicks).TotalMilliseconds;
                log.Information($"[NavDataLoader] 飞行构建挂接: {cacheKey} | Wall={flightWallMs:F0}ms (ReadBuilt={flightReadMs:F0})");
            }
            else
                log.Debug($"[NavDataLoader] 飞行导航已挂接: {cacheKey}");
        }
        catch (OperationCanceledException)
        {
            // ignored
        }
        catch (Exception ex)
        {
            log.Error($"[NavDataLoader] 加载导航数据失败: {ex}");
        }
        finally
        {
            Volatile.Write(ref groundProgress, -1f);
            Volatile.Write(ref flightProgress, -1f);
        }
    }

    private SceneExtractor ExtractBuildScene
    (
        SceneDefinition      scene,
        NavmeshCustomization customization,
        CancellationToken    cancel
    )
    {
        var extractor = new SceneExtractor(scene, dataManager);
        customization.CustomizeScene(extractor);
        cancel.ThrowIfCancellationRequested();
        return extractor;
    }

    internal static GroundBuildOptions CreateGroundOptions
    (
        SceneDefinition      scene,
        NavmeshCustomization customization
    ) =>
        customization.CustomizeGroundOptions(scene, new()) with
        {
            CustomizationVersion = customization.Version
        };

    internal static LogicalLinkSet BuildLogicalLinks
    (
        NavmeshCustomization customization
    )
    {
        var builder = new OffMeshConnectionBuilder();
        customization.CustomizeOffMeshConnections(builder);
        var built = builder.Build();

        if (built.Count == 0)
            return LogicalLinkSet.Empty;

        var links = new List<LogicalLink>(built.Count);

        foreach (var conn in built)
        {
            var kind = (NavmeshOffMeshKind)conn.Kind switch
            {
                NavmeshOffMeshKind.Teleport            => LogicalLinkKind.Teleport,
                NavmeshOffMeshKind.ClientPath          => LogicalLinkKind.ClientPath,
                NavmeshOffMeshKind.GeneratedDropDown   => LogicalLinkKind.Drop,
                NavmeshOffMeshKind.GeneratedUpwardJump => LogicalLinkKind.Jump,
                _                                      => LogicalLinkKind.Shortcut
            };

            var distanceScale = kind is LogicalLinkKind.Teleport or LogicalLinkKind.ClientPath ?
                                    0f :
                                    1f;

            links.Add
            (
                new
                (
                    conn.UserId,
                    conn.Start,
                    conn.End,
                    kind,
                    conn.Bidirectional,
                    distanceScale,
                    0.5f
                )
            );
        }

        return new(links);
    }

    private void CancelAndClear()
    {
        CancellationTokenSource? previous;

        lock (stateLock)
        {
            previous         = loadCancelSource;
            loadCancelSource = null;
        }

        previous?.Cancel();
        previous?.Dispose();
        navigationService.CancelAll();
        dataStore.Clear();
        Volatile.Write(ref isFlightSupported, false);
        Volatile.Write(ref groundProgress,    -1f);
        Volatile.Write(ref flightProgress,    -1f);
    }
}
