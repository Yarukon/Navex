using System.Diagnostics;
using Dalamud.Plugin.Services;
using Navex.Core.Build;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Ground;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Data;
using Navex.Core.Data.Ground;
using Navex.Customization;
using Navex.Customization.Abstractions;
using Navex.Game;
using Navex.Game.Scene;
using Navex.Hosting;

namespace Navex.Runtime;

public sealed class NavDataLoader
(
    PluginConfigStore            configStore,
    GameLayoutService            layoutService,
    GameWorldState               worldState,
    LayoutClientPathRuleProvider clientPathRuleProvider,
    NavDataStore                 dataStore,
    NavCacheStore                cacheStore,
    WorkerBuildClient            workerClient,
    NavigationService            navigationService,
    INavmeshCustomizationSource  customizationSource,
    IFramework                   framework,
    IDataManager                 dataManager,
    IPluginLog                   log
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
        var preserve    = currentKey.Length > 0 && dataStore.Current != null;
        Reload(true, preserve);
    }

    public bool Reload
    (
        bool allowCache
    ) =>
        Reload(allowCache, false);

    public bool Reload
    (
        bool allowCache,
        bool preserveCurrentWhileProbing
    )
    {
        NavData? previousNavData = null;

        if (preserveCurrentWhileProbing && ActiveLayoutKey.Length > 0)
        {
            CancelPendingLoad();
            previousNavData = dataStore.Current;
        }
        else
            CancelAndClear();

        if (ActiveLayoutKey.Length == 0)
            return false;

        var cts = new CancellationTokenSource();

        lock (stateLock)
        {
            loadCancelSource = cts;
        }

        _ = Task.Run(() => RunTwoStageLoadAsync(allowCache, previousNavData, cts.Token), cts.Token);
        return true;
    }

    private async Task RunTwoStageLoadAsync
    (
        bool              allowCache,
        NavData?          previousNavData,
        CancellationToken cancel
    )
    {
        Volatile.Write(ref groundProgress, previousNavData != null ? -1f : 0f);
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
            var links           = BuildLogicalLinks(scene, customization, clientPathRuleProvider.GetRules(), log);
            var groundFile      = cacheStore.GetGroundCacheFile(cacheKey);
            var flightSupported = customization.IsFlyingSupported(scene);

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

            var prevGroundMatches = previousNavData?.Ground != null &&
                                    previousNavData.Ground.Metadata.CustomizationVersion == groundOptions.CustomizationVersion &&
                                    string.Equals(previousNavData.Ground.Metadata.BuildSignature, groundSig, StringComparison.Ordinal);

            var prevFlightMatches = flightSupported &&
                                    previousNavData?.Flight != null &&
                                    previousNavData.Flight.Metadata.CustomizationVersion == flightOptions!.CustomizationVersion &&
                                    string.Equals(previousNavData.Flight.Metadata.BuildSignature, flightSig, StringComparison.Ordinal);

            // 第 1a 层：CacheKey 与构建签名完全一致，直接原地复用内存数据
            if (allowCache &&
                previousNavData != null &&
                string.Equals(previousNavData.SceneKey, cacheKey, StringComparison.Ordinal) &&
                prevGroundMatches &&
                (!flightSupported || prevFlightMatches))
            {
                Volatile.Write(ref isFlightSupported, flightSupported);
                dataStore.TryUpdateLinks(cacheKey, links);
                log.Debug($"[NavDataLoader] 场景键未变化，原地复用内存导航数据: {cacheKey}");
                return;
            }

            var cacheProbeStart = Stopwatch.GetTimestamp();
            var groundResult = allowCache ?
                                   cacheStore.TryReadGround(groundFile, groundOptions.CustomizationVersion, groundSig, cancel) :
                                   null;

            var flightResult = flightSupported &&
                               allowCache ?
                                   cacheStore.TryReadFlight(flightFile!, flightOptions!.CustomizationVersion, flightSig!, cancel) :
                                   null;
            var cacheProbeMs = Stopwatch.GetElapsedTime(cacheProbeStart).TotalMilliseconds;

            SceneExtractor? extractedScene  = null;
            var             extractMs       = 0d;
            GroundNavData?  reusedGroundMem = null;
            FlightNavData?  reusedFlightMem = null;
            string?         baseGroundPath  = null;
            string?         baseFlightPath  = null;

            var needGround = groundResult == null;
            var needFlight = flightSupported && flightResult == null;

            if (needGround || needFlight)
            {
                Volatile.Write(ref groundProgress, needGround ? 0f : -1f);
                var extractStart = Stopwatch.GetTimestamp();
                extractedScene = ExtractBuildScene(scene, customization, cancel);
                extractMs      = Stopwatch.GetElapsedTime(extractStart).TotalMilliseconds;

                GroundSceneFingerprint? groundFp = allowCache && needGround ? SceneGeometryHasher.ComputeGroundFingerprint(extractedScene) : null;
                FlightSceneFingerprint? flightFp = allowCache && needFlight ? SceneGeometryHasher.ComputeFlightFingerprint(extractedScene) : null;

                // 第 1b 层：内存几何指纹一致，原地复用并尝试为新键建立别名
                if (allowCache && needGround && prevGroundMatches &&
                    previousNavData!.Ground!.Fingerprint != null &&
                    previousNavData.Ground.Fingerprint.SceneHash == groundFp!.SceneHash)
                {
                    reusedGroundMem = previousNavData.Ground;
                    needGround      = false;
                    var prevTarget  = cacheStore.GetGroundCacheFile(reusedGroundMem.Metadata.CacheKey);
                    cacheStore.WriteGroundAlias(groundFile, prevTarget, groundOptions.CustomizationVersion, groundSig);
                    log.Information($"[NavDataLoader] 地面指纹与内存一致，原地复用: {cacheKey}");
                }

                if (allowCache && needFlight && prevFlightMatches &&
                    previousNavData!.Flight!.Fingerprint != null &&
                    previousNavData.Flight.Fingerprint.SceneHash == flightFp!.SceneHash)
                {
                    reusedFlightMem = previousNavData.Flight;
                    needFlight      = false;
                    var prevTarget  = cacheStore.GetFlightCacheFile(reusedFlightMem.Metadata.CacheKey);
                    cacheStore.WriteFlightAlias(flightFile!, prevTarget, flightOptions!.CustomizationVersion, flightSig!);
                    log.Information($"[NavDataLoader] 飞行指纹与内存一致，原地复用: {cacheKey}");
                }

                if (reusedGroundMem != null &&
                    (!flightSupported || reusedFlightMem != null))
                {
                    Volatile.Write(ref isFlightSupported, flightSupported);
                    dataStore.PublishReusedInPlace(cacheKey, reusedGroundMem, flightSupported ? reusedFlightMem : null, links);
                    return;
                }

                // 第 2 层（兄弟精确命中建别名）与第 3 层（增量构建底板）
                if (allowCache && needGround)
                {
                    var groundSibling = cacheStore.FindBestGroundSibling(cacheKey, groundFp!, groundOptions.CustomizationVersion, groundSig);

                    if (groundSibling is { IsExactMatch: true })
                    {
                        cacheStore.WriteGroundAlias(groundFile, groundSibling.ConcreteFile, groundOptions.CustomizationVersion, groundSig);
                        groundResult = cacheStore.TryReadGround(groundFile, groundOptions.CustomizationVersion, groundSig, cancel);

                        if (groundResult != null)
                        {
                            needGround = false;
                            log.Information($"[NavDataLoader] 地面指纹命中兄弟缓存，建立别名复用: {cacheKey} -> {groundSibling.ConcreteFile.Name}");
                        }
                    }
                    else if (groundSibling != null)
                        baseGroundPath = groundSibling.ConcreteFile.FullName;
                }

                if (allowCache && needFlight)
                {
                    var flightSibling = cacheStore.FindBestFlightSibling(cacheKey, flightFp!, flightOptions!.CustomizationVersion, flightSig!);

                    if (flightSibling is { IsExactMatch: true })
                    {
                        cacheStore.WriteFlightAlias(flightFile!, flightSibling.ConcreteFile, flightOptions!.CustomizationVersion, flightSig!);
                        flightResult = cacheStore.TryReadFlight(flightFile!, flightOptions!.CustomizationVersion, flightSig!, cancel);

                        if (flightResult != null)
                        {
                            needFlight = false;
                            log.Information($"[NavDataLoader] 飞行指纹命中兄弟缓存，建立别名复用: {cacheKey} -> {flightSibling.ConcreteFile.Name}");
                        }
                    }
                    else if (flightSibling != null)
                        baseFlightPath = flightSibling.ConcreteFile.FullName;
                }
            }

            if (groundResult != null)
                MarkUnreachableGround(groundResult.Data, links);

            // 确认无法全量原地复用，清理旧的运行态（若地面已就绪且复用同一引用则保留）
            var resolvedGround = groundResult?.Data ?? reusedGroundMem;
            var resolvedFlight = flightResult?.Data ?? reusedFlightMem;

            if (previousNavData != null)
            {
                if (resolvedGround == null || !ReferenceEquals(resolvedGround, previousNavData.Ground))
                    ClearStaleRuntimeState();
            }

            if (flightSupported &&
                resolvedGround == null &&
                resolvedFlight == null)
            {
                Volatile.Write(ref groundProgress, 0f);
                var builtFlightFile = await workerClient.BuildAllAsync
                                      (
                                          cacheKey,
                                          extractedScene!,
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
                                              MarkUnreachableGround(builtGround.Data, links);
                                              var readBuiltMs = Stopwatch.GetElapsedTime(readStart).TotalMilliseconds;
                                              Volatile.Write(ref isFlightSupported, true);
                                              dataStore.PublishGround(cacheKey, builtGround.Data, links);
                                              Volatile.Write(ref groundProgress, -1f);
                                              Volatile.Write(ref flightProgress, 0f);
                                              var wallMs = Stopwatch.GetElapsedTime(loadStartTicks).TotalMilliseconds;
                                              log.Information($"[NavDataLoader] 地面构建就绪: {cacheKey} | Wall={wallMs:F0}ms (Capture={captureMs:F0}, CacheProbe={cacheProbeMs:F0}, Extract={extractMs:F0}, ReadBuilt={readBuiltMs:F0})");
                                          },
                                          p => Volatile.Write(ref flightProgress, (float)p),
                                          cancel,
                                          baseGroundPath,
                                          baseFlightPath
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

            var groundBuilt  = resolvedGround == null;
            var groundReadMs = 0d;

            if (resolvedGround == null)
            {
                Volatile.Write(ref groundProgress, 0f);
                var builtFile = await workerClient.BuildGroundAsync
                                (
                                    cacheKey,
                                    extractedScene!,
                                    groundOptions,
                                    p => Volatile.Write(ref groundProgress, (float)p),
                                    cancel,
                                    baseGroundPath
                                );
                cacheStore.MoveToCache(builtFile, groundFile);
                var readStart = Stopwatch.GetTimestamp();
                groundResult = cacheStore.TryReadGround(groundFile, groundOptions.CustomizationVersion, groundSig, cancel) ??
                               throw new InvalidOperationException("地面缓存写入后读取失败");
                resolvedGround = groundResult.Data;
                MarkUnreachableGround(resolvedGround, links);
                groundReadMs   = Stopwatch.GetElapsedTime(readStart).TotalMilliseconds;
            }

            cancel.ThrowIfCancellationRequested();
            Volatile.Write(ref isFlightSupported, flightSupported);

            if (ReferenceEquals(resolvedGround, previousNavData?.Ground))
                dataStore.PublishReusedInPlace(cacheKey, resolvedGround, flightSupported ? resolvedFlight : null, links);
            else
                dataStore.PublishGround(cacheKey, resolvedGround, links);

            Volatile.Write(ref groundProgress, -1f);

            if (groundBuilt)
            {
                var groundWallMs = Stopwatch.GetElapsedTime(loadStartTicks).TotalMilliseconds;
                log.Information($"[NavDataLoader] 地面构建就绪: {cacheKey} | Wall={groundWallMs:F0}ms (Capture={captureMs:F0}, CacheProbe={cacheProbeMs:F0}, Extract={extractMs:F0}, ReadBuilt={groundReadMs:F0})");
            }
            else
                log.Debug($"[NavDataLoader] 地面导航已就绪: {cacheKey}");

            if (!flightSupported)
            {
                log.Debug($"[NavDataLoader] 当前区域不支持飞行，跳过飞行导航构建: {cacheKey}, IntendedUse={scene.TerritoryIntendedUse}");
                return;
            }

            if (resolvedFlight != null && ReferenceEquals(resolvedGround, previousNavData?.Ground))
                return;

            Volatile.Write(ref flightProgress, 0f);
            var flightBuilt  = resolvedFlight == null;
            var flightReadMs = 0d;

            if (resolvedFlight == null)
            {
                var builtFile = await workerClient.BuildFlightAsync
                                (
                                    cacheKey,
                                    extractedScene!,
                                    flightOptions!,
                                    p => Volatile.Write(ref flightProgress, (float)p),
                                    cancel,
                                    baseFlightPath
                                );
                cacheStore.MoveToCache(builtFile, flightFile!);
                var readStart = Stopwatch.GetTimestamp();
                flightResult = cacheStore.TryReadFlight(flightFile!, flightOptions!.CustomizationVersion, flightSig!, cancel) ??
                               throw new InvalidOperationException("飞行缓存写入后读取失败");
                resolvedFlight = flightResult.Data;
                flightReadMs   = Stopwatch.GetElapsedTime(readStart).TotalMilliseconds;
            }

            cancel.ThrowIfCancellationRequested();
            dataStore.TryAttachFlight(cacheKey, resolvedFlight);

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
            CustomizationVersion     = customization.Version,
            ClassifyUnlandableGround = customization.IsFlyingSupported(scene)
        };

    private void MarkUnreachableGround
    (
        GroundNavData  ground,
        LogicalLinkSet links
    )
    {
        var start  = Stopwatch.GetTimestamp();
        var marked = UnlandableGroundMarker.Apply(ground.Mesh, links);

        if (marked > 0)
            log.Debug($"[NavDataLoader] 已标记无法抵达的禁止降落地面: {marked} 个多边形, {Stopwatch.GetElapsedTime(start).TotalMilliseconds:F0}ms");
    }

    internal static LogicalLinkSet BuildLogicalLinks
    (
        NavmeshCustomization customization
    )
    {
        var manualLinks = BuildManualLogicalLinks(customization);
        return manualLinks.Count == 0 ?
                   LogicalLinkSet.Empty :
                   new(manualLinks);
    }

    internal static LogicalLinkSet BuildLogicalLinks
    (
        SceneDefinition          scene,
        NavmeshCustomization     customization,
        LayoutClientPathRuleSet? clientPathRules = null,
        IPluginLog?              log             = null
    )
    {
        var links     = BuildManualLogicalLinks(customization);
        var autoLinks = ClientPathLinkResolver.Resolve(scene.ToClientPathSceneData(), clientPathRules ?? LayoutClientPathRuleSet.Empty, links);

        if (autoLinks.Count > 0)
        {
            links.AddRange(autoLinks);
            log?.Debug($"[NavDataLoader] 自动解析 ClientPath 逻辑连接: {autoLinks.Count} 条 (Territory={scene.TerritoryID}, IntendedUse={scene.TerritoryIntendedUse})");
        }

        return links.Count == 0 ?
                   LogicalLinkSet.Empty :
                   new(links);
    }

    private static List<LogicalLink> BuildManualLogicalLinks
    (
        NavmeshCustomization customization
    )
    {
        var builder = new OffMeshConnectionBuilder();
        customization.CustomizeOffMeshConnections(builder);
        var built = builder.Build();

        if (built.Count == 0)
            return [];

        var links = new List<LogicalLink>(built.Count);

        foreach (var conn in built)
        {
            var kind = (NavmeshOffMeshKind)conn.Kind switch
            {
                NavmeshOffMeshKind.Teleport            => LogicalLinkKind.Teleport,
                NavmeshOffMeshKind.ClientPath          => LogicalLinkKind.ClientPath,
                NavmeshOffMeshKind.GeneratedDropDown   => LogicalLinkKind.Drop,
                NavmeshOffMeshKind.GeneratedUpwardJump => LogicalLinkKind.Jump,
                _ => (NavmeshArea)conn.Area switch
                {
                    NavmeshArea.Teleport            => LogicalLinkKind.Teleport,
                    NavmeshArea.ClientPath          => LogicalLinkKind.ClientPath,
                    NavmeshArea.GeneratedDropDown   => LogicalLinkKind.Drop,
                    NavmeshArea.GeneratedUpwardJump => LogicalLinkKind.Jump,
                    _                               => LogicalLinkKind.Shortcut
                }
            };

            var defaultDistanceScale = kind is LogicalLinkKind.Teleport or LogicalLinkKind.ClientPath ?
                                           0f :
                                           1f;
            var distanceScale = conn.TraversalProfile is { } profile ?
                                    MathF.Max(0f, profile.DistanceScale) :
                                    defaultDistanceScale;
            var fixedPenalty = conn.TraversalProfile is { } penaltyProfile ?
                                   MathF.Max(0f, penaltyProfile.FixedPenalty) :
                                   0.5f;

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
                    fixedPenalty
                )
            );
        }

        return links;
    }

    private void CancelPendingLoad()
    {
        CancellationTokenSource? previous;

        lock (stateLock)
        {
            previous         = loadCancelSource;
            loadCancelSource = null;
        }

        previous?.Cancel();
        previous?.Dispose();
    }

    private void ClearStaleRuntimeState()
    {
        navigationService.CancelAll();
        dataStore.Clear();
        Volatile.Write(ref isFlightSupported, false);
    }

    private void CancelAndClear()
    {
        CancelPendingLoad();
        ClearStaleRuntimeState();
        Volatile.Write(ref groundProgress, -1f);
        Volatile.Write(ref flightProgress, -1f);
    }
}
