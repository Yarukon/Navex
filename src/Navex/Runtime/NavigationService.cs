using System.Numerics;
using Dalamud.Plugin.Services;
using Navex.Core.Data;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query;
using Navex.Game;

namespace Navex.Runtime;

public sealed class NavigationService : IDisposable
{
    private const int DEFAULT_QUERY_TIMEOUT_MS = 8000;

    private const int MAX_CONCURRENT_QUERIES = 4;

    public enum FlagResolveStatus
    {
        Success,

        NoFlag,

        DifferentTerritory,

        NavDataNotReady,

        Unresolvable
    }

    private sealed class ActiveQuery
    (
        long id
    )
    {
        private int remainingOwners = 2;

        public Lock SyncRoot { get; } = new();

        public long ID { get; } = id;

        public TaskCompletionSource<NavigationPath> Completion { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);

        public CancellationTokenSource InternalCancel { get; } = new();

        public CancellationTokenRegistration ExternalRegistration { get; set; }

        public CancellationTokenRegistration TimeoutRegistration { get; set; }

        public bool Settled { get; set; }

        public bool WorkerRunning { get; set; }

        public bool CountedAsOrphan { get; set; }

        public void ReleaseOwner()
        {
            if (Interlocked.Decrement(ref remainingOwners) != 0)
                return;

            ExternalRegistration.Dispose();
            TimeoutRegistration.Dispose();
            InternalCancel.Dispose();
        }
    }

    private readonly NavDataStore                  store;
    private readonly IGroundPlanner                groundPlanner;
    private readonly IFlightPlanner                flightPlanner;
    private readonly IHybridPlanner                hybridPlanner;
    private readonly IGroundSpatialQuery           groundQuery;
    private readonly IFlightSpatialQuery           flightQuery;
    private readonly IHybridSpatialQuery           hybridQuery;
    private readonly GameWorldState                worldState;
    private readonly GameControlService            gameControl;
    private readonly IPluginLog                    log;
    private readonly Lock                          sessionLock     = new();
    private readonly Dictionary<long, ActiveQuery> activeQueries   = [];
    private readonly SemaphoreSlim                 concurrencyGate = new(MAX_CONCURRENT_QUERIES, MAX_CONCURRENT_QUERIES);

    private long sessionEpoch;
    private long nextQueryID;
    private int  orphanedQueryCount;
    private bool disposed;

    public NavigationService
    (
        NavDataStore        store,
        IGroundPlanner      groundPlanner,
        IFlightPlanner      flightPlanner,
        IHybridPlanner      hybridPlanner,
        IGroundSpatialQuery groundQuery,
        IFlightSpatialQuery flightQuery,
        IHybridSpatialQuery hybridQuery,
        GameWorldState      worldState,
        GameControlService  gameControl,
        IPluginLog          log
    )
    {
        this.store         = store;
        this.groundPlanner = groundPlanner;
        this.flightPlanner = flightPlanner;
        this.hybridPlanner = hybridPlanner;
        this.groundQuery   = groundQuery;
        this.flightQuery   = flightQuery;
        this.hybridQuery   = hybridQuery;
        this.worldState    = worldState;
        this.gameControl   = gameControl;
        this.log           = log;

        this.store.SessionInvalidated += OnSessionInvalidated;
    }

    public bool HasNavData =>
        store.Current != null;

    public long SessionEpoch =>
        Volatile.Read(ref sessionEpoch);

    public bool HasActiveQueries =>
        ActiveQueryCount > 0;

    public int ActiveQueryCount
    {
        get
        {
            lock (sessionLock)
            {
                return activeQueries.Count;
            }
        }
    }

    public int OrphanedQueryCount =>
        Volatile.Read(ref orphanedQueryCount);

    public void Dispose()
    {
        lock (sessionLock)
        {
            if (disposed)
                return;

            disposed = true;
        }

        store.SessionInvalidated -= OnSessionInvalidated;
        CancelAll();
    }

    public void CancelAll()
    {
        ActiveQuery[] toCancel;

        lock (sessionLock)
        {
            Interlocked.Increment(ref sessionEpoch);

            if (activeQueries.Count == 0)
                return;

            toCancel = [.. activeQueries.Values];
            activeQueries.Clear();
        }

        foreach (var query in toCancel)
            SettleAborted(query, false);
    }

    public Vector3? FindNearestGroundPoint
    (
        Vector3 point,
        Vector3 halfExtents
    ) =>
        store.Current?.Ground is { } ground ?
            groundQuery.FindNearestPoint(ground, point, halfExtents) :
            null;

    public bool IsPointOnGroundMesh
    (
        Vector3 point,
        float   halfExtentY
    ) =>
        store.Current?.Ground is { } ground &&
        groundQuery.IsPointOnMesh(ground, point, halfExtentY);

    public bool IsGroundConnected
    (
        Vector3 from,
        Vector3 to
    ) =>
        store.Current?.Ground is { } ground &&
        groundQuery.IsConnected(ground, from, to);

    public bool HasGroundLineOfSight
    (
        Vector3 from,
        Vector3 to
    ) =>
        store.Current?.Ground is { } ground &&
        groundQuery.HasLineOfSight(ground, from, to);

    public Vector3? FindRandomGroundPoint
    (
        Vector3 center,
        float   maxRadius
    ) =>
        store.Current?.Ground is { } ground ?
            groundQuery.FindRandomPointAroundCircle(ground, center, maxRadius) :
            null;

    public Vector3? FindNearestFlightPoint
    (
        Vector3 point,
        Vector3 halfExtents
    ) =>
        store.Current?.Flight is { } flight ?
            flightQuery.FindNearestOpenPoint(flight, point, halfExtents) :
            null;

    public bool IsPointInFlightSpace
    (
        Vector3 point
    ) =>
        store.Current?.Flight is { } flight &&
        flightQuery.IsPointInOpenSpace(flight, point);

    public bool IsFlightReachable
    (
        Vector3 from,
        Vector3 to
    ) =>
        store.Current?.Flight is { } flight &&
        flightQuery.IsConnected(flight, from, to);

    public bool HasFlightLineOfSight
    (
        Vector3 from,
        Vector3 to
    ) =>
        store.Current?.Flight is { } flight &&
        flightQuery.HasLineOfSight(flight, from, to);

    public Vector3? FindRandomFlightPoint
    (
        Vector3 center,
        float   maxRadius
    ) =>
        store.Current?.Flight is { } flight ?
            flightQuery.FindRandomPointAroundSphere(flight, center, maxRadius) :
            null;

    public bool IsUnderWater
    (
        Vector3 position
    ) =>
        store.Current?.Ground?.DiveLayer.IsUnderwater(position) == true;

    public bool IsOpenSky
    (
        Vector3 position
    ) =>
        store.Current?.Flight is { } flight &&
        flightQuery.IsOpenSky(flight, position);

    public Vector3? ResolveWorldXZ
    (
        Vector2 worldXZ
    )
    {
        if (store.Current is not { } navData)
            return null;

        var referencePos = worldState.ReferencePosition;
        var isRefUnderwater = gameControl.IsDiving() ||
                              navData.Ground?.DiveLayer.IsUnderwater(referencePos) == true;
        var useFlight = (isRefUnderwater || gameControl.IsFlightZoneAllowed()) &&
                        navData.Flight != null;

        if (navData.Ground == null &&
            !useFlight)
            return null;

        return hybridQuery.ResolveMapPoint
        (
            navData,
            new(worldXZ, referencePos, useFlight)
        );
    }

    public Vector3? ResolveFlag()
    {
        if (!worldState.TryGetFlagMarker(out var marker) ||
            marker.TerritoryID != worldState.CurrentTerritoryID)
            return null;

        return ResolveWorldXZ(marker.Position);
    }

    public FlagResolveStatus TryResolveFlagPoint
    (
        out Vector3 position,
        bool        preferFlight    = false,
        float       minSearchRadius = 5f
    )
    {
        position = default;

        if (!worldState.TryGetFlagMarker(out var marker))
            return FlagResolveStatus.NoFlag;

        if (marker.TerritoryID != worldState.CurrentTerritoryID)
            return FlagResolveStatus.DifferentTerritory;

        if (store.Current is not { } navData)
            return FlagResolveStatus.NavDataNotReady;

        var isRefUnderwater = gameControl.IsDiving() ||
                              navData.Ground?.DiveLayer.IsUnderwater(worldState.ReferencePosition) == true;
        var useFlight = (isRefUnderwater || (preferFlight && gameControl.IsFlightZoneAllowed())) &&
                        navData.Flight != null;

        if (navData.Ground == null &&
            !useFlight)
            return FlagResolveStatus.NavDataNotReady;

        var resolved = hybridQuery.ResolveMapPoint
        (
            navData,
            new(marker.Position, worldState.ReferencePosition, useFlight, minSearchRadius)
        );

        if (resolved is not { } validPosition)
            return FlagResolveStatus.Unresolvable;

        position = validPosition;
        return FlagResolveStatus.Success;
    }

    public Task<NavigationPath> PlanGroundAsync
    (
        GroundQueryRequest request,
        CancellationToken  cancel = default
    ) =>
        RunQueryAsync
        (
            (data, token) =>
                data.Ground is { } ground ?
                    groundPlanner.Plan(ground, data.Links, request, token) :
                    throw new InvalidOperationException("地面导航数据尚未就绪"),
            cancel
        );

    public Task<NavigationPath> PlanFlightAsync
    (
        FlightQueryRequest request,
        CancellationToken  cancel = default
    )
    {
        var isPlayerDiving = worldState  != null &&
                             gameControl != null &&
                             Vector3.DistanceSquared(request.Start, worldState.ReferencePosition) <= 4f &&
                             gameControl.IsDiving();

        return RunQueryAsync
        (
            (data, token) =>
            {
                if (data.Flight is not { } flight)
                    throw new InvalidOperationException("飞行导航数据尚未就绪");

                var resolvedRequest = request;

                if (resolvedRequest.SurfaceFloor == null                             &&
                    !isPlayerDiving                                                  &&
                    data.Ground?.DiveLayer is { HasDiveZones: true } diveLayer       &&
                    !diveLayer.IsUnderwater(resolvedRequest.Start)                   &&
                    !diveLayer.IsUnderwater(resolvedRequest.Destination))
                    resolvedRequest = resolvedRequest with
                    {
                        SurfaceFloor = diveLayer
                    };

                return flightPlanner.Plan(flight, resolvedRequest, token);
            },
            cancel
        );
    }

    public Task<NavigationPath> PlanHybridAsync
    (
        HybridQueryRequest request,
        CancellationToken  cancel = default
    ) =>
        RunQueryAsync
        (
            (data, token) => hybridPlanner.Plan(data, request, token),
            cancel
        );

    public Task<NavigationPath> PlanAsync
    (
        Vector3            from,
        Vector3            to,
        NavigationPlanMode mode,
        float              tolerance,
        CancellationToken  cancel = default
    )
    {
        var resolvedTol = MathF.Max(0f, tolerance);
        var nearPlayer  = Vector3.DistanceSquared(from, worldState.ReferencePosition) <= 4f;
        var startInDive = nearPlayer ?
                              gameControl.IsDiving() :
                              (bool?)null;
        var startInFlight = nearPlayer ?
                                gameControl.IsFlying() :
                                (bool?)null;

        return mode switch
        {
            NavigationPlanMode.Ground => PlanGroundAsync(new(from, to, resolvedTol), cancel),
            NavigationPlanMode.Flight => PlanHybridAsync
            (
                new
                (
                    from,
                    to,
                    true,
                    resolvedTol,
                    null,
                    0,
                    gameControl.IsDiveUnlocked(),
                    startInDive,
                    false,
                    startInFlight
                ),
                cancel
            ),
            _ => PlanHybridAsync
            (
                new
                (
                    from,
                    to,
                    gameControl.IsFlightZoneAllowed(),
                    resolvedTol,
                    null,
                    0,
                    gameControl.IsDiveUnlocked(),
                    startInDive,
                    true,
                    startInFlight
                ),
                cancel
            )
        };
    }

    private void OnSessionInvalidated
    (
        long epoch
    ) =>
        CancelAll();

    private Task<NavigationPath> RunQueryAsync
    (
        Func<NavData, CancellationToken, NavigationPath> execute,
        CancellationToken                                externalCancel
    )
    {
        if (externalCancel.IsCancellationRequested)
            return Task.FromCanceled<NavigationPath>(externalCancel);

        var snapshot = store.Current ?? throw new InvalidOperationException("导航数据尚未就绪");
        var queryID  = Interlocked.Increment(ref nextQueryID);

        ActiveQuery query;

        lock (sessionLock)
        {
            if (disposed)
                return Task.FromCanceled<NavigationPath>(new(true));

            query                  = new(queryID);
            activeQueries[queryID] = query;
        }

        query.InternalCancel.CancelAfter(DEFAULT_QUERY_TIMEOUT_MS);

        if (externalCancel.CanBeCanceled)
        {
            query.ExternalRegistration = externalCancel.Register
            (
                static state =>
                {
                    var (service, target) = ((NavigationService, ActiveQuery))state!;
                    service.CancelQuery(target, false);
                },
                (this, query)
            );
        }

        query.TimeoutRegistration = query.InternalCancel.Token.Register
        (
            static state =>
            {
                var (service, target) = ((NavigationService, ActiveQuery))state!;
                service.CancelQuery(target, true);
            },
            (this, query)
        );

        _ = Task.Run(() => ExecuteWorkerAsync(query, snapshot, execute), CancellationToken.None);
        return query.Completion.Task;
    }

    private async Task ExecuteWorkerAsync
    (
        ActiveQuery                                      query,
        NavData                                          snapshot,
        Func<NavData, CancellationToken, NavigationPath> execute
    )
    {
        var gateAcquired = false;

        try
        {
            lock (query.SyncRoot)
            {
                if (query.Settled)
                    return;
            }

            await concurrencyGate.WaitAsync(query.InternalCancel.Token).ConfigureAwait(false);
            gateAcquired = true;

            lock (query.SyncRoot)
            {
                if (query.Settled)
                    return;

                query.WorkerRunning = true;
            }

            var result = execute(snapshot, query.InternalCancel.Token);
            RemoveActiveQuery(query);
            SettleSucceeded(query, result);
        }
        catch (OperationCanceledException)
        {
            RemoveActiveQuery(query);
            SettleAborted(query, false);
        }
        catch (Exception ex)
        {
            RemoveActiveQuery(query);
            SettleFaulted(query, ex);
        }
        finally
        {
            bool wasOrphan;

            lock (query.SyncRoot)
            {
                query.WorkerRunning   = false;
                wasOrphan             = query.CountedAsOrphan;
                query.CountedAsOrphan = false;
            }

            if (wasOrphan)
                Interlocked.Decrement(ref orphanedQueryCount);

            if (gateAcquired)
                concurrencyGate.Release();

            query.ReleaseOwner();
        }
    }

    private void CancelQuery
    (
        ActiveQuery query,
        bool        isTimeout
    )
    {
        RemoveActiveQuery(query);
        SettleAborted(query, isTimeout);
    }

    private void RemoveActiveQuery
    (
        ActiveQuery query
    )
    {
        lock (sessionLock)
        {
            activeQueries.Remove(query.ID);
        }
    }

    private static void SettleSucceeded
    (
        ActiveQuery    query,
        NavigationPath result
    )
    {
        lock (query.SyncRoot)
        {
            if (query.Settled)
                return;

            query.Settled = true;
        }

        query.Completion.TrySetResult(result);
        query.ReleaseOwner();
    }

    private static void SettleFaulted
    (
        ActiveQuery query,
        Exception   exception
    )
    {
        lock (query.SyncRoot)
        {
            if (query.Settled)
                return;

            query.Settled = true;
        }

        query.Completion.TrySetException(exception);
        query.ReleaseOwner();
    }

    private void SettleAborted
    (
        ActiveQuery query,
        bool        isTimeout
    )
    {
        bool becameOrphan;

        lock (query.SyncRoot)
        {
            if (query.Settled)
                return;

            query.Settled = true;
            becameOrphan  = query.WorkerRunning;

            if (becameOrphan)
                query.CountedAsOrphan = true;
        }

        if (becameOrphan)
        {
            var orphans = Interlocked.Increment(ref orphanedQueryCount);

            if (isTimeout)
                log.Warning($"[NavigationService] 算路任务 #{query.ID} 超时且后台线程仍在运行 (滞留数={orphans})");
            else
                log.Debug($"[NavigationService] 算路任务 #{query.ID} 已取消，等待后台线程退出 (滞留数={orphans})");
        }
        else if (isTimeout)
            log.Warning($"[NavigationService] 算路任务 #{query.ID} 超时取消");

        try
        {
            query.InternalCancel.Cancel();
        }
        catch (ObjectDisposedException)
        {
            // ignored
        }

        if (isTimeout)
            query.Completion.TrySetException(new TimeoutException("算路超时"));
        else
            query.Completion.TrySetCanceled();

        query.ReleaseOwner();
    }
}
