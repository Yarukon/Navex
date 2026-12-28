using System.Numerics;
using System.Runtime.CompilerServices;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Data;
using Navex.Core.Extensions;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.World;

namespace Navex.Core.Query.Ground;

using static DtDetour;

public sealed class GroundPlanner : IGroundPlanner
{
    private const int MAX_SEARCH_ITERATIONS = 262144;

    private const int MAX_STRAIGHT_PATH_POINTS = 2048;

    private const float AVOIDANCE_PENALTY_SCALE = 8f;

    private const float REOPEN_EPSILON = 1e-4f;

    private static readonly DtQueryDefaultFilter GroundSnapFilter = new
    (
        (int)(NavmeshPolyFlags.Ground | NavmeshPolyFlags.Water),
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private static readonly DtQueryDefaultFilter TraversableFilter = new
    (
        (int)NavmeshPolyFlags.AllTraversable,
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private static readonly DtQueryDefaultFilter NoJumpTraversableFilter = new
    (
        (int)(NavmeshPolyFlags.AllTraversable & ~NavmeshPolyFlags.GeneratedUpwardJump),
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private static readonly DtQueryDefaultFilter WalkOnlyTraversableFilter = new
    (
        (int)(NavmeshPolyFlags.AllTraversable & ~(NavmeshPolyFlags.GeneratedUpwardJump | NavmeshPolyFlags.GeneratedDropDown)),
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private const float LOCAL_ANCHOR_RADIUS = 15f;

    private const float LOCAL_ANCHOR_MAX_SNAP_XZ = 0.55f;

    private const float LOCAL_ANCHOR_MAX_SNAP_Y = 0.75f;

    private const int LOCAL_BYPASS_MAX_ITERATIONS = 8192;

    private const float JUMP_BASE_BYPASS_MARGIN = 2.5f;

    private const float JUMP_EXTRA_HEIGHT_MARGIN_THRESHOLD = 0.85f;

    private const float JUMP_EXTRA_HEIGHT_MARGIN_PER_METER = 4.5f;

    private const float DROP_BYPASS_MARGIN = 0.3f;

    private const float STANDALONE_DROP_BYPASS_MARGIN = 1.0f;

    private const float LOCAL_CLUSTER_MAX_CONNECTOR_WALK = 6.0f;

    private const float LOCAL_CLUSTER_MAX_BRIDGE_WALK_TO_DROP = 42.0f;

    private const float LOCAL_CLUSTER_MAX_SPAN = 50.0f;

    private const float MAX_CLUSTER_JUMP_MARGIN = 6.5f;

    private const float MAX_LONG_BRIDGE_BYPASS_MARGIN = 2.5f;

    private const float SIDE_LEDGE_BYPASS_MARGIN = 9.0f;

    private const float NARROW_JUMP_BYPASS_MARGIN = 7.5f;

    private const float MAX_STANDALONE_DROP_BYPASS_MARGIN = 2.0f;

    private const float BYPASS_SHORTER_EPSILON = 0.5f;

    private const float MAX_BYPASS_LATERAL_DEVIATION = 4.5f;

    private const float MAX_SIDE_LEDGE_LATERAL_DEVIATION = 11.0f;

    private const float MAX_SNAPPED_AUTO_JUMP_HEIGHT = 1.70f;

    private const float AUTO_JUMP_LANDING_PROBE_DIST = 1.50f;

    private const float AUTO_JUMP_NARROW_LANDING_THRESHOLD = 1.10f;

    private const float AUTO_JUMP_NARROW_MAX_PENALTY = 8.0f;

    private readonly record struct AutoJumpInfo
    (
        Vector3 Start,
        Vector3 End,
        float   DistXZ,
        float   ForwardDepth,
        float   NarrowLandingPenalty
    );

    private const float OVERLAY_ON_MESH_MAX_Y      = 0.35f;
    private const float OVERLAY_CHAIN_MAX_XZ       = 0.55f;
    private const float OVERLAY_CHAIN_MAX_Y        = 0.40f;
    private const float OVERLAY_TIGHT_SNAP_XZ      = 0.60f;
    private const float OVERLAY_TIGHT_SNAP_Y       = 0.60f;
    private const float OVERLAY_FALLBACK_SNAP_DIST = 1.50f;
    private const float START_RELAY_MATCH_XZ       = 0.75f;
    private const float START_RELAY_MATCH_Y        = 0.45f;

    private readonly record struct VirtualRelayNode
    (
        long    PolyRef,
        Vector3 Position
    );

    private readonly record struct OverlayEdge
    (
        long        TargetPolyRef,
        Vector3     EntryPoint,
        Vector3     ExitPoint,
        Vector3     ActionStart,
        Vector3     ActionEnd,
        LogicalLink Link,
        float       Cost
    );

    private readonly record struct ShortcutGoalBound
    (
        Vector3 Entry,
        float   CostToGoal
    );

    private sealed class SearchNode
    (
        long         polyRef,
        Vector3      position,
        long         parentPolyRef,
        OverlayEdge? incomingOverlay,
        float        g,
        float        f
    )
    {
        public long PolyRef { get; } = polyRef;

        public Vector3 Position { get; set; } = position;

        public long ParentPolyRef { get; set; } = parentPolyRef;

        public OverlayEdge? IncomingOverlay { get; set; } = incomingOverlay;

        public float G { get; set; } = g;

        public float F { get; set; } = f;

        public bool Closed { get; set; }
    }

    private readonly record struct PathTraceItem
    (
        long         PolyRef,
        OverlayEdge? IncomingOverlay
    );

    public NavigationPath Plan
    (
        GroundNavData      data,
        LogicalLinkSet     links,
        GroundQueryRequest request,
        CancellationToken  cancel = default
    )
    {
        ArgumentNullException.ThrowIfNull(data);
        ArgumentNullException.ThrowIfNull(links);

        if (!request.Start.IsFinite() ||
            !request.Destination.IsFinite())
            return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);

        cancel.ThrowIfCancellationRequested();

        var mesh  = data.Mesh;
        var query = new DtNavMeshQuery(mesh);

        var overlayMap = BuildOverlayAdjacency(query, links, request.ActiveConditionMask, cancel, out var relayNodes);

        long    startRef;
        Vector3 startSys;

        if (TrySnapGroundOnPoly(query, request.Start, out var tightStartRef, out var tightStartPos))
        {
            startRef = tightStartRef;
            startSys = tightStartPos.ToSystem();
        }
        else if (TryFindNearbyRelay(relayNodes, request.Start, START_RELAY_MATCH_XZ, START_RELAY_MATCH_Y, out var startRelay))
        {
            startRef = startRelay.PolyRef;
            startSys = request.Start;
        }
        else if (TrySnapGround(query, request.Start, out startRef, out var snappedStartPos))
        {
            startSys = snappedStartPos.ToSystem();
        }
        else
        {
            return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);
        }

        long    endRef;
        Vector3 endSys;

        if (TrySnapGroundOnPoly(query, request.Destination, out var tightEndRef, out var tightEndPos))
        {
            endRef = tightEndRef;
            endSys = tightEndPos.ToSystem();
        }
        else if (TryFindNearbyRelay(relayNodes, request.Destination, OVERLAY_CHAIN_MAX_XZ, OVERLAY_CHAIN_MAX_Y, out var endRelay))
        {
            endRef = endRelay.PolyRef;
            endSys = endRelay.Position;
        }
        else if (TrySnapGround(query, request.Destination, out endRef, out var snappedEndPos))
        {
            endSys = snappedEndPos.ToSystem();
        }
        else
        {
            return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);
        }

        var endArea = NavmeshArea.Ground;

        if (endRef > 0)
        {
            mesh.GetTileAndPolyByRefUnsafe(endRef, out _, out var endPoly);
            endArea = (NavmeshArea)endPoly.GetArea();
        }

        if (request.DestinationTolerance                    > 0f &&
            Vector3.Distance(startSys, request.Destination) <= request.DestinationTolerance)
        {
            return new
            (
                PathfindStatus.ReachedWithinRange,
                NavigationMode.Ground,
                request.Destination,
                startSys,
                request.DestinationTolerance,
                [new(NavigationActionKind.Walk, startSys, startSys, request.DestinationTolerance)]
            );
        }

        var shortcutBounds = links.HasHeuristicSensitiveLinks ?
                                 BuildShortcutGoalBounds(overlayMap, endSys) :
                                 [];

        var openSet       = new PriorityQueue<long, float>();
        var nodes         = new Dictionary<long, SearchNode>(512);
        var autoJumpCache = new Dictionary<long, AutoJumpInfo>();
        var startH        = EvaluateHeuristic(startSys, endSys, shortcutBounds);
        var startNode     = new SearchNode(startRef, startSys, 0, null, 0f, startH);
        nodes[startRef]   = startNode;
        openSet.Enqueue(startRef, startH);

        var bestNode       = startNode;
        var bestDistToGoal = Vector3.DistanceSquared(startSys, endSys);
        var reachedGoal    = false;
        var iterations     = 0;

        while (openSet.Count > 0 &&
               iterations    < MAX_SEARCH_ITERATIONS)
        {
            if ((iterations & 255) == 0)
                cancel.ThrowIfCancellationRequested();

            iterations++;

            var currentRef = openSet.Dequeue();
            var current    = nodes[currentRef];

            if (current.Closed)
                continue;

            current.Closed = true;

            if (currentRef == endRef)
            {
                bestNode    = current;
                reachedGoal = true;
                break;
            }

            var distSq = Vector3.DistanceSquared(current.Position, endSys);

            if (distSq < bestDistToGoal)
            {
                bestDistToGoal = distSq;
                bestNode       = current;
            }

            if (currentRef > 0)
            {
                ExpandPhysicalNeighbors
                (
                    mesh,
                    query,
                    current,
                    endRef,
                    endSys,
                    shortcutBounds,
                    request.Avoidance,
                    TraversableFilter,
                    nodes,
                    openSet,
                    autoJumpCache
                );
            }

            if (overlayMap.TryGetValue(currentRef, out var overlayEdges))
            {
                ExpandOverlayNeighbors
                (
                    current,
                    overlayEdges,
                    endRef,
                    endArea,
                    endSys,
                    shortcutBounds,
                    request.Avoidance,
                    nodes,
                    openSet
                );
            }
        }

        cancel.ThrowIfCancellationRequested();

        var trace = ReconstructTrace(nodes, bestNode);
        var targetPos = reachedGoal ?
                            endSys :
                            bestNode.Position;
        var steps = BuildSteps(mesh, query, startSys, targetPos, trace, request.DestinationTolerance, request.Avoidance, cancel, out var overlayStepIndices);

        if (steps.Count == 0)
        {
            if (reachedGoal)
                steps.Add(new(NavigationActionKind.Walk, startSys, targetPos, request.DestinationTolerance));
            else
                return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);
        }

        steps = RefineUnnecessaryJumpSegments(mesh, query, steps, overlayStepIndices, request.Avoidance, request.DestinationTolerance, cancel);

        var finalDest = steps[^1].End;
        var status = ResolveStatus
        (
            reachedGoal,
            finalDest,
            request.Destination,
            request.DestinationTolerance
        );

        return new
        (
            status,
            NavigationMode.Ground,
            request.Destination,
            finalDest,
            request.DestinationTolerance,
            steps
        );
    }

    private static void ExpandPhysicalNeighbors
    (
        DtNavMesh                       mesh,
        DtNavMeshQuery                  query,
        SearchNode                      current,
        long                            endRef,
        Vector3                         endPos,
        ReadOnlySpan<ShortcutGoalBound> shortcutBounds,
        AvoidanceConstraint?            avoidance,
        DtQueryDefaultFilter            filter,
        Dictionary<long, SearchNode>    nodes,
        PriorityQueue<long, float>      openSet,
        Dictionary<long, AutoJumpInfo>? autoJumpCache = null
    )
    {
        mesh.GetTileAndPolyByRefUnsafe(current.PolyRef, out var tile, out var poly);

        for (var linkIdx = poly.firstLink; linkIdx != DT_NULL_LINK; linkIdx = tile.links[linkIdx].next)
        {
            var neighborRef = tile.links[linkIdx].refs;

            if (neighborRef == 0 ||
                neighborRef == current.ParentPolyRef)
                continue;

            mesh.GetTileAndPolyByRefUnsafe(neighborRef, out var nextTile, out var nextPoly);

            if (!filter.PassFilter(neighborRef, nextTile, nextPoly))
                continue;

            var currentArea          = (NavmeshArea)poly.GetArea();
            var nextArea             = (NavmeshArea)nextPoly.GetArea();
            var narrowLandingPenalty = 0f;

            if (nextArea == NavmeshArea.GeneratedUpwardJump &&
                nextPoly.GetPolyType() == DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION &&
                nextPoly.vertCount >= 2)
            {
                var jumpInfo = GetOrComputeAutoJumpInfo(mesh, query, nextTile, nextPoly, neighborRef, autoJumpCache);
                var jumpDy   = jumpInfo.End.Y - jumpInfo.Start.Y;

                if (jumpDy > MAX_SNAPPED_AUTO_JUMP_HEIGHT)
                    continue;

                if (jumpDy > WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
                {
                    var launchSpeed = currentArea == NavmeshArea.Water ?
                                          WorldCharacterPhysics.SWIM_SURFACE_MOVE_SPEED :
                                          WorldCharacterPhysics.MOVE_SPEED;

                    if (!WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow(jumpDy, launchSpeed, out _, out var maxTakeoffDist) ||
                        jumpInfo.DistXZ > maxTakeoffDist + 0.25f)
                        continue;
                }

                narrowLandingPenalty = jumpInfo.NarrowLandingPenalty;
            }

            nodes.TryGetValue(neighborRef, out var existing);

            if (!TryGetTransitionPosition(query, current.PolyRef, neighborRef, current.Position, endPos, out var nextPos))
                continue;

            var areaWeight    = GetAreaCostWeight(currentArea);
            var heightPenalty = currentArea == NavmeshArea.GeneratedUpwardJump ?
                                    MathF.Max(0f, (nextPos.Y - current.Position.Y) - 1.0f) * 3.5f :
                                    0f;
            var stepCost   = (Vector3.Distance(current.Position, nextPos) * areaWeight) + heightPenalty + narrowLandingPenalty + GetAreaTransitionPenalty(currentArea, nextArea);
            var avoidCost   = ComputeAvoidancePenalty(current.Position, nextPos, avoidance);
            var tentativeG  = current.G + stepCost + avoidCost;
            var isGoal      = neighborRef == endRef;

            if (isGoal)
            {
                tentativeG += (Vector3.Distance(nextPos, endPos) * GetAreaCostWeight(nextArea)) +
                              ComputeAvoidancePenalty(nextPos, endPos, avoidance);
            }

            if (existing   != null &&
                tentativeG >= existing.G - REOPEN_EPSILON)
                continue;

            var f = isGoal ?
                        tentativeG :
                        tentativeG + EvaluateHeuristic(nextPos, endPos, shortcutBounds);

            if (existing == null)
            {
                existing           = new(neighborRef, nextPos, current.PolyRef, null, tentativeG, f);
                nodes[neighborRef] = existing;
            }
            else
            {
                existing.Position        = nextPos;
                existing.ParentPolyRef   = current.PolyRef;
                existing.IncomingOverlay = null;
                existing.G               = tentativeG;
                existing.F               = f;
                existing.Closed          = false;
            }

            openSet.Enqueue(neighborRef, f);
        }
    }

    private static void ExpandOverlayNeighbors
    (
        SearchNode                      current,
        List<OverlayEdge>               edges,
        long                            endRef,
        NavmeshArea                     endArea,
        Vector3                         endPos,
        ReadOnlySpan<ShortcutGoalBound> shortcutBounds,
        AvoidanceConstraint?            avoidance,
        Dictionary<long, SearchNode>    nodes,
        PriorityQueue<long, float>      openSet
    )
    {
        foreach (var edge in edges)
        {
            nodes.TryGetValue(edge.TargetPolyRef, out var existing);

            var approachCost = Vector3.Distance(current.Position, edge.EntryPoint);
            var tentativeG   = current.G + approachCost + edge.Cost;
            var isGoal       = edge.TargetPolyRef == endRef;

            if (isGoal)
            {
                tentativeG += (Vector3.Distance(edge.ExitPoint, endPos) * GetAreaCostWeight(endArea)) +
                              ComputeAvoidancePenalty(edge.ExitPoint, endPos, avoidance);
            }

            if (existing   != null &&
                tentativeG >= existing.G - REOPEN_EPSILON)
                continue;

            var f = isGoal ?
                        tentativeG :
                        tentativeG + EvaluateHeuristic(edge.ExitPoint, endPos, shortcutBounds);

            if (existing == null)
            {
                existing                  = new(edge.TargetPolyRef, edge.ExitPoint, current.PolyRef, edge, tentativeG, f);
                nodes[edge.TargetPolyRef] = existing;
            }
            else
            {
                existing.Position        = edge.ExitPoint;
                existing.ParentPolyRef   = current.PolyRef;
                existing.IncomingOverlay = edge;
                existing.G               = tentativeG;
                existing.F               = f;
                existing.Closed          = false;
            }

            openSet.Enqueue(edge.TargetPolyRef, f);
        }
    }

    private static Dictionary<long, List<OverlayEdge>> BuildOverlayAdjacency
    (
        DtNavMeshQuery         query,
        LogicalLinkSet         links,
        uint                   activeConditionMask,
        CancellationToken      cancel,
        out List<VirtualRelayNode> relayNodes
    )
    {
        var map = new Dictionary<long, List<OverlayEdge>>();
        relayNodes = [];

        if (links.Count == 0)
            return map;

        var directedLinks = new List<(LogicalLink Link, int SourceIndex, Vector3 From, Vector3 To)>(links.Count);
        var checkedCount  = 0;

        for (var i = 0; i < links.Links.Length; ++i)
        {
            if ((checkedCount++ & 63) == 0)
                cancel.ThrowIfCancellationRequested();

            var link = links.Links[i];

            if ((link.ConditionMask & ~activeConditionMask) != 0)
                continue;

            directedLinks.Add((link, i, link.Start, link.End));

            if (link.Bidirectional)
                directedLinks.Add((link, i, link.End, link.Start));
        }

        if (directedLinks.Count == 0)
            return map;

        var fromOnPoly = new (bool Hit, long PolyRef, Vector3 SnapSys)[directedLinks.Count];
        var toOnPoly   = new (bool Hit, long PolyRef, Vector3 SnapSys)[directedLinks.Count];

        for (var i = 0; i < directedLinks.Count; ++i)
        {
            if ((i & 63) == 0)
                cancel.ThrowIfCancellationRequested();

            var entry = directedLinks[i];

            if (entry.Link.Kind is not (LogicalLinkKind.Jump or LogicalLinkKind.Drop))
                continue;

            if (TrySnapGroundOnPoly(query, entry.From, out var fRef, out var fPt))
                fromOnPoly[i] = (true, fRef, fPt.ToSystem() with { Y = entry.From.Y });

            if (TrySnapGroundOnPoly(query, entry.To, out var tRef, out var tPt))
                toOnPoly[i] = (true, tRef, tPt.ToSystem() with { Y = entry.To.Y });
        }

        for (var i = 0; i < directedLinks.Count; ++i)
        {
            if ((i & 63) == 0)
                cancel.ThrowIfCancellationRequested();

            var (link, sourceIndex, fromPt, toPt) = directedLinks[i];
            long    fromRef;
            Vector3 fromSys;
            long    toRef;
            Vector3 toSys;
            Vector3 actionStart;
            Vector3 actionEnd;

            if (link.Kind is LogicalLinkKind.Jump or LogicalLinkKind.Drop)
            {
                if (!ResolveRelayCapableEndpoint(query, directedLinks, fromOnPoly, toOnPoly, relayNodes, i, sourceIndex, link.Kind, false, fromPt, out fromRef, out fromSys) ||
                    !ResolveRelayCapableEndpoint(query, directedLinks, fromOnPoly, toOnPoly, relayNodes, i, sourceIndex, link.Kind, true,  toPt,   out toRef,   out toSys))
                    continue;

                actionStart = fromRef < 0 || Vector3.Distance(fromSys, fromPt) <= 1.5f ?
                                  fromPt :
                                  fromSys;
                actionEnd = toRef < 0 || Vector3.Distance(toSys, toPt) <= 1.5f ?
                                toPt :
                                toSys;
            }
            else
            {
                if (!TrySnapGround(query, fromPt, out fromRef, out var snappedFrom) ||
                    !TrySnapGround(query, toPt,   out toRef,   out var snappedTo))
                    continue;

                fromSys = snappedFrom.ToSystem();
                toSys   = snappedTo.ToSystem();

                if (MathF.Abs(fromSys.Y - fromPt.Y) <= 0.35f)
                    fromSys = fromSys with { Y = fromPt.Y };

                if (MathF.Abs(toSys.Y - toPt.Y) <= 0.35f)
                    toSys = toSys with { Y = toPt.Y };

                actionStart = link.Kind == LogicalLinkKind.ClientPath && Vector3.Distance(fromSys, fromPt) <= 3.5f ?
                                  fromPt with { Y = fromSys.Y } :
                                  fromSys;
                actionEnd = toSys;
            }

            var cost = MathF.Max(0.01f, link.EstimateCost());
            AddEdge(map, fromRef, new(toRef, fromSys, toSys, actionStart, actionEnd, link, cost));
        }

        return map;

        static bool ResolveRelayCapableEndpoint
        (
            DtNavMeshQuery                                                      query,
            List<(LogicalLink Link, int SourceIndex, Vector3 From, Vector3 To)> directedLinks,
            (bool Hit, long PolyRef, Vector3 SnapSys)[]                         fromOnPoly,
            (bool Hit, long PolyRef, Vector3 SnapSys)[]                         toOnPoly,
            List<VirtualRelayNode>                                              relayNodes,
            int                                                                 selfIndex,
            int                                                                 selfSourceIndex,
            LogicalLinkKind                                                     linkKind,
            bool                                                                isEnd,
            Vector3                                                             pt,
            out long                                                            polyRef,
            out Vector3                                                         snapSys
        )
        {
            var ownHit = isEnd ? toOnPoly[selfIndex] : fromOnPoly[selfIndex];

            if (ownHit.Hit)
            {
                polyRef = ownHit.PolyRef;
                snapSys = ownHit.SnapSys;
                return true;
            }

            var isChained = false;

            for (var j = 0; j < directedLinks.Count; ++j)
            {
                if (directedLinks[j].SourceIndex == selfSourceIndex ||
                    directedLinks[j].Link.Kind is not (LogicalLinkKind.Jump or LogicalLinkKind.Drop))
                    continue;

                var partnerPt = isEnd ? directedLinks[j].From : directedLinks[j].To;

                if (!IsWithinChainTolerance(pt, partnerPt))
                    continue;

                isChained = true;
                var partnerHit = isEnd ? fromOnPoly[j] : toOnPoly[j];

                if (partnerHit.Hit && IsWithinChainTolerance(pt, partnerHit.SnapSys))
                {
                    polyRef = partnerHit.PolyRef;
                    snapSys = partnerHit.SnapSys;
                    return true;
                }
            }

            if (isChained)
            {
                var relay = GetOrCreateRelay(relayNodes, pt);
                polyRef = relay.PolyRef;
                snapSys = pt;
                return true;
            }

            if (TrySnapGroundBounded(query, pt, OVERLAY_TIGHT_SNAP_XZ, OVERLAY_TIGHT_SNAP_Y, out polyRef, out var tightPt)         ||
                TrySnapGroundBounded(query, pt, OVERLAY_FALLBACK_SNAP_DIST, OVERLAY_FALLBACK_SNAP_DIST, out polyRef, out tightPt) ||
                (linkKind == LogicalLinkKind.Drop && TrySnapGround(query, pt, out polyRef, out tightPt)))
            {
                snapSys = tightPt.ToSystem();

                if (MathF.Abs(snapSys.Y - pt.Y) <= 0.35f)
                    snapSys = snapSys with { Y = pt.Y };

                return true;
            }

            polyRef = 0;
            snapSys = default;
            return false;
        }

        static bool IsWithinChainTolerance(Vector3 a, Vector3 b)
        {
            var dx = a.X - b.X;
            var dz = a.Z - b.Z;
            return (dx * dx) + (dz * dz) <= OVERLAY_CHAIN_MAX_XZ * OVERLAY_CHAIN_MAX_XZ &&
                   MathF.Abs(a.Y - b.Y)  <= OVERLAY_CHAIN_MAX_Y;
        }

        static VirtualRelayNode GetOrCreateRelay(List<VirtualRelayNode> relays, Vector3 point)
        {
            if (TryFindNearbyRelay(relays, point, OVERLAY_CHAIN_MAX_XZ, OVERLAY_CHAIN_MAX_Y, out var existing))
                return existing;

            var created = new VirtualRelayNode(-(relays.Count + 1), point);
            relays.Add(created);
            return created;
        }

        static void AddEdge
        (
            Dictionary<long, List<OverlayEdge>> target,
            long                                fromRef,
            OverlayEdge                         edge
        )
        {
            if (!target.TryGetValue(fromRef, out var list))
            {
                list            = [];
                target[fromRef] = list;
            }

            list.Add(edge);
        }
    }

    private static List<PathTraceItem> ReconstructTrace
    (
        Dictionary<long, SearchNode> nodes,
        SearchNode                   goalNode
    )
    {
        var trace         = new List<PathTraceItem>();
        var curr          = goalNode;
        var maxTraceSteps = nodes.Count + 1;

        while (trace.Count < maxTraceSteps)
        {
            trace.Add(new(curr.PolyRef, curr.IncomingOverlay));

            if (curr.ParentPolyRef == 0 ||
                !nodes.TryGetValue(curr.ParentPolyRef, out var parent))
                break;

            curr = parent;
        }

        trace.Reverse();
        return trace;
    }

    private static List<NavigationStep> BuildSteps
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        Vector3              startPos,
        Vector3              endPos,
        List<PathTraceItem>  trace,
        float                destinationTolerance,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel,
        out HashSet<int>?    overlayStepIndices
    )
    {
        overlayStepIndices = null;
        var      steps             = new List<NavigationStep>();
        var      corridor          = new List<long>();
        var      segmentStart      = startPos;
        Vector3? pendingActionExit = null;

        foreach (var item in trace)
        {
            cancel.ThrowIfCancellationRequested();

            if (item.IncomingOverlay is { } overlay)
            {
                if (corridor.Count > 0)
                {
                    AppendCorridorStepsWithExitBridge(mesh, query, segmentStart, overlay.EntryPoint, corridor, 0f, avoidance, cancel, steps, ref pendingActionExit);
                    corridor.Clear();
                }
                else
                {
                    pendingActionExit = null;
                }

                (overlayStepIndices ??= []).Add(steps.Count);
                steps.Add
                (
                    new
                    (
                        MapLogicalAction(overlay.Link.Kind),
                        overlay.ActionStart,
                        overlay.ActionEnd,
                        0f,
                        overlay.Link.ID
                    )
                );

                segmentStart      = overlay.ExitPoint;
                pendingActionExit = Vector3.DistanceSquared(overlay.ActionEnd, overlay.ExitPoint) > 1e-4f ?
                                        overlay.ActionEnd :
                                        null;
            }

            if (item.PolyRef > 0)
                corridor.Add(item.PolyRef);
        }

        if (corridor.Count > 0)
            AppendCorridorStepsWithExitBridge(mesh, query, segmentStart, endPos, corridor, destinationTolerance, avoidance, cancel, steps, ref pendingActionExit);

        return steps;
    }

    private static void AppendCorridorStepsWithExitBridge
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        Vector3              startPos,
        Vector3              endPos,
        List<long>           corridor,
        float                finalTolerance,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel,
        List<NavigationStep> steps,
        ref Vector3?         pendingActionExit
    )
    {
        var beforeCount = steps.Count;
        AppendCorridorSteps(mesh, query, startPos, endPos, corridor, finalTolerance, avoidance, cancel, steps);

        if (pendingActionExit is { } actionExit)
        {
            if (steps.Count > beforeCount &&
                steps[beforeCount].Action == NavigationActionKind.Walk)
                steps[beforeCount] = steps[beforeCount] with { Start = actionExit };
            else if (steps.Count == beforeCount &&
                     Vector3.Distance(actionExit, endPos) > MathF.Max(0.05f, finalTolerance))
                steps.Add(new(NavigationActionKind.Walk, actionExit, endPos, finalTolerance));

            pendingActionExit = null;
        }
    }

    private static void AppendCorridorSteps
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        Vector3              startPos,
        Vector3              endPos,
        List<long>           corridor,
        float                finalTolerance,
        AvoidanceConstraint? avoidance,
        CancellationToken    cancel,
        List<NavigationStep> steps
    ) =>
        steps.AddRange
        (
            GroundPathPostprocessor.BuildCorridorSteps
            (
                mesh,
                query,
                startPos,
                endPos,
                corridor,
                finalTolerance,
                avoidance,
                cancel
            )
        );

    private static List<NavigationStep> RefineUnnecessaryJumpSegments
    (
        DtNavMesh            mesh,
        DtNavMeshQuery       query,
        List<NavigationStep> steps,
        HashSet<int>?        overlayStepIndices,
        AvoidanceConstraint? avoidance,
        float                finalDestinationTolerance,
        CancellationToken    cancel
    )
    {
        var hasAutoOffMesh = false;

        for (var idx = 0; idx < steps.Count; ++idx)
        {
            if (IsAutoJump(steps[idx], idx, overlayStepIndices) || IsAutoDrop(steps[idx], idx, overlayStepIndices))
            {
                hasAutoOffMesh = true;
                break;
            }
        }

        if (!hasAutoOffMesh)
            return steps;

        var           output               = new List<NavigationStep>(steps.Count);
        HashSet<int>? outputOverlayIndices = overlayStepIndices != null ? [] : null;
        var           i                    = 0;

        while (i < steps.Count)
        {
            cancel.ThrowIfCancellationRequested();

            if (!IsAutoJump(steps[i], i, overlayStepIndices) && !IsAutoDrop(steps[i], i, overlayStepIndices))
            {
                if (overlayStepIndices?.Contains(i) == true)
                    outputOverlayIndices!.Add(output.Count);

                output.Add(steps[i]);
                i++;
                continue;
            }

            // Expand contiguous auto-generated Jump/Drop cluster (allowing one or more connector Walks between them).
            var clusterStart        = i;
            var candidateEnds       = new List<int> { clusterStart };
            var candidateLongBridge = new List<bool> { false };
            var candidateSpanXZ     = new List<float> { MeasureHorizontalLength(steps[clusterStart]) };
            var clusterSpanXZ       = candidateSpanXZ[0];
            var hasJumpInCluster    = IsAutoJump(steps[clusterStart], clusterStart, overlayStepIndices);
            var hasLongBridge       = false;
            var scan                = clusterStart + 1;

            while (scan < steps.Count)
            {
                var connectorXZ = 0f;
                var nextOffMesh = scan;

                while (nextOffMesh < steps.Count && IsAutoWalk(steps[nextOffMesh], nextOffMesh, overlayStepIndices))
                {
                    connectorXZ += MeasureHorizontalLength(steps[nextOffMesh]);

                    if (connectorXZ > LOCAL_CLUSTER_MAX_BRIDGE_WALK_TO_DROP)
                        break;

                    nextOffMesh++;
                }

                if (nextOffMesh >= steps.Count)
                    break;

                var nextStep   = steps[nextOffMesh];
                var nextIsJump = IsAutoJump(nextStep, nextOffMesh, overlayStepIndices);
                var nextIsDrop = IsAutoDrop(nextStep, nextOffMesh, overlayStepIndices);

                if (!nextIsJump && !nextIsDrop)
                    break;

                var maxConnector = hasJumpInCluster && nextIsDrop ?
                                       LOCAL_CLUSTER_MAX_BRIDGE_WALK_TO_DROP :
                                       LOCAL_CLUSTER_MAX_CONNECTOR_WALK;
                var nextOffMeshXZ = MeasureHorizontalLength(nextStep);

                if (connectorXZ > maxConnector || clusterSpanXZ + connectorXZ + nextOffMeshXZ > LOCAL_CLUSTER_MAX_SPAN)
                    break;

                clusterSpanXZ    += connectorXZ + nextOffMeshXZ;
                hasJumpInCluster |= nextIsJump;
                hasLongBridge    |= connectorXZ > LOCAL_CLUSTER_MAX_CONNECTOR_WALK;
                candidateEnds.Add(nextOffMesh);
                candidateLongBridge.Add(hasLongBridge);
                candidateSpanXZ.Add(clusterSpanXZ);
                scan = nextOffMesh + 1;
            }

            // Collect backward walk anchor from output tail up to LOCAL_ANCHOR_RADIUS.
            var             savedBackCount = 0;
            var             backDist       = 0f;
            NavigationStep? prefixStep     = null;
            var             backSteps      = new List<NavigationStep>();
            var             anchorStart    = steps[clusterStart].Start;

            while (output.Count - savedBackCount > 0 && backDist < LOCAL_ANCHOR_RADIUS)
            {
                var idx  = output.Count - 1 - savedBackCount;
                var prev = output[idx];

                if (!IsAutoWalk(prev, idx, outputOverlayIndices))
                    break;

                var len       = MeasureHorizontalLength(prev);
                var remaining = LOCAL_ANCHOR_RADIUS - backDist;

                if (len > remaining && len > 1e-4f)
                {
                    var t          = (len - remaining) / len;
                    var splitPoint = ResolveWalkSplitPoint(query, prev, t);
                    prefixStep     = prev with { End = splitPoint, Tolerance = 0f };
                    backSteps.Add(prev with { Start = splitPoint });
                    anchorStart = splitPoint;
                    savedBackCount++;
                    break;
                }

                backSteps.Add(prev);
                backDist    += len;
                anchorStart  = prev.Start;
                savedBackCount++;
            }

            backSteps.Reverse();

            var replaced = false;

            // Try candidate cluster ends from longest down to single off-mesh step.
            for (var endIdxPos = candidateEnds.Count - 1; endIdxPos >= 0; --endIdxPos)
            {
                var clusterEnd         = candidateEnds[endIdxPos];
                var usesLongDropBridge = candidateLongBridge[endIdxPos];
                var candidateSpan      = candidateSpanXZ[endIdxPos];

                // Collect forward walk anchor after clusterEnd up to LOCAL_ANCHOR_RADIUS.
                var             fwdDist    = 0f;
                var             nextIndex  = clusterEnd + 1;
                NavigationStep? suffixStep = null;
                var             fwdSteps   = new List<NavigationStep>();
                var             anchorEnd  = steps[clusterEnd].End;

                while (nextIndex < steps.Count && fwdDist < LOCAL_ANCHOR_RADIUS)
                {
                    var next = steps[nextIndex];

                    if (!IsAutoWalk(next, nextIndex, overlayStepIndices))
                        break;

                    var len       = MeasureHorizontalLength(next);
                    var remaining = LOCAL_ANCHOR_RADIUS - fwdDist;

                    if (len > remaining && len > 1e-4f)
                    {
                        var t          = remaining / len;
                        var splitPoint = ResolveWalkSplitPoint(query, next, t);
                        fwdSteps.Add(next with { End = splitPoint, Tolerance = 0f });
                        suffixStep = next with { Start = splitPoint };
                        anchorEnd  = splitPoint;
                        nextIndex++;
                        break;
                    }

                    fwdSteps.Add(next);
                    fwdDist   += len;
                    anchorEnd  = next.End;
                    nextIndex++;
                }

                // Compute horizontal distance, 3D search budget, and bypass margin for the cluster segment.
                var             segmentXZ            = 0f;
                var             segment3D            = 0f;
                var             jumpMargin           = 0f;
                var             segmentJumpCount     = 0;
                var             segmentDropCount     = 0;
                var             hasNarrowJumpLanding = false;
                NavigationStep? firstJumpStep        = null;
                NavigationStep? lastDropStep         = null;
                var             origSegmentSteps     = new List<NavigationStep>(backSteps.Count + (clusterEnd - clusterStart + 1) + fwdSteps.Count);

                foreach (var s in backSteps)
                {
                    segmentXZ += MeasureHorizontalLength(s);
                    segment3D += Vector3.Distance(s.Start, s.End);
                    origSegmentSteps.Add(s);
                }

                for (var k = clusterStart; k <= clusterEnd; ++k)
                {
                    var s = steps[k];
                    segmentXZ += MeasureHorizontalLength(s);
                    segment3D += Vector3.Distance(s.Start, s.End);
                    origSegmentSteps.Add(s);

                    if (s.Action == NavigationActionKind.Jump)
                    {
                        segmentJumpCount++;
                        firstJumpStep        ??= s;
                        hasNarrowJumpLanding |=  IsNarrowAutoJumpLanding(query, s);
                        jumpMargin += JUMP_BASE_BYPASS_MARGIN + (MathF.Max(0f, (s.End.Y - s.Start.Y) - JUMP_EXTRA_HEIGHT_MARGIN_THRESHOLD) * JUMP_EXTRA_HEIGHT_MARGIN_PER_METER);
                    }
                    else if (s.Action == NavigationActionKind.Drop)
                    {
                        segmentDropCount++;
                        lastDropStep = s;
                    }
                }

                foreach (var s in fwdSteps)
                {
                    segmentXZ += MeasureHorizontalLength(s);
                    segment3D += Vector3.Distance(s.Start, s.End);
                    origSegmentSteps.Add(s);
                }

                var isSideReturnCluster = firstJumpStep is { } firstJump &&
                                          lastDropStep  is { } lastDrop  &&
                                          IsSideReturnJumpDropPair(firstJump, lastDrop);
                var cappedJumpMargin = isSideReturnCluster ?
                                           MathF.Max(MathF.Min(jumpMargin, MAX_CLUSTER_JUMP_MARGIN), SIDE_LEDGE_BYPASS_MARGIN) :
                                           MathF.Min(jumpMargin, usesLongDropBridge ? MAX_LONG_BRIDGE_BYPASS_MARGIN : MAX_CLUSTER_JUMP_MARGIN);

                if (hasNarrowJumpLanding && !usesLongDropBridge)
                    cappedJumpMargin = MathF.Max(cappedJumpMargin, NARROW_JUMP_BYPASS_MARGIN);

                var baseMargin = segmentJumpCount > 0 ?
                                     cappedJumpMargin + (segmentDropCount * DROP_BYPASS_MARGIN) :
                                     MathF.Min(segmentDropCount * STANDALONE_DROP_BYPASS_MARGIN, MAX_STANDALONE_DROP_BYPASS_MARGIN);

                if (segmentJumpCount > 0 && usesLongDropBridge && !isSideReturnCluster)
                    baseMargin = MathF.Min(baseMargin, MAX_LONG_BRIDGE_BYPASS_MARGIN);

                var maxLateralDeviation = isSideReturnCluster ?
                                              Math.Clamp(candidateSpan * 0.35f, MAX_BYPASS_LATERAL_DEVIATION, MAX_SIDE_LEDGE_LATERAL_DEVIATION) :
                                              MAX_BYPASS_LATERAL_DEVIATION;

                var maxAllowedCost = segment3D + baseMargin + 8.0f;
                var isFinalCluster = nextIndex == steps.Count && suffixStep == null;
                var localTol       = isFinalCluster ? finalDestinationTolerance : 0f;

                List<NavigationStep>? acceptedSteps = null;

                if (TryPlanLocalSegment(mesh, query, anchorStart, anchorEnd, avoidance, localTol, maxAllowedCost, WalkOnlyTraversableFilter, cancel, out var walkSteps) &&
                    ShouldAcceptLocalReplacement(walkSteps, origSegmentSteps, anchorStart, anchorEnd, segmentXZ, segmentJumpCount, segmentDropCount, cappedJumpMargin, usesLongDropBridge && !isSideReturnCluster, maxLateralDeviation))
                {
                    acceptedSteps = walkSteps;
                }
                else if (segmentJumpCount > 0 &&
                         TryPlanLocalSegment(mesh, query, anchorStart, anchorEnd, avoidance, localTol, maxAllowedCost, NoJumpTraversableFilter, cancel, out var noJumpSteps) &&
                         ShouldAcceptLocalReplacement(noJumpSteps, origSegmentSteps, anchorStart, anchorEnd, segmentXZ, segmentJumpCount, segmentDropCount, cappedJumpMargin, usesLongDropBridge && !isSideReturnCluster, maxLateralDeviation))
                {
                    acceptedSteps = noJumpSteps;
                }

                if (acceptedSteps != null)
                {
                    output.RemoveRange(output.Count - savedBackCount, savedBackCount);

                    var localStart = acceptedSteps[0].Start;

                    if (prefixStep is { } pre)
                    {
                        var stitchedPre = pre with { End = localStart };

                        if (Vector3.DistanceSquared(stitchedPre.Start, stitchedPre.End) > 1e-6f)
                            output.Add(stitchedPre);
                        else if (output.Count > 0)
                            acceptedSteps[0] = acceptedSteps[0] with { Start = output[^1].End };
                    }
                    else if (output.Count > 0)
                    {
                        if (IsAutoWalk(output[^1], output.Count - 1, outputOverlayIndices) &&
                            Vector3.DistanceSquared(output[^1].Start, localStart) > 1e-6f)
                            output[^1] = output[^1] with { End = localStart };
                        else
                            acceptedSteps[0] = acceptedSteps[0] with { Start = output[^1].End };
                    }

                    if (suffixStep is { } suf)
                    {
                        var stitchedSuf = suf with { Start = acceptedSteps[^1].End };

                        if (Vector3.DistanceSquared(stitchedSuf.Start, stitchedSuf.End) > 1e-6f)
                        {
                            output.AddRange(acceptedSteps);
                            output.Add(stitchedSuf);
                        }
                        else
                        {
                            acceptedSteps[^1] = acceptedSteps[^1] with { End = stitchedSuf.End, Tolerance = stitchedSuf.Tolerance };
                            output.AddRange(acceptedSteps);
                        }
                    }
                    else
                    {
                        if (nextIndex < steps.Count)
                        {
                            var nextStart = steps[nextIndex].Start;

                            if (Vector3.DistanceSquared(acceptedSteps[^1].Start, nextStart) > 1e-6f)
                                acceptedSteps[^1] = acceptedSteps[^1] with { End = nextStart };
                        }

                        output.AddRange(acceptedSteps);
                    }

                    i        = nextIndex;
                    replaced = true;
                    break;
                }
            }

            if (replaced)
                continue;

            // Not replaced: keep only the leading step so later auto off-mesh steps can still be refined independently.
            output.Add(steps[clusterStart]);
            i = clusterStart + 1;
        }

        return output;

        static bool ShouldAcceptLocalReplacement
        (
            List<NavigationStep> localSteps,
            List<NavigationStep> origSegmentSteps,
            Vector3              anchorStart,
            Vector3              anchorEnd,
            float                segmentXZ,
            int                  segmentJumpCount,
            int                  segmentDropCount,
            float                cappedJumpMargin,
            bool                 capForLongDropBridge,
            float                maxLateralDeviation
        )
        {
            if (localSteps.Count == 0)
                return false;

            if (MathF.Abs(localSteps[0].Start.Y - anchorStart.Y) > LOCAL_ANCHOR_MAX_SNAP_Y ||
                MathF.Abs(localSteps[^1].End.Y  - anchorEnd.Y)   > LOCAL_ANCHOR_MAX_SNAP_Y)
                return false;

            var localDropCount = 0;
            var localWalkXZ    = 0f;

            foreach (var s in localSteps)
            {
                localWalkXZ += MeasureHorizontalLength(s);

                if (s.Action == NavigationActionKind.Drop)
                    localDropCount++;
            }

            if (segmentJumpCount == 0 && localDropCount >= segmentDropCount)
                return false;

            var effectiveMargin = segmentJumpCount > 0 ?
                                      cappedJumpMargin + (Math.Max(0, segmentDropCount - localDropCount) * DROP_BYPASS_MARGIN) :
                                      MathF.Min(Math.Max(0, segmentDropCount - localDropCount) * STANDALONE_DROP_BYPASS_MARGIN, MAX_STANDALONE_DROP_BYPASS_MARGIN);

            if (segmentJumpCount > 0 && capForLongDropBridge)
                effectiveMargin = MathF.Min(effectiveMargin, MAX_LONG_BRIDGE_BYPASS_MARGIN);

            if (localWalkXZ > segmentXZ + effectiveMargin)
                return false;

            if (localWalkXZ > segmentXZ + BYPASS_SHORTER_EPSILON &&
                ComputeMaxLateralDeviationXZ(localSteps, origSegmentSteps) > maxLateralDeviation)
                return false;

            return true;
        }
    }

    private static float ComputeMaxLateralDeviationXZ
    (
        List<NavigationStep> localSteps,
        List<NavigationStep> origSteps
    )
    {
        if (localSteps.Count == 0 || origSteps.Count == 0)
            return 0f;

        var maxDev = 0f;

        for (var i = 0; i < localSteps.Count; ++i)
        {
            var step = localSteps[i];

            if (i < localSteps.Count - 1)
                maxDev = MathF.Max(maxDev, MinDistanceToOrigPolylineXZ(step.End, origSteps));

            if (MeasureHorizontalLength(step) > 6f)
            {
                var mid = Vector3.Lerp(step.Start, step.End, 0.5f);
                maxDev = MathF.Max(maxDev, MinDistanceToOrigPolylineXZ(mid, origSteps));
            }
        }

        return maxDev;

        static float MinDistanceToOrigPolylineXZ(Vector3 point, List<NavigationStep> orig)
        {
            var minDist = float.MaxValue;

            foreach (var seg in orig)
                minDist = MathF.Min(minDist, DistancePointToSegmentXZ(point, seg.Start, seg.End));

            return minDist;
        }
    }

    private static float DistancePointToSegmentXZ
    (
        Vector3 point,
        Vector3 a,
        Vector3 b
    )
    {
        var abX   = b.X - a.X;
        var abZ   = b.Z - a.Z;
        var lenSq = (abX * abX) + (abZ * abZ);
        var t = lenSq > 1e-6f ?
                    Math.Clamp((((point.X - a.X) * abX) + ((point.Z - a.Z) * abZ)) / lenSq, 0f, 1f) :
                    0f;
        var dx = point.X - (a.X + (abX * t));
        var dz = point.Z - (a.Z + (abZ * t));
        return MathF.Sqrt((dx * dx) + (dz * dz));
    }

    private static bool TryPlanLocalSegment
    (
        DtNavMesh                mesh,
        DtNavMeshQuery           query,
        Vector3                  anchorStart,
        Vector3                  anchorEnd,
        AvoidanceConstraint?     avoidance,
        float                    finalTolerance,
        float                    maxAllowedCost,
        DtQueryDefaultFilter     filter,
        CancellationToken        cancel,
        out List<NavigationStep> localSteps
    )
    {
        localSteps = [];

        if (!TrySnapLocalAnchor(query, anchorStart, out var startRef, out var startPt) ||
            !TrySnapLocalAnchor(query, anchorEnd,   out var endRef,   out var endPt))
            return false;

        var startSys = startPt.ToSystem();
        var endSys   = endPt.ToSystem();

        if (startRef == endRef)
        {
            localSteps.Add(new(NavigationActionKind.Walk, startSys, endSys, finalTolerance));
            return true;
        }

        var openSet     = new PriorityQueue<long, float>();
        var nodes       = new Dictionary<long, SearchNode>(128);
        var startH      = Vector3.Distance(startSys, endSys);
        var startNode   = new SearchNode(startRef, startSys, 0, null, 0f, startH);
        nodes[startRef] = startNode;
        openSet.Enqueue(startRef, startH);

        SearchNode? goalNode   = null;
        var         iterations = 0;

        while (openSet.Count > 0 && iterations < LOCAL_BYPASS_MAX_ITERATIONS)
        {
            if ((iterations & 255) == 0)
                cancel.ThrowIfCancellationRequested();

            iterations++;

            var currentRef = openSet.Dequeue();
            var current    = nodes[currentRef];

            if (current.Closed)
                continue;

            if (current.F > maxAllowedCost)
                break;

            current.Closed = true;

            if (currentRef == endRef)
            {
                goalNode = current;
                break;
            }

            ExpandPhysicalNeighbors
            (
                mesh,
                query,
                current,
                endRef,
                endSys,
                [],
                avoidance,
                filter,
                nodes,
                openSet
            );
        }

        if (goalNode == null)
            return false;

        var trace    = ReconstructTrace(nodes, goalNode);
        var corridor = new List<long>(trace.Count);

        foreach (var item in trace)
            corridor.Add(item.PolyRef);

        AppendCorridorSteps(mesh, query, startSys, endSys, corridor, finalTolerance, avoidance, cancel, localSteps);
        return localSteps.Count > 0;
    }

    private static bool IsAutoJump(NavigationStep step, int index, HashSet<int>? overlayStepIndices) =>
        step.Action == NavigationActionKind.Jump && step.MetadataID == 0 && !(overlayStepIndices?.Contains(index) ?? false);

    private static bool IsAutoDrop(NavigationStep step, int index, HashSet<int>? overlayStepIndices) =>
        step.Action == NavigationActionKind.Drop && step.MetadataID == 0 && !(overlayStepIndices?.Contains(index) ?? false);

    private static bool IsAutoWalk(NavigationStep step, int index, HashSet<int>? overlayStepIndices) =>
        step.Action == NavigationActionKind.Walk && step.MetadataID == 0 && !(overlayStepIndices?.Contains(index) ?? false);

    private static float MeasureHorizontalLength(NavigationStep step)
    {
        var dx = step.End.X - step.Start.X;
        var dz = step.End.Z - step.Start.Z;
        return MathF.Sqrt((dx * dx) + (dz * dz));
    }

    private static NavigationActionKind MapLogicalAction
    (
        LogicalLinkKind kind
    ) =>
        kind switch
        {
            LogicalLinkKind.Teleport   => NavigationActionKind.Teleport,
            LogicalLinkKind.ClientPath => NavigationActionKind.ClientPath,
            LogicalLinkKind.Jump       => NavigationActionKind.Jump,
            LogicalLinkKind.Drop       => NavigationActionKind.Drop,
            _                          => NavigationActionKind.Walk
        };

    private static float GetAreaCostWeight
    (
        NavmeshArea area
    ) =>
        area switch
        {
            NavmeshArea.Ground              => 1.0f,
            NavmeshArea.Water               => 2.0f,
            NavmeshArea.GeneratedDropDown   => 1.05f,
            NavmeshArea.GeneratedUpwardJump => 1.20f,
            NavmeshArea.Shortcut            => 1.15f,
            _                               => 1.0f
        };

    private static float GetAreaTransitionPenalty
    (
        NavmeshArea fromArea,
        NavmeshArea toArea
    ) =>
        toArea switch
        {
            NavmeshArea.Water when fromArea != NavmeshArea.Water => 4.0f,
            NavmeshArea.GeneratedDropDown                        => 0.5f,
            NavmeshArea.GeneratedUpwardJump                      => 1.6f,
            _                                                    => 0f
        };

    private static float ComputeAvoidancePenalty
    (
        Vector3              a,
        Vector3              b,
        AvoidanceConstraint? avoidance
    )
    {
        if (avoidance is not { IsActive: true } avoid)
            return 0f;

        var ab    = b - a;
        var lenSq = ab.LengthSquared();
        var t = lenSq > 1e-6f ?
                    Math.Clamp(Vector3.Dot(avoid.Center - a, ab) / lenSq, 0f, 1f) :
                    0f;
        var closest = a + (ab * t);
        var dist    = Vector3.Distance(closest, avoid.Center);

        if (dist >= avoid.Radius)
            return 0f;

        var depth = avoid.Radius - dist;
        return depth * AVOIDANCE_PENALTY_SCALE;
    }

    private static bool TryGetTransitionPosition
    (
        DtNavMeshQuery query,
        long           fromRef,
        long           toRef,
        Vector3        fromPos,
        Vector3        toPos,
        out Vector3    position
    )
    {
        position = Vector3.Zero;

        if (query.GetPortalPoints(fromRef, toRef, out var left, out var right, out _, out _).Failed())
            return false;

        var fromRecast = fromPos.ToRecast();
        var toRecast   = toPos.ToRecast();
        float t;

        if (DtUtils.IntersectSegSeg2D(fromRecast, toRecast, left, right, out var s, out var t2) &&
            s >= 0f)
        {
            t = Math.Clamp(t2, 0.1f, 0.9f);
        }
        else
        {
            DtUtils.DistancePtSegSqr2D(fromRecast, left, right, out var closestT);
            t = Math.Clamp(closestT, 0.1f, 0.9f);
        }

        position = RcVec3f.Lerp(left, right, t).ToSystem();
        return true;
    }

    private static AutoJumpInfo GetOrComputeAutoJumpInfo
    (
        DtNavMesh                       mesh,
        DtNavMeshQuery                  query,
        DtMeshTile                      offTile,
        DtPoly                          offPoly,
        long                            offPolyRef,
        Dictionary<long, AutoJumpInfo>? cache
    )
    {
        if (cache != null && cache.TryGetValue(offPolyRef, out var cached))
            return cached;

        var v0Idx  = offPoly.verts[0] * 3;
        var v1Idx  = offPoly.verts[1] * 3;
        var start  = new Vector3(offTile.data.verts[v0Idx], offTile.data.verts[v0Idx + 1], offTile.data.verts[v0Idx + 2]);
        var end    = new Vector3(offTile.data.verts[v1Idx], offTile.data.verts[v1Idx + 1], offTile.data.verts[v1Idx + 2]);
        var dx     = end.X - start.X;
        var dz     = end.Z - start.Z;
        var distXZ = MathF.Sqrt((dx * dx) + (dz * dz));

        var landPolyRef = 0L;

        for (var l = offPoly.firstLink; l != DT_NULL_LINK; l = offTile.links[l].next)
        {
            if (offTile.links[l].edge == 1 && offTile.links[l].refs != 0)
            {
                landPolyRef = offTile.links[l].refs;
                break;
            }
        }

        var forwardDepth = AUTO_JUMP_LANDING_PROBE_DIST;

        if (landPolyRef != 0 && distXZ > 0.05f)
        {
            var dirX = dx / distXZ;
            var dirZ = dz / distXZ;

            if (!HasForwardDropOffFromPoly(mesh, landPolyRef, dirX, dirZ))
            {
                var dir     = new Vector3(dirX, 0f, dirZ);
                var startPt = query.ClosestPointOnPoly(landPolyRef, end.ToRecast(), out var closestLand, out _).Succeeded() ?
                                  closestLand :
                                  end.ToRecast();
                var probeEnd = (startPt.ToSystem() + (dir * AUTO_JUMP_LANDING_PROBE_DIST)).ToRecast();
                Span<long> visited = stackalloc long[32];
                var rayStatus = query.Raycast(landPolyRef, startPt, probeEnd, GroundSnapFilter, out var fwdT, out _, visited, out _, visited.Length);
                forwardDepth = rayStatus.Failed() || fwdT >= 1f ?
                                   AUTO_JUMP_LANDING_PROBE_DIST :
                                   MathF.Max(0f, fwdT) * AUTO_JUMP_LANDING_PROBE_DIST;
            }
        }

        var narrowPenalty = forwardDepth < AUTO_JUMP_NARROW_LANDING_THRESHOLD ?
                                ((AUTO_JUMP_NARROW_LANDING_THRESHOLD - forwardDepth) / AUTO_JUMP_NARROW_LANDING_THRESHOLD) * AUTO_JUMP_NARROW_MAX_PENALTY :
                                0f;

        var computed = new AutoJumpInfo(start, end, distXZ, forwardDepth, narrowPenalty);

        if (cache != null)
            cache[offPolyRef] = computed;

        return computed;
    }

    private static bool HasForwardDropOffFromPoly
    (
        DtNavMesh mesh,
        long      landPolyRef,
        float     jumpDirX,
        float     jumpDirZ
    )
    {
        mesh.GetTileAndPolyByRefUnsafe(landPolyRef, out var landTile, out var landPoly);

        for (var l = landPoly.firstLink; l != DT_NULL_LINK; l = landTile.links[l].next)
        {
            var neiRef = landTile.links[l].refs;

            if (neiRef == 0)
                continue;

            mesh.GetTileAndPolyByRefUnsafe(neiRef, out var neiTile, out var neiPoly);

            if (neiPoly.GetPolyType() != DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION ||
                (NavmeshArea)neiPoly.GetArea() != NavmeshArea.GeneratedDropDown     ||
                neiPoly.vertCount < 2)
                continue;

            var d0     = neiPoly.verts[0] * 3;
            var d1     = neiPoly.verts[1] * 3;
            var dropDx = neiTile.data.verts[d1]     - neiTile.data.verts[d0];
            var dropDz = neiTile.data.verts[d1 + 2] - neiTile.data.verts[d0 + 2];
            var dropLen = MathF.Sqrt((dropDx * dropDx) + (dropDz * dropDz));

            if (dropLen > 0.05f && ((jumpDirX * dropDx) + (jumpDirZ * dropDz)) / dropLen > 0.25f)
                return true;
        }

        return false;
    }

    private static bool IsNarrowAutoJumpLanding
    (
        DtNavMeshQuery query,
        NavigationStep jumpStep
    )
    {
        var dx     = jumpStep.End.X - jumpStep.Start.X;
        var dz     = jumpStep.End.Z - jumpStep.Start.Z;
        var distXZ = MathF.Sqrt((dx * dx) + (dz * dz));

        if (distXZ <= 0.05f || !TrySnapLocalAnchor(query, jumpStep.End, out var landRef, out var landPt))
            return false;

        var dir      = new Vector3(dx / distXZ, 0f, dz / distXZ);
        var probeEnd = (landPt.ToSystem() + (dir * AUTO_JUMP_LANDING_PROBE_DIST)).ToRecast();
        Span<long> visited = stackalloc long[32];
        var rayStatus = query.Raycast(landRef, landPt, probeEnd, GroundSnapFilter, out var fwdT, out _, visited, out _, visited.Length);

        if (rayStatus.Failed() || fwdT >= 1f)
            return false;

        return MathF.Max(0f, fwdT) * AUTO_JUMP_LANDING_PROBE_DIST < AUTO_JUMP_NARROW_LANDING_THRESHOLD;
    }

    private static bool IsSideReturnJumpDropPair
    (
        NavigationStep jumpStep,
        NavigationStep dropStep
    )
    {
        var jVec = new Vector2(jumpStep.End.X - jumpStep.Start.X, jumpStep.End.Z - jumpStep.Start.Z);
        var dVec = new Vector2(dropStep.End.X - dropStep.Start.X, dropStep.End.Z - dropStep.Start.Z);

        if (jVec.LengthSquared() <= 1e-3f || dVec.LengthSquared() <= 1e-3f)
            return false;

        return Vector2.Dot(Vector2.Normalize(jVec), Vector2.Normalize(dVec)) <= 0.25f;
    }

    private static Vector3 ResolveWalkSplitPoint
    (
        DtNavMeshQuery query,
        NavigationStep walkStep,
        float          t
    )
    {
        var rawSplit = Vector3.Lerp(walkStep.Start, walkStep.End, t);

        if (TryTraceWalkSplitSurface(query, walkStep.Start, rawSplit, out var fromStart))
            return fromStart;

        if (TryTraceWalkSplitSurface(query, walkStep.End, rawSplit, out var fromEnd))
            return fromEnd;

        return TrySnapLocalAnchor(query, rawSplit, out _, out var snapped) ?
                   snapped.ToSystem() :
                   rawSplit;

        static bool TryTraceWalkSplitSurface
        (
            DtNavMeshQuery query,
            Vector3        origin,
            Vector3        target,
            out Vector3    surfacePoint
        )
        {
            surfacePoint = default;

            if (!TrySnapLocalAnchor(query, origin, out var originRef, out var originPt))
                return false;

            var        targetRc = target.ToRecast();
            Span<long> visited  = stackalloc long[128];
            var rayStatus = query.Raycast(originRef, originPt, targetRc, GroundSnapFilter, out var hitT, out _, visited, out var count, visited.Length);

            if (rayStatus.Failed() || rayStatus.Has(DtStatus.DT_BUFFER_TOO_SMALL) || hitT < 1f || count <= 0)
                return false;

            var targetRef = visited[count - 1];

            if (query.GetPolyHeight(targetRef, targetRc, out var polyY).Succeeded())
            {
                surfacePoint = target with { Y = polyY };
                return true;
            }

            if (query.ClosestPointOnPoly(targetRef, targetRc, out var closest, out _).Succeeded())
            {
                var dx = closest.X - target.X;
                var dz = closest.Z - target.Z;

                if ((dx * dx) + (dz * dz) <= 0.05f * 0.05f)
                {
                    surfacePoint = closest.ToSystem();
                    return true;
                }
            }

            return false;
        }
    }

    private static bool TrySnapLocalAnchor
    (
        DtNavMeshQuery query,
        Vector3        point,
        out long       polyRef,
        out RcVec3f    nearestPt
    ) =>
        TrySnapGroundOnPoly(query, point, out polyRef, out nearestPt) ||
        TrySnapGroundBounded(query, point, LOCAL_ANCHOR_MAX_SNAP_XZ, LOCAL_ANCHOR_MAX_SNAP_Y, out polyRef, out nearestPt);

    private static bool TrySnapGroundOnPoly
    (
        DtNavMeshQuery query,
        Vector3        point,
        out long       polyRef,
        out RcVec3f    nearestPt
    )
    {
        var status = query.FindNearestPoly
        (
            point.ToRecast(),
            new(0.25f, OVERLAY_ON_MESH_MAX_Y, 0.25f),
            GroundSnapFilter,
            out polyRef,
            out nearestPt,
            out var isOverPoly
        );

        return status.Succeeded() &&
               polyRef != 0       &&
               isOverPoly         &&
               MathF.Abs(nearestPt.Y - point.Y) <= OVERLAY_ON_MESH_MAX_Y;
    }

    private static bool TrySnapGroundBounded
    (
        DtNavMeshQuery query,
        Vector3        point,
        float          maxXZ,
        float          maxY,
        out long       polyRef,
        out RcVec3f    nearestPt
    )
    {
        var status = query.FindNearestPoly
        (
            point.ToRecast(),
            new(maxXZ, maxY, maxXZ),
            GroundSnapFilter,
            out polyRef,
            out nearestPt,
            out _
        );

        if (status.Failed() || polyRef == 0)
            return false;

        var dx = nearestPt.X - point.X;
        var dz = nearestPt.Z - point.Z;
        return (dx * dx) + (dz * dz) <= maxXZ * maxXZ &&
               MathF.Abs(nearestPt.Y - point.Y) <= maxY;
    }

    private static bool TryFindNearbyRelay
    (
        List<VirtualRelayNode> relays,
        Vector3                point,
        float                  maxXZ,
        float                  maxY,
        out VirtualRelayNode   match
    )
    {
        match = default;
        var bestDistSq = maxXZ * maxXZ;
        var found      = false;

        foreach (var relay in relays)
        {
            if (MathF.Abs(relay.Position.Y - point.Y) > maxY)
                continue;

            var dx     = relay.Position.X - point.X;
            var dz     = relay.Position.Z - point.Z;
            var distSq = (dx * dx) + (dz * dz);

            if (distSq <= bestDistSq)
            {
                bestDistSq = distSq;
                match      = relay;
                found      = true;
            }
        }

        return found;
    }

    private static bool TrySnapGround
    (
        DtNavMeshQuery query,
        Vector3        point,
        out long       polyRef,
        out RcVec3f    nearestPt
    )
    {
        var recastPt = point.ToRecast();

        var nearStatus = query.FindNearestPoly
        (
            recastPt,
            new(2f, 5f, 2f),
            GroundSnapFilter,
            out polyRef,
            out nearestPt,
            out _
        );

        if (nearStatus.Succeeded() &&
            polyRef != 0)
            return true;

        var wideStatus = query.FindNearestPoly
        (
            recastPt,
            new(5f, 32f, 5f),
            GroundSnapFilter,
            out polyRef,
            out nearestPt,
            out _
        );

        return wideStatus.Succeeded() && polyRef != 0;
    }

    /// <summary>
    ///     针对含传送/飞线等快捷逻辑边的地图，从终点反向在快捷边抽象图上求精确下界，
    ///     构造严格可采纳且一致的 A* 启发式，避免大地图退化为盲目 Dijkstra 耗尽迭代上限。
    /// </summary>
    private static ShortcutGoalBound[] BuildShortcutGoalBounds
    (
        Dictionary<long, List<OverlayEdge>> overlayMap,
        Vector3                             endPos
    )
    {
        if (overlayMap.Count == 0)
            return [];

        var shortcuts = new List<(Vector3 Entry, Vector3 Exit, float Cost)>();

        foreach (var edges in overlayMap.Values)
        {
            foreach (var edge in edges)
            {
                if (edge.Cost < Vector3.Distance(edge.EntryPoint, edge.ExitPoint) - 1e-3f)
                    shortcuts.Add((edge.EntryPoint, edge.ExitPoint, edge.Cost));
            }
        }

        var count = shortcuts.Count;

        if (count == 0)
            return [];

        var exitToGoal  = new float[count];
        var entryToGoal = new float[count];
        var finalized   = new bool[count];

        for (var i = 0; i < count; ++i)
        {
            exitToGoal[i]  = Vector3.Distance(shortcuts[i].Exit, endPos);
            entryToGoal[i] = shortcuts[i].Cost + exitToGoal[i];
        }

        for (var step = 0; step < count; ++step)
        {
            var bestIdx  = -1;
            var bestCost = float.PositiveInfinity;

            for (var i = 0; i < count; ++i)
            {
                if (!finalized[i] && entryToGoal[i] < bestCost)
                {
                    bestCost = entryToGoal[i];
                    bestIdx  = i;
                }
            }

            if (bestIdx < 0)
                break;

            finalized[bestIdx] = true;
            var bestEntry = shortcuts[bestIdx].Entry;

            for (var j = 0; j < count; ++j)
            {
                if (finalized[j])
                    continue;

                var viaBest = Vector3.Distance(shortcuts[j].Exit, bestEntry) + bestCost;

                if (viaBest < exitToGoal[j])
                {
                    exitToGoal[j]  = viaBest;
                    entryToGoal[j] = shortcuts[j].Cost + viaBest;
                }
            }
        }

        var bounds = new List<ShortcutGoalBound>(count);

        for (var i = 0; i < count; ++i)
        {
            if (entryToGoal[i] < Vector3.Distance(shortcuts[i].Entry, endPos) - 1e-3f)
                bounds.Add(new(shortcuts[i].Entry, entryToGoal[i]));
        }

        if (bounds.Count == 0)
            return [];

        bounds.Sort(static (a, b) => a.CostToGoal.CompareTo(b.CostToGoal));
        return [.. bounds];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float EvaluateHeuristic
    (
        Vector3                         position,
        Vector3                         endPos,
        ReadOnlySpan<ShortcutGoalBound> shortcutBounds
    )
    {
        var best = Vector3.Distance(position, endPos);

        for (var i = 0; i < shortcutBounds.Length; ++i)
        {
            var bound = shortcutBounds[i];

            if (bound.CostToGoal >= best)
                break;

            var candidate = Vector3.Distance(position, bound.Entry) + bound.CostToGoal;

            if (candidate < best)
                best = candidate;
        }

        return best;
    }

    private static PathfindStatus ResolveStatus
    (
        bool    reachedGoal,
        Vector3 finalDestination,
        Vector3 requestedDestination,
        float   tolerance
    )
    {
        if (reachedGoal)
            return PathfindStatus.Complete;

        if (tolerance                                                > 0f &&
            Vector3.Distance(finalDestination, requestedDestination) <= tolerance)
            return PathfindStatus.ReachedWithinRange;

        return PathfindStatus.Partial;
    }
}
