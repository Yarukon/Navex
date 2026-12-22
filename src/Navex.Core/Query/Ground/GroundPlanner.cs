using System.Numerics;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Data;
using Navex.Core.Extensions;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;

namespace Navex.Core.Query.Ground;

using static DtDetour;

public sealed class GroundPlanner : IGroundPlanner
{
    private const int MAX_SEARCH_ITERATIONS = 65536;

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

    private readonly record struct OverlayEdge
    (
        long        TargetPolyRef,
        Vector3     EntryPoint,
        Vector3     ExitPoint,
        LogicalLink Link,
        float       Cost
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

        if (!TrySnapGround(query, request.Start,       out var startRef, out var startPos) ||
            !TrySnapGround(query, request.Destination, out var endRef,   out var endPos))
            return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);

        var startSys = startPos.ToSystem();
        var endSys   = endPos.ToSystem();
        mesh.GetTileAndPolyByRefUnsafe(endRef, out _, out var endPoly);
        var endArea  = (NavmeshArea)endPoly.GetArea();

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

        var overlayMap = BuildOverlayAdjacency(query, links, request.ActiveConditionMask, cancel);
        var heuristicWeight = links.HasHeuristicSensitiveLinks ?
                                  0f :
                                  1f;

        var openSet   = new PriorityQueue<long, float>();
        var nodes     = new Dictionary<long, SearchNode>(512);
        var startH    = heuristicWeight * Vector3.Distance(startSys, endSys);
        var startNode = new SearchNode(startRef, startSys, 0, null, 0f, startH);
        nodes[startRef] = startNode;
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

            ExpandPhysicalNeighbors
            (
                mesh,
                query,
                current,
                endRef,
                endSys,
                heuristicWeight,
                request.Avoidance,
                nodes,
                openSet
            );

            if (overlayMap.TryGetValue(currentRef, out var overlayEdges))
            {
                ExpandOverlayNeighbors
                (
                    current,
                    overlayEdges,
                    endRef,
                    endArea,
                    endSys,
                    heuristicWeight,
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
        var steps = BuildSteps(mesh, query, startSys, targetPos, trace, request.DestinationTolerance, request.Avoidance, cancel);

        if (steps.Count == 0)
        {
            if (reachedGoal)
                steps.Add(new(NavigationActionKind.Walk, startSys, targetPos, request.DestinationTolerance));
            else
                return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);
        }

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
        DtNavMesh                    mesh,
        DtNavMeshQuery               query,
        SearchNode                   current,
        long                         endRef,
        Vector3                      endPos,
        float                        heuristicWeight,
        AvoidanceConstraint?         avoidance,
        Dictionary<long, SearchNode> nodes,
        PriorityQueue<long, float>   openSet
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

            if (!TraversableFilter.PassFilter(neighborRef, nextTile, nextPoly))
                continue;

            nodes.TryGetValue(neighborRef, out var existing);

            if (!TryGetTransitionPosition(query, current.PolyRef, neighborRef, current.Position, endPos, out var nextPos))
                continue;

            var currentArea = (NavmeshArea)poly.GetArea();
            var nextArea    = (NavmeshArea)nextPoly.GetArea();
            var areaWeight  = GetAreaCostWeight(currentArea);
            var stepCost    = (Vector3.Distance(current.Position, nextPos) * areaWeight) + GetAreaTransitionPenalty(currentArea, nextArea);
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
                        tentativeG + (heuristicWeight * Vector3.Distance(nextPos, endPos));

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
        SearchNode                   current,
        List<OverlayEdge>            edges,
        long                         endRef,
        NavmeshArea                  endArea,
        Vector3                      endPos,
        float                        heuristicWeight,
        AvoidanceConstraint?         avoidance,
        Dictionary<long, SearchNode> nodes,
        PriorityQueue<long, float>   openSet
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
                        tentativeG + (heuristicWeight * Vector3.Distance(edge.ExitPoint, endPos));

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
        DtNavMeshQuery    query,
        LogicalLinkSet    links,
        uint              activeConditionMask,
        CancellationToken cancel
    )
    {
        var map = new Dictionary<long, List<OverlayEdge>>();

        if (links.Count == 0)
            return map;

        var checkedCount = 0;

        foreach (var link in links.Links)
        {
            if ((checkedCount++ & 63) == 0)
                cancel.ThrowIfCancellationRequested();

            if ((link.ConditionMask & ~activeConditionMask) != 0)
                continue;

            if (!TrySnapGround(query, link.Start, out var startRef, out var startPt) ||
                !TrySnapGround(query, link.End,   out var endRef,   out var endPt))
                continue;

            var startSys = startPt.ToSystem();
            var endSys   = endPt.ToSystem();
            var cost     = MathF.Max(0.01f, link.EstimateCost());

            AddEdge(map, startRef, new(endRef, startSys, endSys, link, cost));

            if (link.Bidirectional)
                AddEdge(map, endRef, new(startRef, endSys, startSys, link, cost));
        }

        return map;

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
        CancellationToken    cancel
    )
    {
        var steps        = new List<NavigationStep>();
        var corridor     = new List<long>();
        var segmentStart = startPos;

        foreach (var item in trace)
        {
            cancel.ThrowIfCancellationRequested();

            if (item.IncomingOverlay is { } overlay)
            {
                if (corridor.Count > 0)
                {
                    AppendCorridorSteps(mesh, query, segmentStart, overlay.EntryPoint, corridor, 0f, avoidance, cancel, steps);
                    corridor.Clear();
                }

                steps.Add
                (
                    new
                    (
                        MapLogicalAction(overlay.Link.Kind),
                        overlay.EntryPoint,
                        overlay.ExitPoint,
                        0f,
                        overlay.Link.ID
                    )
                );

                segmentStart = overlay.ExitPoint;
            }

            corridor.Add(item.PolyRef);
        }

        if (corridor.Count > 0)
            AppendCorridorSteps(mesh, query, segmentStart, endPos, corridor, destinationTolerance, avoidance, cancel, steps);

        return steps;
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
            NavmeshArea.GeneratedUpwardJump => 1.10f,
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
            NavmeshArea.GeneratedUpwardJump                      => 0.8f,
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
