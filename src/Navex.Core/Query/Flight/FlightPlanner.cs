using System.Numerics;
using System.Runtime.CompilerServices;
using Navex.Core.Data;
using Navex.Core.Data.Flight;
using Navex.Core.Data.Ground;
using Navex.Core.Extensions;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;

namespace Navex.Core.Query.Flight;

public sealed class FlightPlanner : IFlightPlanner
{
    private const int MAX_HIGH_LEVEL_ITERATIONS = 32768;

    private const int MAX_LOCAL_BRICK_ITERATIONS = 8192;

    private const int LOCAL_SEARCH_MARGIN_BRICKS = 16;

    private const float LOCAL_HEURISTIC_WEIGHT = 1.25f;

    private const ulong BITBOARD_NOT_LEFT = 0xFEFEFEFEFEFEFEFEUL;

    private const ulong BITBOARD_NOT_RIGHT = 0x7F7F7F7F7F7F7F7FUL;

    private const ulong BITBOARD_COL_X0 = 0x0101010101010101UL;

    private const ulong BITBOARD_COL_X7 = 0x8080808080808080UL;

    private const ulong BITBOARD_ROW_Z0 = 0x00000000000000FFUL;

    private const ulong BITBOARD_ROW_Z7 = 0xFF00000000000000UL;

    private const float AVOIDANCE_PENALTY_SCALE = 12f;

    private const int TIGHTEN_MAX_PASSES = 2;

    private const int TIGHTEN_BINARY_SEARCH_STEPS = 6;

    private const float CORNER_SAFETY_MARGIN = 0.75f;

    private const float MIN_CORNER_PULL_SQ = 0.25f;

    private const float MIN_CUT_SEGMENT_LENGTH = 4f;

    private const float MAX_CUT_COS_ANGLE = 0.96f;

    private const float MIN_CUT_SAVINGS = 1f;

    private static readonly Vector3 SnapHalfExtents = new(8f, 12f, 8f);

    private static readonly Vector3 ReconcileSolidHalfExtents = new(2.5f, 4f, 2.5f);

    private static readonly Vector3 PortalSnapHalfExtents = new(8f, 16f, 8f);

    private static readonly int[] NeighborDX = [1, -1, 0, 0, 0, 0];
    private static readonly int[] NeighborDY = [0, 0, 1, -1, 0, 0];
    private static readonly int[] NeighborDZ = [0, 0, 0, 0, 1, -1];

    [ThreadStatic]
    private static HighLevelSearchScratch? HighLevelScratch;

    [ThreadStatic]
    private static LocalBrickSearchScratch? ForwardBrickScratch;

    [ThreadStatic]
    private static LocalBrickSearchScratch? BackwardBrickScratch;

    private readonly record struct AnchorPoint
    (
        Vector3 Position,
        bool    NeedsLocalBridge
    );

    private struct HighLevelNodeState
    {
        public int ParentNodeIndex;

        public Vector3 Position;

        public Vector3 BridgePortalPoint;

        public float G;

        public bool Closed;

        public bool NeedsLocalBridge;
    }

    private sealed class HighLevelSearchScratch
    {
        public HighLevelNodeState[] States { get; private set; } = [];

        public uint[] Generations { get; private set; } = [];

        public uint CurrentGeneration { get; private set; }

        public PriorityQueue<int, float> OpenSet { get; } = new(256);

        public List<AnchorPoint> Anchors { get; } = new(32);

        public void Prepare
        (
            int nodeCount
        )
        {
            if (States.Length < nodeCount)
            {
                var newSize = Math.Max(nodeCount, States.Length * 2);
                States      = new HighLevelNodeState[newSize];
                Generations = new uint[newSize];
            }

            CurrentGeneration++;

            if (CurrentGeneration == 0)
            {
                Array.Clear(Generations);
                CurrentGeneration = 1;
            }

            OpenSet.Clear();
            Anchors.Clear();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool IsVisited
        (
            int nodeIndex
        ) =>
            Generations[nodeIndex] == CurrentGeneration;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void MarkVisited
        (
            int nodeIndex
        ) =>
            Generations[nodeIndex] = CurrentGeneration;
    }

    private readonly record struct BrickChainStep
    (
        long Key,
        int  EntryLocal,
        int  ExitLocal
    );

    private struct LocalBrickNodeState
    {
        public long Key;

        public int ParentIndex;

        public short ExitLocalInParent;

        public short EntryLocalInChild;

        public float G;

        public bool Closed;
    }

    private sealed class LocalBrickSearchScratch
    {
        private const int INITIAL_NODE_CAPACITY = 512;

        private const int INITIAL_BUCKET_CAPACITY = 1024;

        private int[]  buckets           = new int[INITIAL_BUCKET_CAPACITY];
        private uint[] bucketGenerations = new uint[INITIAL_BUCKET_CAPACITY];
        private uint   currentGeneration;

        public LocalBrickNodeState[] Nodes { get; private set; } = new LocalBrickNodeState[INITIAL_NODE_CAPACITY];

        public int NodeCount { get; private set; }

        public PriorityQueue<int, float> OpenSet { get; } = new(256);

        public ulong[] BfsLayers { get; } = new ulong[FlightVolume.BLOCK_CELL_COUNT * FlightVolume.LEAF_WORDS_PER_BRICK];

        public List<BrickChainStep> ChainBuffer { get; } = new(64);

        public List<int> ReverseLocalBuffer { get; } = new(64);

        public List<Vector3> PathBuffer { get; } = new(128);

        public void Prepare()
        {
            NodeCount = 0;
            currentGeneration++;

            if (currentGeneration == 0)
            {
                Array.Clear(bucketGenerations);
                currentGeneration = 1;
            }

            OpenSet.Clear();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool TryFindNode
        (
            long    key,
            out int nodeIndex
        )
        {
            var mask = buckets.Length - 1;
            var slot = HashBrickKey(key) & mask;

            while (bucketGenerations[slot] == currentGeneration)
            {
                var idx = buckets[slot];

                if (Nodes[idx].Key == key)
                {
                    nodeIndex = idx;
                    return true;
                }

                slot = (slot + 1) & mask;
            }

            nodeIndex = -1;
            return false;
        }

        public int AddNode
        (
            long  key,
            int   parentIndex,
            int   exitLocalInParent,
            int   entryLocalInChild,
            float g
        )
        {
            if ((NodeCount + 1) * 10 >= buckets.Length * 6)
                GrowBuckets();

            if (NodeCount == Nodes.Length)
            {
                var expanded = new LocalBrickNodeState[Nodes.Length * 2];
                Array.Copy(Nodes, expanded, NodeCount);
                Nodes = expanded;
            }

            var     nodeIndex = NodeCount++;
            ref var node      = ref Nodes[nodeIndex];
            node.Key               = key;
            node.ParentIndex       = parentIndex;
            node.ExitLocalInParent = (short)exitLocalInParent;
            node.EntryLocalInChild = (short)entryLocalInChild;
            node.G                 = g;
            node.Closed            = false;

            InsertBucket(key, nodeIndex);
            return nodeIndex;
        }

        private void GrowBuckets()
        {
            var newCapacity = buckets.Length * 2;
            buckets           = new int[newCapacity];
            bucketGenerations = new uint[newCapacity];
            currentGeneration = 1;

            for (var i = 0; i < NodeCount; ++i)
                InsertBucket(Nodes[i].Key, i);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void InsertBucket
        (
            long key,
            int  nodeIndex
        )
        {
            var mask = buckets.Length - 1;
            var slot = HashBrickKey(key) & mask;

            while (bucketGenerations[slot] == currentGeneration)
                slot = (slot + 1) & mask;

            bucketGenerations[slot] = currentGeneration;
            buckets[slot]           = nodeIndex;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static int HashBrickKey
        (
            long key
        )
        {
            var hash = (ulong)key;
            hash ^= hash >> 33;
            hash *= 0xff51afd7ed558ccdUL;
            hash ^= hash >> 33;
            return (int)hash;
        }
    }

    public NavigationPath Plan
    (
        FlightNavData      data,
        FlightQueryRequest request,
        CancellationToken  cancel = default
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        if (!request.Start.IsFinite() ||
            !request.Destination.IsFinite())
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        cancel.ThrowIfCancellationRequested();

        var volume       = data.Volume;
        var graph        = data.Graph;
        var surfaceFloor = request.SurfaceFloor is { HasDiveZones: true } f ?
                               f :
                               null;

        var startOpt = FlightSpatialQuery.FindNearestOpenPoint(volume, request.Start,       SnapHalfExtents, cancel, surfaceFloor);
        var endOpt   = FlightSpatialQuery.FindNearestOpenPoint(volume, request.Destination, SnapHalfExtents, cancel, surfaceFloor);

        if (startOpt is not { } start ||
            endOpt is not { } end)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        if (request.DestinationTolerance                 > 0f &&
            Vector3.Distance(start, request.Destination) <= request.DestinationTolerance)
        {
            return new
            (
                PathfindStatus.ReachedWithinRange,
                NavigationMode.Flight,
                request.Destination,
                start,
                request.DestinationTolerance,
                [new(NavigationActionKind.Fly, start, start, request.DestinationTolerance)]
            );
        }

        if (FlightSpatialQuery.HasLineOfSight(volume, start, end, request.Avoidance, cancel, surfaceFloor))
            return BuildResult(start, end, request.Destination, request.DestinationTolerance, [start, end], true);

        if (!graph.TryFindNode(volume, start, out var startNode) ||
            !graph.TryFindNode(volume, end,   out var endNode))
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        if (!graph.AreConnected(startNode, endNode))
        {
            if (!TryReconcileDisconnectedEndpoints(volume, graph, request.Start, request.Destination, ref start, ref startNode, ref end, ref endNode, surfaceFloor, cancel))
                return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

            if (FlightSpatialQuery.HasLineOfSight(volume, start, end, request.Avoidance, cancel, surfaceFloor))
                return BuildResult(start, end, request.Destination, request.DestinationTolerance, [start, end], true);
        }

        if (surfaceFloor != null &&
            !graph.AreConnectedAboveSurface(surfaceFloor, startNode, endNode))
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        var anchors = FindHighLevelAnchors(volume, graph, start, end, startNode, endNode, request.Avoidance, surfaceFloor, cancel);

        if (anchors.Count < 2)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        var rawWaypoints = new List<Vector3>(anchors.Count * 2)
        {
            anchors[0].Position
        };

        var fullyConnected = true;
        var currentIndex   = 0;

        while (currentIndex < anchors.Count - 1)
        {
            cancel.ThrowIfCancellationRequested();

            var nextAnchor = anchors[currentIndex + 1];

            if (!nextAnchor.NeedsLocalBridge)
            {
                AppendWaypoint(rawWaypoints, nextAnchor.Position);
                currentIndex++;
                continue;
            }

            var segStart  = rawWaypoints[^1];
            var connected = false;
            var maxLook   = Math.Min(anchors.Count - 1, currentIndex + 3);

            for (var targetIndex = maxLook; targetIndex >= currentIndex + 1; --targetIndex)
            {
                var segEnd = anchors[targetIndex].Position;

                if (!FlightSpatialQuery.HasLineOfSight(volume, segStart, segEnd, request.Avoidance, cancel, surfaceFloor))
                    continue;

                AppendWaypoint(rawWaypoints, segEnd);
                currentIndex = targetIndex;
                connected    = true;
                break;
            }

            if (!connected)
            {
                for (var targetIndex = currentIndex + 1; targetIndex <= maxLook; ++targetIndex)
                {
                    var segEnd = anchors[targetIndex].Position;

                    if (!TryFindLocalVoxelPath(volume, segStart, segEnd, request.Avoidance, surfaceFloor, cancel, out var localPath))
                        continue;

                    foreach (var pt in localPath)
                        AppendWaypoint(rawWaypoints, pt);

                    currentIndex = targetIndex;
                    connected    = true;
                    break;
                }
            }

            if (!connected)
            {
                fullyConnected = false;
                break;
            }
        }

        var smoothed  = SmoothByLineOfSight(volume, rawWaypoints, request.Avoidance, surfaceFloor, cancel);
        var tightened = TightenPath(volume, smoothed, request.Avoidance, surfaceFloor, cancel);

        return tightened.Count < 2 ?
                   NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance) :
                   BuildResult(start, tightened[^1], request.Destination, request.DestinationTolerance, tightened, fullyConnected);
    }

    private static List<AnchorPoint> FindHighLevelAnchors
    (
        FlightVolume         volume,
        FlightGraph          graph,
        Vector3              start,
        Vector3              end,
        int                  startNode,
        int                  endNode,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor,
        CancellationToken    cancel
    )
    {
        var scratch = HighLevelScratch ??= new();
        scratch.Prepare(graph.Nodes.Length);

        var anchors = scratch.Anchors;

        if (startNode == endNode)
        {
            anchors.Add(new(start, false));
            anchors.Add(new(end, true));
            return anchors;
        }

        var states  = scratch.States;
        var openSet = scratch.OpenSet;

        scratch.MarkVisited(startNode);
        ref var startState = ref states[startNode];
        startState.ParentNodeIndex   = FlightGraph.NO_NODE;
        startState.Position          = start;
        startState.BridgePortalPoint = start;
        startState.G                 = 0f;
        startState.Closed            = false;
        startState.NeedsLocalBridge  = false;
        openSet.Enqueue(startNode, Vector3.Distance(start, end));

        var reached    = false;
        var iterations = 0;

        while (openSet.Count > 0 &&
               iterations    < MAX_HIGH_LEVEL_ITERATIONS)
        {
            if ((iterations & 255) == 0)
                cancel.ThrowIfCancellationRequested();

            iterations++;

            var currentIdx = openSet.Dequeue();

            if (states[currentIdx].Closed)
                continue;

            if (currentIdx != startNode)
                ResolveLazyParent(volume, graph, scratch, currentIdx, avoidance, surfaceFloor);

            ref var current = ref states[currentIdx];
            current.Closed = true;

            if (currentIdx == endNode)
            {
                reached = true;
                break;
            }

            if (currentIdx       != startNode &&
                (iterations & 7) == 0         &&
                FlightSpatialQuery.HasLineOfSight(volume, current.Position, end, avoidance, cancel, surfaceFloor))
            {
                var directEndG = current.G + Vector3.Distance(current.Position, end);
                var endVisited = scratch.IsVisited(endNode);

                if (!endVisited ||
                    directEndG < states[endNode].G)
                {
                    if (!endVisited)
                        scratch.MarkVisited(endNode);

                    ref var endState = ref states[endNode];
                    endState.ParentNodeIndex   = currentIdx;
                    endState.Position          = end;
                    endState.BridgePortalPoint = end;
                    endState.G                 = directEndG;
                    endState.Closed            = false;
                    endState.NeedsLocalBridge  = false;
                    openSet.Enqueue(endNode, directEndG);
                }
            }

            var candidateParent = current.ParentNodeIndex != FlightGraph.NO_NODE &&
                                  !current.NeedsLocalBridge ?
                                      current.ParentNodeIndex :
                                      currentIdx;
            var parentPos = states[candidateParent].Position;
            var parentG   = states[candidateParent].G;
            var portals   = graph.GetPortals(currentIdx);

            foreach (ref readonly var portal in portals)
            {
                var nextIdx = portal.TargetNodeIndex;
                var visited = scratch.IsVisited(nextIdx);

                if (visited &&
                    states[nextIdx].Closed)
                    continue;

                if (surfaceFloor != null &&
                    surfaceFloor.IsAtOrBelowDiveSurface(portal.PortalPoint))
                    continue;

                var nextPos = visited ?
                                  states[nextIdx].Position :
                                  ResolveNodePosition(volume, graph, nextIdx, endNode, end, portal.PortalPoint, surfaceFloor);

                if (surfaceFloor != null &&
                    surfaceFloor.IsAtOrBelowDiveSurface(nextPos))
                    continue;

                var avoidPenalty = ComputeAvoidancePenalty(parentPos, nextPos, avoidance);
                var tentativeG   = parentG + Vector3.Distance(parentPos, nextPos) + avoidPenalty;

                if (visited)
                {
                    if (tentativeG >= states[nextIdx].G)
                        continue;
                }
                else
                    scratch.MarkVisited(nextIdx);

                ref var nextState = ref states[nextIdx];
                nextState.ParentNodeIndex   = candidateParent;
                nextState.Position          = nextPos;
                nextState.BridgePortalPoint = portal.PortalPoint;
                nextState.G                 = tentativeG;
                nextState.Closed            = false;
                nextState.NeedsLocalBridge  = false;
                openSet.Enqueue(nextIdx, tentativeG + Vector3.Distance(nextPos, end));
            }
        }

        if (!reached)
            return anchors;

        var cursor        = endNode;
        var maxTraceSteps = graph.Nodes.Length + 1;
        var traceSteps    = 0;

        while (cursor != FlightGraph.NO_NODE)
        {
            if (++traceSteps > maxTraceSteps)
            {
                anchors.Clear();
                return anchors;
            }

            ref readonly var state = ref states[cursor];
            anchors.Add(new(state.Position, state.NeedsLocalBridge));

            if (cursor == startNode)
                break;

            if (state.NeedsLocalBridge)
            {
                var portalPt = !volume.IsSolidWorld(state.BridgePortalPoint) &&
                               (surfaceFloor == null || !surfaceFloor.IsAtOrBelowDiveSurface(state.BridgePortalPoint)) ?
                                   state.BridgePortalPoint :
                                   FlightSpatialQuery.FindNearestOpenPoint(volume, state.BridgePortalPoint, PortalSnapHalfExtents, cancel, surfaceFloor);

                if (portalPt is { } openPortalPt &&
                    (surfaceFloor == null || !surfaceFloor.IsAtOrBelowDiveSurface(openPortalPt)))
                    anchors.Add(new(openPortalPt, true));
            }

            cursor = state.ParentNodeIndex;
        }

        anchors.Reverse();
        return anchors;
    }

    private static void ResolveLazyParent
    (
        FlightVolume           volume,
        FlightGraph            graph,
        HighLevelSearchScratch scratch,
        int                    currentIdx,
        AvoidanceConstraint?   avoidance,
        DiveLayerData?         surfaceFloor
    )
    {
        var     states    = scratch.States;
        ref var current   = ref states[currentIdx];
        var     parentIdx = current.ParentNodeIndex;

        if (parentIdx == FlightGraph.NO_NODE)
            return;

        var parentPos = states[parentIdx].Position;

        if (FlightSpatialQuery.HasLineOfSight(volume, parentPos, current.Position, avoidance, default, surfaceFloor))
        {
            current.NeedsLocalBridge = false;
            return;
        }

        var bestDirectParent = FlightGraph.NO_NODE;
        var bestDirectG      = float.PositiveInfinity;
        var bestBridgeParent = FlightGraph.NO_NODE;
        var bestBridgeG      = float.PositiveInfinity;
        var bestBridgePortal = current.BridgePortalPoint;
        var portals          = graph.GetPortals(currentIdx);

        foreach (ref readonly var portal in portals)
        {
            var neighborIdx = portal.TargetNodeIndex;

            if (!scratch.IsVisited(neighborIdx) ||
                !states[neighborIdx].Closed)
                continue;

            var neighborPos = states[neighborIdx].Position;
            var neighborG   = states[neighborIdx].G;

            if (FlightSpatialQuery.HasLineOfSight(volume, neighborPos, current.Position, avoidance, default, surfaceFloor))
            {
                var directG = neighborG                                       +
                              Vector3.Distance(neighborPos, current.Position) +
                              ComputeAvoidancePenalty(neighborPos, current.Position, avoidance);

                if (directG < bestDirectG)
                {
                    bestDirectG      = directG;
                    bestDirectParent = neighborIdx;
                }

                continue;
            }

            if (surfaceFloor != null &&
                surfaceFloor.IsAtOrBelowDiveSurface(portal.PortalPoint))
                continue;

            var bridgeG = neighborG                                                                  +
                          Vector3.Distance(neighborPos,        portal.PortalPoint)                   +
                          Vector3.Distance(portal.PortalPoint, current.Position)                     +
                          ComputeAvoidancePenalty(neighborPos,        portal.PortalPoint, avoidance) +
                          ComputeAvoidancePenalty(portal.PortalPoint, current.Position,   avoidance);

            if (bridgeG < bestBridgeG)
            {
                bestBridgeG      = bridgeG;
                bestBridgeParent = neighborIdx;
                bestBridgePortal = portal.PortalPoint;
            }
        }

        if (bestDirectParent != FlightGraph.NO_NODE)
        {
            current.ParentNodeIndex  = bestDirectParent;
            current.G                = bestDirectG;
            current.NeedsLocalBridge = false;
            return;
        }

        if (bestBridgeParent != FlightGraph.NO_NODE)
        {
            current.ParentNodeIndex   = bestBridgeParent;
            current.G                 = bestBridgeG;
            current.BridgePortalPoint = bestBridgePortal;
        }

        current.NeedsLocalBridge = true;
    }

    private static Vector3 ResolveNodePosition
    (
        FlightVolume   volume,
        FlightGraph    graph,
        int            nodeIndex,
        int            endNode,
        Vector3        end,
        Vector3        fallbackPortalPoint,
        DiveLayerData? surfaceFloor
    )
    {
        if (nodeIndex == endNode)
            return end;

        var center = graph.Nodes[nodeIndex].Center;

        if (surfaceFloor != null &&
            surfaceFloor.TryGetDiveSurfaceY(center.X, center.Z, out var surfaceY) &&
            center.Y <= surfaceY)
        {
            var lifted = center with
            {
                Y = surfaceY + 0.75f
            };

            if (!volume.IsSolidWorld(lifted)                          &&
                graph.TryFindNode(volume, lifted, out var liftedNode) &&
                liftedNode == nodeIndex)
                return lifted;
        }
        else if (graph.TryFindNode(volume, center, out var centerNode) &&
                 centerNode == nodeIndex)
            return center;

        var componentId = graph.Nodes[nodeIndex].ComponentId;

        if ((surfaceFloor == null || !surfaceFloor.IsAtOrBelowDiveSurface(fallbackPortalPoint)) &&
            graph.TryFindNode(volume, fallbackPortalPoint, out var portalNode)                   &&
            graph.Nodes[portalNode].ComponentId == componentId)
            return fallbackPortalPoint;

        return FlightSpatialQuery.FindNearestOpenPointInComponent(volume, graph, fallbackPortalPoint, PortalSnapHalfExtents, componentId, default, surfaceFloor) ??
               fallbackPortalPoint;
    }

    private static bool TryReconcileDisconnectedEndpoints
    (
        FlightVolume      volume,
        FlightGraph       graph,
        Vector3           requestedStart,
        Vector3           requestedEnd,
        ref Vector3       start,
        ref int           startNode,
        ref Vector3       end,
        ref int           endNode,
        DiveLayerData?    surfaceFloor,
        CancellationToken cancel
    )
    {
        var endComponent   = graph.Nodes[endNode].ComponentId;
        var startComponent = graph.Nodes[startNode].ComponentId;
        var altStart = volume.IsSolidWorld(requestedStart) ?
                           FlightSpatialQuery.FindNearestOpenPointInComponent(volume, graph, requestedStart, ReconcileSolidHalfExtents, endComponent, cancel, surfaceFloor) :
                           null;
        var altEnd = volume.IsSolidWorld(requestedEnd) ?
                         FlightSpatialQuery.FindNearestOpenPointInComponent(volume, graph, requestedEnd, ReconcileSolidHalfExtents, startComponent, cancel, surfaceFloor) :
                         null;

        var altStartNode = FlightGraph.NO_NODE;
        var altEndNode   = FlightGraph.NO_NODE;
        var hasAltStart = altStart is { } s                                                 &&
                          FlightSpatialQuery.CanExitSolidToPoint(volume, requestedStart, s) &&
                          graph.TryFindNode(volume, s, out altStartNode)                    &&
                          graph.AreConnected(altStartNode, endNode);
        var hasAltEnd = altEnd is { } e                                                 &&
                        FlightSpatialQuery.CanExitSolidToPoint(volume, requestedEnd, e) &&
                        graph.TryFindNode(volume, e, out altEndNode)                    &&
                        graph.AreConnected(startNode, altEndNode);

        if (hasAltStart &&
            (!hasAltEnd ||
             Vector3.DistanceSquared(requestedStart, altStart!.Value) <= Vector3.DistanceSquared(requestedEnd, altEnd!.Value)))
        {
            start     = altStart!.Value;
            startNode = altStartNode;
            return true;
        }

        if (!hasAltEnd)
            return false;

        end     = altEnd!.Value;
        endNode = altEndNode;
        return true;
    }

    private static bool TryFindLocalVoxelPath
    (
        FlightVolume         volume,
        Vector3              start,
        Vector3              end,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor,
        CancellationToken    cancel,
        out List<Vector3>    path
    )
    {
        var forwardScratch  = ForwardBrickScratch ??= new();
        var backwardScratch = BackwardBrickScratch ??= new();
        path = forwardScratch.PathBuffer;
        path.Clear();

        if (surfaceFloor != null &&
            (surfaceFloor.IsAtOrBelowDiveSurface(start) || surfaceFloor.IsAtOrBelowDiveSurface(end)))
            return false;

        if (!volume.TryWorldToVoxel(start, out var sx, out var sy, out var sz) ||
            !volume.TryWorldToVoxel(end,   out var ex, out var ey, out var ez) ||
            volume.IsSolidVoxel(sx, sy, sz)                                    ||
            volume.IsSolidVoxel(ex, ey, ez))
            return false;

        if (sx == ex &&
            sy == ey &&
            sz == ez)
        {
            path.Add(end);
            return true;
        }

        var sbx    = sx >> FlightVolume.BLOCK_SHIFT;
        var sby    = sy >> FlightVolume.BLOCK_SHIFT;
        var sbz    = sz >> FlightVolume.BLOCK_SHIFT;
        var ebx    = ex >> FlightVolume.BLOCK_SHIFT;
        var eby    = ey >> FlightVolume.BLOCK_SHIFT;
        var ebz    = ez >> FlightVolume.BLOCK_SHIFT;
        var sLocal = FlightVolume.GetLocalIndex(sx & FlightVolume.BLOCK_MASK, sy & FlightVolume.BLOCK_MASK, sz & FlightVolume.BLOCK_MASK);
        var eLocal = FlightVolume.GetLocalIndex(ex & FlightVolume.BLOCK_MASK, ey & FlightVolume.BLOCK_MASK, ez & FlightVolume.BLOCK_MASK);
        var sL1    = GetL1Cell(volume, sbx, sby, sbz);
        var eL1    = GetL1Cell(volume, ebx, eby, ebz);

        Span<ulong> tmpEmpty   = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];
        Span<ulong> tmpReached = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];
        int         sComp;

        if (sL1 > 0 ||
            surfaceFloor != null)
        {
            if (!FillBrickEmptyWords(volume, sL1, sbx, sby, sbz, surfaceFloor, tmpEmpty))
                return false;

            sComp = sL1 == FlightVolume.CELL_EMPTY && IsAllEmpty(tmpEmpty) ?
                        0 :
                        FloodFillBrickMasked(tmpEmpty, sLocal, tmpReached);
        }
        else
            sComp = 0;

        int eComp;

        if (eL1 > 0 ||
            surfaceFloor != null)
        {
            if (!FillBrickEmptyWords(volume, eL1, ebx, eby, ebz, surfaceFloor, tmpEmpty))
                return false;

            eComp = eL1 == FlightVolume.CELL_EMPTY && IsAllEmpty(tmpEmpty) ?
                        0 :
                        FloodFillBrickMasked(tmpEmpty, eLocal, tmpReached);
        }
        else
            eComp = 0;

        var startKey = PackBrickKey(sbx, sby, sbz, sComp);
        var endKey   = PackBrickKey(ebx, eby, ebz, eComp);

        if (startKey == endKey)
        {
            if (sL1 > 0 ||
                surfaceFloor != null)
                ExtractBrickPath(volume, sL1, sbx, sby, sbz, sLocal, eLocal, avoidance, surfaceFloor, forwardScratch, path);

            AppendWaypoint(path, end);
            return true;
        }

        var maxBrickX = (volume.TotalVoxelsX >> FlightVolume.BLOCK_SHIFT) - 1;
        var maxBrickY = (volume.TotalVoxelsY >> FlightVolume.BLOCK_SHIFT) - 1;
        var maxBrickZ = (volume.TotalVoxelsZ >> FlightVolume.BLOCK_SHIFT) - 1;
        var minBX     = Math.Max(0, Math.Min(sbx, ebx)         - LOCAL_SEARCH_MARGIN_BRICKS);
        var maxBX     = Math.Min(maxBrickX, Math.Max(sbx, ebx) + LOCAL_SEARCH_MARGIN_BRICKS);
        var minBY     = Math.Max(0, Math.Min(sby, eby)         - LOCAL_SEARCH_MARGIN_BRICKS);
        var maxBY     = Math.Min(maxBrickY, Math.Max(sby, eby) + LOCAL_SEARCH_MARGIN_BRICKS);
        var minBZ     = Math.Max(0, Math.Min(sbz, ebz)         - LOCAL_SEARCH_MARGIN_BRICKS);
        var maxBZ     = Math.Min(maxBrickZ, Math.Max(sbz, ebz) + LOCAL_SEARCH_MARGIN_BRICKS);

        var brickStepXZ = FlightVolume.BLOCK_DIM * volume.LeafCellSize;
        var brickStepY  = FlightVolume.BLOCK_DIM * volume.LeafCellHeight;
        var hasAvoid    = avoidance is { IsActive: true };

        forwardScratch.Prepare();
        backwardScratch.Prepare();

        var initialH   = Vector3.Distance(start, end) * LOCAL_HEURISTIC_WEIGHT;
        var startIndex = forwardScratch.AddNode(startKey, -1, -1, sLocal, 0f);
        var endIndex   = backwardScratch.AddNode(endKey, -1, -1, eLocal, 0f);
        forwardScratch.OpenSet.Enqueue(startIndex, initialH);
        backwardScratch.OpenSet.Enqueue(endIndex, initialH);

        var meetForwardIndex  = -1;
        var meetBackwardIndex = -1;
        var iterations        = 0;

        Span<ulong> curEmpty       = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];
        Span<ulong> nbEmpty        = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];
        Span<ulong> curReached     = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];
        Span<ulong> nbReached      = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];
        Span<ulong> nbEntryPending = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];

        while (forwardScratch.OpenSet.Count  > 0 &&
               backwardScratch.OpenSet.Count > 0 &&
               iterations                    < MAX_LOCAL_BRICK_ITERATIONS)
        {
            if ((iterations & 63) == 0)
                cancel.ThrowIfCancellationRequested();

            iterations++;

            var expandForward = forwardScratch.OpenSet.Count <= backwardScratch.OpenSet.Count;

            if (expandForward)
            {
                if (ExpandLocalBrickStep
                    (
                        volume,
                        forwardScratch,
                        backwardScratch,
                        end,
                        minBX,
                        maxBX,
                        minBY,
                        maxBY,
                        minBZ,
                        maxBZ,
                        brickStepXZ,
                        brickStepY,
                        hasAvoid,
                        avoidance,
                        surfaceFloor,
                        curEmpty,
                        nbEmpty,
                        curReached,
                        nbReached,
                        nbEntryPending,
                        out meetForwardIndex,
                        out meetBackwardIndex
                    ))
                    break;
            }
            else if (ExpandLocalBrickStep
                     (
                         volume,
                         backwardScratch,
                         forwardScratch,
                         start,
                         minBX,
                         maxBX,
                         minBY,
                         maxBY,
                         minBZ,
                         maxBZ,
                         brickStepXZ,
                         brickStepY,
                         hasAvoid,
                         avoidance,
                         surfaceFloor,
                         curEmpty,
                         nbEmpty,
                         curReached,
                         nbReached,
                         nbEntryPending,
                         out meetBackwardIndex,
                         out meetForwardIndex
                     ))
                break;
        }

        if (meetForwardIndex  < 0 ||
            meetBackwardIndex < 0)
            return false;

        BuildBidirectionalBrickPath
        (
            volume,
            forwardScratch,
            backwardScratch,
            meetForwardIndex,
            meetBackwardIndex,
            eLocal,
            end,
            avoidance,
            surfaceFloor,
            path
        );
        return path.Count > 0;
    }

    private static bool ExpandLocalBrickStep
    (
        FlightVolume            volume,
        LocalBrickSearchScratch activeScratch,
        LocalBrickSearchScratch otherScratch,
        Vector3                 goalPos,
        int                     minBX,
        int                     maxBX,
        int                     minBY,
        int                     maxBY,
        int                     minBZ,
        int                     maxBZ,
        float                   brickStepXZ,
        float                   brickStepY,
        bool                    hasAvoid,
        AvoidanceConstraint?    avoidance,
        DiveLayerData?          surfaceFloor,
        Span<ulong>             curEmpty,
        Span<ulong>             nbEmpty,
        Span<ulong>             curReached,
        Span<ulong>             nbReached,
        Span<ulong>             nbEntryPending,
        out int                 meetActiveIndex,
        out int                 meetOtherIndex
    )
    {
        meetActiveIndex = -1;
        meetOtherIndex  = -1;

        var     currentIndex = activeScratch.OpenSet.Dequeue();
        ref var current      = ref activeScratch.Nodes[currentIndex];

        if (current.Closed)
            return false;

        current.Closed = true;

        var currentKey = current.Key;
        var currentG   = current.G;

        if (otherScratch.TryFindNode(currentKey, out var otherIndex))
        {
            meetActiveIndex = currentIndex;
            meetOtherIndex  = otherIndex;
            return true;
        }

        UnpackBrickKey(currentKey, out var bx, out var by, out var bz, out var compId);

        var curL1 = GetL1Cell(volume, bx, by, bz);
        var curCenter = hasAvoid ?
                            BrickToWorldCenter(volume, bx, by, bz) :
                            Vector3.Zero;

        if (curL1 > 0 ||
            surfaceFloor != null)
        {
            if (!FillBrickEmptyWords(volume, curL1, bx, by, bz, surfaceFloor, curEmpty))
                return false;

            if (curL1 == FlightVolume.CELL_EMPTY &&
                IsAllEmpty(curEmpty))
                curReached.Fill(ulong.MaxValue);
            else
                FloodFillBrickMasked(curEmpty, compId, curReached);
        }
        else
            curReached.Fill(ulong.MaxValue);

        for (var dir = 0; dir < 6; ++dir)
        {
            var nbx = bx + NeighborDX[dir];
            var nby = by + NeighborDY[dir];
            var nbz = bz + NeighborDZ[dir];

            if (nbx < minBX ||
                nbx > maxBX ||
                nby < minBY ||
                nby > maxBY ||
                nbz < minBZ ||
                nbz > maxBZ)
                continue;

            var nbL1 = GetL1Cell(volume, nbx, nby, nbz);

            if (nbL1 == FlightVolume.CELL_SOLID)
                continue;

            var nbCenter = BrickToWorldCenter(volume, nbx, nby, nbz);
            var stepDist = NeighborDY[dir] != 0 ?
                               brickStepY :
                               brickStepXZ;
            var avoidPenalty = hasAvoid ?
                                   ComputeAvoidancePenalty(curCenter, nbCenter, avoidance) :
                                   0f;
            var tentativeG = currentG + stepDist + avoidPenalty;

            var isFullyEmpty = nbL1 == FlightVolume.CELL_EMPTY && surfaceFloor == null;

            if (nbL1 == FlightVolume.CELL_EMPTY &&
                surfaceFloor != null)
            {
                if (!FillBrickEmptyWords(volume, nbL1, nbx, nby, nbz, surfaceFloor, nbEmpty))
                    continue;

                isFullyEmpty = IsAllEmpty(nbEmpty);
            }

            if (isFullyEmpty)
            {
                var exitLocal = FindAnyExitVoxelOnFace(curReached, dir);

                if (exitLocal < 0)
                    continue;

                var entryLocal = MapExitToNeighborEntry(exitLocal, dir);
                var nextKey    = PackBrickKey(nbx, nby, nbz, 0);

                if (TryRelaxBrickNeighbor
                    (
                        activeScratch,
                        otherScratch,
                        currentIndex,
                        nextKey,
                        exitLocal,
                        entryLocal,
                        tentativeG,
                        nbCenter,
                        goalPos,
                        out meetActiveIndex,
                        out meetOtherIndex
                    ))
                    return true;

                continue;
            }

            if (nbL1 > 0 &&
                !FillBrickEmptyWords(volume, nbL1, nbx, nby, nbz, surfaceFloor, nbEmpty))
                continue;

            if (!ComputeFaceEntryOverlap(curReached, nbEmpty, dir, nbEntryPending))
                continue;

            for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                while (nbEntryPending[y] != 0UL)
                {
                    var entryLocal = (y << 6) | BitOperations.TrailingZeroCount(nbEntryPending[y]);
                    var nbComp     = FloodFillBrickMasked(nbEmpty, entryLocal, nbReached);

                    for (var cy = 0; cy < FlightVolume.LEAF_WORDS_PER_BRICK; ++cy)
                        nbEntryPending[cy] &= ~nbReached[cy];

                    var exitLocal = MapNeighborEntryToExit(entryLocal, dir);
                    var nextKey   = PackBrickKey(nbx, nby, nbz, nbComp);

                    if (TryRelaxBrickNeighbor
                        (
                            activeScratch,
                            otherScratch,
                            currentIndex,
                            nextKey,
                            exitLocal,
                            entryLocal,
                            tentativeG,
                            nbCenter,
                            goalPos,
                            out meetActiveIndex,
                            out meetOtherIndex
                        ))
                        return true;
                }
        }

        return false;
    }

    private static bool TryRelaxBrickNeighbor
    (
        LocalBrickSearchScratch activeScratch,
        LocalBrickSearchScratch otherScratch,
        int                     currentIndex,
        long                    nextKey,
        int                     exitLocalInParent,
        int                     entryLocalInChild,
        float                   tentativeG,
        Vector3                 nbCenter,
        Vector3                 goalPos,
        out int                 meetActiveIndex,
        out int                 meetOtherIndex
    )
    {
        meetActiveIndex = -1;
        meetOtherIndex  = -1;

        var exists = activeScratch.TryFindNode(nextKey, out var existingIndex);

        if (exists &&
            activeScratch.Nodes[existingIndex].Closed)
            return false;

        if (exists &&
            tentativeG >= activeScratch.Nodes[existingIndex].G)
            return false;

        int nextIndex;

        if (exists)
        {
            ref var existing = ref activeScratch.Nodes[existingIndex];
            existing.ParentIndex       = currentIndex;
            existing.ExitLocalInParent = (short)exitLocalInParent;
            existing.EntryLocalInChild = (short)entryLocalInChild;
            existing.G                 = tentativeG;
            nextIndex                  = existingIndex;
        }
        else
            nextIndex = activeScratch.AddNode(nextKey, currentIndex, exitLocalInParent, entryLocalInChild, tentativeG);

        if (otherScratch.TryFindNode(nextKey, out var hitOtherIndex))
        {
            meetActiveIndex = nextIndex;
            meetOtherIndex  = hitOtherIndex;
            return true;
        }

        var f = tentativeG + (Vector3.Distance(nbCenter, goalPos) * LOCAL_HEURISTIC_WEIGHT);
        activeScratch.OpenSet.Enqueue(nextIndex, f);
        return false;
    }

    private static void BuildBidirectionalBrickPath
    (
        FlightVolume            volume,
        LocalBrickSearchScratch forwardScratch,
        LocalBrickSearchScratch backwardScratch,
        int                     meetForwardIndex,
        int                     meetBackwardIndex,
        int                     endLocal,
        Vector3                 end,
        AvoidanceConstraint?    avoidance,
        DiveLayerData?          surfaceFloor,
        List<Vector3>           path
    )
    {
        var chain = forwardScratch.ChainBuffer;
        chain.Clear();

        var cursor        = meetForwardIndex;
        var nextExitLocal = -1;
        var maxSteps      = forwardScratch.Nodes.Length + 1;
        var stepCount     = 0;

        while (cursor >= 0)
        {
            if (++stepCount > maxSteps)
                break;

            ref readonly var node = ref forwardScratch.Nodes[cursor];
            chain.Add(new(node.Key, node.EntryLocalInChild, nextExitLocal));
            nextExitLocal = node.ExitLocalInParent;
            cursor        = node.ParentIndex;
        }

        chain.Reverse();

        if (chain.Count == 0)
            return;

        ref readonly var meetBackNode = ref backwardScratch.Nodes[meetBackwardIndex];
        chain[^1] = chain[^1] with
        {
            ExitLocal = meetBackNode.EntryLocalInChild
        };

        var backCursor   = meetBackNode.ParentIndex;
        var curEntry     = (int)meetBackNode.ExitLocalInParent;
        var maxBackSteps = backwardScratch.Nodes.Length + 1;
        var backCount    = 0;

        while (backCursor >= 0)
        {
            if (++backCount > maxBackSteps)
                break;

            ref readonly var node = ref backwardScratch.Nodes[backCursor];

            if (node.ParentIndex < 0)
            {
                chain.Add(new(node.Key, curEntry, endLocal));
                break;
            }

            chain.Add(new(node.Key, curEntry, node.EntryLocalInChild));
            curEntry   = node.ExitLocalInParent;
            backCursor = node.ParentIndex;
        }

        foreach (var step in chain)
        {
            UnpackBrickKey(step.Key, out var bx, out var by, out var bz, out _);

            var l1Val    = GetL1Cell(volume, bx, by, bz);
            var entryPos = LocalVoxelToWorldCenter(volume, bx, by, bz, step.EntryLocal);
            AppendWaypoint(path, entryPos);

            if (step.EntryLocal == step.ExitLocal ||
                step.ExitLocal  < 0)
                continue;

            if (l1Val > 0 ||
                surfaceFloor != null)
                ExtractBrickPath(volume, l1Val, bx, by, bz, step.EntryLocal, step.ExitLocal, avoidance, surfaceFloor, forwardScratch, path);
            else
                AppendWaypoint(path, LocalVoxelToWorldCenter(volume, bx, by, bz, step.ExitLocal));
        }

        AppendWaypoint(path, end);
    }

    private static bool FillBrickEmptyWords
    (
        FlightVolume   volume,
        int            l1Val,
        int            bx,
        int            by,
        int            bz,
        DiveLayerData? surfaceFloor,
        Span<ulong>    empty
    )
    {
        if (l1Val == FlightVolume.CELL_SOLID)
        {
            empty.Clear();
            return false;
        }

        if (l1Val == FlightVolume.CELL_EMPTY)
            empty.Fill(ulong.MaxValue);
        else
        {
            var wordBase = (l1Val - 1) * FlightVolume.LEAF_WORDS_PER_BRICK;
            var l2       = volume.L2Bits.AsSpan(wordBase, FlightVolume.LEAF_WORDS_PER_BRICK);

            for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                empty[y] = ~l2[y];
        }

        if (surfaceFloor != null)
        {
            var baseX = bx << FlightVolume.BLOCK_SHIFT;
            var baseY = by << FlightVolume.BLOCK_SHIFT;
            var baseZ = bz << FlightVolume.BLOCK_SHIFT;

            for (var lz = 0; lz < FlightVolume.BLOCK_DIM; ++lz)
            {
                var worldZ = volume.BoundsMin.Z + ((baseZ + lz + 0.5f) * volume.LeafCellSize);

                for (var lx = 0; lx < FlightVolume.BLOCK_DIM; ++lx)
                {
                    var worldX = volume.BoundsMin.X + ((baseX + lx + 0.5f) * volume.LeafCellSize);

                    if (!surfaceFloor.TryGetDiveSurfaceY(worldX, worldZ, out var floorY))
                        continue;

                    var bitMask = ~(1UL << ((lz << FlightVolume.BLOCK_SHIFT) | lx));

                    for (var ly = 0; ly < FlightVolume.BLOCK_DIM; ++ly)
                    {
                        var worldY = volume.BoundsMin.Y + ((baseY + ly + 0.5f) * volume.LeafCellHeight);

                        if (worldY <= floorY)
                            empty[ly] &= bitMask;
                    }
                }
            }
        }

        for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
            if (empty[y] != 0UL)
                return true;

        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsAllEmpty
    (
        ReadOnlySpan<ulong> empty
    )
    {
        for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
            if (empty[y] != ulong.MaxValue)
                return false;

        return true;
    }

    private static int FloodFillBrickMasked
    (
        ReadOnlySpan<ulong> empty,
        int                 seedLocalIdx,
        Span<ulong>         reached
    )
    {
        reached.Clear();
        reached[seedLocalIdx >> 6] = 1UL << (seedLocalIdx & 63);

        while (true)
        {
            var changed = false;

            for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
            {
                var cur = reached[y];
                var next = cur                               |
                           ((cur << 1) & BITBOARD_NOT_LEFT)  |
                           ((cur >> 1) & BITBOARD_NOT_RIGHT) |
                           (cur << 8)                        |
                           (cur >> 8);

                if (y > 0)
                    next |= reached[y - 1];

                if (y < FlightVolume.LEAF_WORDS_PER_BRICK - 1)
                    next |= reached[y + 1];

                next &= empty[y];

                if (next == cur)
                    continue;

                reached[y] = next;
                changed    = true;
            }

            if (!changed)
                break;

            for (var y = FlightVolume.LEAF_WORDS_PER_BRICK - 2; y >= 0; --y)
            {
                var cur  = reached[y];
                var next = (cur | reached[y + 1]) & empty[y];

                if (next != cur)
                    reached[y] = next;
            }
        }

        for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
            if (reached[y] != 0UL)
                return (y << 6) | BitOperations.TrailingZeroCount(reached[y]);

        return seedLocalIdx;
    }

    private static void ExtractBrickPath
    (
        FlightVolume            volume,
        int                     l1Val,
        int                     bx,
        int                     by,
        int                     bz,
        int                     entryLocal,
        int                     exitLocal,
        AvoidanceConstraint?    avoidance,
        DiveLayerData?          surfaceFloor,
        LocalBrickSearchScratch scratch,
        List<Vector3>           path
    )
    {
        if (entryLocal == exitLocal)
            return;

        var entryPos = LocalVoxelToWorldCenter(volume, bx, by, bz, entryLocal);
        var exitPos  = LocalVoxelToWorldCenter(volume, bx, by, bz, exitLocal);

        if (FlightSpatialQuery.HasLineOfSight(volume, entryPos, exitPos, avoidance, default, surfaceFloor))
        {
            AppendWaypoint(path, exitPos);
            return;
        }

        Span<ulong> empty = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];

        if (!FillBrickEmptyWords(volume, l1Val, bx, by, bz, surfaceFloor, empty))
            return;

        var layers = scratch.BfsLayers;
        Array.Clear(layers, 0, FlightVolume.LEAF_WORDS_PER_BRICK);
        layers[entryLocal >> 6] = 1UL << (entryLocal & 63);

        var exitY   = exitLocal >> 6;
        var exitBit = 1UL       << (exitLocal & 63);
        var depth   = 0;

        while (depth                                                                   < FlightVolume.BLOCK_CELL_COUNT - 1 &&
               (layers[(depth * FlightVolume.LEAF_WORDS_PER_BRICK) + exitY] & exitBit) == 0UL)
        {
            var curOff  = depth       * FlightVolume.LEAF_WORDS_PER_BRICK;
            var nextOff = (depth + 1) * FlightVolume.LEAF_WORDS_PER_BRICK;
            var any     = false;

            for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
            {
                var c = layers[curOff + y];
                var n = c                               |
                        ((c << 1) & BITBOARD_NOT_LEFT)  |
                        ((c >> 1) & BITBOARD_NOT_RIGHT) |
                        (c << 8)                        |
                        (c >> 8);

                if (y > 0)
                    n |= layers[curOff + y - 1];

                if (y < FlightVolume.LEAF_WORDS_PER_BRICK - 1)
                    n |= layers[curOff + y + 1];

                n &= empty[y];

                if (n != c)
                    any = true;

                layers[nextOff + y] = n;
            }

            depth++;

            if (!any)
                break;
        }

        if ((layers[(depth * FlightVolume.LEAF_WORDS_PER_BRICK) + exitY] & exitBit) == 0UL)
            return;

        var rev = scratch.ReverseLocalBuffer;
        rev.Clear();

        var cur = exitLocal;
        rev.Add(cur);

        for (var d = depth - 1; d >= 0; --d)
        {
            var cx  = cur                               & FlightVolume.BLOCK_MASK;
            var cz  = (cur >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK;
            var cy  = cur >> (FlightVolume.BLOCK_SHIFT * 2);
            var off = d * FlightVolume.LEAF_WORDS_PER_BRICK;

            for (var dir = 0; dir < 6; ++dir)
            {
                var nx = cx + NeighborDX[dir];
                var ny = cy + NeighborDY[dir];
                var nz = cz + NeighborDZ[dir];

                if ((uint)nx >= FlightVolume.BLOCK_DIM ||
                    (uint)ny >= FlightVolume.BLOCK_DIM ||
                    (uint)nz >= FlightVolume.BLOCK_DIM)
                    continue;

                if ((layers[off + ny] & (1UL << ((nz << FlightVolume.BLOCK_SHIFT) | nx))) == 0UL)
                    continue;

                cur = FlightVolume.GetLocalIndex(nx, ny, nz);
                rev.Add(cur);
                break;
            }
        }

        for (var i = rev.Count - 2; i >= 0; --i)
            AppendWaypoint(path, LocalVoxelToWorldCenter(volume, bx, by, bz, rev[i]));
    }

    private static int FindAnyExitVoxelOnFace
    (
        ReadOnlySpan<ulong> reached,
        int                 dir
    )
    {
        switch (dir)
        {
            case 0:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var m = reached[y] & BITBOARD_COL_X7;

                    if (m != 0UL)
                        return (y << 6) | BitOperations.TrailingZeroCount(m);
                }

                return -1;
            case 1:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var m = reached[y] & BITBOARD_COL_X0;

                    if (m != 0UL)
                        return (y << 6) | BitOperations.TrailingZeroCount(m);
                }

                return -1;
            case 2:
                return reached[7] != 0UL ?
                           (7 << 6) | BitOperations.TrailingZeroCount(reached[7]) :
                           -1;
            case 3:
                return reached[0] != 0UL ?
                           BitOperations.TrailingZeroCount(reached[0]) :
                           -1;
            case 4:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var m = reached[y] & BITBOARD_ROW_Z7;

                    if (m != 0UL)
                        return (y << 6) | BitOperations.TrailingZeroCount(m);
                }

                return -1;
            default:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var m = reached[y] & BITBOARD_ROW_Z0;

                    if (m != 0UL)
                        return (y << 6) | BitOperations.TrailingZeroCount(m);
                }

                return -1;
        }
    }

    private static bool ComputeFaceEntryOverlap
    (
        ReadOnlySpan<ulong> curReached,
        ReadOnlySpan<ulong> nbEmpty,
        int                 dir,
        Span<ulong>         nbEntryPending
    )
    {
        nbEntryPending.Clear();

        var any = false;

        switch (dir)
        {
            case 0:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var overlap = ((curReached[y] & BITBOARD_COL_X7) >> 7) & nbEmpty[y] & BITBOARD_COL_X0;
                    nbEntryPending[y] = overlap;

                    if (overlap != 0UL)
                        any = true;
                }

                return any;
            case 1:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var overlap = ((curReached[y] & BITBOARD_COL_X0) << 7) & nbEmpty[y] & BITBOARD_COL_X7;
                    nbEntryPending[y] = overlap;

                    if (overlap != 0UL)
                        any = true;
                }

                return any;
            case 2:
                nbEntryPending[0] = curReached[7] & nbEmpty[0];
                return nbEntryPending[0] != 0UL;
            case 3:
                nbEntryPending[7] = curReached[0] & nbEmpty[7];
                return nbEntryPending[7] != 0UL;
            case 4:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var overlap = (curReached[y] >> 56) & nbEmpty[y] & BITBOARD_ROW_Z0;
                    nbEntryPending[y] = overlap;

                    if (overlap != 0UL)
                        any = true;
                }

                return any;
            default:
                for (var y = 0; y < FlightVolume.LEAF_WORDS_PER_BRICK; ++y)
                {
                    var overlap = ((curReached[y] & BITBOARD_ROW_Z0) << 56) & nbEmpty[y] & BITBOARD_ROW_Z7;
                    nbEntryPending[y] = overlap;

                    if (overlap != 0UL)
                        any = true;
                }

                return any;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int MapExitToNeighborEntry
    (
        int exitLocal,
        int dir
    ) =>
        dir switch
        {
            0 => exitLocal & ~7,
            1 => exitLocal | 7,
            2 => exitLocal & 63,
            3 => exitLocal | (7 << 6),
            4 => exitLocal & ~(7 << 3),
            _ => exitLocal | (7 << 3)
        };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int MapNeighborEntryToExit
    (
        int entryLocal,
        int dir
    ) =>
        dir switch
        {
            0 => entryLocal | 7,
            1 => entryLocal & ~7,
            2 => entryLocal | (7 << 6),
            3 => entryLocal & 63,
            4 => entryLocal | (7 << 3),
            _ => entryLocal & ~(7 << 3)
        };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int GetL1Cell
    (
        FlightVolume volume,
        int          bx,
        int          by,
        int          bz
    )
    {
        var l0Val = volume.L0Cells[volume.GetL0Index
                                       (bx >> FlightVolume.BLOCK_SHIFT, by >> FlightVolume.BLOCK_SHIFT, bz >> FlightVolume.BLOCK_SHIFT)];

        if (l0Val <= 0)
            return l0Val;

        return volume.L1Cells[((l0Val - 1) * FlightVolume.BLOCK_CELL_COUNT) +
                              FlightVolume.GetLocalIndex
                              (
                                  bx & FlightVolume.BLOCK_MASK,
                                  by & FlightVolume.BLOCK_MASK,
                                  bz & FlightVolume.BLOCK_MASK
                              )];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector3 BrickToWorldCenter
    (
        FlightVolume volume,
        int          bx,
        int          by,
        int          bz
    ) =>
        new
        (
            volume.BoundsMin.X + ((bx + 0.5f) * FlightVolume.BLOCK_DIM * volume.LeafCellSize),
            volume.BoundsMin.Y + ((by + 0.5f) * FlightVolume.BLOCK_DIM * volume.LeafCellHeight),
            volume.BoundsMin.Z + ((bz + 0.5f) * FlightVolume.BLOCK_DIM * volume.LeafCellSize)
        );

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector3 LocalVoxelToWorldCenter
    (
        FlightVolume volume,
        int          bx,
        int          by,
        int          bz,
        int          localIdx
    ) =>
        volume.VoxelToWorldCenter
        (
            (bx << FlightVolume.BLOCK_SHIFT) + (localIdx & FlightVolume.BLOCK_MASK),
            (by << FlightVolume.BLOCK_SHIFT) + (localIdx >> (FlightVolume.BLOCK_SHIFT * 2)),
            (bz << FlightVolume.BLOCK_SHIFT) + ((localIdx >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK)
        );

    private static List<Vector3> SmoothByLineOfSight
    (
        FlightVolume         volume,
        List<Vector3>        waypoints,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor,
        CancellationToken    cancel
    )
    {
        if (waypoints.Count <= 2)
            return waypoints;

        var smoothed = new List<Vector3>(waypoints.Count)
        {
            waypoints[0]
        };

        var anchorIndex = 0;

        while (anchorIndex < waypoints.Count - 1)
        {
            cancel.ThrowIfCancellationRequested();

            var anchor   = waypoints[anchorIndex];
            var furthest = anchorIndex + 1;

            for (var candidate = waypoints.Count - 1; candidate > anchorIndex + 1; --candidate)
                if (FlightSpatialQuery.HasLineOfSight(volume, anchor, waypoints[candidate], avoidance, cancel, surfaceFloor))
                {
                    furthest = candidate;
                    break;
                }

            AppendWaypoint(smoothed, waypoints[furthest]);
            anchorIndex = furthest;
        }

        return smoothed;
    }

    private static List<Vector3> TightenPath
    (
        FlightVolume         volume,
        List<Vector3>        waypoints,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor,
        CancellationToken    cancel
    )
    {
        if (waypoints.Count <= 2)
            return waypoints;

        var current = waypoints;

        for (var pass = 0; pass < TIGHTEN_MAX_PASSES; ++pass)
        {
            cancel.ThrowIfCancellationRequested();

            var changed = PullCornersTowardChord(volume, current, avoidance, surfaceFloor, cancel);
            var cut     = CutWideCorners(volume, current, avoidance, surfaceFloor, cancel, out var didCut);

            if (didCut)
            {
                current = cut;
                changed = true;
            }

            if (!changed)
                break;

            current = SmoothByLineOfSight(volume, current, avoidance, surfaceFloor, cancel);

            if (current.Count <= 2)
                break;
        }

        return current;
    }

    private static bool PullCornersTowardChord
    (
        FlightVolume         volume,
        List<Vector3>        waypoints,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor,
        CancellationToken    cancel
    )
    {
        var changed = false;
        var index   = 1;

        while (index < waypoints.Count - 1)
        {
            cancel.ThrowIfCancellationRequested();

            var a = waypoints[index - 1];
            var b = waypoints[index];
            var c = waypoints[index + 1];

            if (FlightSpatialQuery.HasLineOfSight(volume, a, c, avoidance, cancel, surfaceFloor))
            {
                waypoints.RemoveAt(index);
                changed = true;
                continue;
            }

            var ac    = c - a;
            var lenSq = ac.LengthSquared();

            if (lenSq <= 1e-4f)
            {
                index++;
                continue;
            }

            var projT = Math.Clamp(Vector3.Dot(b - a, ac) / lenSq, 0f, 1f);
            var chord = a + (ac * projT);

            if (Vector3.DistanceSquared(b, chord) <= MIN_CORNER_PULL_SQ)
            {
                index++;
                continue;
            }

            var lo    = 0f;
            var hi    = 1f;
            var bestT = 0f;

            for (var step = 0; step < TIGHTEN_BINARY_SEARCH_STEPS; ++step)
            {
                var mid       = (lo + hi) * 0.5f;
                var candidate = Vector3.Lerp(b, chord, mid);

                if (CanPassCorner(volume, a, candidate, c, avoidance, surfaceFloor))
                {
                    bestT = mid;
                    lo    = mid;
                }
                else
                    hi = mid;
            }

            if (bestT > 0f)
            {
                var pulled = ApplyCornerSafetyMargin(volume, a, b, chord, c, bestT, avoidance, surfaceFloor);

                if (Vector3.DistanceSquared(b, pulled) > 1e-4f)
                {
                    waypoints[index] = pulled;
                    changed          = true;
                }
            }

            index++;
        }

        return changed;
    }

    private static List<Vector3> CutWideCorners
    (
        FlightVolume         volume,
        List<Vector3>        waypoints,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor,
        CancellationToken    cancel,
        out bool             didCut
    )
    {
        didCut = false;

        if (waypoints.Count <= 2)
            return waypoints;

        List<Vector3>? result = null;
        var            lastA  = waypoints[0];

        for (var i = 1; i < waypoints.Count - 1; ++i)
        {
            cancel.ThrowIfCancellationRequested();

            var a    = lastA;
            var b    = waypoints[i];
            var c    = waypoints[i + 1];
            var ab   = b - a;
            var bc   = c - b;
            var lenA = ab.Length();
            var lenC = bc.Length();

            if (lenA <= MIN_CUT_SEGMENT_LENGTH ||
                lenC <= MIN_CUT_SEGMENT_LENGTH)
            {
                if (result != null)
                    AppendWaypoint(result, b);

                lastA = b;
                continue;
            }

            var cosAngle = Vector3.Dot(ab, bc) / (lenA * lenC);

            if (cosAngle >= MAX_CUT_COS_ANGLE)
            {
                if (result != null)
                    AppendWaypoint(result, b);

                lastA = b;
                continue;
            }

            var lo    = 0f;
            var hi    = 0.5f;
            var bestT = 0f;

            for (var step = 0; step < TIGHTEN_BINARY_SEARCH_STEPS; ++step)
            {
                var mid = (lo + hi) * 0.5f;
                var pA  = Vector3.Lerp(b, a, mid);
                var pC  = Vector3.Lerp(b, c, mid);

                if (!volume.IsSolidWorld(pA)                                                           &&
                    !volume.IsSolidWorld(pC)                                                           &&
                    (surfaceFloor == null || (!surfaceFloor.IsAtOrBelowDiveSurface(pA) && !surfaceFloor.IsAtOrBelowDiveSurface(pC))) &&
                    FlightSpatialQuery.HasLineOfSight(volume, pA, pC, avoidance, default, surfaceFloor))
                {
                    bestT = mid;
                    lo    = mid;
                }
                else
                    hi = mid;
            }

            if (bestT <= 0f)
            {
                if (result != null)
                    AppendWaypoint(result, b);

                lastA = b;
                continue;
            }

            var shortLen = MathF.Min(lenA, lenC);
            var cutDist  = shortLen * bestT;

            if (cutDist <= CORNER_SAFETY_MARGIN)
            {
                if (result != null)
                    AppendWaypoint(result, b);

                lastA = b;
                continue;
            }

            var safeT = bestT * ((cutDist - CORNER_SAFETY_MARGIN) / cutDist);
            var cutA  = Vector3.Lerp(b, a, safeT);
            var cutC  = Vector3.Lerp(b, c, safeT);

            if (volume.IsSolidWorld(cutA) ||
                volume.IsSolidWorld(cutC) ||
                (surfaceFloor != null && (surfaceFloor.IsAtOrBelowDiveSurface(cutA) || surfaceFloor.IsAtOrBelowDiveSurface(cutC))) ||
                !FlightSpatialQuery.HasLineOfSight(volume, cutA, cutC, avoidance, default, surfaceFloor))
            {
                if (result != null)
                    AppendWaypoint(result, b);

                lastA = b;
                continue;
            }

            var savings = (lenA * safeT) + (lenC * safeT) - Vector3.Distance(cutA, cutC);

            if (savings < MIN_CUT_SAVINGS)
            {
                if (result != null)
                    AppendWaypoint(result, b);

                lastA = b;
                continue;
            }

            if (result == null)
            {
                result = new(waypoints.Count + 4);

                for (var k = 0; k < i; ++k)
                    result.Add(waypoints[k]);
            }

            AppendWaypoint(result, cutA);
            AppendWaypoint(result, cutC);
            lastA  = result[^1];
            didCut = true;
        }

        if (result == null)
            return waypoints;

        AppendWaypoint(result, waypoints[^1]);
        return result;
    }

    private static bool CanPassCorner
    (
        FlightVolume         volume,
        Vector3              a,
        Vector3              corner,
        Vector3              c,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor
    )
    {
        if (volume.IsSolidWorld(corner) ||
            (surfaceFloor != null && surfaceFloor.IsAtOrBelowDiveSurface(corner)))
            return false;

        if (Vector3.DistanceSquared(a, corner) <= Vector3.DistanceSquared(corner, c))
        {
            return FlightSpatialQuery.HasLineOfSight(volume, a,      corner, avoidance, default, surfaceFloor) &&
                   FlightSpatialQuery.HasLineOfSight(volume, corner, c,      avoidance, default, surfaceFloor);
        }

        return FlightSpatialQuery.HasLineOfSight(volume, corner, c,      avoidance, default, surfaceFloor) &&
               FlightSpatialQuery.HasLineOfSight(volume, a,      corner, avoidance, default, surfaceFloor);
    }

    private static Vector3 ApplyCornerSafetyMargin
    (
        FlightVolume         volume,
        Vector3              a,
        Vector3              b,
        Vector3              chord,
        Vector3              c,
        float                bestT,
        AvoidanceConstraint? avoidance,
        DiveLayerData?       surfaceFloor
    )
    {
        var pulled = Vector3.Lerp(b, chord, bestT);

        if (bestT >= 0.99f)
            return pulled;

        var pullDist = Vector3.Distance(b, chord) * bestT;

        if (pullDist <= CORNER_SAFETY_MARGIN)
            return b;

        var safeT     = bestT * ((pullDist - CORNER_SAFETY_MARGIN) / pullDist);
        var candidate = Vector3.Lerp(b, chord, safeT);
        return CanPassCorner(volume, a, candidate, c, avoidance, surfaceFloor) ?
                   candidate :
                   pulled;
    }

    private static NavigationPath BuildResult
    (
        Vector3       start,
        Vector3       finalDestination,
        Vector3       requestedDestination,
        float         tolerance,
        List<Vector3> waypoints,
        bool          reachedGoal
    )
    {
        var steps = new List<NavigationStep>(waypoints.Count - 1);

        for (var i = 0; i < waypoints.Count - 1; ++i)
        {
            var isLast = i == waypoints.Count - 2;
            steps.Add
            (
                new
                (
                    NavigationActionKind.Fly,
                    waypoints[i],
                    waypoints[i + 1],
                    isLast ?
                        tolerance :
                        0f
                )
            );
        }

        if (steps.Count == 0)
            steps.Add(new(NavigationActionKind.Fly, start, finalDestination, tolerance));

        var status = ResolveStatus(reachedGoal, finalDestination, requestedDestination, tolerance);
        return new
        (
            status,
            NavigationMode.Flight,
            requestedDestination,
            finalDestination,
            tolerance,
            steps
        );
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

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static long PackBrickKey
    (
        int bx,
        int by,
        int bz,
        int compId
    ) =>
        (uint)bx                   |
        ((long)(uint)by     << 16) |
        ((long)(uint)bz     << 32) |
        ((long)(uint)compId << 48);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void UnpackBrickKey
    (
        long    key,
        out int bx,
        out int by,
        out int bz,
        out int compId
    )
    {
        bx     = (int)(key         & 0xFFFFL);
        by     = (int)((key >> 16) & 0xFFFFL);
        bz     = (int)((key >> 32) & 0xFFFFL);
        compId = (int)((key >> 48) & 0xFFFFL);
    }

    private static float ComputeAvoidancePenalty
    (
        Vector3              a,
        Vector3              b,
        AvoidanceConstraint? avoidance
    )
    {
        if (avoidance is not { IsActive: true } avoid)
            return 0f;

        if (!FlightSpatialQuery.SegmentIntersectsSphere(a, b, avoid.Center, avoid.Radius))
            return 0f;

        return avoid.Radius * AVOIDANCE_PENALTY_SCALE;
    }

    private static void AppendWaypoint
    (
        List<Vector3> list,
        Vector3       point
    )
    {
        if (list.Count                               == 0 ||
            Vector3.DistanceSquared(list[^1], point) > 1e-4f)
            list.Add(point);
    }
}
