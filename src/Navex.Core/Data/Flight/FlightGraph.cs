using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Navex.Core.Data.Ground;

namespace Navex.Core.Data.Flight;

public sealed class FlightGraph
{
    [StructLayout(LayoutKind.Sequential, Pack = 4)]
    public readonly record struct SplitRange
    (
        int Start,
        int Count
    );

    [StructLayout(LayoutKind.Sequential, Pack = 4)]
    public readonly record struct SplitSeed
    (
        int LocalVoxelIndex,
        int NodeIndex
    );

    public const int NO_NODE = -1;

    private static readonly int[] NeighborDX = [1, -1, 0, 0, 0, 0];
    private static readonly int[] NeighborDY = [0, 0, 1, -1, 0, 0];
    private static readonly int[] NeighborDZ = [0, 0, 0, 0, 1, -1];

    private readonly ConditionalWeakTable<DiveLayerData, int[]> surfaceComponents = [];

    public FlightNode[] Nodes { get; }

    public FlightPortal[] Portals { get; }

    public int[] L0NodeLookup { get; }

    public int[] L1NodeLookup { get; }

    public SplitRange[] L2SplitRanges { get; }

    public SplitSeed[] L2SplitSeeds { get; }

    public int ComponentCount { get; }

    public FlightGraph
    (
        FlightNode[]   nodes,
        FlightPortal[] portals,
        int[]          l0NodeLookup,
        int[]          l1NodeLookup,
        SplitRange[]   l2SplitRanges,
        SplitSeed[]    l2SplitSeeds,
        int            componentCount
    )
    {
        Nodes          = nodes;
        Portals        = portals;
        L0NodeLookup   = l0NodeLookup;
        L1NodeLookup   = l1NodeLookup;
        L2SplitRanges  = l2SplitRanges;
        L2SplitSeeds   = l2SplitSeeds;
        ComponentCount = componentCount;
    }

    public bool TryFindNode
    (
        FlightVolume volume,
        Vector3      point,
        out int      nodeIndex
    )
    {
        nodeIndex = NO_NODE;

        if (!volume.TryWorldToVoxel(point, out var vx, out var vy, out var vz) ||
            volume.IsSolidVoxel(vx, vy, vz))
            return false;

        return TryFindNodeAtVoxel(volume, vx, vy, vz, out nodeIndex);
    }

    public bool TryFindNodeAtVoxel
    (
        FlightVolume volume,
        int          vx,
        int          vy,
        int          vz,
        out int      nodeIndex
    )
    {
        var l0Index = volume.GetL0Index(vx >> FlightVolume.REGION_VOXEL_SHIFT, vy >> FlightVolume.REGION_VOXEL_SHIFT, vz >> FlightVolume.REGION_VOXEL_SHIFT);
        var entry   = L0NodeLookup[l0Index];
        nodeIndex = entry switch
        {
            NO_NODE => NO_NODE,
            >= 0    => entry,
            _       => LookupL1Node(volume, -entry - 2, vx, vy, vz)
        };
        return nodeIndex >= 0;
    }

    private int LookupL1Node
    (
        FlightVolume volume,
        int          blockIndex,
        int          vx,
        int          vy,
        int          vz
    )
    {
        var l1Local = FlightVolume.GetLocalIndex
        (
            (vx >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK,
            (vy >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK,
            (vz >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK
        );
        var l1Entry = L1NodeLookup[(blockIndex * FlightVolume.BLOCK_CELL_COUNT) + l1Local];
        return l1Entry switch
        {
            NO_NODE => NO_NODE,
            >= 0    => l1Entry,
            _       => LookupSplitL2Node(volume, -l1Entry - 2, vx, vy, vz)
        };
    }

    private int LookupSplitL2Node
    (
        FlightVolume volume,
        int          splitIndex,
        int          vx,
        int          vy,
        int          vz
    )
    {
        var range = L2SplitRanges[splitIndex];
        var seeds = L2SplitSeeds.AsSpan(range.Start, range.Count);

        var startLocal = FlightVolume.GetLocalIndex
        (
            vx & FlightVolume.BLOCK_MASK,
            vy & FlightVolume.BLOCK_MASK,
            vz & FlightVolume.BLOCK_MASK
        );

        foreach (ref readonly var seed in seeds)
        {
            if (seed.LocalVoxelIndex == startLocal)
                return seed.NodeIndex;
        }

        var l0Val = volume.L0Cells[volume.GetL0Index
                                       (vx >> FlightVolume.REGION_VOXEL_SHIFT, vy >> FlightVolume.REGION_VOXEL_SHIFT, vz >> FlightVolume.REGION_VOXEL_SHIFT)];

        if (l0Val <= 0)
        {
            return range.Count > 0 ?
                       seeds[0].NodeIndex :
                       NO_NODE;
        }

        var l1Local = FlightVolume.GetLocalIndex
        (
            (vx >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK,
            (vy >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK,
            (vz >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK
        );
        var l1Val = volume.L1Cells[((l0Val - 1) * FlightVolume.BLOCK_CELL_COUNT) + l1Local];

        if (l1Val <= 0)
        {
            return range.Count > 0 ?
                       seeds[0].NodeIndex :
                       NO_NODE;
        }

        var         wordBase = (l1Val - 1) * FlightVolume.LEAF_WORDS_PER_BRICK;
        Span<ulong> visited  = stackalloc ulong[FlightVolume.LEAF_WORDS_PER_BRICK];
        Span<int>   queue    = stackalloc int[FlightVolume.BLOCK_CELL_COUNT];
        var         head     = 0;
        var         tail     = 0;

        queue[tail++]            =  startLocal;
        visited[startLocal >> 6] |= 1UL << (startLocal & 63);

        while (head < tail)
        {
            var curr = queue[head++];
            var lx   = curr                               & FlightVolume.BLOCK_MASK;
            var lz   = (curr >> FlightVolume.BLOCK_SHIFT) & FlightVolume.BLOCK_MASK;
            var ly   = curr >> (FlightVolume.BLOCK_SHIFT * 2);

            for (var dir = 0; dir < 6; ++dir)
            {
                var nx = lx + NeighborDX[dir];
                var ny = ly + NeighborDY[dir];
                var nz = lz + NeighborDZ[dir];

                if ((uint)nx >= FlightVolume.BLOCK_DIM ||
                    (uint)ny >= FlightVolume.BLOCK_DIM ||
                    (uint)nz >= FlightVolume.BLOCK_DIM)
                    continue;

                var next    = FlightVolume.GetLocalIndex(nx, ny, nz);
                var wordIdx = next >> 6;
                var bitMask = 1UL  << (next & 63);

                if ((visited[wordIdx]                  & bitMask) != 0UL ||
                    (volume.L2Bits[wordBase + wordIdx] & bitMask) != 0UL)
                    continue;

                foreach (ref readonly var seed in seeds)
                {
                    if (seed.LocalVoxelIndex == next)
                        return seed.NodeIndex;
                }

                visited[wordIdx] |= bitMask;
                queue[tail++]    =  next;
            }
        }

        return NO_NODE;
    }

    public bool AreConnected
    (
        int nodeA,
        int nodeB
    ) =>
        (uint)nodeA              < (uint)Nodes.Length &&
        (uint)nodeB              < (uint)Nodes.Length &&
        Nodes[nodeA].ComponentId == Nodes[nodeB].ComponentId;

    /// <summary>
    ///     Checks connectivity without passing through the dive surface.
    /// </summary>
    public bool AreConnectedAboveSurface
    (
        DiveLayerData surface,
        int           nodeA,
        int           nodeB
    )
    {
        var components = surfaceComponents.GetValue(surface, BuildSurfaceComponents);
        return (uint)nodeA       < (uint)components.Length &&
               (uint)nodeB       < (uint)components.Length &&
               components[nodeA] == components[nodeB];
    }

    private int[] BuildSurfaceComponents
    (
        DiveLayerData surface
    )
    {
        var components = new int[Nodes.Length];
        var pending    = new Stack<int>();
        var component  = 0;

        for (var i = 0; i < Nodes.Length; ++i)
        {
            if (components[i] != 0)
                continue;

            components[i] = ++component;
            pending.Push(i);

            while (pending.TryPop(out var node))
            {
                foreach (ref readonly var portal in GetPortals(node))
                {
                    if (components[portal.TargetNodeIndex] != 0 ||
                        surface.IsAtOrBelowDiveSurface(portal.PortalPoint))
                        continue;

                    components[portal.TargetNodeIndex] = component;
                    pending.Push(portal.TargetNodeIndex);
                }
            }
        }

        return components;
    }

    public ReadOnlySpan<FlightPortal> GetPortals
    (
        int nodeIndex
    )
    {
        ref readonly var node = ref Nodes[nodeIndex];
        return Portals.AsSpan(node.PortalStart, node.PortalCount);
    }
}
