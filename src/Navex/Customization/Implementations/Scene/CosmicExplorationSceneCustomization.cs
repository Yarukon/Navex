using System.Numerics;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Ground;
using Navex.Customization.Abstractions;
using Navex.Customization.Extensions;
using Navex.Game.Scene;

namespace Navex.Customization.Implementations.Scene;

/// <summary>
///     宇宙探索区域通用场景定制：根据当前已开放的 EventMountGimmickPathMove 规则，
///     在每个绿色飞线出发踏板处自动放置方向对齐的阻挡盒，避免普通地面路径误踩触发飞线。
/// </summary>
internal sealed class CosmicExplorationSceneCustomization
(
    LayoutClientPathRuleProvider clientPathRuleProvider
)
    : SceneNavmeshCustomization
{
    private const           uint    COSMIC_EXPLORATION_INTENDED_USE          = 60;
    private static readonly Vector3 COSMOLINER_ENTRY_BLOCKER_HALF_EXTENTS    = new(1.50f, 3.75f, 1.80f);
    private const           float   COSMOLINER_ENTRY_BLOCKER_FORWARD_OFFSET  = 0.55f;
    private const           float   COSMOLINER_ENTRY_BLOCKER_VERTICAL_OFFSET = 1.45f;

    public override int Version => 1;

    public override bool Matches
    (
        SceneDefinition definition
    ) =>
        definition.TerritoryIntendedUse == COSMIC_EXPLORATION_INTENDED_USE;

    public override void CustomizeScene
    (
        SceneExtractor scene
    )
    {
        var activeMoves = ClientPathLinkResolver.ResolveActiveMountPathMoves
        (
            scene.Definition.ToClientPathSceneData(),
            clientPathRuleProvider.GetRules()
        );

        if (activeMoves.Count == 0)
            return;

        var blockedRanges = new HashSet<uint>(activeMoves.Count);

        foreach (var move in activeMoves)
        {
            if (move.EventRange.InstanceId != 0 &&
                !blockedRanges.Add(move.EventRange.InstanceId))
                continue;

            if (!TryResolveLaunchDirection(move.EventRange.Translation, move.ClientPath.ControlPoints, out var launchDir))
                continue;

            var center = new Vector3
            (
                move.EventRange.Translation.X + (launchDir.X * COSMOLINER_ENTRY_BLOCKER_FORWARD_OFFSET),
                move.Start.Y                  + COSMOLINER_ENTRY_BLOCKER_VERTICAL_OFFSET,
                move.EventRange.Translation.Z + (launchDir.Z * COSMOLINER_ENTRY_BLOCKER_FORWARD_OFFSET)
            );
            var rotationDegrees = float.RadiansToDegrees(MathF.Atan2(launchDir.X, launchDir.Z));

            scene.InsertOrientedBoxCollider
            (
                COSMOLINER_ENTRY_BLOCKER_HALF_EXTENTS,
                center,
                rotationDegrees,
                PrimitiveFlags.ForceUnwalkable
            );
        }
    }

    private static bool TryResolveLaunchDirection
    (
        Vector3     rangeOrigin,
        Vector3[]   controlPoints,
        out Vector3 direction
    )
    {
        direction = default;

        if (controlPoints is not { Length: >= 2 })
            return false;

        var delta = new Vector3
        (
            controlPoints[0].X - rangeOrigin.X,
            0f,
            controlPoints[0].Z - rangeOrigin.Z
        );

        if (delta.LengthSquared() < 1e-4f)
        {
            delta = new Vector3
            (
                controlPoints[1].X - controlPoints[0].X,
                0f,
                controlPoints[1].Z - controlPoints[0].Z
            );
        }

        var lenSq = delta.LengthSquared();
        if (lenSq < 1e-4f)
            return false;

        direction = delta / MathF.Sqrt(lenSq);
        return true;
    }
}
