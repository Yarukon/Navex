using System.Numerics;
using Navex.Core.Data;

namespace Navex.Core.Build.Ground;

public enum LayoutRangeShape : byte
{
    None     = 0,
    Box      = 1,
    Sphere   = 2,
    Cylinder = 3,
    Plane    = 4
}

public readonly record struct LayoutEventRange
(
    uint             InstanceId,
    Vector3          Translation,
    Quaternion       Rotation,
    Vector3          Scale,
    LayoutRangeShape Shape
);

public readonly record struct LayoutClientPath
(
    uint      InstanceId,
    Vector3[] ControlPoints
);

public readonly record struct LayoutPopRange
(
    uint    InstanceId,
    Vector3 Translation
);

public readonly record struct LayoutMountPathMoveRule
(
    uint   EventRangeId,
    uint   ClientPathId,
    ushort RequiredFestivalId,
    ushort RequiredFestivalPhase
);

public readonly record struct ActiveMountPathMove
(
    LayoutEventRange EventRange,
    LayoutClientPath ClientPath,
    Vector3          Start
);

public sealed record LayoutClientPathRuleSet
(
    IReadOnlySet<uint>                     WhitelistedEventRangeIds,
    IReadOnlyList<LayoutMountPathMoveRule> MountPathMoveRules
)
{
    public static LayoutClientPathRuleSet Empty { get; } = new(new HashSet<uint>(), []);
}

public sealed record LayoutClientPathSceneData
(
    uint                               TerritoryIntendedUse,
    IReadOnlyDictionary<ushort, ushort> ActiveFestivals,
    IReadOnlyCollection<uint>          FestivalLayers,
    IReadOnlyList<LayoutClientPath>    ClientPaths,
    IReadOnlyList<LayoutEventRange>    EventRanges,
    IReadOnlyList<LayoutPopRange>      PopRanges
);

/// <summary>
///     从场景布局中的 ClientPath / EventRange / PopRange 与事件位移表自动解析单向 ClientPath 逻辑连接。
/// </summary>
public static class ClientPathLinkResolver
{
    private const float MIN_PATH_DISPLACEMENT          = 3.0f;
    private const float MAX_DUTY_RANGE_HORIZONTAL_SIZE = 16.0f;
    private const float RANGE_CONTAIN_XZ_PADDING       = 0.35f;
    private const float RANGE_CONTAIN_Y_PADDING        = 1.50f;
    private const float POP_RANGE_SNAP_MAX_XZ          = 4.5f;
    private const float POP_RANGE_SNAP_MAX_Y           = 4.0f;
    private const float AUTO_DEDUP_START_XZ            = 2.5f;
    private const float AUTO_DEDUP_START_Y             = 2.5f;
    private const float AUTO_DEDUP_END_XZ              = 3.0f;
    private const float AUTO_DEDUP_END_Y               = 3.5f;
    private const float EXISTING_DEDUP_START_XZ        = 5.0f;
    private const float EXISTING_DEDUP_START_Y         = 4.0f;
    private const float EXISTING_DEDUP_END_XZ          = 6.0f;
    private const float EXISTING_DEDUP_END_Y           = 5.0f;
    private const float DEFAULT_CLIENT_PATH_PENALTY    = 0.5f;

    public static bool IsAutoClientPathDuty
    (
        uint territoryIntendedUse
    ) =>
        territoryIntendedUse is
            3  // Dungeon
            or 4  // VariantDungeon
            or 8  // AllianceRaid
            or 10 // Trial
            or 16 // Raid1
            or 17 // Raid2
            or 31 // DeepDungeon
            or 36 // ChaoticRaid
            or 52 // DelubrumReginae
            or 53 // DelubrumReginaeSavage
            or 57 // CriterionDungeon
            or 58; // CriterionDungeonSavage

    public static List<ActiveMountPathMove> ResolveActiveMountPathMoves
    (
        LayoutClientPathSceneData scene,
        LayoutClientPathRuleSet   rules
    )
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(rules);

        if (scene.ClientPaths.Count         == 0 ||
            scene.EventRanges.Count         == 0 ||
            rules.MountPathMoveRules.Count  == 0)
            return [];

        var eventRangeById = BuildEventRangeLookup(scene.EventRanges);
        var clientPathById = BuildClientPathLookup(scene.ClientPaths);
        var active         = new List<ActiveMountPathMove>();

        foreach (var rule in rules.MountPathMoveRules)
        {
            if (rule.EventRangeId == 0 ||
                rule.ClientPathId == 0)
                continue;

            if (!clientPathById.TryGetValue(rule.ClientPathId, out var path) ||
                !eventRangeById.TryGetValue(rule.EventRangeId, out var range))
                continue;

            if (rule.RequiredFestivalId != 0 &&
                !IsFestivalPhaseReached(scene, rule.RequiredFestivalId, rule.RequiredFestivalPhase))
                continue;

            if (path.ControlPoints is not { Length: >= 2 } points)
                continue;

            if (Vector3.Distance(points[0], points[^1]) < MIN_PATH_DISPLACEMENT)
                continue;

            active.Add(new(range, path, ResolveStartPoint(range, points[0])));
        }

        return active;
    }

    public static List<LogicalLink> Resolve
    (
        LayoutClientPathSceneData   scene,
        LayoutClientPathRuleSet     rules,
        IReadOnlyList<LogicalLink>? existingLinks = null
    )
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(rules);

        if (scene.ClientPaths.Count == 0 ||
            scene.EventRanges.Count == 0)
            return [];

        var existing = existingLinks ?? [];
        var resolved = new List<LogicalLink>();

        var eventRangeById      = BuildEventRangeLookup(scene.EventRanges);
        var clientPathById      = BuildClientPathLookup(scene.ClientPaths);
        var consumedClientPaths = new HashSet<uint>();

        // 第一阶段：显式 EventMountGimmickPathMove 绑定（宇宙探索飞线等，支持节日发展阶段门控）
        foreach (var rule in rules.MountPathMoveRules)
        {
            if (rule.EventRangeId == 0 ||
                rule.ClientPathId == 0)
                continue;

            if (!clientPathById.TryGetValue(rule.ClientPathId, out var path) ||
                !eventRangeById.TryGetValue(rule.EventRangeId, out var range))
                continue;

            // 一旦被显式规则绑定，无论当前阶段是否开放，都不再落入第二阶段的空间猜测
            consumedClientPaths.Add(path.InstanceId);

            if (rule.RequiredFestivalId != 0 &&
                !IsFestivalPhaseReached(scene, rule.RequiredFestivalId, rule.RequiredFestivalPhase))
                continue;

            TryEmitLink(path, range, scene.PopRanges, existing, resolved);
        }

        // 第二阶段：EventRange 空间包含匹配（白名单 EventGimmickPathMove 或副本区域）
        var isDuty = IsAutoClientPathDuty(scene.TerritoryIntendedUse);
        var candidateRanges = new List<(LayoutEventRange Range, bool Whitelisted, float Volume)>();

        foreach (var range in scene.EventRanges)
        {
            if (!IsValidTriggerShape(range))
                continue;

            var whitelisted = range.InstanceId != 0 &&
                              rules.WhitelistedEventRangeIds.Contains(range.InstanceId);
            if (!whitelisted && (!isDuty || !IsDutyCandidateRange(range)))
                continue;

            var volume = MathF.Abs(range.Scale.X * range.Scale.Y * range.Scale.Z);
            candidateRanges.Add((range, whitelisted, volume));
        }

        if (candidateRanges.Count == 0)
            return resolved;

        foreach (var path in scene.ClientPaths.OrderBy(static p => p.InstanceId))
        {
            if (path.InstanceId != 0 && consumedClientPaths.Contains(path.InstanceId))
                continue;

            if (path.ControlPoints is not { Length: >= 2 } points)
                continue;

            var rawStart = points[0];
            var rawEnd   = points[^1];
            if (Vector3.Distance(rawStart, rawEnd) < MIN_PATH_DISPLACEMENT)
                continue;

            if (!TryFindContainingRange(rawStart, candidateRanges, out var matchedRange))
                continue;

            TryEmitLink(path, matchedRange, scene.PopRanges, existing, resolved);
        }

        return resolved;
    }

    public static bool ContainsPoint
    (
        LayoutEventRange range,
        Vector3          worldPoint
    )
    {
        if (!IsValidTriggerShape(range))
            return false;

        var absScaleX = MathF.Abs(range.Scale.X);
        var absScaleY = MathF.Abs(range.Scale.Y);
        var absScaleZ = MathF.Abs(range.Scale.Z);

        var delta = worldPoint - range.Translation;
        var rot   = range.Rotation;
        var rotSq = rot.LengthSquared();
        var invRot = rotSq > 1e-6f ?
                         Quaternion.Conjugate(Quaternion.Normalize(rot)) :
                         Quaternion.Identity;
        var local = Vector3.Transform(delta, invRot);

        var lx = local.X / (absScaleX + RANGE_CONTAIN_XZ_PADDING);
        var ly = local.Y / (absScaleY + RANGE_CONTAIN_Y_PADDING);
        var lz = local.Z / (absScaleZ + RANGE_CONTAIN_XZ_PADDING);

        return range.Shape switch
        {
            LayoutRangeShape.Box      => MathF.Abs(lx) <= 1f && MathF.Abs(ly) <= 1f && MathF.Abs(lz) <= 1f,
            LayoutRangeShape.Sphere   => (lx * lx) + (ly * ly) + (lz * lz) <= 1f,
            LayoutRangeShape.Cylinder => (lx * lx) + (lz * lz) <= 1f && MathF.Abs(ly) <= 1f,
            _                         => false
        };
    }

    private static void TryEmitLink
    (
        LayoutClientPath              path,
        LayoutEventRange              range,
        IReadOnlyList<LayoutPopRange> popRanges,
        IReadOnlyList<LogicalLink>    existingLinks,
        List<LogicalLink>             resolved
    )
    {
        if (path.ControlPoints is not { Length: >= 2 } points)
            return;

        var rawStart = points[0];
        var rawEnd   = points[^1];
        if (Vector3.Distance(rawStart, rawEnd) < MIN_PATH_DISPLACEMENT)
            return;

        var start = ResolveStartPoint(range, rawStart);
        var end   = ResolveEndPoint(rawEnd, popRanges);
        if (Vector3.Distance(start, end) < MIN_PATH_DISPLACEMENT)
            return;

        if (IsCoveredByExisting(start, end, existingLinks) ||
            IsDuplicateAutoLink(start, end, resolved))
            return;

        resolved.Add
        (
            new
            (
                unchecked((int)path.InstanceId),
                start,
                end,
                LogicalLinkKind.ClientPath,
                false,
                0f,
                DEFAULT_CLIENT_PATH_PENALTY
            )
        );
    }

    private static Vector3 ResolveStartPoint
    (
        LayoutEventRange range,
        Vector3          pathStart
    )
    {
        var dx       = pathStart.X - range.Translation.X;
        var dz       = pathStart.Z - range.Translation.Z;
        var maxRange = MathF.Max(MathF.Abs(range.Scale.X), MathF.Abs(range.Scale.Z)) + 4.0f;
        var y        = range.Translation.Y;

        if ((dx * dx) + (dz * dz) <= maxRange * maxRange)
        {
            var minFloorY = range.Translation.Y - MathF.Abs(range.Scale.Y) - 1.5f;
            y = MathF.Max(minFloorY, MathF.Min(range.Translation.Y, pathStart.Y));
        }

        return new(range.Translation.X, y, range.Translation.Z);
    }

    private static Vector3 ResolveEndPoint
    (
        Vector3                       pathEnd,
        IReadOnlyList<LayoutPopRange> popRanges
    )
    {
        var bestPop     = default(LayoutPopRange);
        var bestFound   = false;
        var bestScoreSq = float.PositiveInfinity;
        var bestBelow   = false;

        foreach (var pop in popRanges)
        {
            var dx   = pop.Translation.X - pathEnd.X;
            var dz   = pop.Translation.Z - pathEnd.Z;
            var xzSq = (dx * dx) + (dz * dz);
            if (xzSq > POP_RANGE_SNAP_MAX_XZ * POP_RANGE_SNAP_MAX_XZ)
                continue;

            var dy = pop.Translation.Y - pathEnd.Y;
            if (MathF.Abs(dy) > POP_RANGE_SNAP_MAX_Y)
                continue;

            var isBelow = dy <= 0.75f;
            var scoreSq = xzSq + (dy * dy);

            if (!bestFound ||
                (isBelow && !bestBelow) ||
                (isBelow == bestBelow && scoreSq < bestScoreSq))
            {
                bestFound   = true;
                bestBelow   = isBelow;
                bestScoreSq = scoreSq;
                bestPop     = pop;
            }
        }

        return bestFound ?
                   bestPop.Translation :
                   pathEnd;
    }

    private static bool TryFindContainingRange
    (
        Vector3                                                                point,
        List<(LayoutEventRange Range, bool Whitelisted, float Volume)>         candidates,
        out LayoutEventRange                                                   matched
    )
    {
        matched = default;
        var found             = false;
        var bestWhitelisted   = false;
        var bestVolume        = float.PositiveInfinity;
        var bestHorizDistSq   = float.PositiveInfinity;

        foreach (var (range, whitelisted, volume) in candidates)
        {
            if (!ContainsPoint(range, point))
                continue;

            var dx   = point.X - range.Translation.X;
            var dz   = point.Z - range.Translation.Z;
            var xzSq = (dx * dx) + (dz * dz);

            var better = !found ||
                         (whitelisted && !bestWhitelisted) ||
                         (whitelisted == bestWhitelisted && volume < bestVolume - 1e-3f) ||
                         (whitelisted == bestWhitelisted && MathF.Abs(volume - bestVolume) <= 1e-3f && xzSq < bestHorizDistSq);
            if (!better)
                continue;

            found           = true;
            bestWhitelisted = whitelisted;
            bestVolume      = volume;
            bestHorizDistSq = xzSq;
            matched         = range;
        }

        return found;
    }

    private static bool IsValidTriggerShape
    (
        LayoutEventRange range
    ) =>
        range.Shape is LayoutRangeShape.Box or LayoutRangeShape.Sphere or LayoutRangeShape.Cylinder &&
        MathF.Abs(range.Scale.X) > 1e-3f                                                            &&
        MathF.Abs(range.Scale.Y) > 1e-3f                                                            &&
        MathF.Abs(range.Scale.Z) > 1e-3f;

    private static bool IsDutyCandidateRange
    (
        LayoutEventRange range
    ) =>
        MathF.Max(MathF.Abs(range.Scale.X), MathF.Abs(range.Scale.Z)) <= MAX_DUTY_RANGE_HORIZONTAL_SIZE;

    private static bool IsFestivalPhaseReached
    (
        LayoutClientPathSceneData scene,
        ushort                    requiredFestivalId,
        ushort                    requiredFestivalPhase
    )
    {
        if (scene.ActiveFestivals.TryGetValue(requiredFestivalId, out var activePhase))
            return activePhase >= requiredFestivalPhase;

        foreach (var layer in scene.FestivalLayers)
        {
            var id    = (ushort)(layer & 0xFFFF);
            var phase = (ushort)(layer >> 16);
            if (id == requiredFestivalId && phase >= requiredFestivalPhase)
                return true;
        }

        return false;
    }

    private static bool IsCoveredByExisting
    (
        Vector3                    start,
        Vector3                    end,
        IReadOnlyList<LogicalLink> existingLinks
    )
    {
        foreach (var existing in existingLinks)
        {
            if (existing.Kind is not (LogicalLinkKind.ClientPath or LogicalLinkKind.Teleport or LogicalLinkKind.Shortcut))
                continue;

            if (EndpointsMatch(start, end, existing.Start, existing.End, EXISTING_DEDUP_START_XZ, EXISTING_DEDUP_START_Y, EXISTING_DEDUP_END_XZ, EXISTING_DEDUP_END_Y))
                return true;

            if (existing.Bidirectional &&
                EndpointsMatch(start, end, existing.End, existing.Start, EXISTING_DEDUP_START_XZ, EXISTING_DEDUP_START_Y, EXISTING_DEDUP_END_XZ, EXISTING_DEDUP_END_Y))
                return true;
        }

        return false;
    }

    private static bool IsDuplicateAutoLink
    (
        Vector3           start,
        Vector3           end,
        List<LogicalLink> resolved
    )
    {
        foreach (var existing in resolved)
        {
            if (EndpointsMatch(start, end, existing.Start, existing.End, AUTO_DEDUP_START_XZ, AUTO_DEDUP_START_Y, AUTO_DEDUP_END_XZ, AUTO_DEDUP_END_Y))
                return true;
        }

        return false;
    }

    private static bool EndpointsMatch
    (
        Vector3 startA,
        Vector3 endA,
        Vector3 startB,
        Vector3 endB,
        float   startMaxXz,
        float   startMaxY,
        float   endMaxXz,
        float   endMaxY
    ) =>
        PointsClose(startA, startB, startMaxXz, startMaxY) &&
        PointsClose(endA,   endB,   endMaxXz,   endMaxY);

    private static bool PointsClose
    (
        Vector3 a,
        Vector3 b,
        float   maxXz,
        float   maxY
    )
    {
        var dx = a.X - b.X;
        var dz = a.Z - b.Z;
        return (dx * dx) + (dz * dz) <= maxXz * maxXz &&
               MathF.Abs(a.Y - b.Y)  <= maxY;
    }

    private static Dictionary<uint, LayoutEventRange> BuildEventRangeLookup
    (
        IReadOnlyList<LayoutEventRange> eventRanges
    )
    {
        var lookup = new Dictionary<uint, LayoutEventRange>(eventRanges.Count);
        foreach (var range in eventRanges)
        {
            if (range.InstanceId != 0)
                lookup.TryAdd(range.InstanceId, range);
        }

        return lookup;
    }

    private static Dictionary<uint, LayoutClientPath> BuildClientPathLookup
    (
        IReadOnlyList<LayoutClientPath> clientPaths
    )
    {
        var lookup = new Dictionary<uint, LayoutClientPath>(clientPaths.Count);
        foreach (var path in clientPaths)
        {
            if (path.InstanceId != 0)
                lookup.TryAdd(path.InstanceId, path);
        }

        return lookup;
    }
}
