using System.Numerics;
using Navex.Core.Build.Ground;
using Navex.Core.Data;
using Xunit;

namespace Navex.Tests;

public class ClientPathLinkResolverTests
{
    [Fact]
    public void WorqorZormorDutyResolvesAllFourClientPathsAndSnapsToPopRanges()
    {
        var scene = new LayoutClientPathSceneData
        (
            TerritoryIntendedUse: 3, // Dungeon
            ActiveFestivals: new Dictionary<ushort, ushort>(),
            FestivalLayers: [],
            ClientPaths:
            [
                new(10333994, [new(-60.60f, 42.18f, 52.18f), new(-55.0f, 56.0f, 45.0f), new(-49.13f, 54.80f, 38.12f)]),
                new(10334278, [new(-49.69f, 56.61f, 16.16f), new(-66.19f, 86.20f, 13.93f)]),
                new(10334280, [new(-106.28f, 72.04f, 43.53f), new(-145.50f, 81.30f, 41.33f)]),
                // 第 4 处上升气流：样条起点偏高（Y=105.86），EventRange 中心位于地面附近（Y=100.71）
                new(10863780, [new(-52.03f, 105.86f, -22.84f), new(-57.0f, 210.0f, -21.0f), new(-62.88f, 321.10f, -20.22f)]),
                // 无关的 Boss 区域内巡逻路径（大尺寸 Boss EventRange 不应被当作跳板）
                new(19990001, [new(0f, 10f, 0f), new(12f, 10f, 0f)])
            ],
            EventRanges:
            [
                new(10311223, new(-60.60f, 41.18f, 52.18f), Quaternion.Identity, new(3.5f, 2.0f, 3.5f), LayoutRangeShape.Cylinder),
                new(10312619, new(-49.69f, 55.61f, 16.16f), Quaternion.Identity, new(3.5f, 2.0f, 3.5f), LayoutRangeShape.Cylinder),
                new(10312620, new(-106.28f, 71.04f, 43.53f), Quaternion.Identity, new(3.5f, 2.0f, 3.5f), LayoutRangeShape.Cylinder),
                new(10312774, new(-52.03f, 100.71f, -22.84f), Quaternion.Identity, new(6.35f, 9.92f, 6.46f), LayoutRangeShape.Cylinder),
                // 超大 Boss 房触发范围
                new(19990002, new(0f, 10f, 0f), Quaternion.Identity, new(35f, 15f, 35f), LayoutRangeShape.Box)
            ],
            PopRanges:
            [
                new(10148735, new(-49.13f, 53.77f, 38.12f)),
                new(10148949, new(-66.19f, 85.05f, 13.93f)),
                new(10148951, new(-145.50f, 80.13f, 41.33f)),
                new(10149381, new(-62.88f, 319.27f, -20.22f))
            ]
        );

        var links = ClientPathLinkResolver.Resolve(scene, LayoutClientPathRuleSet.Empty);

        Assert.Equal(4, links.Count);
        Assert.All
        (
            links,
            link =>
            {
                Assert.Equal(LogicalLinkKind.ClientPath, link.Kind);
                Assert.False(link.Bidirectional);
                Assert.Equal(0f, link.DistanceScale);
                Assert.Equal(0.5f, link.FixedPenalty);
            }
        );

        var lift4 = Assert.Single(links, l => l.ID == 10863780);
        Assert.Equal(100.71f, lift4.Start.Y, 2);
        Assert.Equal(319.27f, lift4.End.Y,   2);
    }

    [Fact]
    public void DutyDeduplicatesMultipleVariantSplinesAndSkipsClosedLoops()
    {
        var scene = new LayoutClientPathSceneData
        (
            TerritoryIntendedUse: 3, // Dungeon (e.g. Skydeep Cenote y6d3)
            ActiveFestivals: new Dictionary<ushort, ushort>(),
            FestivalLayers: [],
            ClientPaths:
            [
                // 同一处跳台的 3 条高度/弧线变体
                new(10383175, [new(100.1f, -189.0f, -231.0f), new(139.6f, -184.5f, -294.4f)]),
                new(10383173, [new(100.0f, -189.1f, -231.1f), new(139.8f, -184.7f, -294.2f)]),
                new(10383174, [new(99.9f, -188.9f, -230.9f), new(139.5f, -184.6f, -294.5f)]),
                // 闭合巡逻样条（首尾间距 < 3m）
                new(10389999, [new(100.0f, -189.0f, -231.0f), new(115.0f, -189.0f, -231.0f), new(100.5f, -189.0f, -231.2f)])
            ],
            EventRanges:
            [
                new(10380001, new(100.0f, -189.9f, -231.0f), Quaternion.Identity, new(3.5f, 2.0f, 3.5f), LayoutRangeShape.Cylinder)
            ],
            PopRanges: []
        );

        var links = ClientPathLinkResolver.Resolve(scene, LayoutClientPathRuleSet.Empty);

        var single = Assert.Single(links);
        // 应按 InstanceId 确定性保留最小 ID
        Assert.Equal(10383173, single.ID);
    }

    [Fact]
    public void NonDutyRequiresWhitelistAndBlocksNpcPatrols()
    {
        var rules = new LayoutClientPathRuleSet
        (
            WhitelistedEventRangeIds: new HashSet<uint> { 10611851, 10611868 },
            MountPathMoveRules: []
        );

        var solutionNine = new LayoutClientPathSceneData
        (
            TerritoryIntendedUse: 0, // Town (x6t1)
            ActiveFestivals: new Dictionary<ushort, ushort>(),
            FestivalLayers: [],
            ClientPaths:
            [
                new(10114730, [new(146.60f, 1.00f, 5.00f), new(216.60f, 63.00f, 5.00f)]),
                new(10114905, [new(-218.77f, 1.45f, -67.74f), new(-224.49f, 38.07f, -73.50f)]),
                // 非白名单 EventRange 内的 NPC 巡逻路径
                new(10754436, [new(-374.91f, 14.00f, 174.79f), new(-330.59f, 14.00f, 163.75f)])
            ],
            EventRanges:
            [
                new(10611851, new(146.60f, 0.55f, 5.00f), Quaternion.Identity, new(3.9f, 2.0f, 3.9f), LayoutRangeShape.Cylinder),
                new(10611868, new(-218.77f, 1.08f, -67.73f), Quaternion.Identity, new(1.9f, 1.0f, 1.9f), LayoutRangeShape.Cylinder),
                new(99999901, new(-374.91f, 14.00f, 174.79f), Quaternion.Identity, new(4.0f, 2.0f, 4.0f), LayoutRangeShape.Cylinder)
            ],
            PopRanges:
            [
                // x6t1 弹射终点 PopRange 位于样条末端外延 ~3.4m、低 ~2.3m 的落台中心
                new(10114719, new(220.00f, 60.70f, 5.00f)),
                new(10114903, new(-224.55f, 36.10f, -73.54f))
            ]
        );

        var townLinks = ClientPathLinkResolver.Resolve(solutionNine, rules);
        Assert.Equal(2, townLinks.Count);
        var eastPad = Assert.Single(townLinks, l => l.ID == 10114730);
        Assert.Equal(new Vector3(220.00f, 60.70f, 5.00f), eastPad.End);
        var liftPad = Assert.Single(townLinks, l => l.ID == 10114905);
        Assert.Equal(new Vector3(-224.55f, 36.10f, -73.54f), liftPad.End);

        // 金碟 / 跳跳乐（IntendedUse 23 / 44）无白名单时不应生成任何自动连接
        foreach (var nonDutyUse in new uint[] { 23, 44, 61 })
        {
            var nonDutyScene = solutionNine with { TerritoryIntendedUse = nonDutyUse };
            Assert.Empty(ClientPathLinkResolver.Resolve(nonDutyScene, LayoutClientPathRuleSet.Empty));
        }
    }

    [Fact]
    public void CosmicExplorationMountPathRulesRespectFestivalPhase()
    {
        var rules = new LayoutClientPathRuleSet
        (
            WhitelistedEventRangeIds: new HashSet<uint>(),
            MountPathMoveRules:
            [
                new(11410288, 10967741, RequiredFestivalId: 158, RequiredFestivalPhase: 8),
                new(11483083, 11483616, RequiredFestivalId: 158, RequiredFestivalPhase: 19)
            ]
        );

        var baseScene = new LayoutClientPathSceneData
        (
            TerritoryIntendedUse: 60, // CosmicExploration (c1w1)
            ActiveFestivals: new Dictionary<ushort, ushort> { [158] = 10 },
            FestivalLayers: [],
            ClientPaths:
            [
                // 注意：宇宙探索飞线的 ClientPath 起点位于 EventRange 盒外 ~2.8m，依赖显式表绑定
                new(10967741, [new(4.49f, 3.56f, -66.82f), new(4.49f, 40.89f, -377.25f)]),
                new(11483616, [new(-421.2f, 38.5f, -4.5f), new(-676.3f, 62.7f, 5.5f)])
            ],
            EventRanges:
            [
                new(11410288, new(4.50f, 4.44f, -64.06f), Quaternion.Identity, new(1.0f, 1.0f, 2.0f), LayoutRangeShape.Box),
                new(11483083, new(-418.5f, 39.4f, -4.5f), Quaternion.Identity, new(2.0f, 1.0f, 1.0f), LayoutRangeShape.Box)
            ],
            PopRanges: []
        );

        // Phase=10：仅第一条（要求 Phase>=8）生效，第二条（要求 Phase>=19）锁定
        var phase10Links = ClientPathLinkResolver.Resolve(baseScene, rules);
        var onlyOpen     = Assert.Single(phase10Links);
        Assert.Equal(10967741, onlyOpen.ID);
        Assert.Equal(4.50f,    onlyOpen.Start.X, 2);
        Assert.Equal(3.56f,    onlyOpen.Start.Y, 2);
        Assert.Equal(-64.06f,  onlyOpen.Start.Z, 2);

        // Phase=19：两条都生效
        var phase19Scene = baseScene with { ActiveFestivals = new Dictionary<ushort, ushort> { [158] = 19 } };
        var phase19Links = ClientPathLinkResolver.Resolve(phase19Scene, rules);
        Assert.Equal(2, phase19Links.Count);

        // 仅通过 FestivalLayers 回退判断（ActiveFestivals 为空）
        var layerFallbackScene = baseScene with
        {
            ActiveFestivals = new Dictionary<ushort, ushort>(),
            FestivalLayers = [((uint)19 << 16) | 158]
        };
        Assert.Equal(2, ClientPathLinkResolver.Resolve(layerFallbackScene, rules).Count);

        // ResolveActiveMountPathMoves 与 Resolve 共享相同的阶段门控与起跳点计算
        var activePhase10 = ClientPathLinkResolver.ResolveActiveMountPathMoves(baseScene, rules);
        var onlyMove      = Assert.Single(activePhase10);
        Assert.Equal(11410288u, onlyMove.EventRange.InstanceId);
        Assert.Equal(10967741u, onlyMove.ClientPath.InstanceId);
        Assert.Equal(onlyOpen.Start, onlyMove.Start);
        Assert.Equal(2, ClientPathLinkResolver.ResolveActiveMountPathMoves(phase19Scene, rules).Count);
    }

    [Fact]
    public void RotatedBoxContainmentRespectsEventRangeOrientation()
    {
        var rot   = Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 4f);
        var range = new LayoutEventRange(1, new(10f, 0f, 10f), rot, new(6f, 2f, 1f), LayoutRangeShape.Box);

        // 沿旋转后的长轴方向距离 4m 应在盒内
        var dirLong = Vector3.Transform(Vector3.UnitX, rot);
        Assert.True(ClientPathLinkResolver.ContainsPoint(range, range.Translation + (dirLong * 4.0f)));

        // 沿旋转后的短轴方向距离 3m 应在盒外（即使落入未旋转时的 6x6 AABB）
        var dirShort = Vector3.Transform(Vector3.UnitZ, rot);
        Assert.False(ClientPathLinkResolver.ContainsPoint(range, range.Translation + (dirShort * 3.0f)));
    }

    [Fact]
    public void ExistingManualLinksSuppressOverlappingAutoLinks()
    {
        var rules = new LayoutClientPathRuleSet
        (
            WhitelistedEventRangeIds: new HashSet<uint> { 10611851, 10611861 },
            MountPathMoveRules: []
        );

        var scene = new LayoutClientPathSceneData
        (
            TerritoryIntendedUse: 0,
            ActiveFestivals: new Dictionary<ushort, ushort>(),
            FestivalLayers: [],
            ClientPaths:
            [
                new(10114730, [new(146.60f, 1.00f, 5.00f), new(216.60f, 63.00f, 5.00f)]),
                new(10114817, [new(220.00f, 61.25f, -5.00f), new(150.00f, 3.75f, -5.00f)])
            ],
            EventRanges:
            [
                new(10611851, new(146.60f, 0.55f, 5.00f), Quaternion.Identity, new(3.9f, 2.0f, 3.9f), LayoutRangeShape.Cylinder),
                new(10611861, new(220.00f, 60.70f, -5.00f), Quaternion.Identity, new(3.9f, 2.0f, 3.9f), LayoutRangeShape.Cylinder)
            ],
            PopRanges: []
        );

        // Z1186 手动配置了第一条（起终点与自动提取相差 ~3m），未配置第二条
        var manualLinks = new List<LogicalLink>
        {
            new(0, new(143.62f, 0.55f, 4.90f), new(219.99f, 60.70f, 4.99f), LogicalLinkKind.ClientPath, false, 0f, 0.5f)
        };

        var autoLinks = ClientPathLinkResolver.Resolve(scene, rules, manualLinks);

        var remaining = Assert.Single(autoLinks);
        Assert.Equal(10114817, remaining.ID);
    }
}
