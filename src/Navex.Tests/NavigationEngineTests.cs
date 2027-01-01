using System.Numerics;
using DotRecast.Detour;
using Navex.Core.Build;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Flight;
using Navex.Core.Build.Ground;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Build.Models;
using Navex.Core.Codec;
using Navex.Core.Data;
using Navex.Core.Data.Ground;
using Navex.Core.Extensions;
using Navex.Core.Geometry;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query.Flight;
using Navex.Core.Query.Ground;
using Navex.Core.Query.Hybrid;
using Navex.Core.World;

namespace Navex.Tests;

public sealed class NavigationEngineTests
{
    [Fact]
    public void GroundAndFlightPlansReachTheTarget()
    {
        var scene         = CreateOpenGround();
        var groundBuilder = new GroundNavBuilder();
        var flightBuilder = new FlightNavBuilder();

        var groundData = groundBuilder.Build("test-open", scene, new());
        var flightData = flightBuilder.Build("test-open", scene, new());

        try
        {
            var groundQuery   = new GroundSpatialQuery();
            var flightQuery   = new FlightSpatialQuery();
            var groundPlanner = new GroundPlanner();
            var flightPlanner = new FlightPlanner();
            var hybridPlanner = new HybridPlanner(groundPlanner, flightPlanner, groundQuery, flightQuery);

            var from = new Vector3(-4f, 0.5f, -4f);
            var to   = new Vector3(4f,  0.5f, 4f);

            var groundPath = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));
            Assert.Equal(PathfindStatus.Complete, groundPath.Status);
            Assert.NotEmpty(groundPath.Steps);

            var flightPath = flightPlanner.Plan(flightData, new(from + new Vector3(0f, 4f, 0f), to + new Vector3(0f, 4f, 0f)));
            Assert.True(flightPath.Succeeded);
            Assert.NotEmpty(flightPath.Steps);

            var navData    = new NavData("test-open", groundData, flightData, LogicalLinkSet.Empty);
            var hybridPath = hybridPlanner.Plan(navData, new(from, to, true));
            Assert.True(hybridPath.Succeeded);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void SpatialQueriesSeeOpenGroundAndAirspace()
    {
        var scene         = CreateOpenGround();
        var groundBuilder = new GroundNavBuilder();
        var flightBuilder = new FlightNavBuilder();

        var groundData = groundBuilder.Build("test-spatial", scene, new());
        var flightData = flightBuilder.Build("test-spatial", scene, new());

        try
        {
            var groundQuery = new GroundSpatialQuery();
            var flightQuery = new FlightSpatialQuery();

            Assert.True(groundQuery.IsPointOnMesh(groundData,  new(-4f, 0.5f, -4f)));
            Assert.False(groundQuery.IsPointOnMesh(groundData, new(80f, 0.5f, 80f)));

            var nearest = groundQuery.FindNearestPoint(groundData, new(-4f, 2f, -4f), new(5f, 5f, 5f));
            Assert.NotNull(nearest);
            Assert.InRange(nearest.Value.Y, -0.5f, 0.5f);

            var airA = new Vector3(-4f, 4f, -4f);
            var airB = new Vector3(4f,  4f, 4f);
            Assert.True(flightQuery.HasLineOfSight(flightData, airA, airB));
            Assert.True(flightQuery.IsConnected(flightData, airA, airB));
        }
        finally
        {
            groundData.Release();
        }
    }

    private static BuildScene CreateOpenGround()
    {
        var part = new MeshPart
        {
            Vertices =
            [
                new(-12f, 0f, -12f),
                new(12f, 0f, -12f),
                new(12f, 0f, 12f),
                new(-12f, 0f, 12f)
            ],
            Primitives =
            [
                new(0, 2, 1, PrimitiveFlags.None),
                new(0, 3, 2, PrimitiveFlags.None)
            ],
            LocalBounds = new(new(-12f, 0f, -12f), new(12f, 0f, 12f))
        };
        var mesh = new Mesh
        {
            MeshType    = MeshType.Terrain,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add
        (
            new
            (
                1,
                Matrix4x3.Identity,
                part.LocalBounds,
                0,
                PrimitiveFlags.None,
                PrimitiveFlags.None
            )
        );

        var scene = new BuildScene();
        scene.Meshes.Add("open-ground", mesh);
        return scene;
    }

    [Fact]
    public void UnlandableFileMeshDoorwayRemainsWalkable()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("room-1", CreateQuadMesh(MeshType.FileMesh, -10f, -2f, -4f, 4f, 0f, 0x2000UL));
        scene.Meshes.Add("doorway", CreateQuadMesh(MeshType.FileMesh, -2f, 2f, -2f, 2f, 0f, 0x202000UL));
        scene.Meshes.Add("room-2", CreateQuadMesh(MeshType.FileMesh, 2f, 10f, -4f, 4f, 0f, 0x2000UL));
        scene.Meshes.Add("unlandable-terrain", CreateQuadMesh(MeshType.Terrain, 30f, 42f, -4f, 4f, 0f, 0x202000UL));
        scene.Meshes.Add("boundary-wall", CreateQuadMesh(MeshType.Terrain, 50f, 62f, -4f, 4f, 0f, 0x202411UL));
        scene.Meshes.Add("road-west", CreateQuadMesh(MeshType.Terrain, 70f, 76f, -4f, 4f, 0f, 0x7004UL));
        scene.Meshes.Add("road-unlandable", CreateQuadMesh(MeshType.Terrain, 76f, 82f, -4f, 4f, 0f, 0x207004UL));
        scene.Meshes.Add("road-east", CreateQuadMesh(MeshType.Terrain, 82f, 88f, -4f, 4f, 0f, 0x7004UL));
        scene.Meshes.Add("steep-unlandable-cliff", CreateRampMesh(MeshType.Terrain, 96f, 100f, -4f, 4f, 0f, 10f, 0x207004UL));

        var groundData = new GroundNavBuilder().Build("test-unlandable", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var groundQuery   = new GroundSpatialQuery();

            var path = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(new(-6f, 0.5f, 0f), new(6f, 0.5f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);

            Assert.True(groundQuery.IsPointOnMesh(groundData, new(36f, 0.5f, 0f)));
            Assert.False(groundQuery.IsPointOnMesh(groundData, new(56f, 0.5f, 0f)));
            Assert.True(groundQuery.IsConnected(groundData, new(73f, 0.2f, 0f), new(85f, 0.2f, 0f)));
            Assert.False(groundQuery.IsPointOnMesh(groundData, new(98f, 5f, 0f), halfExtentY: 1f));
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void UnlandableGroundIsKeptOnlyWhereItCanBeReached()
    {
        var scene   = CreateUnlandableScene();
        var options = new Navex.Core.Build.Abstractions.GroundBuildOptions { ClassifyUnlandableGround = true };
        var data    = new GroundNavBuilder().Build("test-unlandable-reach", scene, options);
        var query   = new GroundSpatialQuery();

        try
        {
            // Same material: the road joins landable ground, the mountain does not.
            Assert.True(query.IsPointOnMesh(data, new(32f, 0f, 0f), 1f));
            Assert.Equal(PathfindStatus.Complete, new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(new(5f, 0f, 0f), new(59f, 0f, 0f))).Status);
            Assert.False(query.IsPointOnMesh(data, new(90f, 12f, 0f), 1f));

            // The marks survive the cache, and a teleport onto the mountain makes it reachable.
            using var stream = new MemoryStream();
            var       codec  = new GroundNavCodec();
            codec.Write(new BinaryWriter(stream), data);
            stream.Position = 0;
            var loaded   = codec.TryReadWithoutVersionCheck(new BinaryReader(stream))!.Data;
            var teleport = new LogicalLinkSet([new(1, new(5f, 0f, 0f), new(90f, 12f, 0f), LogicalLinkKind.Teleport, false, 0f, 0f)]);
            Assert.True(UnlandableGroundMarker.Apply(loaded.Mesh, LogicalLinkSet.Empty) > 0);
            Assert.False(query.IsPointOnMesh(loaded, new(90f, 12f, 0f), 1f));
            Assert.Equal(0, UnlandableGroundMarker.Apply(loaded.Mesh, teleport));
            Assert.True(query.IsPointOnMesh(loaded, new(90f, 12f, 0f), 1f));
            loaded.Release();
        }
        finally
        {
            data.Release();
        }

        // Areas without flight keep every walkable surface.
        var groundOnly = new GroundNavBuilder().Build("test-unlandable-no-flight", scene, new());
        Assert.True(query.IsPointOnMesh(groundOnly, new(90f, 12f, 0f), 1f));
        groundOnly.Release();
    }

    [Fact]
    public void HybridPlannerNeverLandsOnUnlandableGround()
    {
        var scene   = CreateUnlandableScene();
        var options = new Navex.Core.Build.Abstractions.GroundBuildOptions { ClassifyUnlandableGround = true };
        var ground  = new GroundNavBuilder().Build("test-unlandable-landing", scene, options);
        var flight  = new FlightNavBuilder().Build("test-unlandable-landing", scene, new());

        try
        {
            var navData = new NavData("test-unlandable-landing", ground, flight, LogicalLinkSet.Empty);
            var start   = new Vector3(5f, 15f, 0f);

            // The road spans x 20..44; the target is nearer its right end.
            var road = CreateHybridPlanner().Plan(navData, new(start, new(36f, 0f, 0f), true, 0.5f, AllowGroundFallback: false, StartInFlight: true));
            Assert.Equal(PathfindStatus.Complete, road.Status);
            var land = Assert.Single(road.Steps, step => step.Action == NavigationActionKind.Land);
            Assert.True(land.End.X > 44f, $"landed at {land.End:F1}");
            Assert.Equal(NavigationActionKind.Walk, road.Steps[^1].Action);
            Assert.InRange(Vector3.Distance(road.FinalDestination, new(36f, 0f, 0f)), 0f, 0.6f);

            // Starting right above the road must not shortcut into a direct landing either.
            var above = CreateHybridPlanner().Plan(navData, new(new(36f, 2.5f, 0f), new(36f, 0f, 0f), true, 0.5f, AllowGroundFallback: false, StartInFlight: true));
            Assert.All(above.Steps, step => Assert.True(step.Action != NavigationActionKind.Land || step.End.X is < 20f or > 44f));

            var mountain = CreateHybridPlanner().Plan(navData, new(start, new(90f, 12f, 0f), true, 0.5f, AllowGroundFallback: false, StartInFlight: true));
            Assert.DoesNotContain(mountain.Steps, step => step.Action == NavigationActionKind.Land);

            // Landable ground is still landed on directly.
            var meadow = CreateHybridPlanner().Plan(navData, new(start, new(56f, 0f, 0f), true, 0.5f, AllowGroundFallback: false, StartInFlight: true));
            Assert.Equal(NavigationActionKind.Land, meadow.Steps[^1].Action);
        }
        finally
        {
            ground.Release();
        }
    }

    private static BuildScene CreateUnlandableScene()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("meadow-west", CreateQuadMesh(MeshType.Terrain, 0f, 20f, -10f, 10f, 0f, 0x7004UL));
        scene.Meshes.Add("road", CreateQuadMesh(MeshType.Terrain, 20f, 44f, -10f, 10f, 0f, 0x207004UL));
        scene.Meshes.Add("meadow-east", CreateQuadMesh(MeshType.Terrain, 44f, 64f, -10f, 10f, 0f, 0x7004UL));
        scene.Meshes.Add("mountain", CreateQuadMesh(MeshType.Terrain, 80f, 100f, -10f, 10f, 12f, 0x207004UL));
        scene.Meshes.Add("pebble", CreateQuadMesh(MeshType.FileMesh, 84f, 86f, -1f, 1f, 12.05f, 0x7004UL));
        return scene;
    }

    [Fact]
    public void GroundPlannerPushesWaypointsAwayFromObstacleWalls()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -20f, 20f, -20f, 20f, 0f, 0x2000UL));
        scene.Meshes.Add("obstacle", CreateBoxMesh(MeshType.FileMesh, new(-2f, -3f, -2f), new(2f, 3f, 2f), 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-clearance", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var groundQuery   = new GroundSpatialQuery();

            var from = new Vector3(-8f, 0.5f, -1f);
            var to   = new Vector3(8f,  0.5f, -1f);
            var path = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.True(path.Steps.Count >= 2);

            foreach (var step in path.Steps)
                Assert.True(groundQuery.IsPointOnMesh(groundData, step.End));

            var minInteriorDist = float.MaxValue;

            for (var i = 0; i < path.Steps.Count - 1; ++i)
            {
                var p = path.Steps[i].End;
                minInteriorDist = MathF.Min(minInteriorDist, DistanceToBoxXZ(p, -2f, 2f, -2f, 2f));
            }

            Assert.True(minInteriorDist > 0.65f, $"Expected waypoints pushed away from box wall (>0.65m), got {minInteriorDist:F3}m");
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundPlannerOpenGroundDiagonalHasNoDetour()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("large-ground", CreateQuadMesh(MeshType.Terrain, -80f, 80f, -80f, 80f, 0f, 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-diagonal", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var from          = new Vector3(-50f, 0.5f, -20f);
            var to            = new Vector3(50f,  0.5f, 25f);
            var path          = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
            Assert.True(path.Steps.Count <= 5, $"Expected sparse straight path (<=5 steps), got {path.Steps.Count}");

            var totalLength = 0f;

            foreach (var step in path.Steps)
                totalLength += Vector3.Distance(step.Start, step.End);

            var directLength = Vector3.Distance(from, to);
            Assert.True(totalLength <= directLength * 1.02f, $"Expected near-direct length (<={directLength * 1.02f:F2}), got {totalLength:F2}");
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderPreservesSteepWalkableSlope()
    {
        var topY  = 4f * MathF.Tan(53f * (MathF.PI / 180f));
        var scene = new BuildScene();
        scene.Meshes.Add("lower", CreateQuadMesh(MeshType.Terrain, -10f, 0f, -4f, 4f, 0f, 0x2000UL));
        scene.Meshes.Add("ramp", CreateRampMesh(MeshType.Terrain, 0f, 4f, -4f, 4f, 0f, topY, 0x2000UL));
        scene.Meshes.Add("upper", CreateQuadMesh(MeshType.Terrain, 4f, 14f, -4f, 4f, topY, 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-steep-slope", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var from          = new Vector3(-6f, 0.5f, 0f);
            var to            = new Vector3(10f, topY + 0.5f, 0f);
            var path          = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
            Assert.True(path.Steps.Count <= 4, $"Expected sparse path up 53-degree ramp (<=4 steps), got {path.Steps.Count}");

            var totalXZ = 0f;

            foreach (var step in path.Steps)
            {
                var dx = step.End.X - step.Start.X;
                var dz = step.End.Z - step.Start.Z;
                totalXZ += MathF.Sqrt((dx * dx) + (dz * dz));
            }

            Assert.True(totalXZ <= 16.5f, $"Expected near-direct horizontal length (<=16.5m), got {totalXZ:F2}m");
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundPlannerRockyCorridorAvoidsFragmentedZigzag()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -20f, 20f, -20f, 20f, 0f, 0x2000UL));
        scene.Meshes.Add("rock-1", CreateBoxMesh(MeshType.FileMesh, new(-7f, -1f, 1.8f), new(-5f, 2f, 4f), 0x2000UL));
        scene.Meshes.Add("rock-2", CreateBoxMesh(MeshType.FileMesh, new(-1f, -1f, -4f), new(1f, 2f, -1.8f), 0x2000UL));
        scene.Meshes.Add("rock-3", CreateBoxMesh(MeshType.FileMesh, new(5f, -1f, 1.8f), new(7f, 2f, 4f), 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-rocky-corridor", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var groundQuery   = new GroundSpatialQuery();
            var from          = new Vector3(-14f, 0.5f, 0f);
            var to            = new Vector3(14f, 0.5f, 0f);
            var path          = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
            Assert.True(path.Steps.Count <= 4, $"Expected smooth corridor path (<=4 steps), got {path.Steps.Count}");

            var totalLength = 0f;

            foreach (var step in path.Steps)
            {
                Assert.True(groundQuery.IsPointOnMesh(groundData, step.End));
                totalLength += Vector3.Distance(step.Start, step.End);
            }

            Assert.True(totalLength <= 28f * 1.05f, $"Expected near-direct corridor length (<={28f * 1.05f:F2}m), got {totalLength:F2}m");
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundPlannerSimplificationDoesNotClipProtrudingCorner()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -20f, 20f, -20f, 20f, 0f, 0x2000UL));
        scene.Meshes.Add("protrusion", CreateBoxMesh(MeshType.FileMesh, new(-0.6f, -1f, 0.2f), new(0.6f, 2f, 4f), 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-protrusion", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var groundQuery   = new GroundSpatialQuery();
            var from          = new Vector3(-10f, 0.5f, 0.8f);
            var to            = new Vector3(10f,  0.5f, 0.8f);
            var path          = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.True(path.Steps.Count >= 2);

            var minDistToBox = float.MaxValue;

            foreach (var step in path.Steps)
            {
                Assert.True(groundQuery.IsPointOnMesh(groundData, step.End));

                var segLen = Vector3.Distance(step.Start, step.End);
                var count  = Math.Max(1, (int)MathF.Ceiling(segLen / 0.5f));

                for (var i = 0; i <= count; ++i)
                {
                    var sample = Vector3.Lerp(step.Start, step.End, (float)i / count);
                    minDistToBox = MathF.Min(minDistToBox, DistanceToBoxXZ(sample, -0.6f, 0.6f, 0.2f, 4f));
                }
            }

            Assert.True(minDistToBox > 0.65f, $"Expected simplified path to stay clear of protruding corner (>0.65m), got {minDistToBox:F3}m");
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundRasterizerDoesNotLeakWalkableAreaOntoHigherUnwalkableWall()
    {
        var groundQuery = new GroundSpatialQuery();

        // 1. 高墙/天花板 (Y = 2.5m > CHARACTER_HEIGHT)：不应泄漏可行走标记到墙面，地面仍可行走
        // 顺序 1：先光栅化地面再光栅化墙体
        var floorFirst = new BuildScene();
        floorFirst.Meshes.Add("floor", CreateQuadMesh(MeshType.Terrain, -4f, 4f, -4f, 4f, 0f, 0x2000UL));
        floorFirst.Meshes.Add("wall", CreateQuadMesh(MeshType.FileMesh, -4f, 4f, -4f, 4f, 2.5f, 0x202411UL));

        var floorFirstData = new GroundNavBuilder().Build("test-wall-order-1", floorFirst, new());

        try
        {
            Assert.False(groundQuery.IsPointOnMesh(floorFirstData, new(0f, 2.5f, 0f), halfExtentY: 0.5f));
            Assert.True(groundQuery.IsPointOnMesh(floorFirstData, new(0f, 0f, 0f), halfExtentY: 0.5f));
        }
        finally
        {
            floorFirstData.Release();
        }

        // 顺序 2：先光栅化墙体再光栅化地面
        var wallFirst = new BuildScene();
        wallFirst.Meshes.Add("wall", CreateQuadMesh(MeshType.FileMesh, -4f, 4f, -4f, 4f, 2.5f, 0x202411UL));
        wallFirst.Meshes.Add("floor", CreateQuadMesh(MeshType.Terrain, -4f, 4f, -4f, 4f, 0f, 0x2000UL));

        var wallFirstData = new GroundNavBuilder().Build("test-wall-order-2", wallFirst, new());

        try
        {
            Assert.False(groundQuery.IsPointOnMesh(wallFirstData, new(0f, 2.5f, 0f), halfExtentY: 0.5f));
            Assert.True(groundQuery.IsPointOnMesh(wallFirstData, new(0f, 0f, 0f), halfExtentY: 0.5f));
        }
        finally
        {
            wallFirstData.Release();
        }

        // 2. 低障碍 (Y = 0.8m > MAX_CLIMB_HEIGHT 且 < CHARACTER_HEIGHT)：触发 span 合并，两种顺序都不应泄漏 Ground 到顶部
        var lowFloorFirst = new BuildScene();
        lowFloorFirst.Meshes.Add("floor", CreateQuadMesh(MeshType.Terrain, -4f, 4f, -4f, 4f, 0f, 0x2000UL));
        lowFloorFirst.Meshes.Add("low-wall", CreateQuadMesh(MeshType.FileMesh, -4f, 4f, -4f, 4f, 0.8f, 0x202411UL));

        var lowFloorFirstData = new GroundNavBuilder().Build("test-low-wall-order-1", lowFloorFirst, new());

        try
        {
            Assert.False(groundQuery.IsPointOnMesh(lowFloorFirstData, new(0f, 0.8f, 0f), halfExtentY: 1.5f));
        }
        finally
        {
            lowFloorFirstData.Release();
        }

        var lowWallFirst = new BuildScene();
        lowWallFirst.Meshes.Add("low-wall", CreateQuadMesh(MeshType.FileMesh, -4f, 4f, -4f, 4f, 0.8f, 0x202411UL));
        lowWallFirst.Meshes.Add("floor", CreateQuadMesh(MeshType.Terrain, -4f, 4f, -4f, 4f, 0f, 0x2000UL));

        var lowWallFirstData = new GroundNavBuilder().Build("test-low-wall-order-2", lowWallFirst, new());

        try
        {
            Assert.False(groundQuery.IsPointOnMesh(lowWallFirstData, new(0f, 0.8f, 0f), halfExtentY: 1.5f));
        }
        finally
        {
            lowWallFirstData.Release();
        }
    }

    [Fact]
    public void GroundRasterizerMergesSubCharacterHeightSliverGaps()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -10f, 10f, -6f, 6f, 0f, 0x2000UL));
        scene.Meshes.Add("sliver", CreateDownwardQuadMesh(MeshType.FileMesh, -1f, 1f, -4f, 4f, 0.3f, 0x2000UL));
        scene.Meshes.Add("cap", CreateQuadMesh(MeshType.FileMesh, -1f, 1f, -4f, 4f, 0.45f, 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-sliver-merge", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var from          = new Vector3(-6f, 0.5f, 0f);
            var to            = new Vector3(6f,  0.5f, 0f);
            var path          = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);

            var totalLength = 0f;

            foreach (var step in path.Steps)
                totalLength += Vector3.Distance(step.Start, step.End);

            Assert.True(totalLength <= 13.0f, $"Expected straight traversal across merged sliver gap (<=13.0m), got {totalLength:F2}m");
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundPlannerStraightensLongGentleHillWithoutTileBoundaryDetour()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("hill", CreateRollingHillMesh(MeshType.Terrain, -70f, 70f, -12f, 12f, 1.4f, 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-gentle-hill", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var from          = new Vector3(-60f, 0.5f, 0f);
            var to            = new Vector3(60f,  0.5f, 0f);
            var path          = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Single(path.Steps);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderKeepsRotatedNarrowDoorwayConnected()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("floor", CreateQuadMesh(MeshType.Terrain, -10f, 10f, -10f, 10f, 0f, 0x2000UL));

        var rot = Matrix4x4.CreateRotationY(0.26f);
        var xform = new Matrix4x3
        (
            new(rot.M11, rot.M12, rot.M13),
            new(rot.M21, rot.M22, rot.M23),
            new(rot.M31, rot.M32, rot.M33),
            new(rot.M41, rot.M42, rot.M43)
        );

        var leftJamb = CreateBoxMesh(MeshType.FileMesh, new(-0.2f, 0f, -4.0f), new(0.2f, 3.5f, -0.861f), 0x2000UL);
        leftJamb.Instances.Clear();
        leftJamb.Instances.Add(new(6, xform, leftJamb.LocalBounds, 0x2000UL, PrimitiveFlags.None, PrimitiveFlags.None));
        scene.Meshes.Add("left-jamb", leftJamb);

        var rightJamb = CreateBoxMesh(MeshType.FileMesh, new(-0.2f, 0f, 0.847f), new(0.2f, 3.5f, 4.0f), 0x2000UL);
        rightJamb.Instances.Clear();
        rightJamb.Instances.Add(new(7, xform, rightJamb.LocalBounds, 0x2000UL, PrimitiveFlags.None, PrimitiveFlags.None));
        scene.Meshes.Add("right-jamb", rightJamb);

        var groundData = new GroundNavBuilder().Build("test-rotated-doorway", scene, new());

        try
        {
            var groundQuery   = new GroundSpatialQuery();
            var groundPlanner = new GroundPlanner();
            var from          = new Vector3(-3f, 0.5f, 0.8f);
            var to            = new Vector3(3f,  0.5f, -0.8f);

            Assert.True(groundQuery.IsConnected(groundData, from, to));

            var path = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Theory]
    [InlineData(1.45f, true)]
    [InlineData(0.95f, false)]
    public void SlantedPassageOpensOnlyWhereTheCollisionSphereFits
    (
        float width,
        bool  passable
    )
    {
        const float YAW = 0.6f;

        var scene = new BuildScene();
        scene.Meshes.Add("floor", CreateRotatedBox(new(-8f, -1f, -0.1f), new(8f, 0f, width + 0.1f), YAW));
        scene.Meshes.Add("wall-left", CreateRotatedBox(new(-8f, -1f, -0.3f), new(8f, 4f, 0f), YAW));
        scene.Meshes.Add("wall-right", CreateRotatedBox(new(-8f, -1f, width), new(8f, 4f, width + 0.3f), YAW));

        var data = new GroundNavBuilder().Build("test-slanted-passage", scene, new() { GenerateDropDownLinks = false, GenerateUpwardJumpLinks = false });

        try
        {
            var path = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(Along(-6f), Along(6f)));
            Assert.Equal(passable, path.Status == PathfindStatus.Complete);
        }
        finally
        {
            data.Release();
        }

        Vector3 Along(float x) =>
            Vector3.Transform(new(x, 0f, width * 0.5f), Matrix4x4.CreateRotationY(YAW));
    }

    [Theory]
    [InlineData(1.8f)]
    [InlineData(2.1f)]
    public void DropLinksCoverShortBorderEdges
    (
        float width
    )
    {
        // The only way off this beam is its narrow end.
        var scene = new BuildScene();
        scene.Meshes.Add("beam", CreateBoxMesh(MeshType.FileMesh, new(2f, -12f, 0f), new(10f, 4f, width), 0x7005UL));
        scene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, -6f), new(20f, 0f, 6f), 0x7005UL));

        var data = new GroundNavBuilder().Build("test-beam-drop", scene, new() { GenerateDropDownLinks = true, GenerateUpwardJumpLinks = false });

        try
        {
            var path = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(new(5f, 4f, width * 0.5f), new(16f, 0f, width * 0.5f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
        }
        finally
        {
            data.Release();
        }
    }

    private static Mesh CreateRotatedBox
    (
        Vector3 min,
        Vector3 max,
        float   yaw
    )
    {
        var rot  = Matrix4x4.CreateRotationY(yaw);
        var mesh = CreateBoxMesh(MeshType.FileMesh, min, max, 0x2000UL);
        var xform = new Matrix4x3
        (
            new(rot.M11, rot.M12, rot.M13),
            new(rot.M21, rot.M22, rot.M23),
            new(rot.M31, rot.M32, rot.M33),
            new(rot.M41, rot.M42, rot.M43)
        );
        mesh.Instances.Clear();
        mesh.Instances.Add(new(1, xform, mesh.LocalBounds, 0x2000UL, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(-24.28f)]
    public void GroundNavBuilderBlocksBeveledHandrailSideClimb
    (
        float baseY
    )
    {
        var scene = new BuildScene();
        scene.Meshes.Add("right-ground", CreateQuadMesh(MeshType.Terrain, 0.5f, 8f, -8f, 8f, baseY, 0x2000UL));
        scene.Meshes.Add("left-ground", CreateQuadMesh(MeshType.Terrain, -8f, -0.5f, -8f, 8f, baseY - 1.5f, 0x2000UL));

        const ulong mat = 0x2000UL;
        var flags = CollisionMaterial.GetFlags(mat);
        var part = new MeshPart
        {
            Vertices =
            [
                // Left vertical wall (-0.5, -1.5..0.49)
                new(-0.50f, baseY - 1.50f, -6f), // 0
                new(-0.50f, baseY + 0.49f, -6f), // 1
                new(-0.50f, baseY + 0.49f,  6f), // 2
                new(-0.50f, baseY - 1.50f,  6f), // 3
                // Chamfered top profile vertices
                new(-0.35f, baseY + 0.58f, -6f), // 4
                new(-0.35f, baseY + 0.58f,  6f), // 5
                new( 0.35f, baseY + 0.58f, -6f), // 6
                new( 0.35f, baseY + 0.58f,  6f), // 7
                new( 0.50f, baseY + 0.49f, -6f), // 8
                new( 0.50f, baseY + 0.49f,  6f), // 9
                // Right vertical wall bottom (0.5, 0)
                new( 0.50f, baseY + 0.00f, -6f), // 10
                new( 0.50f, baseY + 0.00f,  6f)  // 11
            ],
            Primitives =
            [
                // Left vertical wall
                new(0, 1, 2, flags, mat),
                new(0, 2, 3, flags, mat),
                // Left 45-deg chamfer (upward normal)
                new(1, 5, 4, flags, mat),
                new(1, 2, 5, flags, mat),
                // Flat top (upward normal)
                new(4, 7, 6, flags, mat),
                new(4, 5, 7, flags, mat),
                // Right 45-deg chamfer (upward normal)
                new(6, 9, 8, flags, mat),
                new(6, 7, 9, flags, mat),
                // Right vertical wall
                new(8, 9, 11, flags, mat),
                new(8, 11, 10, flags, mat)
            ],
            LocalBounds = new(new(-0.5f, baseY - 1.5f, -6f), new(0.5f, baseY + 0.58f, 6f))
        };
        var handrail = new Mesh
        {
            MeshType    = MeshType.FileMesh,
            LocalBounds = part.LocalBounds
        };
        handrail.Parts.Add(part);
        handrail.Instances.Add(new(8, Matrix4x3.Identity, part.LocalBounds, mat, PrimitiveFlags.None, PrimitiveFlags.None));
        scene.Meshes.Add("beveled-handrail", handrail);

        var groundData = new GroundNavBuilder().Build("test-beveled-handrail", scene, new());

        try
        {
            var groundQuery = new GroundSpatialQuery();
            Assert.False(groundQuery.IsPointOnMesh(groundData, new(0f, baseY + 0.58f, 0f), halfExtentY: 0.25f));
            Assert.True(groundQuery.IsPointOnMesh(groundData, new(3f, baseY, 0f), halfExtentY: 0.5f));
        }
        finally
        {
            groundData.Release();
        }
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(-30.77f)]
    public void GroundNavBuilderKeepsHalfMeterFlatStepConnected
    (
        float upperY
    )
    {
        var scene = new BuildScene();
        scene.Meshes.Add("upper-platform", CreateBoxMesh(MeshType.FileMesh, new(-8f, upperY - 1.13f, -4f), new(0f, upperY, 4f), 0x7005UL));
        scene.Meshes.Add("lower-landing",  CreateBoxMesh(MeshType.FileMesh, new(-1.5f, upperY - 1.51f, -4f), new(8f, upperY - 0.50f, 4f), 0x7005UL));

        var groundData = new GroundNavBuilder().Build("test-half-meter-step", scene, new());

        try
        {
            var groundQuery   = new GroundSpatialQuery();
            var groundPlanner = new GroundPlanner();
            var from          = new Vector3(-3f, upperY + 0.2f, 0f);
            var to            = new Vector3(3f, upperY - 0.3f, 0f);

            Assert.True(groundQuery.IsConnected(groundData, from, to));

            var path = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderKeepsRampIntoHalfMeterStepConnected()
    {
        const ulong mat   = 0x7005UL;
        var         flags = CollisionMaterial.GetFlags(mat);
        var         scene = new BuildScene();

        var rampPart = new MeshPart
        {
            Vertices =
            [
                new(-706.70f, -49.07f, -239.94f),
                new(-698.69f, -49.07f, -239.94f),
                new(-698.69f, -45.27f, -232.57f),
                new(-706.70f, -45.27f, -232.57f)
            ],
            Primitives =
            [
                new(0, 2, 1, flags, mat),
                new(0, 3, 2, flags, mat)
            ],
            LocalBounds = new(new(-706.70f, -49.07f, -239.94f), new(-698.69f, -45.27f, -232.57f))
        };
        var ramp = new Mesh
        {
            MeshType    = MeshType.FileMesh,
            LocalBounds = rampPart.LocalBounds
        };
        ramp.Parts.Add(rampPart);
        ramp.Instances.Add(new(9, Matrix4x3.Identity, rampPart.LocalBounds, mat, PrimitiveFlags.None, PrimitiveFlags.None));
        scene.Meshes.Add("a2f1-ramp", ramp);
        scene.Meshes.Add("a2f1-landing", CreateQuadMesh(MeshType.FileMesh, -706.70f, -698.69f, -232.57f, -230.29f, -45.27f, mat));
        scene.Meshes.Add("a2f1-upper", CreateBoxMesh(MeshType.FileMesh, new(-708.74f, -45.90f, -232.26f), new(-698.69f, -44.77f, -224.44f), mat));

        var groundData = new GroundNavBuilder().Build("test-a2f1-ramp-step", scene, new());

        try
        {
            var groundQuery   = new GroundSpatialQuery();
            var groundPlanner = new GroundPlanner();

            Assert.True(groundQuery.IsPointOnMesh(groundData, new(-701.44f, -45.27f, -232.75f), halfExtentY: 0.5f));
            Assert.True(groundQuery.IsConnected(groundData, new(-703.0f, -45.6f, -233.5f), new(-705.0f, -45.6f, -233.5f)));

            var path = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(new(-701.44f, -45.66f, -233.32f), new(-701.44f, -44.77f, -230.0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);

            var totalXZ = 0f;

            foreach (var step in path.Steps)
            {
                var dx = step.End.X - step.Start.X;
                var dz = step.End.Z - step.Start.Z;
                totalXZ += MathF.Sqrt((dx * dx) + (dz * dz));
            }

            Assert.True(totalXZ <= 3.8f, $"Expected near-direct path up ramp into 0.50m step (<=3.8m), got {totalXZ:F2}m");
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderKeepsStairBaseWithVerticalRiserConnected()
    {
        var opts = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = false
        };

        // P1 pattern (e3f1_a1_stir8.pcb on flat terrain): +0.36m step + vertical front riser wall into 25.7-degree ramp
        var scene1 = new BuildScene();
        scene1.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, 64f, 76f, -604f, -597f, 2.10f, 0x7007UL));
        scene1.Meshes.Add("riser",  CreateBoxMesh(MeshType.FileMesh, new(71.36f, 0.0f, -602.34f), new(71.41f, 2.46f, -598.96f), 0x2005UL));
        scene1.Meshes.Add("ramp",   CreateRampMesh(MeshType.FileMesh, 68.18f, 71.41f, -602.34f, -598.96f, 4.01f, 2.46f, 0x7005UL));
        scene1.Meshes.Add("top",    CreateQuadMesh(MeshType.FileMesh, 66.5f, 68.18f, -602.34f, -598.96f, 4.01f, 0x7005UL));

        var data1 = new GroundNavBuilder().Build("test-stir8-p1", scene1, opts);

        try
        {
            var query = new GroundSpatialQuery();
            Assert.True(query.IsConnected(data1, new(73.0f, 2.1f, -600.65f), new(67.5f, 4.01f, -600.65f)));
        }
        finally
        {
            data1.Release();
        }

        // P2 pattern (e3f1_a1_stir8.pcb on gently sloped terrain): +0.41m step + vertical front riser wall into 25.7-degree ramp
        var scene2 = new BuildScene();
        scene2.Meshes.Add("ground", CreateRampZMesh(MeshType.Terrain, 44f, 52f, -600f, -590f, 3.46f, 1.52f, 0x7007UL));
        scene2.Meshes.Add("riser",  CreateBoxMesh(MeshType.FileMesh, new(46.21f, 0.0f, -593.89f), new(49.59f, 2.66f, -593.84f), 0x2005UL));
        scene2.Meshes.Add("ramp",   CreateRampZMesh(MeshType.FileMesh, 46.21f, 49.59f, -597.07f, -593.84f, 4.21f, 2.66f, 0x7005UL));
        scene2.Meshes.Add("top",    CreateQuadMesh(MeshType.FileMesh, 46.21f, 49.59f, -598.6f, -597.07f, 4.21f, 0x7005UL));

        var data2 = new GroundNavBuilder().Build("test-stir8-p2", scene2, opts);

        try
        {
            var query = new GroundSpatialQuery();
            Assert.True(query.IsConnected(data2, new(47.9f, 2.0f, -592.0f), new(47.9f, 4.21f, -597.8f)));
        }
        finally
        {
            data2.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderKeepsBeveledCurbAboveBuriedSteepSkirtConnected()
    {
        const ulong curbMat = 0x7006UL;
        var         flags   = CollisionMaterial.GetFlags(curbMat);
        var         scene   = new BuildScene();

        scene.Meshes.Add("terrain", CreateQuadMesh(MeshType.Terrain, -72f, -52f, 144f, 164f, 305.566f, 0x7001UL));
        scene.Meshes.Add("courtyard", CreateQuadMesh(MeshType.FileMesh, -72f, -52f, 144f, 164f, 305.935f, 0x7004UL));

        var curbPart = new MeshPart
        {
            Vertices =
            [
                new(-95.07f, 301.057f, 100.71f), // 0
                new(-62.39f, 306.007f, 151.29f), // 1
                new(-90.52f, 306.007f, 102.61f), // 2
                new(-89.85f, 306.570f, 102.89f), // 3
                new(-65.26f, 301.057f, 152.29f), // 4
                new(-61.96f, 306.570f, 151.14f), // 5
                new(-66.42f, 306.570f, 118.40f), // 6
                new(-35.88f, 306.570f, 171.24f), // 7
                new(-34.25f, 306.007f, 199.96f), // 8
                new(-34.08f, 306.570f, 199.38f), // 9
                new(-35.45f, 301.057f, 203.87f)  // 10
            ],
            Primitives =
            [
                // 58.9-deg buried steep skirt
                new(0, 1, 2, flags, curbMat),
                new(4, 1, 0, flags, curbMat),
                new(1, 4, 8, flags, curbMat),
                new(8, 4, 10, flags, curbMat),
                // 51.8-deg walkable bevel
                new(1, 3, 2, flags, curbMat),
                new(5, 3, 1, flags, curbMat),
                new(1, 9, 5, flags, curbMat),
                new(8, 9, 1, flags, curbMat),
                // Flat upper platform
                new(5, 6, 3, flags, curbMat),
                new(7, 6, 5, flags, curbMat),
                new(7, 5, 9, flags, curbMat)
            ],
            LocalBounds = new(new(-95.07f, 301.057f, 100.71f), new(-34.08f, 306.570f, 203.87f))
        };
        var curb = new Mesh
        {
            MeshType    = MeshType.FileMesh,
            LocalBounds = curbPart.LocalBounds
        };
        curb.Parts.Add(curbPart);
        curb.Instances.Add(new(10, Matrix4x3.Identity, curbPart.LocalBounds, curbMat, PrimitiveFlags.None, PrimitiveFlags.None));
        scene.Meshes.Add("g3f2-curb", curb);

        var opts = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = false
        };
        var data = new GroundNavBuilder().Build("test-g3f2-beveled-curb", scene, opts);

        try
        {
            var query   = new GroundSpatialQuery();
            var planner = new GroundPlanner();
            var from    = new Vector3(-62.23f, 305.93f, 154.27f);
            var to      = new Vector3(-58.0f, 306.57f, 151.5f);

            Assert.True(query.IsConnected(data, from, to));

            var path = planner.Plan(data, LogicalLinkSet.Empty, new(from, to));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);

            var totalXZ = 0f;

            foreach (var step in path.Steps)
            {
                var dx = step.End.X - step.Start.X;
                var dz = step.End.Z - step.Start.Z;
                totalXZ += MathF.Sqrt((dx * dx) + (dz * dz));
            }

            Assert.True(totalXZ <= 7.0f, $"Expected direct path across beveled curb (<=7.0m), got {totalXZ:F2}m");
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderBlocksStandaloneLowSteepRimPromotion()
    {
        const ulong mat   = 0x7006UL;
        var         flags = CollisionMaterial.GetFlags(mat);
        var         opts = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = false
        };

        // 1. Low protruding 70-deg steep ridge (+0.40m <= MAX_CLIMB_HEIGHT) with no walkable top platform
        //    (reproducing protruding low barrel rims / broken well lips such as x6f1_a1_bar05.pcb).
        var lowRimScene = new BuildScene();
        lowRimScene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -8f, 8f, -8f, 8f, 0f, mat));
        lowRimScene.Meshes.Add("low-steep-rim", CreateSteepRidgeMesh(-0.15f, 0.15f, -4f, 4f, 0f, 0.40f, mat, flags));

        var lowRimData = new GroundNavBuilder().Build("test-low-steep-rim", lowRimScene, opts);

        try
        {
            var query   = new GroundSpatialQuery();
            var planner = new GroundPlanner();

            Assert.False(query.IsPointOnMesh(lowRimData, new(0f, 0.40f, 0f), halfExtentY: 0.6f));

            var path = planner.Plan(lowRimData, LogicalLinkSet.Empty, new(new(-3f, 0.2f, 0f), new(3f, 0.2f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, step => MathF.Abs(step.End.Z) >= 3.8f);
        }
        finally
        {
            lowRimData.Release();
        }

        // 2. Multi-cell 63.4-deg steep ridge (+0.00m -> +0.85m -> +0.00m over 0.85m width) must not chain-promote
        //    adjacent WALL_ABOVE_GROUND_AREA cells upward or leave a walkable pocket on the steep flanks.
        var chainedRimScene = new BuildScene();
        chainedRimScene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -8f, 8f, -8f, 8f, 0f, mat));
        chainedRimScene.Meshes.Add("chained-steep-rim", CreateSteepRidgeMesh(-0.42f, 0.42f, -4f, 4f, 0f, 0.85f, mat, flags));

        var chainedRimData = new GroundNavBuilder().Build("test-chained-steep-rim", chainedRimScene, opts);

        try
        {
            var query   = new GroundSpatialQuery();
            var planner = new GroundPlanner();

            Assert.False(query.IsPointOnMesh(chainedRimData, new(0f,    0.5f, 0f), halfExtentY: 0.8f));
            Assert.False(query.IsPointOnMesh(chainedRimData, new(0.25f, 0.4f, 0f), halfExtentY: 0.8f));
            Assert.False(query.IsPointOnMesh(chainedRimData, new(-0.25f, 0.4f, 0f), halfExtentY: 0.8f));

            var path = planner.Plan(chainedRimData, LogicalLinkSet.Empty, new(new(-3f, 0.2f, 0f), new(3f, 0.2f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, step => MathF.Abs(step.End.Z) >= 3.8f);
        }
        finally
        {
            chainedRimData.Release();
        }

        static Mesh CreateSteepRidgeMesh(float minX, float maxX, float minZ, float maxZ, float baseY, float crestY, ulong material, PrimitiveFlags primFlags)
        {
            var midX = (minX + maxX) * 0.5f;
            var part = new MeshPart
            {
                Vertices =
                [
                    new(minX, baseY,  minZ), // 0
                    new(minX, baseY,  maxZ), // 1
                    new(midX, crestY, minZ), // 2
                    new(midX, crestY, maxZ), // 3
                    new(maxX, baseY,  minZ), // 4
                    new(maxX, baseY,  maxZ)  // 5
                ],
                Primitives =
                [
                    // Left steep face (+Y/+X-tilted outward normal: (-X, +Y))
                    new(0, 1, 3, primFlags, material),
                    new(0, 3, 2, primFlags, material),
                    // Right steep face (+X, +Y outward normal)
                    new(2, 3, 5, primFlags, material),
                    new(2, 5, 4, primFlags, material)
                ],
                LocalBounds = new(new(minX, baseY, minZ), new(maxX, crestY, maxZ))
            };
            var mesh = new Mesh
            {
                MeshType    = MeshType.FileMesh,
                LocalBounds = part.LocalBounds
            };
            mesh.Parts.Add(part);
            mesh.Instances.Add(new(11, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
            return mesh;
        }
    }

    [Fact]
    public void GroundNavBuilderKeepsNarrowWalkableRampBetweenLowRisingBanksConnected()
    {
        const ulong mat   = 0x7004UL;
        var         flags = CollisionMaterial.GetFlags(mat);
        var         opts = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = false
        };

        // 1. Narrow 0.75m-wide 40-deg walkable chute climbing +3.4m (X: 0..4), flanked by 58-deg rising rock banks
        //    that slope gently outward (+0.25m..+0.60m, clearing the character's 0.50m collision sphere centered at +1.01m),
        //    reproducing the Shaaloani rocky mesa SE chute.
        var chuteScene = new BuildScene();
        chuteScene.Meshes.Add("lower", CreateQuadMesh(MeshType.Terrain, -6f, 0f, -4f, 4f, 0f, mat));
        chuteScene.Meshes.Add("upper", CreateQuadMesh(MeshType.Terrain, 4f, 10f, -4f, 4f, 3.36f, mat));
        chuteScene.Meshes.Add("chute", CreateChuteWithBanksMesh(0f, 4f, 0f, 3.36f, halfWidth: 0.38f, bankWidth: 0.75f, bankRise: 1.05f, mat, flags));

        var chuteData = new GroundNavBuilder().Build("test-narrow-chute-soft-banks", chuteScene, opts);

        try
        {
            var path = new GroundPlanner().Plan(chuteData, LogicalLinkSet.Empty, new(new(-3f, 0.2f, 0f), new(7f, 3.56f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
        }
        finally
        {
            chuteData.Release();
        }

        // 2. Narrow 0.50m-wide walkable rock cut flanked by 2-cell (0.50m) ~62-deg rock risers (+0.95m)
        //    terminating onto wide walkable upper terraces (reproducing the Shaaloani rocky mesa West Slope pinch,
        //    where step 1 stays within walkableClimb, step 2 exceeds 0.75m bottom clearance, and step 3..4 form an
        //    interior walkable plateau while the 0.50m collision sphere remains clear).
        var terraceBankScene = new BuildScene();
        terraceBankScene.Meshes.Add("lower", CreateQuadMesh(MeshType.Terrain, -6f, 0f, -4f, 4f, 0f, mat));
        terraceBankScene.Meshes.Add("upper", CreateQuadMesh(MeshType.Terrain, 4f, 10f, -4f, 4f, 0f, mat));
        terraceBankScene.Meshes.Add("chute", CreateChuteWithTerraceBanksMesh(0f, 4f, 0f, 0f, halfWidth: 0.25f, bankWidth: 0.50f, bankRise: 0.95f, terraceWidth: 2.00f, mat, flags));

        var terraceBankData = new GroundNavBuilder().Build("test-narrow-chute-terrace-banks", terraceBankScene, opts);

        try
        {
            var path = new GroundPlanner().Plan(terraceBankData, LogicalLinkSet.Empty, new(new(-3f, 0.2f, 0f), new(7f, 0.2f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
            Assert.All(path.Steps, step => Assert.True(MathF.Abs(step.End.Z) < 0.6f, $"Expected direct path through rock cut, got Z={step.End.Z:F2}"));
        }
        finally
        {
            terraceBankData.Release();
        }

        // 3. Same 0.75m-wide ramp flanked by tall vertical walls (width 0.75m < 1.00m sphere diameter) must stay blocked.
        var walledScene = new BuildScene();
        walledScene.Meshes.Add("lower", CreateQuadMesh(MeshType.Terrain, -6f, 0f, -4f, 4f, 0f, mat));
        walledScene.Meshes.Add("upper", CreateQuadMesh(MeshType.Terrain, 4f, 10f, -4f, 4f, 3.36f, mat));
        walledScene.Meshes.Add("ramp", CreateRampMesh(MeshType.Terrain, 0f, 4f, -0.38f, 0.38f, 0f, 3.36f, mat));
        walledScene.Meshes.Add("wall-n", CreateBoxMesh(MeshType.FileMesh, new(0f, -0.5f, -3f), new(4f, 6f, -0.38f), mat));
        walledScene.Meshes.Add("wall-s", CreateBoxMesh(MeshType.FileMesh, new(0f, -0.5f, 0.38f), new(4f, 6f, 3f), mat));

        var walledData = new GroundNavBuilder().Build("test-narrow-chute-tall-walls", walledScene, opts);

        try
        {
            var path = new GroundPlanner().Plan(walledData, LogicalLinkSet.Empty, new(new(-3f, 0.2f, 0f), new(7f, 3.56f, 0f)));
            Assert.NotEqual(PathfindStatus.Complete, path.Status);
        }
        finally
        {
            walledData.Release();
        }

        static Mesh CreateChuteWithBanksMesh(float x0, float x1, float y0, float y1, float halfWidth, float bankWidth, float bankRise, ulong material, PrimitiveFlags primFlags)
        {
            var zOut = halfWidth + bankWidth;
            var part = new MeshPart
            {
                Vertices =
                [
                    // Chute floor (40-deg walkable)
                    new(x0, y0, -halfWidth), // 0
                    new(x1, y1, -halfWidth), // 1
                    new(x1, y1,  halfWidth), // 2
                    new(x0, y0,  halfWidth), // 3
                    // North rising bank (~58-deg)
                    new(x0, y0 + bankRise, -zOut), // 4
                    new(x1, y1 + bankRise, -zOut), // 5
                    // South rising bank (~58-deg)
                    new(x0, y0 + bankRise,  zOut), // 6
                    new(x1, y1 + bankRise,  zOut)  // 7
                ],
                Primitives =
                [
                    // Chute walkable quad (+Y normal)
                    new(0, 2, 1, primFlags, material),
                    new(0, 3, 2, primFlags, material),
                    // North bank sloping up toward -Z (+Z, +Y normal)
                    new(4, 1, 5, primFlags, material),
                    new(4, 0, 1, primFlags, material),
                    // South bank sloping up toward +Z (-Z, +Y normal)
                    new(3, 7, 2, primFlags, material),
                    new(3, 6, 7, primFlags, material)
                ],
                LocalBounds = new(new(x0, y0, -zOut), new(x1, y1 + bankRise, zOut))
            };
            var mesh = new Mesh
            {
                MeshType    = MeshType.Terrain,
                LocalBounds = part.LocalBounds
            };
            mesh.Parts.Add(part);
            mesh.Instances.Add(new(12, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
            return mesh;
        }

        static Mesh CreateChuteWithTerraceBanksMesh(float x0, float x1, float y0, float y1, float halfWidth, float bankWidth, float bankRise, float terraceWidth, ulong material, PrimitiveFlags primFlags)
        {
            var zBank    = halfWidth + bankWidth;
            var zTerrace = zBank + terraceWidth;
            var tx0      = x0 - 1f;
            var tx1      = x1 + 1f;
            var part = new MeshPart
            {
                Vertices =
                [
                    // Chute floor
                    new(x0, y0, -halfWidth), // 0
                    new(x1, y1, -halfWidth), // 1
                    new(x1, y1,  halfWidth), // 2
                    new(x0, y0,  halfWidth), // 3
                    // North 2-cell steep bank (~62-deg) + extended wide walkable terrace
                    new(x0,  y0 + bankRise, -zBank),    // 4
                    new(x1,  y1 + bankRise, -zBank),    // 5
                    new(tx0, y0 + bankRise, -zBank),    // 6
                    new(tx1, y1 + bankRise, -zBank),    // 7
                    new(tx0, y0 + bankRise, -zTerrace), // 8
                    new(tx1, y1 + bankRise, -zTerrace), // 9
                    // South 2-cell steep bank (~62-deg) + extended wide walkable terrace
                    new(x0,  y0 + bankRise,  zBank),    // 10
                    new(x1,  y1 + bankRise,  zBank),    // 11
                    new(tx0, y0 + bankRise,  zBank),    // 12
                    new(tx1, y1 + bankRise,  zBank),    // 13
                    new(tx0, y0 + bankRise,  zTerrace), // 14
                    new(tx1, y1 + bankRise,  zTerrace)  // 15
                ],
                Primitives =
                [
                    // Chute walkable quad (+Y normal)
                    new(0, 2, 1, primFlags, material),
                    new(0, 3, 2, primFlags, material),
                    // North bank + terrace (+Y normal)
                    new(4, 1, 5, primFlags, material),
                    new(4, 0, 1, primFlags, material),
                    new(8, 7, 9, primFlags, material),
                    new(8, 6, 7, primFlags, material),
                    // South bank + terrace (+Y normal)
                    new(3, 11, 2, primFlags, material),
                    new(3, 10, 11, primFlags, material),
                    new(12, 15, 13, primFlags, material),
                    new(12, 14, 15, primFlags, material)
                ],
                LocalBounds = new(new(tx0, y0, -zTerrace), new(tx1, y1 + bankRise, zTerrace))
            };
            var mesh = new Mesh
            {
                MeshType    = MeshType.Terrain,
                LocalBounds = part.LocalBounds
            };
            mesh.Parts.Add(part);
            mesh.Instances.Add(new(13, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
            return mesh;
        }
    }

    [Fact]
    public void GroundNavBuilderGeneratesSafeDropDownShortcutLink()
    {
        var options = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = true,
            GenerateUpwardJumpLinks = false
        };

        var safeScene = new BuildScene();
        safeScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(10f, 4f, 14f), 0x7005UL));
        safeScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, 0f, 14f), 0x7005UL));

        var safeData = new GroundNavBuilder().Build("test-safe-drop", safeScene, options);

        try
        {
            Assert.True(safeData.GeneratedDropDownLinkCount > 0, $"Expected safe 4m cliff to generate drop-down links, got {safeData.GeneratedDropDownLinkCount}");

            var planner = new GroundPlanner();
            var down    = planner.Plan(safeData, LogicalLinkSet.Empty, new(new(6f, 4.2f, 8f), new(16f, 0.2f, 8f)));
            Assert.Equal(PathfindStatus.Complete, down.Status);
            Assert.Contains(down.Steps, step => step.Action == NavigationActionKind.Drop);

            var up = planner.Plan(safeData, LogicalLinkSet.Empty, new(new(16f, 0.2f, 8f), new(6f, 4.2f, 8f)));
            Assert.NotEqual(PathfindStatus.Complete, up.Status);
        }
        finally
        {
            safeData.Release();
        }

        var unsafeScene = new BuildScene();
        unsafeScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(10f, 12f, 14f), 0x7005UL));
        unsafeScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, 0f, 14f), 0x7005UL));

        var unsafeData = new GroundNavBuilder().Build("test-unsafe-drop", unsafeScene, options);

        try
        {
            Assert.Equal(0, unsafeData.GeneratedDropDownLinkCount);
        }
        finally
        {
            unsafeData.Release();
        }

        var railingScene = new BuildScene();
        railingScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(10f, 4f, 14f), 0x7005UL));
        railingScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, 0f, 14f), 0x7005UL));
        railingScene.Meshes.Add("railing", CreateBoxMesh(MeshType.FileMesh, new(9.8f, 4f, 2f), new(10f, 5f, 14f), 0x7005UL));

        var railingData = new GroundNavBuilder().Build("test-railing-drop", railingScene, options);

        try
        {
            Assert.Equal(0, railingData.GeneratedDropDownLinkCount);
        }
        finally
        {
            railingData.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderBlocksDropDownLinksOverThinAndFloatingHandrails()
    {
        var options = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = true,
            GenerateUpwardJumpLinks = false
        };

        // 1. Stepped curb (+0.42m) + thin 0.31m handrail (+0.80m total, matching Kugane e3t1_h0_star1.pcb)
        var steppedScene = new BuildScene();
        steppedScene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -15f, 15f, -15f, 15f, 0f, 0x7004UL));
        steppedScene.Meshes.Add("deck", CreateQuadMesh(MeshType.FileMesh, -10f, 2f, -6f, 6f, 3f, 0x7004UL));
        steppedScene.Meshes.Add("curb", CreateBoxMesh(MeshType.FileMesh, new(1.96f, 2.0f, -6f), new(2.66f, 3.42f, 6f), 0x7006UL));
        steppedScene.Meshes.Add("rail", CreateBoxMesh(MeshType.FileMesh, new(2.15f, 3.42f, -6f), new(2.46f, 3.80f, 6f), 0x2006UL));

        var steppedData = new GroundNavBuilder().Build("test-stepped-handrail", steppedScene, options);

        try
        {
            Assert.Equal(0, CountDropDownLinksMovingPositiveX(steppedData));
            Assert.True(steppedData.GeneratedDropDownLinkCount > 0, "Expected open sides of deck to still generate drop-down links");
        }
        finally
        {
            steppedData.Release();
        }

        // 2. Low thin handrail (0.10m wide, 0.45m tall right on cliff edge)
        var lowThinScene = new BuildScene();
        lowThinScene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -15f, 15f, -15f, 15f, 0f, 0x7004UL));
        lowThinScene.Meshes.Add("deck", CreateQuadMesh(MeshType.FileMesh, -10f, 2f, -6f, 6f, 3f, 0x7004UL));
        lowThinScene.Meshes.Add("rail", CreateBoxMesh(MeshType.FileMesh, new(2.00f, 3.00f, -6f), new(2.10f, 3.45f, 6f), 0x2006UL));

        var lowThinData = new GroundNavBuilder().Build("test-low-thin-handrail", lowThinScene, options);

        try
        {
            Assert.Equal(0, CountDropDownLinksMovingPositiveX(lowThinData));
            Assert.True(lowThinData.GeneratedDropDownLinkCount > 0, "Expected open sides of deck to still generate drop-down links");
        }
        finally
        {
            lowThinData.Release();
        }

        // 3. Floating / offset thin handrail (0.15m wide, 0.30m gap past cliff edge, Y=[+0.30..+0.80])
        var floatingScene = new BuildScene();
        floatingScene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -15f, 15f, -15f, 15f, 0f, 0x7004UL));
        floatingScene.Meshes.Add("deck", CreateQuadMesh(MeshType.FileMesh, -10f, 2f, -6f, 6f, 3f, 0x7004UL));
        floatingScene.Meshes.Add("rail", CreateBoxMesh(MeshType.FileMesh, new(2.30f, 3.30f, -6f), new(2.45f, 3.80f, 6f), 0x2006UL));

        var floatingData = new GroundNavBuilder().Build("test-floating-handrail", floatingScene, options);

        try
        {
            Assert.Equal(0, CountDropDownLinksMovingPositiveX(floatingData));
            Assert.True(floatingData.GeneratedDropDownLinkCount > 0, "Expected open sides of deck to still generate drop-down links");
        }
        finally
        {
            floatingData.Release();
        }

        // 4. Fence posts with 0.35m clear gaps (unpassable for a 1.0m-wide character)
        var postsScene = new BuildScene();
        postsScene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -15f, 15f, -15f, 15f, 0f, 0x7004UL));
        postsScene.Meshes.Add("deck", CreateBoxMesh(MeshType.FileMesh, new(-5f, 2.9f, -5f), new(5f, 3.0f, 5f), 0x7004UL));

        var postIndex = 0;

        for (var z = -5.0f; z <= 5.0f; z += 0.65f)
            postsScene.Meshes.Add($"post-{postIndex++}", CreateBoxMesh(MeshType.FileMesh, new(4.85f, 3.0f, z - 0.15f), new(5.0f, 4.0f, z + 0.15f), 0x2006UL));

        var postsData = new GroundNavBuilder().Build("test-fence-posts", postsScene, options);

        try
        {
            Assert.Equal(0, CountDropDownLinksMovingPositiveX(postsData));
            Assert.True(postsData.GeneratedDropDownLinkCount > 0, "Expected open sides of deck to still generate drop-down links");
        }
        finally
        {
            postsData.Release();
        }
    }

    private static int CountDropDownLinksMovingPositiveX
    (
        GroundNavData data
    )
    {
        var count = 0;

        for (var t = 0; t < data.Mesh.GetMaxTiles(); ++t)
        {
            var tile = data.Mesh.GetTile(t);

            if (tile?.data?.offMeshCons == null)
                continue;

            for (var j = 0; j < tile.data.header.offMeshConCount; ++j)
            {
                ref readonly var con = ref tile.data.offMeshCons[j];

                if (con.pos[1].X > con.pos[0].X + 0.5f)
                    count++;
            }
        }

        return count;
    }

    [Fact]
    public void GroundNavBuilderDoesNotGenerateMeshOntoSteppedStairHandrail()
    {
        // 1. Staircase matching Kugane e3t1_h0_star1.pcb: ramp + upper landing + +0.42m curb + +0.38m thin handrail
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -12f, 12f, -14f, 8f, -0.32f, 0x7004UL));
        scene.Meshes.Add("landing", CreateQuadMesh(MeshType.FileMesh, -2.89f, 2.89f, -7.36f, -5.11f, 2.82f, 0x7004UL));
        scene.Meshes.Add("ramp", CreateRampZMesh(MeshType.FileMesh, -2.89f, 2.89f, -5.11f, 0.99f, 2.82f, -0.32f, 0x7004UL));
        scene.Meshes.Add("curb-landing", CreateBoxMesh(MeshType.FileMesh, new(2.85f, -1.63f, -7.36f), new(3.55f, 3.24f, -5.11f), 0x7006UL));
        scene.Meshes.Add("rail-landing", CreateBoxMesh(MeshType.FileMesh, new(3.04f, 3.24f, -7.36f), new(3.35f, 3.62f, -5.11f), 0x2006UL));
        scene.Meshes.Add("curb-ramp", CreateSlopedBoxZMesh(MeshType.FileMesh, 2.85f, 3.55f, -5.11f, 0.99f, 3.24f, 0.10f, 0.60f, 0x7006UL));
        scene.Meshes.Add("rail-ramp", CreateSlopedBoxZMesh(MeshType.FileMesh, 3.04f, 3.35f, -5.11f, 0.99f, 3.62f, 0.48f, 0.38f, 0x2006UL));

        var data = new GroundNavBuilder().Build("test-stepped-stair-handrail", scene, new());

        try
        {
            var query = new GroundSpatialQuery();

            // Stair center and landing remain walkable and connected
            Assert.True(query.IsPointOnMesh(data, new(0f, 2.82f, -6.2f), halfExtentY: 0.5f));
            Assert.True(query.IsPointOnMesh(data, new(0f, 1.25f, -2.0f), halfExtentY: 0.5f));
            Assert.True(query.IsConnected(data, new(0f, -0.1f, 3.0f), new(0f, 2.9f, -6.2f)));

            // Stone curb & handrail tops on both landing and ramp must NOT have navmesh
            Assert.False(query.IsPointOnMesh(data, new(2.90f, 3.24f, -6.2f), halfExtentY: 0.25f));
            Assert.False(query.IsPointOnMesh(data, new(3.20f, 3.62f, -6.2f), halfExtentY: 0.25f));
            Assert.False(query.IsPointOnMesh(data, new(2.90f, 1.80f, -2.5f), halfExtentY: 0.25f));
            Assert.False(query.IsPointOnMesh(data, new(3.20f, 2.15f, -2.5f), halfExtentY: 0.25f));
        }
        finally
        {
            data.Release();
        }

        // 2. Thin 53-degree sloped ramp with downward-facing underside must remain fully walkable
        var topY       = 4f * MathF.Tan(53f * (MathF.PI / 180f));
        var thinScene  = new BuildScene();
        thinScene.Meshes.Add("lower", CreateQuadMesh(MeshType.Terrain, -10f, 0f, -4f, 4f, 0f, 0x2000UL));
        thinScene.Meshes.Add("ramp-top", CreateRampMesh(MeshType.Terrain, 0f, 4f, -4f, 4f, 0f, topY, 0x2000UL));
        thinScene.Meshes.Add("ramp-under", CreateDownwardRampMesh(MeshType.Terrain, 0f, 4f, -4f, 4f, -0.15f, topY - 0.15f, 0x2000UL));
        thinScene.Meshes.Add("upper", CreateQuadMesh(MeshType.Terrain, 4f, 14f, -4f, 4f, topY, 0x2000UL));

        var thinData = new GroundNavBuilder().Build("test-thin-steep-ramp", thinScene, new());

        try
        {
            var planner = new GroundPlanner();
            var path    = planner.Plan(thinData, LogicalLinkSet.Empty, new(new(-6f, 0.5f, 0f), new(10f, topY + 0.5f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
        }
        finally
        {
            thinData.Release();
        }
    }

    private static Mesh CreateRampZMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    z0,
        float    z1,
        float    y0,
        float    y1,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var part = new MeshPart
        {
            Vertices =
            [
                new(minX, y0, z0),
                new(maxX, y0, z0),
                new(maxX, y1, z1),
                new(minX, y1, z1)
            ],
            Primitives =
            [
                new(0, 2, 1, flags, material),
                new(0, 3, 2, flags, material)
            ],
            LocalBounds = new(new(minX, MathF.Min(y0, y1), z0), new(maxX, MathF.Max(y0, y1), z1))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(11, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    private static Mesh CreateSlopedBoxZMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    z0,
        float    z1,
        float    topY0,
        float    topY1,
        float    height,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var botY0 = topY0 - height;
        var botY1 = topY1 - height;
        var part = new MeshPart
        {
            Vertices =
            [
                new(minX, botY0, z0), // 0
                new(maxX, botY0, z0), // 1
                new(maxX, botY1, z1), // 2
                new(minX, botY1, z1), // 3
                new(minX, topY0, z0), // 4
                new(maxX, topY0, z0), // 5
                new(maxX, topY1, z1), // 6
                new(minX, topY1, z1)  // 7
            ],
            Primitives =
            [
                // top
                new(4, 6, 5, flags, material),
                new(4, 7, 6, flags, material),
                // bottom
                new(0, 1, 2, flags, material),
                new(0, 2, 3, flags, material),
                // left (-X)
                new(0, 3, 7, flags, material),
                new(0, 7, 4, flags, material),
                // right (+X)
                new(1, 5, 6, flags, material),
                new(1, 6, 2, flags, material),
                // back (z0)
                new(0, 4, 5, flags, material),
                new(0, 5, 1, flags, material),
                // front (z1)
                new(3, 2, 6, flags, material),
                new(3, 6, 7, flags, material)
            ],
            LocalBounds = new(new(minX, MathF.Min(botY0, botY1), z0), new(maxX, MathF.Max(topY0, topY1), z1))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(12, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    private static Mesh CreateDownwardRampMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    minZ,
        float    maxZ,
        float    startY,
        float    endY,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var part = new MeshPart
        {
            Vertices =
            [
                new(minX, startY, minZ),
                new(maxX, endY,   minZ),
                new(maxX, endY,   maxZ),
                new(minX, startY, maxZ)
            ],
            Primitives =
            [
                new(0, 1, 2, flags, material),
                new(0, 2, 3, flags, material)
            ],
            LocalBounds = new(new(minX, MathF.Min(startY, endY), minZ), new(maxX, MathF.Max(startY, endY), maxZ))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(13, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    [Fact]
    public void GroundNavBuilderGeneratesSafeUpwardJumpLinks()
    {
        var options = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = true
        };

        var planner = new GroundPlanner();

        // 1. 陆地 1.30m 台阶 & 1.55m 接近上限台阶
        foreach (var height in new[] { 1.30f, 1.55f })
        {
            var scene = new BuildScene();
            scene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(10f, 0f, 14f), 0x7005UL));
            scene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, height, 14f), 0x7005UL));

            var data = new GroundNavBuilder().Build($"test-up-{height:F2}", scene, options);

            try
            {
                Assert.True(data.GeneratedUpwardJumpLinkCount > 0, $"Expected {height:F2}m ledge to generate upward jump links, got {data.GeneratedUpwardJumpLinkCount}");

                var up = planner.Plan(data, LogicalLinkSet.Empty, new(new(6f, 0.2f, 8f), new(15f, height + 0.2f, 8f)));
                Assert.Equal(PathfindStatus.Complete, up.Status);
                Assert.Contains(up.Steps, step => step.Action == NavigationActionKind.Jump);

                var down = planner.Plan(data, LogicalLinkSet.Empty, new(new(15f, height + 0.2f, 8f), new(6f, 0.2f, 8f)));
                Assert.NotEqual(PathfindStatus.Complete, down.Status);
            }
            finally
            {
                data.Release();
            }
        }

        // 2. 水面起跳上 1.00m 岸边
        var waterScene = new BuildScene();
        waterScene.Meshes.Add("water", CreateQuadMesh(MeshType.FileMesh, 2f, 10f, 2f, 14f, 0f, 0x402000UL));
        waterScene.Meshes.Add("shore", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, 1.0f, 14f), 0x7005UL));

        var waterData = new GroundNavBuilder().Build("test-water-up", waterScene, options);

        try
        {
            Assert.True(waterData.GeneratedUpwardJumpLinkCount > 0, $"Expected swim surface to generate upward jump links onto 1.00m shore, got {waterData.GeneratedUpwardJumpLinkCount}");

            var up = planner.Plan(waterData, LogicalLinkSet.Empty, new(new(6f, 0.1f, 8f), new(15f, 1.1f, 8f)));
            Assert.Equal(PathfindStatus.Complete, up.Status);
            Assert.Contains(up.Steps, step => step.Action == NavigationActionKind.Jump);
        }
        finally
        {
            waterData.Release();
        }

        // 3. 2.00m 超高台阶（> 1.60m）
        var tooHighScene = new BuildScene();
        tooHighScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(10f, 0f, 14f), 0x7005UL));
        tooHighScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, 2.0f, 14f), 0x7005UL));

        var tooHighData = new GroundNavBuilder().Build("test-too-high-up", tooHighScene, options);

        try
        {
            Assert.Equal(0, tooHighData.GeneratedUpwardJumpLinkCount);
        }
        finally
        {
            tooHighData.Release();
        }

        // 4. 1.20m 台阶边缘加 1.00m 栏杆
        var railingScene = new BuildScene();
        railingScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(10f, 0f, 14f), 0x7005UL));
        railingScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, 1.2f, 14f), 0x7005UL));
        railingScene.Meshes.Add("railing", CreateBoxMesh(MeshType.FileMesh, new(9.8f, 1.2f, 2f), new(10.2f, 2.2f, 14f), 0x7005UL));

        var railingData = new GroundNavBuilder().Build("test-railing-up", railingScene, options);

        try
        {
            Assert.Equal(0, railingData.GeneratedUpwardJumpLinkCount);
        }
        finally
        {
            railingData.Release();
        }

        // 5. 1.20m 台阶上方加低矮天花板（Y=[2.6, 3.0]）
        var lowCeilingScene = new BuildScene();
        lowCeilingScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(10f, 0f, 14f), 0x7005UL));
        lowCeilingScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 2f), new(20f, 1.2f, 14f), 0x7005UL));
        lowCeilingScene.Meshes.Add("ceiling", CreateBoxMesh(MeshType.FileMesh, new(6f, 2.6f, 2f), new(18f, 3.0f, 14f), 0x7005UL));

        var lowCeilingData = new GroundNavBuilder().Build("test-low-ceiling-up", lowCeilingScene, options);

        try
        {
            Assert.Equal(0, lowCeilingData.GeneratedUpwardJumpLinkCount);
        }
        finally
        {
            lowCeilingData.Release();
        }
    }

    [Fact]
    public void GroundPlannerJumpsOverLongLowTableInsteadOfDetouring()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.FileMesh, -2f, 26f, 2f, 26f, 0f, 0x7005UL));
        scene.Meshes.Add("table", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 5f), new(15f, 1.0f, 23f), 0x7005UL));

        var data = new GroundNavBuilder().Build("test-jump-table", scene, new());

        try
        {
            var planner = new GroundPlanner();
            var path    = planner.Plan(data, LogicalLinkSet.Empty, new(new(6f, 0.2f, 14f), new(19f, 0.2f, 14f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Jump);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerJumpsOverMediumTableInsteadOfModerateDetour()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.FileMesh, 2f, 40f, 2f, 28f, 50f, 0x7005UL));
        scene.Meshes.Add("table", CreateBoxMesh(MeshType.FileMesh, new(10f, 49f, 10f), new(13f, 51f, 18f), 0x7005UL));

        var data = new GroundNavBuilder().Build("test-jump-medium-table", scene, new());

        try
        {
            var planner = new GroundPlanner();

            // 1. Distant start, goal close behind medium table -> jump + drop instead of walking around
            var overPath = planner.Plan(data, LogicalLinkSet.Empty, new(new(33f, 50.2f, 14f), new(7f, 50.2f, 14f)));
            Assert.Equal(PathfindStatus.Complete, overPath.Status);
            Assert.Contains(overPath.Steps, step => step.Action == NavigationActionKind.Jump);
            Assert.Contains(overPath.Steps, step => step.Action == NavigationActionKind.Drop);

            // 2. Unobstructed straight path beside table -> stay on ground without jumping
            var besidePath = planner.Plan(data, LogicalLinkSet.Empty, new(new(19f, 50.2f, 22f), new(3f, 50.2f, 22f)));
            Assert.Equal(PathfindStatus.Complete, besidePath.Status);
            Assert.DoesNotContain(besidePath.Steps, step => step.Action == NavigationActionKind.Jump);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderGeneratesPerpendicularLinksOnRotatedTable()
    {
        const float angleRad = 35f * (MathF.PI / 180f);
        var         cosA     = MathF.Cos(angleRad);
        var         sinA     = MathF.Sin(angleRad);
        var         center   = new Vector3(24f, 0f, 24f);

        Vector3 RotateY(float x, float y, float z) =>
            new
            (
                center.X + (x * cosA) - (z * sinA),
                center.Y + y,
                center.Z + (x * sinA) + (z * cosA)
            );

        const ulong mat   = 0x7005UL;
        var         flags = CollisionMaterial.GetFlags(mat);
        var         verts = new[]
        {
            RotateY(-1.5f, -1f, -4.5f),
            RotateY( 1.5f, -1f, -4.5f),
            RotateY( 1.5f, -1f,  4.5f),
            RotateY(-1.5f, -1f,  4.5f),
            RotateY(-1.5f,  1f, -4.5f),
            RotateY( 1.5f,  1f, -4.5f),
            RotateY( 1.5f,  1f,  4.5f),
            RotateY(-1.5f,  1f,  4.5f)
        };
        var part = new MeshPart
        {
            Vertices = [.. verts],
            Primitives =
            [
                // top
                new(4, 6, 5, flags, mat),
                new(4, 7, 6, flags, mat),
                // bottom
                new(0, 1, 2, flags, mat),
                new(0, 2, 3, flags, mat),
                // left (-X)
                new(0, 3, 7, flags, mat),
                new(0, 7, 4, flags, mat),
                // right (+X)
                new(1, 5, 6, flags, mat),
                new(1, 6, 2, flags, mat),
                // back (-Z)
                new(0, 4, 5, flags, mat),
                new(0, 5, 1, flags, mat),
                // front (+Z)
                new(3, 2, 6, flags, mat),
                new(3, 6, 7, flags, mat)
            ],
            LocalBounds = ComputeBounds(verts)
        };
        var table = new Mesh
        {
            MeshType    = MeshType.FileMesh,
            LocalBounds = part.LocalBounds
        };
        table.Parts.Add(part);
        table.Instances.Add(new(21, Matrix4x3.Identity, part.LocalBounds, mat, PrimitiveFlags.None, PrimitiveFlags.None));

        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.FileMesh, 4f, 44f, 4f, 44f, 0f, mat));
        scene.Meshes.Add("rotated-table", table);

        var data = new GroundNavBuilder().Build("test-rotated-table-links", scene, new());

        try
        {
            Assert.True(data.GeneratedUpwardJumpLinkCount > 0, "Expected rotated table to generate upward jump links");
            Assert.True(data.GeneratedDropDownLinkCount > 0, "Expected rotated table to generate drop-down links");

            var minAlignCos = MathF.Cos(15f * (MathF.PI / 180f));
            var linkCount   = 0;

            for (var ti = 0; ti < data.Mesh.GetMaxTiles(); ++ti)
            {
                var tile = data.Mesh.GetTile(ti);

                if (tile.data == null || tile.data.offMeshCons == null || tile.data.header.offMeshConCount <= 0)
                    continue;

                for (var li = 0; li < tile.data.header.offMeshConCount; ++li)
                {
                    ref readonly var con = ref tile.data.offMeshCons[li];
                    var dx  = con.pos[1].X - con.pos[0].X;
                    var dz  = con.pos[1].Z - con.pos[0].Z;
                    var len = MathF.Sqrt((dx * dx) + (dz * dz));

                    Assert.True(len > 1e-3f, $"Degenerate off-mesh link length: {len}");

                    var ux       = dx / len;
                    var uz       = dz / len;
                    var dotAxis1 = (ux * cosA) + (uz * sinA);
                    var dotAxis2 = (-ux * sinA) + (uz * cosA);
                    var align    = MathF.Max(MathF.Abs(dotAxis1), MathF.Abs(dotAxis2));

                    Assert.True(align >= minAlignCos, $"Expected perpendicular link to rotated table normals, got align={align:F3} for dir=({ux:F2}, {uz:F2})");
                    linkCount++;
                }
            }

            Assert.True(linkCount > 0);

            var planner = new GroundPlanner();
            var from    = new Vector3(center.X - (6f * cosA), 0.2f, center.Z - (6f * sinA));
            var to      = new Vector3(center.X + (6f * cosA), 0.2f, center.Z + (6f * sinA));
            var path    = planner.Plan(data, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Jump);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Drop);
        }
        finally
        {
            data.Release();
        }

        static AABB ComputeBounds(ReadOnlySpan<Vector3> points)
        {
            var min = new Vector3(float.PositiveInfinity);
            var max = new Vector3(float.NegativeInfinity);

            foreach (var p in points)
            {
                min = Vector3.Min(min, p);
                max = Vector3.Max(max, p);
            }

            return new(min, max);
        }
    }

    [Theory]
    [InlineData(0f, false)]
    [InlineData(0f, true)]
    [InlineData(-0.5f, false)]
    [InlineData(0.5f, false)]
    [InlineData(1.5f, true)]
    [InlineData(-1.5f, false)]
    [InlineData(30f, false)] // tile interior, for reference
    public void GroundNavBuilderLinksLedgesAcrossTileBorders(float edge, bool alongZ)
    {
        // Tile borders lie on multiples of 64m; the ledge runs parallel to one.
        const float LEDGE_HEIGHT = 1.2f;
        var scene = new BuildScene();
        scene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, Place(edge - 12f, -1f, 10f), Place(edge, LEDGE_HEIGHT, 34f), 0x7005UL));
        scene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, Place(edge, -1f, 10f), Place(edge + 12f, 0f, 34f), 0x7005UL));

        var data = new GroundNavBuilder().Build("test-tile-border-links", scene, new());

        try
        {
            // A 24m ledge sampled every 1.5m; interior ledges of this size yield well over 10 of each.
            Assert.True(data.GeneratedDropDownLinkCount    >= 10, $"drop links: {data.GeneratedDropDownLinkCount}");
            Assert.True(data.GeneratedUpwardJumpLinkCount >= 10, $"jump links: {data.GeneratedUpwardJumpLinkCount}");
            Assert.True(data.GeneratedUpwardJumpLinkCount <= 30, $"duplicated jump links: {data.GeneratedUpwardJumpLinkCount}");

            var upper = Place(edge - 6f, LEDGE_HEIGHT, 22f);
            var lower = Place(edge + 6f, 0f, 22f);
            var down  = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(upper, lower));
            var up    = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(lower, upper));

            Assert.Equal(PathfindStatus.Complete, down.Status);
            Assert.Single(down.Steps, step => step.Action == NavigationActionKind.Drop);
            Assert.Equal(PathfindStatus.Complete, up.Status);
            var jump = Assert.Single(up.Steps, step => step.Action == NavigationActionKind.Jump);

            // The jump must head straight across the ledge.
            var dir = Vector3.Normalize((jump.End - jump.Start) with { Y = 0f });
            Assert.True(Vector3.Dot(dir, Place(-1f, 0f, 0f)) > 0.95f, $"jump direction {dir:F2}");
        }
        finally
        {
            data.Release();
        }

        return;

        Vector3 Place(float across, float y, float along) =>
            alongZ ? new(along, y, across) : new(across, y, along);
    }

    [Fact]
    public void GroundNavBuilderRejectsWideChasmUpwardJumpLinks()
    {
        var options = new Navex.Core.Build.Abstractions.GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = true
        };

        // 1. Wide chasm (2.5m open gap -> 3.5m eroded gap): must NOT generate long sideways chasm jumps.
        var chasmScene = new BuildScene();
        chasmScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 4f), new(10f, 0f, 20f), 0x7005UL));
        chasmScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(12.5f, -1f, 4f), new(22f, 0.8f, 20f), 0x7005UL));

        var chasmData = new GroundNavBuilder().Build("test-wide-chasm-up", chasmScene, options);

        try
        {
            Assert.Equal(0, chasmData.GeneratedUpwardJumpLinkCount);
        }
        finally
        {
            chasmData.Release();
        }

        // 2. Normal adjacent 0.8m ledge: must still generate compact upward jump links (<= 2.60m XZ).
        var ledgeScene = new BuildScene();
        ledgeScene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 4f), new(10f, 0f, 20f), 0x7005UL));
        ledgeScene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(10f, -1f, 4f), new(22f, 0.8f, 20f), 0x7005UL));

        var ledgeData = new GroundNavBuilder().Build("test-normal-ledge-up", ledgeScene, options);

        try
        {
            Assert.True(ledgeData.GeneratedUpwardJumpLinkCount > 0, "Expected adjacent 0.8m ledge to generate upward jump links");

            for (var ti = 0; ti < ledgeData.Mesh.GetMaxTiles(); ++ti)
            {
                var tile = ledgeData.Mesh.GetTile(ti);

                if (tile.data == null || tile.data.offMeshCons == null || tile.data.header.offMeshConCount <= 0)
                    continue;

                for (var li = 0; li < tile.data.header.offMeshConCount; ++li)
                {
                    ref readonly var con = ref tile.data.offMeshCons[li];
                    var dx   = con.pos[1].X - con.pos[0].X;
                    var dz   = con.pos[1].Z - con.pos[0].Z;
                    var dist = MathF.Sqrt((dx * dx) + (dz * dz));

                    Assert.True(dist <= 2.60f, $"Expected compact upward jump link (<= 2.60m XZ), got {dist:F2}m");
                }
            }
        }
        finally
        {
            ledgeData.Release();
        }
    }

    [Theory]
    [InlineData(6f)]
    [InlineData(7.8f)]
    [InlineData(8.74f)]
    [InlineData(12f)]
    public void NarrowWallJumpLandsOnWallWhenStoppedMidAir(float speed)
    {
        // Lakeland wall: landing node 0, walkable depth 0.62, solid top spans -0.63 (near) to 1.12 (far).
        const float DELTA_Y       = 0.69f;
        const float LINK_LEN      = 2.0f;
        const float LANDING_DEPTH = 0.62f;
        const float NEAR_EDGE     = -0.63f;
        const float FAR_EDGE      = 1.12f;
        const float STOP_DISTANCE = 3.0f;

        foreach (var fps in new[] { 30f, 60f, 144f })
        {
            foreach (var latency in new[] { 0.08f, 0.12f, 0.15f })
            {
                Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(DELTA_Y, speed, speed, LINK_LEN, out var aimed, LANDING_DEPTH));
                var launchX = SimulateLaunchX(aimed, fps);
                Assert.True(-launchX > STOP_DISTANCE, $"launch must precede the external stop, got {launchX:F2}");
                Assert.InRange(LandingX(launchX, latency), NEAR_EDGE, FAR_EDGE);

                // Without the landing depth the same jump clears the wall entirely.
                Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(DELTA_Y, speed, speed, LINK_LEN, out var unaware));
                Assert.True(LandingX(SimulateLaunchX(unaware, fps), latency) > FAR_EDGE);
            }
        }

        return;

        float SimulateLaunchX(JumpLaunchWindow window, float fps)
        {
            var x = -12f;

            while (-x - Math.Clamp(speed * 0.030f, 0.08f, 0.35f) > window.PreferredLaunchMax)
                x += speed / fps;

            Assert.True(-x >= window.RunUpMinDist);
            return x;
        }

        float LandingX(float launchX, float latency)
        {
            Assert.True(WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(DELTA_Y, out _, out var fallTime));
            return launchX + (speed * (latency + fallTime));
        }
    }

    [Theory]
    [InlineData(0.69f, 2.00f, 0.62f, true)]  // Lakeland wall from the link start
    [InlineData(0.69f, 1.50f, 0.62f, true)]
    [InlineData(0.80f, 2.35f, 0.62f, false)] // stopping 0.35m short of the link start is out of reach
    [InlineData(0.69f, 0.60f, 0.62f, false)] // too close: hits the wall before clearing the top
    [InlineData(0.69f, 2.60f, 0.62f, false)] // too far
    [InlineData(1.60f, 2.25f, 0.62f, false)] // high ledge: too little air time
    [InlineData(1.85f, 1.00f, 0.62f, false)] // above jump height
    public void StandingJumpReachMatchesMeasuredDistance(float deltaY, float dist, float depth, bool expected)
    {
        Assert.Equal(expected, WaypointProgressionMath.CanReachWithStandingJump(deltaY, dist, depth));

        if (!expected)
            return;

        // The measured 2m is approximate: 1.7m and 2.3m must land on the wall as well.
        Assert.True(WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(deltaY, out _, out var fallTime));
        var flatTime = 2f * WorldCharacterPhysics.JUMP_SPEED / WorldCharacterPhysics.GRAVITY;

        foreach (var flatDistance in new[] { 1.7f, 2.0f, 2.3f })
            Assert.InRange((flatDistance / flatTime * fallTime) - dist, -0.5f, depth + 0.5f);
    }

    [Fact]
    public void JumpLaunchWindowKeepsNormalLaunchOnDeepLandings()
    {
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(1.0f, 6f, 6f, 1.5f, out var normal));
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(1.0f, 6f, 6f, 1.5f, out var deep, 5f));
        Assert.Equal(normal, deep);
        Assert.Equal(normal.MinDist, normal.RunUpMinDist);

        var jump     = new NavigationStep(NavigationActionKind.Jump, new(0f, 0f, 0f), new(2f, 1f, 0f), 0.25f);
        var walk     = new NavigationStep(NavigationActionKind.Walk, new(2f, 1f, 0f), new(3f, 1f, 0f), 0.25f);
        var dropOver = new NavigationStep(NavigationActionKind.Drop, new(3f, 1f, 0f), new(5f, 0f, 0f), 0.25f);
        var dropBack = new NavigationStep(NavigationActionKind.Drop, new(3f, 1f, 0f), new(1f, 0f, 0f), 0.25f);
        Assert.True(WaypointProgressionMath.DropsForwardAfterJump([jump, walk, dropOver], 0));
        Assert.False(WaypointProgressionMath.DropsForwardAfterJump([jump, walk, dropBack], 0));
        Assert.False(WaypointProgressionMath.DropsForwardAfterJump([jump, walk], 0));
    }

    [Fact]
    public void GroundPlannerPushesClusteredCorridorCornersAwayFromWalls()
    {
        // L-shaped corridor whose inner corner is stepped, so the funnel emits two corners under a metre apart.
        var scene = new BuildScene();
        scene.Meshes.Add("floor",      CreateBoxMesh(MeshType.FileMesh, new(2f, -1f, 2f), new(30f, 0f, 30f), 0x7005UL));
        scene.Meshes.Add("inner",      CreateBoxMesh(MeshType.FileMesh, new(2f, 0f, 10f), new(14f, 4f, 30f), 0x7005UL));
        scene.Meshes.Add("inner-step", CreateBoxMesh(MeshType.FileMesh, new(14f, 0f, 10.5f), new(14.5f, 4f, 30f), 0x7005UL));
        scene.Meshes.Add("outer-low",  CreateBoxMesh(MeshType.FileMesh, new(2f, 0f, 2f), new(30f, 4f, 6f), 0x7005UL));
        scene.Meshes.Add("outer-side", CreateBoxMesh(MeshType.FileMesh, new(19f, 0f, 2f), new(30f, 4f, 30f), 0x7005UL));

        var data = new GroundNavBuilder().Build
        (
            "test-clustered-corners",
            scene,
            new Navex.Core.Build.Abstractions.GroundBuildOptions { GenerateDropDownLinks = false, GenerateUpwardJumpLinks = false }
        );

        try
        {
            var path = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(new(4f, 0f, 9f), new(16f, 0f, 27f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.True(path.Steps.Count >= 2);

            var query  = new DtNavMeshQuery(data.Mesh);
            var filter = new DtQueryDefaultFilter((int)NavmeshPolyFlags.Ground, (int)NavmeshPolyFlags.Unreachable, []);

            foreach (var step in path.Steps.Take(path.Steps.Count - 1))
            {
                query.FindNearestPoly(step.End.ToRecast(), new(0.5f, 1f, 0.5f), filter, out var polyRef, out var point, out _);
                query.FindDistanceToWall(polyRef, point, 3f, filter, out var clearance, out _, out _);
                Assert.True(clearance >= 0.9f, $"Corner {step.End:F2} is only {clearance:F2}m from the navmesh edge");
            }
        }
        finally
        {
            data.Release();
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void GroundStepIsNotSkippedWhenTheNextEndIsBehindAnObstacle
    (
        bool hasWall
    )
    {
        var scene = CreateOpenGround();

        if (hasWall)
            scene.Meshes.Add("wall", CreateBoxMesh(MeshType.FileMesh, new(1f, -1f, 0.6f), new(6f, 3f, 0.7f), 0x7005UL));

        var data = new GroundNavBuilder().Build("test-skip-step", scene, new() { GenerateDropDownLinks = false, GenerateUpwardJumpLinks = false });

        try
        {
            var corner = new NavigationStep(NavigationActionKind.Walk, new(1.7f, 0f, 1.5f), Vector3.Zero, 0.25f);
            var next   = new NavigationStep(NavigationActionKind.Walk, Vector3.Zero, new(3.4f, 0f, 0f), 0.25f);
            Assert.Equal(!hasWall, WaypointProgressionMath.CanSkipGroundStep(new GroundSpatialQuery(), data, new(1.7f, 0f, 1.4f), corner, next));
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void WaypointProgressionMathJumpOvershootAvoidsBacktracking()
    {
        var start   = new Vector3(0f, 0f, 0f);
        var end     = new Vector3(2f, 1f, 0f);
        var nextEnd = new Vector3(2f, 1f, 10f);

        // 1. 沿跳跃方向前冲 2.5m、横向偏离 0.3m -> 视为已越过落点
        Assert.True(WaypointProgressionMath.HasPassedJumpLanding(new(4.5f, 1f, 0.3f), start, end, nextEnd));

        // 2. 空中提前朝向 nextStepEnd（90° 拐角）落在通往 nextStepEnd 路径附近 2.0m 处 -> 视为已越过
        Assert.True(WaypointProgressionMath.HasPassedJumpLanding(new(2.2f, 1f, 2.0f), start, end, nextEnd));

        // 3. 尚未到达 step.End（前向 -0.5m） -> false
        Assert.False(WaypointProgressionMath.HasPassedJumpLanding(new(1.5f, 1f, 0f), start, end, nextEnd));

        // 4. 横向偏离过大（3.0m）或前冲过远（6.0m） -> false
        Assert.False(WaypointProgressionMath.HasPassedJumpLanding(new(3.0f, 1f, -3.0f), start, end, nextEnd));
        Assert.False(WaypointProgressionMath.HasPassedJumpLanding(new(8.0f, 1f, 0f), start, end, nextEnd));

        // 5. IsPastStepEndXZ 判定
        Assert.False(WaypointProgressionMath.IsPastStepEndXZ(new(1.5f, 1f, 0f), start, end));
        Assert.True(WaypointProgressionMath.IsPastStepEndXZ(new(1.8f, 1f, 0f), start, end));
        Assert.True(WaypointProgressionMath.IsPastStepEndXZ(new(2.6f, 1f, 0f), start, end));

        // 6. 翻桌链条 Jump -> 短Walk(A->B) -> Drop(B->C)：落地 overshoot 到 B 前方或沿 B->C 偏转处均放行，不回头踩 B
        var walkA = new Vector3(2f, 1f, 0f);
        var walkB = new Vector3(4f, 1f, 0f);
        var dropC = new Vector3(6f, 0f, 1f);
        Assert.True(WaypointProgressionMath.HasPassedJumpLanding(new(5.5f, 1f, 0f), walkA, walkB, dropC, 3.0f, 1.2f));
        Assert.True(WaypointProgressionMath.HasPassedJumpLanding(new(5.3f, 1f, 0.7f), walkA, walkB, dropC, 3.0f, 1.2f));
        Assert.True(WaypointProgressionMath.IsPastStepEndXZ(new(3.8f, 1f, 0f), walkA, walkB));

        // 7. 无下落节点的短程后继段：IsProgressingAlongGroundSegment 判定已沿后续 Walk 段推进
        Assert.True(WaypointProgressionMath.IsProgressingAlongGroundSegment(new(3.0f, 1f, 1.4f), walkA, walkB));
        // 下坡 Walk 段中段落地（高度低于起点超过 0.35m，但贴合期望坡面高度）
        Assert.True(WaypointProgressionMath.IsProgressingAlongGroundSegment(new(4.0f, 1.5f, 0f), new(2f, 2f, 0f), new(6f, 1f, 0f)));
        // 越过短 Walk 后进入 90° 拐角后的下一个 Walk 段
        Assert.True(WaypointProgressionMath.IsProgressingAlongGroundSegment(new(4.4f, 1f, 2.0f), new(4f, 1f, 0f), new(4f, 1f, 10f)));
        // 失败跳跃（低于期望高度超过 0.35m）、位于段起点后方、横向偏离过大均返回 false
        Assert.False(WaypointProgressionMath.IsProgressingAlongGroundSegment(new(3.0f, 0.2f, 0f), walkA, walkB));
        Assert.False(WaypointProgressionMath.IsProgressingAlongGroundSegment(new(1.5f, 1f, 0f), walkA, walkB));
        Assert.False(WaypointProgressionMath.IsProgressingAlongGroundSegment(new(3.0f, 1f, 2.5f), walkA, walkB));
    }

    [Fact]
    public void DropTargetContinuesAlongPathAfterPassingLanding()
    {
        var walkIn = new NavigationStep(NavigationActionKind.Walk, new(-5f, 4f, 0f), new(0f, 4f, 0f), 0f);
        var drop   = new NavigationStep(NavigationActionKind.Drop, new(0f, 4f, 0f), new(2.5f, 0f, 0f), 0f);
        var walk   = new NavigationStep(NavigationActionKind.Walk, new(2.5f, 0f, 0f), new(6f, 0f, 6f), 0f);
        var jump   = new NavigationStep(NavigationActionKind.Jump, new(2.5f, 0f, 0f), new(4f, 1f, 0f), 0f);

        // Still short of the landing: steer to it.
        Assert.Equal(drop.End, WaypointProgressionMath.ResolveDropTarget([walkIn, drop, walk], 1, new(1f, 3.8f, 0f)));

        // Past the landing but still high up: keep heading along the path instead of turning back.
        Assert.Equal(walk.End, WaypointProgressionMath.ResolveDropTarget([walkIn, drop, walk], 1, new(2.6f, 2.5f, 0f)));

        // Nothing walkable beyond the landing: brake over it.
        Assert.Equal(drop.End, WaypointProgressionMath.ResolveDropTarget([walkIn, drop], 1, new(2.8f, 2.5f, 0f)));
        Assert.Equal(drop.End, WaypointProgressionMath.ResolveDropTarget([walkIn, drop, jump], 1, new(2.8f, 2.5f, 0f)));

        // Past a short final walk as well: brake over the destination, not the drop landing.
        var shortWalk = new NavigationStep(NavigationActionKind.Walk, new(2.5f, 0f, 0f), new(3f, 0f, 0f), 0f);
        Assert.Equal(shortWalk.End, WaypointProgressionMath.ResolveDropTarget([walkIn, drop, shortWalk], 1, new(3.4f, 2f, 0f)));
    }

    [Fact]
    public void WaypointProgressionMathAirborneJumpTargetHandlesOvershootAndVerticalDrops()
    {
        var jump = new NavigationStep(NavigationActionKind.Jump, new(0f, 0f, 0f), new(2f, 1f, 0f), 0.25f);
        var walk1 = new NavigationStep(NavigationActionKind.Walk, new(2f, 1f, 0f), new(3.5f, 1f, 0f), 0.25f);
        var walk2 = new NavigationStep(NavigationActionKind.Walk, new(3.5f, 1f, 0f), new(8f, 1f, 2f), 0.25f);
        var chain = new[] { jump, walk1, walk2 };

        // 1. 尚未越过 Jump.End -> 仍朝向 Jump.End
        Assert.True(WaypointProgressionMath.TryResolveAirborneJumpTarget(chain, 0, new(1.0f, 1.5f, 0f), out var target));
        Assert.Equal(jump.End, target);

        // 2. 越过 Jump.End -> 朝向下一段 Walk.End
        Assert.True(WaypointProgressionMath.TryResolveAirborneJumpTarget(chain, 0, new(2.2f, 1.5f, 0f), out target));
        Assert.Equal(walk1.End, target);

        // 3. 越过 Jump.End 与短 Walk -> 朝向更前方的 Walk.End
        Assert.True(WaypointProgressionMath.TryResolveAirborneJumpTarget(chain, 0, new(3.6f, 1.5f, 0f), out target));
        Assert.Equal(walk2.End, target);

        // 4. Jump 后紧跟几乎垂直的 Drop（XZ <= 0.1m）-> 借助前一段方向跳过退化 Drop，直接朝向后续 Walk.End
        var verticalDrop = new NavigationStep(NavigationActionKind.Drop, new(2f, 1f, 0f), new(2.05f, 0f, 0f), 0.25f);
        var afterDrop    = new NavigationStep(NavigationActionKind.Walk, new(2.05f, 0f, 0f), new(7f, 0f, 0f), 0.25f);
        var dropChain    = new[] { jump, verticalDrop, afterDrop };
        Assert.True(WaypointProgressionMath.TryResolveAirborneJumpTarget(dropChain, 0, new(2.2f, 0.8f, 0f), out target));
        Assert.Equal(afterDrop.End, target);

        // 5. 越过最终步骤（单步 Jump 或 Jump + 短最终 Walk）-> 返回 false，避免镜头回头
        Assert.False(WaypointProgressionMath.TryResolveAirborneJumpTarget([jump], 0, new(2.1f, 1.2f, 0f), out _));
        Assert.False(WaypointProgressionMath.TryResolveAirborneJumpTarget([jump, walk1], 0, new(3.6f, 1.2f, 0f), out _));
    }

    [Fact]
    public void GroundPlannerOpenWaterDiagonalHasNoDetour()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("sea", CreateQuadMesh(MeshType.FileMesh, -100f, 100f, -100f, 100f, 0f, 0x402000UL));
        scene.Meshes.Add("off-axis-island", CreateBoxMesh(MeshType.FileMesh, new(-20f, -2f, 35f), new(10f, 4f, 55f), 0x7004UL));
        scene.Meshes.Add("center-island", CreateBoxMesh(MeshType.FileMesh, new(-5f, -2f, -5f), new(5f, 4f, 5f), 0x7004UL));

        var groundData = new GroundNavBuilder().Build("test-open-water", scene, new());

        try
        {
            var planner = new GroundPlanner();
            var query   = new GroundSpatialQuery();

            // 1. Long multi-tile open-water diagonal swim
            var from     = new Vector3(-80f, 0f, -40f);
            var to       = new Vector3(80f,  0f, -15f);
            var diagPath = planner.Plan(groundData, LogicalLinkSet.Empty, new(from, to));

            Assert.Equal(PathfindStatus.Complete, diagPath.Status);
            Assert.NotEmpty(diagPath.Steps);
            Assert.True(diagPath.Steps.Count <= 3, $"Expected sparse straight water path (<=3 steps), got {diagPath.Steps.Count}");

            var totalLength = 0f;

            foreach (var step in diagPath.Steps)
                totalLength += Vector3.Distance(step.Start, step.End);

            var directLength = Vector3.Distance(from, to);
            Assert.True(totalLength <= directLength * 1.02f, $"Expected near-direct water length (<={directLength * 1.02f:F2}), got {totalLength:F2}");

            // 2. Swim around central island without clipping through it
            var islandFrom = new Vector3(-30f, 0f, 0f);
            var islandTo   = new Vector3(30f,  0f, 0f);
            var islandPath = planner.Plan(groundData, LogicalLinkSet.Empty, new(islandFrom, islandTo));

            Assert.Equal(PathfindStatus.Complete, islandPath.Status);
            Assert.True(islandPath.Steps.Count >= 2);

            foreach (var step in islandPath.Steps)
            {
                Assert.True(query.IsPointOnMesh(groundData, step.End, halfExtentY: 1f));
                var segLen = Vector3.Distance(step.Start, step.End);
                var count  = Math.Max(1, (int)MathF.Ceiling(segLen / 1.0f));

                for (var i = 0; i <= count; ++i)
                {
                    var sample = Vector3.Lerp(step.Start, step.End, (float)i / count);
                    Assert.True(DistanceToBoxXZ(sample, -5f, 5f, -5f, 5f) > 0f, $"Water path clipped into island at {sample}");
                }
            }
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void CollisionMaterialAndGroundQuerySupportSwimSurface()
    {
        Assert.Equal
        (
            PrimitiveFlags.Ignore,
            CollisionMaterial.GetFlags((ulong)CollisionMaterialFlags.WaterSurface)
        );
        Assert.Equal
        (
            PrimitiveFlags.Ignore,
            CollisionMaterial.GetFlags((ulong)(CollisionMaterialFlags.CharacterCollision | CollisionMaterialFlags.WaterSurface))
        );
        Assert.Equal
        (
            PrimitiveFlags.WaterSurface | PrimitiveFlags.FlyThrough,
            CollisionMaterial.GetFlags((ulong)(CollisionMaterialFlags.CharacterCollision | CollisionMaterialFlags.SwimSurface))
        );
        Assert.Equal
        (
            PrimitiveFlags.WaterSurface | PrimitiveFlags.FlyThrough,
            CollisionMaterial.GetFlags((ulong)(CollisionMaterialFlags.CharacterCollision | CollisionMaterialFlags.DiveEntry))
        );

        var scene = new BuildScene();
        scene.Meshes.Add("swim-surface", CreateQuadMesh(MeshType.FileMesh, -10f, 10f, -10f, 10f, 0f, 0x402000UL));

        var groundData = new GroundNavBuilder().Build("test-swim-surface", scene, new());

        try
        {
            var groundQuery = new GroundSpatialQuery();
            var point       = new Vector3(0f, 0f, 0f);
            Assert.True(groundQuery.IsPointOnMesh(groundData, point, halfExtentY: 1f));
            Assert.NotNull(groundQuery.FindNearestPoint(groundData, point, new(1f, 1f, 1f)));
        }
        finally
        {
            groundData.Release();
        }

        Assert.Equal
        (
            PrimitiveFlags.Ignore,
            CollisionMaterial.GetFlags(0xF000UL)
        );
        Assert.Equal
        (
            PrimitiveFlags.Ignore,
            CollisionMaterial.GetFlags((ulong)(CollisionMaterialFlags.CharacterCollision | CollisionMaterialFlags.FishingSurface))
        );

        var fishingScene = new BuildScene();
        fishingScene.Meshes.Add("fishing-surface", CreateQuadMesh(MeshType.FileMesh, -10f, 10f, -10f, 10f, 0f, 0xF000UL));

        var fishingData = new GroundNavBuilder().Build("test-fishing-surface", fishingScene, new());

        try
        {
            var groundQuery = new GroundSpatialQuery();
            Assert.False(groundQuery.IsPointOnMesh(fishingData, new(0f, 0f, 0f), halfExtentY: 1f));
        }
        finally
        {
            fishingData.Release();
        }
    }

    [Fact]
    public void FlightCannotReachBelowTheMapThroughSwimOnlyWater()
    {
        // Swim-only water: the seam in the lake bed must not lead into the hollow mountain.
        var (swimGround, swimFlight) = BuildLakeWithSeam(0x606400UL);
        var start  = new Vector3(-35f, 10f, 0f);
        var hollow = new Vector3(70f,  4f,  0f);

        try
        {
            var navData = new NavData("test-lake-swim", swimGround, swimFlight, LogicalLinkSet.Empty);
            Assert.False(new FlightSpatialQuery().IsConnected(swimFlight, start, hollow));
            Assert.False(CreateHybridPlanner().Plan(navData, new(start, hollow, true, 0.5f, AllowGroundFallback: false, StartInFlight: true)).Succeeded);

            // Swimming depth stays open, so targets at the water surface still work.
            var surface = CreateHybridPlanner().Plan(navData, new(start, new(5f, -0.6f, 0f), true, 0.5f, AllowGroundFallback: false, StartInFlight: true));
            Assert.Equal(PathfindStatus.Complete, surface.Status);
            Assert.InRange(surface.FinalDestination.Y, -1.2f, 0f);
            Assert.False(swimFlight.Volume.IsSolidWorld(new(5f, -0.9f, 0f)));

            // A target on the deep bed resolves to the surface above it.
            var bed = CreateHybridPlanner().Plan(navData, new(start, new(8f, -6f, 0f), true, 0.5f, AllowGroundFallback: false, StartInFlight: true));
            Assert.Equal(PathfindStatus.Complete, bed.Status);
            Assert.InRange(bed.FinalDestination.Y, -1.2f, 0f);
        }
        finally
        {
            swimGround.Release();
        }

        // Diveable water stays open, even where a swim surface covers the same spot.
        foreach (var materials in new ulong[][] { [0xA06400UL], [0x606400UL, 0xA06400UL] })
        {
            var (diveGround, diveFlight) = BuildLakeWithSeam(materials);
            Assert.True(new FlightSpatialQuery().IsConnected(diveFlight, start, hollow));
            diveGround.Release();
        }
    }

    private static (GroundNavData Ground, FlightNavData Flight) BuildLakeWithSeam
    (
        params ulong[] waterMaterials
    )
    {
        var scene = new BuildScene();
        scene.Meshes.Add("world-shell", CreateBoxMesh(MeshType.FileMesh, new(-50f, -30f, -20f), new(100f, 40f, 20f), 0x2000UL));
        scene.Meshes.Add("meadow-west", CreateQuadMesh(MeshType.Terrain, -50f, 0f, -20f, 20f, 0f, 0x7004UL));
        scene.Meshes.Add("bed-west", CreateQuadMesh(MeshType.Terrain, 0f, 18f, -20f, 20f, -6f, 0x7004UL));
        scene.Meshes.Add("bed-east", CreateQuadMesh(MeshType.Terrain, 22f, 40f, -20f, 20f, -6f, 0x7004UL));
        scene.Meshes.Add("bank-west", CreateBoxMesh(MeshType.FileMesh, new(-0.5f, -6f, -20f), new(0f, 0f, 20f), 0x2000UL));
        scene.Meshes.Add("bank-east", CreateBoxMesh(MeshType.FileMesh, new(40f, -6f, -20f), new(40.5f, 0f, 20f), 0x2000UL));
        scene.Meshes.Add("meadow-east", CreateQuadMesh(MeshType.Terrain, 40f, 60f, -20f, 20f, 0f, 0x7004UL));
        scene.Meshes.Add("mountain-face", CreateBoxMesh(MeshType.FileMesh, new(59.5f, 0f, -20f), new(60f, 20f, 20f), 0x2000UL));
        scene.Meshes.Add("mountain-top", CreateQuadMesh(MeshType.Terrain, 59.5f, 100f, -20f, 20f, 20f, 0x207004UL));
        scene.Meshes.Add("hollow-floor", CreateQuadMesh(MeshType.FileMesh, 66f, 74f, -6f, 6f, 2f, 0x7004UL));

        for (var i = 0; i < waterMaterials.Length; ++i)
            scene.Meshes.Add($"water-{i}", CreateQuadMesh(MeshType.Terrain, 0f, 40f, -20f, 20f, -0.6f, waterMaterials[i]));

        return (new GroundNavBuilder().Build("test-lake-seam", scene, new()), new FlightNavBuilder().Build("test-lake-seam", scene, new()));
    }

    [Fact]
    public void FlightBuilderHandlesFlatSlopedVerticalAndSplitRegions()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("flat-floor", CreateQuadMesh(MeshType.Terrain, -16f, 16f, -12f, 12f, 0f, 0x2000UL));
        scene.Meshes.Add("slope-ramp", CreateRampMesh(MeshType.Terrain, 2f, 10f, -6f, 6f, 0f, 4f, 0x2000UL));
        scene.Meshes.Add("wall-left", CreateBoxMesh(MeshType.FileMesh, new(-0.5f, 0f, -12f), new(0.5f, 8f, -2.5f), 0x2000UL));
        scene.Meshes.Add("wall-right", CreateBoxMesh(MeshType.FileMesh, new(-0.5f, 0f, 2.5f), new(0.5f, 8f, 12f), 0x2000UL));
        scene.Meshes.Add("water-surface", CreateQuadMesh(MeshType.FileMesh, -16f, 16f, -12f, 12f, 5f, 0xC02000UL));

        var flightData    = new FlightNavBuilder().Build("test-flight-shapes", scene, new());
        var flightQuery   = new FlightSpatialQuery();
        var flightPlanner = new FlightPlanner();

        Assert.True(flightData.Volume.IsSolidWorld(new(-8f, 0.2f, 0f)));
        Assert.True(flightData.Volume.IsSolidWorld(new(6f, 2.0f, 0f)));
        Assert.True(flightData.Volume.IsSolidWorld(new(0f, 4.0f, -6f)));
        Assert.True(flightData.Volume.IsSolidWorld(new(0f, 4.0f, 6f)));

        Assert.False(flightData.Volume.IsSolidWorld(new(-8f, 10f, 0f)));
        Assert.False(flightData.Volume.IsSolidWorld(new(0f, 4.0f, 0f)));
        Assert.False(flightData.Volume.IsSolidWorld(new(-8f, 5.0f, 0f)));

        var from = new Vector3(-8f, 4.0f, 0f);
        var to   = new Vector3(12f, 6.5f, 0f);
        Assert.True(flightQuery.IsConnected(flightData, from, to));

        var path = flightPlanner.Plan(flightData, new(from, to));
        Assert.True(path.Succeeded);
        Assert.NotEmpty(path.Steps);
    }

    [Fact]
    public void HybridPlannerFlightModeAddsTakeoffAndLandForGroundDestination()
    {
        var scene      = CreateOpenGround();
        var groundData = new GroundNavBuilder().Build("test-flight-land", scene, new());
        var flightData = new FlightNavBuilder().Build("test-flight-land", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-flight-land", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-8f, 0.5f, -8f);
            var to            = new Vector3(8f,  0.5f, 8f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowGroundFallback: false, StartInFlight: false));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Equal(NavigationMode.Flight, path.RequestedMode);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Takeoff);
            Assert.Equal(NavigationActionKind.Land, path.Steps[^1].Action);
            Assert.InRange(path.FinalDestination.Y, -0.5f, 0.5f);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerLandsWhenDestinationIsSlightlyOffGroundMesh()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -20f, 20f, -20f, 20f, 0f, 0x2000UL));
        scene.Meshes.Add("pillar", CreateBoxMesh(MeshType.FileMesh, new(7.5f, 0f, -0.5f), new(8.5f, 2.5f, 0.5f), 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-flight-offmesh-land", scene, new());
        var flightData = new FlightNavBuilder().Build("test-flight-offmesh-land", scene, new());

        try
        {
            var groundQuery   = new GroundSpatialQuery();
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-flight-offmesh-land", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-10f, 0.5f, 0f);
            var to            = new Vector3(8.0f, 0.3f, 0f); // inside pillar footprint, off eroded ground mesh

            Assert.False(groundQuery.IsPointOnMesh(groundData, to, halfExtentY: 1.0f));

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowGroundFallback: false, StartInFlight: false));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Equal(NavigationActionKind.Land, path.Steps[^1].Action);
            Assert.InRange(path.FinalDestination.Y, -0.5f, 0.5f);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerDoesNotLandForHighAerialDestination()
    {
        var scene      = CreateOpenGround();
        var groundData = new GroundNavBuilder().Build("test-flight-aerial", scene, new());
        var flightData = new FlightNavBuilder().Build("test-flight-aerial", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-flight-aerial", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-8f, 0.5f, 0f);
            var to            = new Vector3(8f, 12f, 0f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowGroundFallback: false, StartInFlight: false));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.DoesNotContain(path.Steps, step => step.Action == NavigationActionKind.Land);
            Assert.Equal(NavigationActionKind.Fly, path.Steps[^1].Action);
            Assert.InRange(path.FinalDestination.Y, 11.5f, 12.5f);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerAlreadyFlyingShortDistanceEmitsLandInsteadOfWalk()
    {
        var scene      = CreateOpenGround();
        var groundData = new GroundNavBuilder().Build("test-flight-short-land", scene, new());
        var flightData = new FlightNavBuilder().Build("test-flight-short-land", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-flight-short-land", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(0f, 1.5f, 0f);
            var to            = new Vector3(3f, 0.1f, 0f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowGroundFallback: true, StartInFlight: true));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Equal(NavigationMode.Flight, path.RequestedMode);
            Assert.DoesNotContain(path.Steps, step => step.Action == NavigationActionKind.Takeoff);
            Assert.DoesNotContain(path.Steps, step => step.Action == NavigationActionKind.Walk);
            Assert.Equal(NavigationActionKind.Land, path.Steps[^1].Action);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerUnderRoofDestinationLandsOutsideAndWalksInside()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -20f, 20f, -20f, 20f, 0f, 0x2000UL));
        scene.Meshes.Add("roof", CreateBoxMesh(MeshType.FileMesh, new(-4f, 1.8f, -4f), new(4f, 2.5f, 4f), 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-flight-under-roof", scene, new());
        var flightData = new FlightNavBuilder().Build("test-flight-under-roof", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-flight-under-roof", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-15f, 0.5f, 0f);
            var to            = new Vector3(0f, 0.1f, 0f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowGroundFallback: true, StartInFlight: false));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Equal(NavigationMode.Flight, path.RequestedMode);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Land);
            Assert.Equal(NavigationActionKind.Walk, path.Steps[^1].Action);
            Assert.InRange(path.FinalDestination.Y, -0.5f, 0.5f);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerLandsOnThinElevatedPlatformOffMeshTarget()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, -20f, 20f, -20f, 20f, 0f, 0x2000UL));
        scene.Meshes.Add("deck",   CreateQuadMesh(MeshType.FileMesh, -6f,  6f,  -6f,  6f,  6f, 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-flight-thin-deck", scene, new());
        var flightData = new FlightNavBuilder().Build("test-flight-thin-deck", scene, new());

        try
        {
            var groundQuery   = new GroundSpatialQuery();
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-flight-thin-deck", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-15f, 10f, 0f);
            var to            = new Vector3(5.85f, 6.2f, 0f);

            Assert.False(groundQuery.IsPointOnMesh(groundData, to, halfExtentY: 1.0f));

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowGroundFallback: false, StartInFlight: true));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Equal(NavigationActionKind.Land, path.Steps[^1].Action);
            Assert.InRange(path.FinalDestination.Y, 5.5f, 6.5f);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerCoastalRoofLandsOnDryGroundInsteadOfDiveableSea()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("shore",      CreateQuadMesh(MeshType.Terrain,  0f, 20f, -12f, 12f, 0f, 0x2000UL));
        scene.Meshes.Add("roof",       CreateBoxMesh(MeshType.FileMesh, new(0f, 1.8f, -5f), new(5f, 2.5f, 5f), 0x2000UL));
        scene.Meshes.Add("dive-entry", CreateQuadMesh(MeshType.FileMesh, -20f, 0f, -12f, 12f, 0f, 0x802000UL));
        scene.Meshes.Add("dive-exit",  CreateQuadMesh(MeshType.FileMesh, -20f, 0f, -12f, 12f, -1.5f, 0x1002000UL));
        scene.Meshes.Add("seabed",     CreateQuadMesh(MeshType.Terrain,  -20f, 0f, -12f, 12f, -12f, 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-coastal-roof", scene, new());
        var flightData = new FlightNavBuilder().Build("test-coastal-roof", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-coastal-roof", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-15f, 6f, 0f);
            var to            = new Vector3(1.5f, 0.1f, 0f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowDive: true, AllowGroundFallback: true, StartInFlight: true));

            Assert.True(path.Succeeded);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Land);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Walk);
            Assert.DoesNotContain(path.Steps, step => step.Action is NavigationActionKind.EnterDive or NavigationActionKind.ExitDive or NavigationActionKind.DiveMove);

            var landStep = path.Steps.First(step => step.Action == NavigationActionKind.Land);
            Assert.True(landStep.End.X >= 0f, $"Expected dry-land touchdown, got {landStep.End}");

            foreach (var step in path.Steps.Where(step => step.Action == NavigationActionKind.Fly))
            {
                Assert.False(groundData.DiveLayer.IsAtOrBelowDiveSurface(step.Start));
                Assert.False(groundData.DiveLayer.IsAtOrBelowDiveSurface(Vector3.Lerp(step.Start, step.End, 0.5f)));
                Assert.False(groundData.DiveLayer.IsAtOrBelowDiveSurface(step.End));
            }
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerSurfaceFlightDoesNotDipIntoDiveableSea()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("west-island", CreateQuadMesh(MeshType.Terrain, -22f, -12f, -12f, 12f, 0f, 0x2000UL));
        scene.Meshes.Add("east-island", CreateQuadMesh(MeshType.Terrain, 12f, 22f, -12f, 12f, 0f, 0x2000UL));
        scene.Meshes.Add("dive-entry",  CreateQuadMesh(MeshType.FileMesh, -12f, 12f, -12f, 12f, 0f, 0x802000UL));
        scene.Meshes.Add("dive-exit",   CreateQuadMesh(MeshType.FileMesh, -12f, 12f, -12f, 12f, -1.5f, 0x1002000UL));
        scene.Meshes.Add("seabed",      CreateQuadMesh(MeshType.Terrain, -12f, 12f, -12f, 12f, -15f, 0x2000UL));
        scene.Meshes.Add("barrier",     CreateBoxMesh(MeshType.FileMesh, new(-2f, 0f, -18f), new(2f, 8f, 18f), 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-sea-flight-no-dip", scene, new());
        var flightData = new FlightNavBuilder().Build("test-sea-flight-no-dip", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-sea-flight-no-dip", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-16f, 4f, 0f);
            var to            = new Vector3(16f, 4f, 0f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowDive: true, AllowGroundFallback: true, StartInFlight: true));

            Assert.True(path.Succeeded);
            Assert.DoesNotContain(path.Steps, step => step.Action is NavigationActionKind.EnterDive or NavigationActionKind.ExitDive or NavigationActionKind.DiveMove);

            foreach (var step in path.Steps.Where(step => step.Action == NavigationActionKind.Fly))
            {
                Assert.False(groundData.DiveLayer.IsAtOrBelowDiveSurface(step.Start));
                Assert.False(groundData.DiveLayer.IsAtOrBelowDiveSurface(Vector3.Lerp(step.Start, step.End, 0.5f)));
                Assert.False(groundData.DiveLayer.IsAtOrBelowDiveSurface(step.End));
            }
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void GroundPlannerReturnsCompleteStepWhenStartAndDestinationSnapToSamePoint()
    {
        var scene      = CreateQuadMesh(MeshType.Terrain, -10f, 10f, -10f, 10f, 0f, 0x2000UL);
        var buildScene = new BuildScene();
        buildScene.Meshes.Add("flat", scene);
        var groundData = new GroundNavBuilder().Build("test-ground-same-snap", buildScene, new());

        try
        {
            var planner = new GroundPlanner();
            var start   = new Vector3(0f, 0.5f, 0f);
            var end     = new Vector3(0f, 0.0f, 0f);

            var path = planner.Plan(groundData, LogicalLinkSet.Empty, new(start, end, DestinationTolerance: 0f));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);
            Assert.Equal(NavigationActionKind.Walk, path.Steps[^1].Action);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerYanxiaStyleSmallDiveHoleSurfacesWithAndWithoutFlight()
    {
        var scene = new BuildScene();
        // Seafloor around Y=-55
        scene.Meshes.Add("seabed", CreateQuadMesh(MeshType.Terrain, 380f, 430f, -320f, -270f, -55f, 0x7007UL));
        // 28x28m dive shaft: DiveEntry at Y=-0.6, DiveExit at Y=-20.0 (inverted normal like e3f2 0x1202400)
        scene.Meshes.Add("swim-surface", CreateQuadMesh(MeshType.Terrain, 380f, 430f, -320f, -270f, -0.6f, 0x606400UL));
        scene.Meshes.Add("dive-entry", CreateQuadMesh(MeshType.Terrain, 388f, 416f, -308f, -280f, -0.6f, 0xA06400UL));
        scene.Meshes.Add("dive-exit", CreateDownwardQuadMesh(MeshType.Terrain, 388f, 416f, -308f, -280f, -20.0f, 0x1202400UL));
        // Surrounding solid underwater overhang ring at Y=-20.0 (0x202000)
        scene.Meshes.Add("ceil-n", CreateQuadMesh(MeshType.Terrain, 380f, 430f, -320f, -308f, -20.0f, 0x202000UL));
        scene.Meshes.Add("ceil-s", CreateQuadMesh(MeshType.Terrain, 380f, 430f, -280f, -270f, -20.0f, 0x202000UL));
        scene.Meshes.Add("ceil-w", CreateQuadMesh(MeshType.Terrain, 380f, 388f, -308f, -280f, -20.0f, 0x202000UL));
        scene.Meshes.Add("ceil-e", CreateQuadMesh(MeshType.Terrain, 416f, 430f, -308f, -280f, -20.0f, 0x202000UL));
        // Dry shore ground east of the shaft
        scene.Meshes.Add("shore", CreateQuadMesh(MeshType.Terrain, 418f, 430f, -320f, -270f, -0.3f, 0x7004UL));

        var groundData = new GroundNavBuilder().Build("test-yanxia-dive-hole", scene, new());
        var flightData = new FlightNavBuilder().Build("test-yanxia-dive-hole", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-yanxia-dive-hole", groundData, flightData, LogicalLinkSet.Empty);
            var start         = new Vector3(398.46f, -29.23f, -288.65f);
            var waterTarget   = new Vector3(406.35f, -0.60f, -281.96f);
            var shoreTarget   = new Vector3(422.0f, -0.30f, -288.0f);

            // 1. PreferFlight=false to water surface with tol=0 and tol=0.05
            foreach (var tol in new[] { 0f, 0.05f })
            {
                var groundModePath = hybridPlanner.Plan
                (
                    navData,
                    new(start, waterTarget, false, tol, AllowDive: true, StartInDive: true, AllowGroundFallback: true)
                );
                Assert.True(groundModePath.Succeeded, $"PreferFlight=false tol={tol} failed: {groundModePath.Status}");
                Assert.Contains(groundModePath.Steps, step => step.Action == NavigationActionKind.DiveMove);
                Assert.Contains(groundModePath.Steps, step => step.Action == NavigationActionKind.ExitDive);
            }

            // 2. PreferFlight=true to water surface
            var flightModePath = hybridPlanner.Plan
            (
                navData,
                new(start, waterTarget, true, 0.05f, AllowDive: true, StartInDive: true, AllowGroundFallback: true)
            );
            Assert.True(flightModePath.Succeeded, $"PreferFlight=true failed: {flightModePath.Status}");
            Assert.Contains(flightModePath.Steps, step => step.Action == NavigationActionKind.DiveMove);
            Assert.Contains(flightModePath.Steps, step => step.Action == NavigationActionKind.ExitDive);

            // 3. PreferFlight=false to dry shore outside the 0x202000 overhang ring
            var shorePath = hybridPlanner.Plan
            (
                navData,
                new(start, shoreTarget, false, 0.05f, AllowDive: true, StartInDive: true, AllowGroundFallback: true)
            );
            Assert.True(shorePath.Succeeded, $"Shore path failed: {shorePath.Status}");
            var exitStep = shorePath.Steps.First(step => step.Action == NavigationActionKind.ExitDive);
            Assert.True(groundData.DiveLayer.TryGetTransitionAt(exitStep.Start.X, exitStep.Start.Z, out _, out _));
            Assert.False(flightData.Volume.IsSolidWorld(exitStep.Start));
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerYanxiaStyleUnderwaterCaveOutsideDiveLayerBounds()
    {
        var scene = new BuildScene();
        // Dive shaft & seafloor matching e3f2
        scene.Meshes.Add("seabed", CreateQuadMesh(MeshType.Terrain, 355f, 430f, -320f, -270f, -65f, 0x7007UL));
        scene.Meshes.Add("swim-surface", CreateQuadMesh(MeshType.Terrain, 380f, 430f, -320f, -270f, -0.6f, 0x606400UL));
        scene.Meshes.Add("dive-entry", CreateQuadMesh(MeshType.Terrain, 388f, 416f, -308f, -280f, -0.6f, 0xA06400UL));
        scene.Meshes.Add("dive-exit", CreateDownwardQuadMesh(MeshType.Terrain, 388f, 416f, -308f, -280f, -20.0f, 0x1202400UL));
        // Overhang ceiling around the shaft
        scene.Meshes.Add("ceil-n", CreateQuadMesh(MeshType.Terrain, 380f, 430f, -320f, -308f, -20.0f, 0x202000UL));
        scene.Meshes.Add("ceil-s", CreateQuadMesh(MeshType.Terrain, 380f, 430f, -280f, -270f, -20.0f, 0x202000UL));
        scene.Meshes.Add("ceil-e", CreateQuadMesh(MeshType.Terrain, 416f, 430f, -308f, -280f, -20.0f, 0x202000UL));
        // Sealed underwater cave tunnel extending west from the shaft (X=[355, 388], Z=[-320, -280], floor=-65, roof=-36, hill above=+5)
        scene.Meshes.Add("cave-roof", CreateDownwardQuadMesh(MeshType.Terrain, 355f, 388f, -320f, -280f, -36.0f, 0x7004UL));
        scene.Meshes.Add("cave-hill", CreateQuadMesh(MeshType.Terrain, 355f, 388f, -320f, -280f, 5.0f, 0x7002UL));
        scene.Meshes.Add("cave-wall-w", CreateBoxMesh(MeshType.Terrain, new(354f, -66f, -321f), new(355f, 6f, -279f), 0x7004UL));
        scene.Meshes.Add("cave-wall-n", CreateBoxMesh(MeshType.Terrain, new(355f, -66f, -321f), new(431f, 6f, -320f), 0x7004UL));
        scene.Meshes.Add("cave-wall-s", CreateBoxMesh(MeshType.Terrain, new(355f, -66f, -280f), new(431f, 6f, -279f), 0x7004UL));
        scene.Meshes.Add("cave-wall-e", CreateBoxMesh(MeshType.Terrain, new(387f, -36f, -321f), new(388f, 6f, -279f), 0x7004UL));
        scene.Meshes.Add("shaft-wall-e", CreateBoxMesh(MeshType.Terrain, new(416f, -66f, -321f), new(417f, 6f, -279f), 0x7004UL));

        var groundData = new GroundNavBuilder().Build("test-yanxia-dive-cave", scene, new());
        var flightData = new FlightNavBuilder().Build("test-yanxia-dive-cave", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-yanxia-dive-cave", groundData, flightData, LogicalLinkSet.Empty);
            var start         = new Vector3(406.5249f, -24.80011f, -281.86337f);
            var caveTarget    = new Vector3(365.84177f, -50.164906f, -309.3022f);

            Assert.False(groundData.DiveLayer.IsUnderwater(caveTarget));

            // 1. From inside the dive shaft to the underwater cave (both PreferFlight=true and false)
            foreach (var preferFlight in new[] { true, false })
            {
                var path = hybridPlanner.Plan
                (
                    navData,
                    new(start, caveTarget, preferFlight, 0.25f, AllowDive: true, StartInDive: true, AllowGroundFallback: true)
                );

                Assert.True(path.Succeeded, $"Shaft->cave PreferFlight={preferFlight} failed: {path.Status}");
                Assert.NotEmpty(path.Steps);
                Assert.All(path.Steps, step => Assert.Equal(NavigationActionKind.DiveMove, step.Action));
            }

            // 2. From above the surface to the underwater cave (PreferFlight=true)
            var surfaceFlyPath = hybridPlanner.Plan
            (
                navData,
                new(new(400f, 5f, -288f), caveTarget, true, 0.25f, AllowDive: true, StartInDive: false, AllowGroundFallback: true, StartInFlight: true)
            );
            Assert.True(surfaceFlyPath.Succeeded, $"Surface(fly)->cave failed: {surfaceFlyPath.Status}");
            Assert.Contains(surfaceFlyPath.Steps, step => step.Action == NavigationActionKind.EnterDive);
            Assert.Equal(NavigationActionKind.DiveMove, surfaceFlyPath.Steps[^1].Action);

            // 3. From water surface to the underwater cave (PreferFlight=false)
            var surfaceSwimPath = hybridPlanner.Plan
            (
                navData,
                new(new(406f, -0.6f, -282f), caveTarget, false, 0.25f, AllowDive: true, StartInDive: false, AllowGroundFallback: true, StartInFlight: false)
            );
            Assert.True(surfaceSwimPath.Succeeded, $"Surface(swim)->cave failed: {surfaceSwimPath.Status}");
            Assert.Contains(surfaceSwimPath.Steps, step => step.Action == NavigationActionKind.EnterDive);
            Assert.Equal(NavigationActionKind.DiveMove, surfaceSwimPath.Steps[^1].Action);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerCloseLowFlightToGroundLandsDirectlyWithoutClimbing()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, 675f, 705f, 195f, 225f, 10.29f, 0x7002UL));

        var groundData = new GroundNavBuilder().Build("test-close-low-land", scene, new());
        var flightData = new FlightNavBuilder().Build("test-close-low-land", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-close-low-land", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(689.62f, 10.66f, 211.93f);
            var to            = new Vector3(689.89f, 10.34f, 210.91f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0f, AllowGroundFallback: true, StartInFlight: true));

            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Single(path.Steps);
            Assert.Equal(NavigationActionKind.Land, path.Steps[0].Action);
            Assert.InRange(path.FinalDestination.Y, 10.2f, 10.4f);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void HybridPlannerSeaSurfaceDestinationStaysInFlightWithoutLanding()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("dive-entry", CreateQuadMesh(MeshType.FileMesh, -20f, 0f, -12f, 12f, 0f, 0x802000UL));
        scene.Meshes.Add("dive-exit",  CreateQuadMesh(MeshType.FileMesh, -20f, 0f, -12f, 12f, -1.5f, 0x1002000UL));
        scene.Meshes.Add("seabed",     CreateQuadMesh(MeshType.Terrain, -20f, 0f, -12f, 12f, -12f, 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-sea-surface-fly", scene, new());
        var flightData = new FlightNavBuilder().Build("test-sea-surface-fly", scene, new());

        try
        {
            var hybridPlanner = CreateHybridPlanner();
            var navData       = new NavData("test-sea-surface-fly", groundData, flightData, LogicalLinkSet.Empty);
            var from          = new Vector3(-15f, 6f, 0f);
            var to            = new Vector3(-5f, 0.8f, 0f);

            var path = hybridPlanner.Plan(navData, new(from, to, true, 0.5f, AllowDive: true, AllowGroundFallback: true, StartInFlight: true));

            Assert.True(path.Succeeded);
            Assert.DoesNotContain(path.Steps, step => step.Action == NavigationActionKind.Land);
            Assert.Equal(NavigationActionKind.Fly, path.Steps[^1].Action);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void FlightPlannerWithSurfaceFloorStaysAboveDiveSurfaceFromWaterSurfaceStart()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("dive-entry", CreateQuadMesh(MeshType.FileMesh, 0f, 60f, 0f, 20f, -0.6f, 0xA06400UL));
        scene.Meshes.Add("dive-exit",  CreateDownwardQuadMesh(MeshType.FileMesh, 0f, 60f, 0f, 20f, -20.0f, 0x1202400UL));
        scene.Meshes.Add("seabed",     CreateQuadMesh(MeshType.Terrain, 0f, 60f, 0f, 20f, -38.0f, 0x207404UL));
        // Small surface obstacle forcing the planner to go around rather than just direct LOS.
        scene.Meshes.Add("pillar", CreateBoxMesh(MeshType.FileMesh, new(25f, -5f, 7f), new(29f, 15f, 13f), 0x2000UL));

        var groundData = new GroundNavBuilder().Build("test-surface-floor-water-start", scene, new());
        var flightData = new FlightNavBuilder().Build("test-surface-floor-water-start", scene, new());

        try
        {
            var flightPlanner = new FlightPlanner();
            var surfaceY      = -0.6f + DiveLayerData.SURFACE_FLIGHT_CLEARANCE;
            var from          = new Vector3(10f, -0.4f, 10f);
            var to            = new Vector3(45f, -1.11f, 10f);

            var path = flightPlanner.Plan
            (
                flightData,
                new(from, to, 0.25f, null, groundData.DiveLayer)
            );

            Assert.True(path.Succeeded);
            Assert.NotEmpty(path.Steps);
            Assert.All(path.Steps, step =>
            {
                Assert.True(step.Start.Y >= surfaceY - 1e-3f, $"Step start dipped below surface: {step.Start} (floor={surfaceY})");
                Assert.True(step.End.Y   >= surfaceY - 1e-3f, $"Step end dipped below surface: {step.End} (floor={surfaceY})");
            });
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void DiveLayerDataAndFlightPlannerRespectDiveEntryOnlySurfaceFloor()
    {
        var entryHeights = Enumerable.Repeat(-0.6f, 30 * 10).ToArray();
        var exitHeights  = Enumerable.Repeat(float.NaN, 30 * 10).ToArray();
        var diveLayer    = new DiveLayerData(0f, 0f, 2f, 30, 10, entryHeights, exitHeights);
        var surfaceY     = -0.6f + DiveLayerData.SURFACE_FLIGHT_CLEARANCE;

        Assert.True(diveLayer.TryGetDiveSurfaceY(10f, 10f, out var sampled));
        Assert.Equal(surfaceY, sampled, 3);

        var scene = new BuildScene();
        scene.Meshes.Add("dive-entry", CreateQuadMesh(MeshType.FileMesh, 0f, 60f, 0f, 20f, -0.6f, 0xA06400UL));
        scene.Meshes.Add("seabed",     CreateQuadMesh(MeshType.Terrain, 0f, 60f, 0f, 20f, -38.0f, 0x207404UL));
        scene.Meshes.Add("pillar",     CreateBoxMesh(MeshType.FileMesh, new(25f, -5f, 7f), new(29f, 15f, 13f), 0x2000UL));

        var flightData = new FlightNavBuilder().Build("test-dive-entry-only-surface-floor", scene, new());
        var path = new FlightPlanner().Plan
        (
            flightData,
            new(new(10f, -0.1f, 10f), new(45f, -3.75f, 10f), 0.25f, null, diveLayer)
        );

        Assert.True(path.Succeeded);
        Assert.NotEmpty(path.Steps);
        Assert.All(path.Steps, step =>
        {
            Assert.True(step.Start.Y >= surfaceY - 1e-3f, $"Step start dipped below DiveEntry-only surface: {step.Start} (floor={surfaceY})");
            Assert.True(step.End.Y   >= surfaceY - 1e-3f, $"Step end dipped below DiveEntry-only surface: {step.End} (floor={surfaceY})");
        });
    }

    private static HybridPlanner CreateHybridPlanner() =>
        new
        (
            new GroundPlanner(),
            new FlightPlanner(),
            new GroundSpatialQuery(),
            new FlightSpatialQuery()
        );

    private static Mesh CreateDownwardQuadMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    minZ,
        float    maxZ,
        float    y,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var part = new MeshPart
        {
            Vertices =
            [
                new(minX, y, minZ),
                new(maxX, y, minZ),
                new(maxX, y, maxZ),
                new(minX, y, maxZ)
            ],
            Primitives =
            [
                new(0, 1, 2, flags, material),
                new(0, 2, 3, flags, material)
            ],
            LocalBounds = new(new(minX, y, minZ), new(maxX, y, maxZ))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(4, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    private static Mesh CreateRollingHillMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    minZ,
        float    maxZ,
        float    peakY,
        ulong    material
    )
    {
        const int SEGMENTS = 28;
        var flags      = CollisionMaterial.GetFlags(material);
        var vertices   = new List<Vector3>((SEGMENTS + 1) * 2);
        var primitives = new List<Primitive>(SEGMENTS * 2);

        for (var i = 0; i <= SEGMENTS; ++i)
        {
            var t = (float)i / SEGMENTS;
            var x = minX + ((maxX - minX) * t);
            var y = peakY * MathF.Sin(MathF.PI * t);
            vertices.Add(new(x, y, minZ));
            vertices.Add(new(x, y, maxZ));
        }

        for (var i = 0; i < SEGMENTS; ++i)
        {
            var a = i * 2;
            var b = a + 1;
            var c = a + 2;
            var d = a + 3;
            primitives.Add(new(a, d, c, flags, material));
            primitives.Add(new(a, b, d, flags, material));
        }

        var part = new MeshPart
        {
            Vertices    = vertices,
            Primitives  = primitives,
            LocalBounds = new(new(minX, 0f, minZ), new(maxX, peakY, maxZ))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(5, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    private static Mesh CreateRampMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    minZ,
        float    maxZ,
        float    startY,
        float    endY,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var part = new MeshPart
        {
            Vertices =
            [
                new(minX, startY, minZ),
                new(maxX, endY,   minZ),
                new(maxX, endY,   maxZ),
                new(minX, startY, maxZ)
            ],
            Primitives =
            [
                new(0, 2, 1, flags, material),
                new(0, 3, 2, flags, material)
            ],
            LocalBounds = new(new(minX, MathF.Min(startY, endY), minZ), new(maxX, MathF.Max(startY, endY), maxZ))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(3, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    private static float DistanceToBoxXZ
    (
        Vector3 p,
        float   minX,
        float   maxX,
        float   minZ,
        float   maxZ
    )
    {
        var dx = MathF.Max(MathF.Max(minX - p.X, 0f), p.X - maxX);
        var dz = MathF.Max(MathF.Max(minZ - p.Z, 0f), p.Z - maxZ);
        return MathF.Sqrt((dx * dx) + (dz * dz));
    }

    private static Mesh CreateQuadMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    minZ,
        float    maxZ,
        float    y,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var part = new MeshPart
        {
            Vertices =
            [
                new(minX, y, minZ),
                new(maxX, y, minZ),
                new(maxX, y, maxZ),
                new(minX, y, maxZ)
            ],
            Primitives =
            [
                new(0, 2, 1, flags, material),
                new(0, 3, 2, flags, material)
            ],
            LocalBounds = new(new(minX, y, minZ), new(maxX, y, maxZ))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(1, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    private static Mesh CreateBoxMesh
    (
        MeshType meshType,
        Vector3  min,
        Vector3  max,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var part = new MeshPart
        {
            Vertices =
            [
                new(min.X, min.Y, min.Z),
                new(min.X, min.Y, max.Z),
                new(max.X, min.Y, min.Z),
                new(max.X, min.Y, max.Z),
                new(min.X, max.Y, min.Z),
                new(min.X, max.Y, max.Z),
                new(max.X, max.Y, min.Z),
                new(max.X, max.Y, max.Z)
            ],
            Primitives =
            [
                new(0, 2, 1, flags, material),
                new(1, 2, 3, flags, material),
                new(5, 7, 4, flags, material),
                new(4, 7, 6, flags, material),
                new(0, 1, 4, flags, material),
                new(4, 1, 5, flags, material),
                new(2, 6, 3, flags, material),
                new(3, 6, 7, flags, material),
                new(0, 4, 2, flags, material),
                new(2, 4, 6, flags, material),
                new(1, 3, 5, flags, material),
                new(5, 3, 7, flags, material)
            ],
            LocalBounds = new(min, max)
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(2, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    [Fact]
    public void GroundPlannerWalksUpRampInsteadOfSideJumpingOntoIt()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.FileMesh, -10f, 20f, -10f, 12f, 0f, mat));
        scene.Meshes.Add("ramp", CreateSolidRampWedgeMesh(MeshType.FileMesh, 0f, 8f, 0f, 4f, 0f, 2.0f, mat));
        scene.Meshes.Add("platform", CreateBoxMesh(MeshType.FileMesh, new(8f, -1f, 0f), new(16f, 2.0f, 4f), mat));

        var data = new GroundNavBuilder().Build("test-ramp-no-side-jump", scene, new());

        try
        {
            Assert.True(data.GeneratedUpwardJumpLinkCount > 0, "Expected side-jump links onto ramp to exist");

            var planner = new GroundPlanner();

            var nearRamp = planner.Plan(data, LogicalLinkSet.Empty, new(new(-2f, 0.2f, -1.5f), new(12f, 2.2f, 2f)));
            Assert.Equal(PathfindStatus.Complete, nearRamp.Status);
            Assert.DoesNotContain(nearRamp.Steps, step => step.Action == NavigationActionKind.Jump);

            var besideRamp = planner.Plan(data, LogicalLinkSet.Empty, new(new(0.5f, 0.2f, -1.5f), new(12f, 2.2f, 2f)));
            Assert.Equal(PathfindStatus.Complete, besideRamp.Status);
            Assert.DoesNotContain(besideRamp.Steps, step => step.Action == NavigationActionKind.Jump);
        }
        finally
        {
            data.Release();
        }
    }

    private static Mesh CreateSolidRampWedgeMesh
    (
        MeshType meshType,
        float    minX,
        float    maxX,
        float    minZ,
        float    maxZ,
        float    minY,
        float    maxY,
        ulong    material
    )
    {
        var flags = CollisionMaterial.GetFlags(material);
        var part = new MeshPart
        {
            Vertices =
            [
                new(minX, minY, minZ), // 0: low-front
                new(maxX, minY, minZ), // 1: high-base-front
                new(maxX, maxY, minZ), // 2: high-top-front
                new(minX, minY, maxZ), // 3: low-back
                new(maxX, minY, maxZ), // 4: high-base-back
                new(maxX, maxY, maxZ)  // 5: high-top-back
            ],
            Primitives =
            [
                // slope (+Y normal)
                new(0, 5, 2, flags, material),
                new(0, 3, 5, flags, material),
                // -Z side wall
                new(0, 2, 1, flags, material),
                // +Z side wall
                new(3, 4, 5, flags, material),
                // +X back wall
                new(1, 2, 5, flags, material),
                new(1, 5, 4, flags, material),
                // -Y bottom
                new(0, 1, 4, flags, material),
                new(0, 4, 3, flags, material)
            ],
            LocalBounds = new(new(minX, minY, minZ), new(maxX, maxY, maxZ))
        };
        var mesh = new Mesh
        {
            MeshType    = meshType,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(3, Matrix4x3.Identity, part.LocalBounds, material, PrimitiveFlags.None, PrimitiveFlags.None));
        return mesh;
    }

    [Fact]
    public void ForceWalkableNarrowIsolatedFloorGeneratesNavmeshAndSupportsManualJump()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.FileMesh, -10f, 10f, -10f, 10f, 0f, mat));

        var narrowFloor = CreateQuadMesh(MeshType.FileMesh, 2.0f, 2.6f, 0.0f, 1.0f, 1.5f, mat);
        narrowFloor.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("narrow-peg", narrowFloor);

        var data = new GroundNavBuilder().Build("test-force-walkable-narrow-peg", scene, new());

        try
        {
            var links = new LogicalLinkSet
            (
                [new LogicalLink(0, new(1.0f, 0f, 0.5f), new(2.3f, 1.5f, 0.5f), LogicalLinkKind.Jump, false, 0f, 0f)]
            );
            var result = new GroundPlanner().Plan(data, links, new(new(0f, 0.2f, 0.5f), new(2.3f, 1.6f, 0.5f)));

            Assert.Equal(PathfindStatus.Complete, result.Status);
            Assert.Contains(result.Steps, s => s.Action == NavigationActionKind.Jump);
            Assert.True(result.FinalDestination.Y >= 1.2f, $"Expected final Y >= 1.2, got {result.FinalDestination.Y}");
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void ManualJumpLogicalLinkWithZeroIdIsNotBypassedByDetourRefinement()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.FileMesh, -10f, 20f, -10f, 12f, 0f, mat));
        scene.Meshes.Add("ramp", CreateSolidRampWedgeMesh(MeshType.FileMesh, 0f, 8f, 0f, 4f, 0f, 2.0f, mat));
        scene.Meshes.Add("platform", CreateBoxMesh(MeshType.FileMesh, new(8f, -1f, 0f), new(16f, 2.0f, 4f), mat));

        var data = new GroundNavBuilder().Build("test-manual-jump-no-bypass", scene, new() { GenerateUpwardJumpLinks = false });

        try
        {
            var links = new LogicalLinkSet
            (
                [new LogicalLink(0, new(1.0f, 0f, -1.5f), new(9.0f, 2.0f, 1.0f), LogicalLinkKind.Jump, false, 0f, 0f)]
            );
            var result = new GroundPlanner().Plan(data, links, new(new(0.5f, 0.2f, -1.5f), new(12f, 2.2f, 2f)));

            Assert.Equal(PathfindStatus.Complete, result.Status);
            Assert.Contains(result.Steps, s => s.Action == NavigationActionKind.Jump);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void ManualLogicalLinkPreservesAuthoredEndpointHeightsAgainstVoxelQuantization()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        var lower = CreateQuadMesh(MeshType.FileMesh, -2f, 2f, -2f, 2f, 17.41f, mat);
        lower.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("lower", lower);

        var upper = CreateQuadMesh(MeshType.FileMesh, 1f, 4f, -2f, 2f, 19.21f, mat);
        upper.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("upper", upper);

        var data = new GroundNavBuilder().Build("test-manual-link-preserve-y", scene, new() { GenerateUpwardJumpLinks = false });

        try
        {
            var links = new LogicalLinkSet
            (
                [new LogicalLink(1, new(0f, 17.41f, 0f), new(2.5f, 19.21f, 0f), LogicalLinkKind.Jump, false, 0f, 0f)]
            );
            var result = new GroundPlanner().Plan(data, links, new(new(-0.5f, 17.41f, 0f), new(3.0f, 19.21f, 0f)));

            Assert.Equal(PathfindStatus.Complete, result.Status);
            var jumpStep = Assert.Single(result.Steps, s => s.Action == NavigationActionKind.Jump);
            Assert.InRange(MathF.Abs(jumpStep.Start.Y - 17.41f), 0f, 0.001f);
            Assert.InRange(MathF.Abs(jumpStep.End.Y - 19.21f), 0f, 0.001f);
            Assert.True(jumpStep.End.Y - jumpStep.Start.Y <= WorldCharacterPhysics.JUMP_HEIGHT);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void ManualJumpSeparatesAuthoredSlopeLipFromErodedNavmeshExit()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        var lower = CreateQuadMesh(MeshType.FileMesh, -1f, 2f, -2f, 2f, 20.91f, mat);
        lower.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("lower", lower);

        // ~33.5° rising roof ramp starting at X=2.0, Y=22.65 up to X=6.0, Y=25.30.
        // Erosion pushes the walkable mesh edge upslope (>0.35m above the authored eave lip).
        scene.Meshes.Add("roof-ramp", CreateSolidRampWedgeMesh(MeshType.FileMesh, 2f, 6f, -2f, 2f, 22.65f, 25.30f, mat));

        var data = new GroundNavBuilder().Build("test-manual-jump-slope-lip", scene, new() { GenerateUpwardJumpLinks = false });

        try
        {
            var authoredStart = new Vector3(1.1f, 20.910149f, 0f);
            var authoredEnd   = new Vector3(2.08f, 22.684814f, 0f);
            var links = new LogicalLinkSet
            (
                [new LogicalLink(1, authoredStart, authoredEnd, LogicalLinkKind.Jump, false, 0f, 0f)]
            );
            var result = new GroundPlanner().Plan(data, links, new(new(0.2f, 20.91f, 0f), new(4.5f, 24.3f, 0f)));

            Assert.Equal(PathfindStatus.Complete, result.Status);
            var jumpIndex = -1;

            for (var i = 0; i < result.Steps.Count; ++i)
            {
                if (result.Steps[i].Action == NavigationActionKind.Jump)
                {
                    jumpIndex = i;
                    break;
                }
            }

            Assert.True(jumpIndex >= 0);
            var jumpStep = result.Steps[jumpIndex];
            Assert.True(Vector3.Distance(jumpStep.Start, authoredStart) <= 0.001f, $"Expected Start={authoredStart}, got {jumpStep.Start}");
            Assert.True(Vector3.Distance(jumpStep.End,   authoredEnd)   <= 0.001f, $"Expected End={authoredEnd}, got {jumpStep.End}");
            Assert.True(jumpStep.End.Y - jumpStep.Start.Y <= WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT);

            Assert.True(jumpIndex + 1 < result.Steps.Count);
            var walkAfterJump = result.Steps[jumpIndex + 1];
            Assert.Equal(NavigationActionKind.Walk, walkAfterJump.Action);
            Assert.True(Vector3.Distance(walkAfterJump.Start, jumpStep.End) <= 0.001f, $"Expected walk Start={jumpStep.End}, got {walkAfterJump.Start}");
            Assert.True(result.FinalDestination.X >= 4.0f && result.FinalDestination.Y >= 23.8f);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void ChainedManualJumpOverRailingUsesVirtualRelayWithoutSnappingThroughWallOrUpLayer()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        var lowerRoof = CreateQuadMesh(MeshType.FileMesh, -6f, 0f, -2f, 2f, 25.46f, mat);
        lowerRoof.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("lower-roof", lowerRoof);

        var platform = CreateQuadMesh(MeshType.FileMesh, 1.0f, 6.0f, -2f, 2f, 26.60f, mat);
        platform.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("platform", platform);

        // Solid railing wall separating the tiny outer ledge (X=0.45, Y=26.60) from the platform behind it.
        scene.Meshes.Add("railing-wall", CreateBoxMesh(MeshType.FileMesh, new(0.6f, 26.60f, -2f), new(1.0f, 27.76f, 2f), mat));

        var railingTop = CreateQuadMesh(MeshType.FileMesh, 0.6f, 1.2f, -2f, 2f, 27.76f, mat);
        railingTop.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("railing-top", railingTop);

        var data = new GroundNavBuilder().Build("test-chained-relay-railing", scene, new() { GenerateUpwardJumpLinks = false });

        try
        {
            var bStart1End = new Vector3(0.45f, 26.60f, 0f);
            var bStart2End = new Vector3(0.90f, 27.76f, 0f);
            var links = new LogicalLinkSet
            (
                [
                    new LogicalLink(1, new(-0.2f, 25.46f, 0f), bStart1End, LogicalLinkKind.Jump, false, 0f, 0f),
                    new LogicalLink(2, bStart1End,              bStart2End, LogicalLinkKind.Jump, false, 0f, 0f)
                ]
            );

            // 1. From lower roof to platform behind the railing: must keep both chained jumps via virtual relay.
            var fullPath = new GroundPlanner().Plan(data, links, new(new(-3.0f, 25.46f, 0f), new(4.5f, 26.60f, 0f)));
            Assert.Equal(PathfindStatus.Complete, fullPath.Status);

            var jumps = fullPath.Steps.Where(s => s.Action == NavigationActionKind.Jump).ToList();
            Assert.Equal(2, jumps.Count);
            Assert.True(Vector3.Distance(jumps[0].End,   bStart1End) <= 0.001f, $"Expected BStart1.End={bStart1End}, got {jumps[0].End}");
            Assert.True(Vector3.Distance(jumps[1].Start, bStart1End) <= 0.001f, $"Expected BStart2.Start={bStart1End}, got {jumps[1].Start}");
            Assert.True(Vector3.Distance(jumps[1].End,   bStart2End) <= 0.001f, $"Expected BStart2.End={bStart2End}, got {jumps[1].End}");

            var firstJumpIdx = fullPath.Steps.ToList().FindIndex(s => s.Action == NavigationActionKind.Jump);
            Assert.Equal(NavigationActionKind.Jump, fullPath.Steps[firstJumpIdx + 1].Action);

            // 2. Starting directly on the off-mesh ledge must take BStart2 up onto the railing rather than phasing through the wall.
            var ledgePath = new GroundPlanner().Plan(data, links, new(new(0.30f, 26.60f, 0f), new(4.5f, 26.60f, 0f)));
            Assert.Equal(PathfindStatus.Complete, ledgePath.Status);
            Assert.Equal(NavigationActionKind.Jump, ledgePath.Steps[0].Action);
            Assert.True(Vector3.Distance(ledgePath.Steps[0].End, bStart2End) <= 0.001f, $"Expected jump onto railing {bStart2End}, got {ledgePath.Steps[0].End}");
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void ChainedManualJumpAndDropWorksWithoutAnyAuxiliaryLedgeOrRailingFloor()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        var lowerRoof = CreateQuadMesh(MeshType.FileMesh, -6f, 0f, -2f, 2f, 25.46f, mat);
        lowerRoof.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("lower-roof", lowerRoof);

        // Solid railing wall separating the tiny outer ledge (X=0.45, Y=26.60) from the platform behind it.
        // Intentionally NO L5 ledge floor and NO L6 railing-top floor.
        scene.Meshes.Add("railing-wall", CreateBoxMesh(MeshType.FileMesh, new(0.6f, 26.60f, -2f), new(1.0f, 27.76f, 2f), mat));

        var platform = CreateQuadMesh(MeshType.FileMesh, 1.0f, 6.0f, -2f, 2f, 26.60f, mat);
        platform.Instances[0].ForceSetPrimFlags |= PrimitiveFlags.ForceWalkable;
        scene.Meshes.Add("platform", platform);

        var data = new GroundNavBuilder().Build("test-chained-jump-jump-drop-no-aux", scene, new() { GenerateUpwardJumpLinks = false });

        try
        {
            var entryPt = new Vector3(-0.2f, 25.46f, 0f);
            var ledgePt = new Vector3(0.45f, 26.60f, 0f);
            var railPt  = new Vector3(0.90f, 27.76f, 0f);
            var dropPt  = new Vector3(1.60f, 26.60f, 0f);

            var links = new LogicalLinkSet
            (
                [
                    new LogicalLink(1, entryPt, ledgePt, LogicalLinkKind.Jump, false, 0f, 0f),
                    new LogicalLink(2, ledgePt, railPt,  LogicalLinkKind.Jump, false, 0f, 0f),
                    new LogicalLink(3, railPt,  dropPt,  LogicalLinkKind.Drop, false, 0f, 0f)
                ]
            );

            // 1. From lower roof to platform behind the railing: Jump(A->M) -> Jump(M->B) -> Drop(B->D) -> Walk.
            var fullPath = new GroundPlanner().Plan(data, links, new(new(-3.0f, 25.46f, 0f), new(4.5f, 26.60f, 0f)));
            Assert.Equal(PathfindStatus.Complete, fullPath.Status);

            var firstJumpIdx = fullPath.Steps.ToList().FindIndex(s => s.Action == NavigationActionKind.Jump);
            Assert.True(firstJumpIdx >= 0);
            Assert.True(firstJumpIdx + 2 < fullPath.Steps.Count);
            Assert.Equal(NavigationActionKind.Jump, fullPath.Steps[firstJumpIdx].Action);
            Assert.Equal(NavigationActionKind.Jump, fullPath.Steps[firstJumpIdx + 1].Action);
            Assert.Equal(NavigationActionKind.Drop, fullPath.Steps[firstJumpIdx + 2].Action);
            Assert.True(Vector3.Distance(fullPath.Steps[firstJumpIdx].End,       ledgePt) <= 0.001f);
            Assert.True(Vector3.Distance(fullPath.Steps[firstJumpIdx + 1].Start, ledgePt) <= 0.001f);
            Assert.True(Vector3.Distance(fullPath.Steps[firstJumpIdx + 1].End,   railPt)  <= 0.001f);
            Assert.True(Vector3.Distance(fullPath.Steps[firstJumpIdx + 2].Start, railPt)  <= 0.001f);
            Assert.True(Vector3.Distance(fullPath.Steps[firstJumpIdx + 2].End,   dropPt)  <= 0.001f);

            // 2. Starting directly on the off-mesh ledge must begin with Jump(M->B) -> Drop(B->D).
            var ledgePath = new GroundPlanner().Plan(data, links, new(new(0.35f, 26.60f, 0f), new(4.5f, 26.60f, 0f)));
            Assert.Equal(PathfindStatus.Complete, ledgePath.Status);
            Assert.True(ledgePath.Steps.Count >= 2);
            Assert.Equal(NavigationActionKind.Jump, ledgePath.Steps[0].Action);
            Assert.Equal(NavigationActionKind.Drop, ledgePath.Steps[1].Action);
            Assert.True(Vector3.Distance(ledgePath.Steps[0].End, railPt) <= 0.001f);
            Assert.True(Vector3.Distance(ledgePath.Steps[1].End, dropPt) <= 0.001f);

            // 3. Starting below the ledge (same XZ, Y=25.14) must NOT jump directly from M->B.
            var belowPath = new GroundPlanner().Plan(data, links, new(new(0.35f, 25.14f, 0f), new(4.5f, 26.60f, 0f)));
            Assert.False(belowPath.Steps.Count > 0 &&
                         belowPath.Steps[0].Action == NavigationActionKind.Jump &&
                         Vector3.Distance(belowPath.Steps[0].End, railPt) <= 0.05f);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerWalksUpAndDownStairsInsteadOfJumpingOntoSideBalustrade()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Wide ramp (X: 0..18, Z: 0..6, Y: 0..5.5) with flat landings and a slightly raised sloped balustrade (Z: 6..7.6, +0.85m).
        scene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(-8f, -1f, -2f), new(0f, 0f, 8f), mat));
        scene.Meshes.Add("ramp", CreateSolidRampWedgeMesh(MeshType.FileMesh, 0f, 18f, 0f, 6f, 0f, 5.5f, mat));
        scene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(18f, -1f, -2f), new(26f, 5.5f, 8f), mat));

        var balustradePart = new MeshPart
        {
            Vertices =
            [
                new(0f,  0f,    6f),
                new(18f, 0f,    6f),
                new(18f, 6.35f, 6f),
                new(0f,  0.85f, 6f),
                new(0f,  0f,    7.6f),
                new(18f, 0f,    7.6f),
                new(18f, 6.35f, 7.6f),
                new(0f,  0.85f, 7.6f)
            ],
            Primitives =
            [
                new(3, 6, 2, CollisionMaterial.GetFlags(mat), mat),
                new(3, 7, 6, CollisionMaterial.GetFlags(mat), mat),
                new(0, 2, 1, CollisionMaterial.GetFlags(mat), mat),
                new(0, 3, 2, CollisionMaterial.GetFlags(mat), mat),
                new(4, 5, 6, CollisionMaterial.GetFlags(mat), mat),
                new(4, 6, 7, CollisionMaterial.GetFlags(mat), mat),
                new(0, 7, 3, CollisionMaterial.GetFlags(mat), mat),
                new(0, 4, 7, CollisionMaterial.GetFlags(mat), mat),
                new(1, 2, 6, CollisionMaterial.GetFlags(mat), mat),
                new(1, 6, 5, CollisionMaterial.GetFlags(mat), mat)
            ],
            LocalBounds = new(new(0f, 0f, 6f), new(18f, 6.35f, 7.6f))
        };
        var balustradeMesh = new Mesh { MeshType = MeshType.FileMesh, LocalBounds = balustradePart.LocalBounds };
        balustradeMesh.Parts.Add(balustradePart);
        balustradeMesh.Instances.Add(new(4, Matrix4x3.Identity, balustradePart.LocalBounds, mat, PrimitiveFlags.None, PrimitiveFlags.None));
        scene.Meshes.Add("balustrade", balustradeMesh);

        var data = new GroundNavBuilder().Build("test-stairs-side-balustrade", scene, new());

        try
        {
            Assert.True(data.GeneratedUpwardJumpLinkCount > 0, "Expected auto jump links onto balustrade");
            Assert.True(data.GeneratedDropDownLinkCount > 0, "Expected auto drop links off balustrade");

            var planner = new GroundPlanner();

            var upPath = planner.Plan(data, LogicalLinkSet.Empty, new(new(-3f, 0.2f, 5.2f), new(22f, 5.7f, 5.2f)));
            Assert.Equal(PathfindStatus.Complete, upPath.Status);
            Assert.DoesNotContain(upPath.Steps, step => step.Action is NavigationActionKind.Jump or NavigationActionKind.Drop);

            var downPath = planner.Plan(data, LogicalLinkSet.Empty, new(new(22f, 5.7f, 5.2f), new(-3f, 0.2f, 5.2f)));
            Assert.Equal(PathfindStatus.Complete, downPath.Status);
            Assert.DoesNotContain(downPath.Steps, step => step.Action is NavigationActionKind.Jump or NavigationActionKind.Drop);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerBypassesPointlessSideCurbJumpDropLongConnector()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Long flat corridor with a 10m-long, 0.9m-tall curb along one side (exceeds the old 4m connector cap).
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.FileMesh, -4f, 24f, -4f, 8f, 0f, mat));
        scene.Meshes.Add("curb", CreateBoxMesh(MeshType.FileMesh, new(5f, -0.5f, 4f), new(15f, 0.9f, 5.8f), mat));

        var data = new GroundNavBuilder().Build("test-side-curb-long-connector", scene, new());

        try
        {
            Assert.True(data.GeneratedUpwardJumpLinkCount > 0);
            Assert.True(data.GeneratedDropDownLinkCount > 0);

            var planner = new GroundPlanner();
            var path    = planner.Plan(data, LogicalLinkSet.Empty, new(new(0f, 0.2f, 3.2f), new(20f, 0.2f, 3.2f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.DoesNotContain(path.Steps, step => step.Action is NavigationActionKind.Jump or NavigationActionKind.Drop);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerKeepsDirectJumpInsteadOfWideLateralDetourAroundBarrier()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Lower deck (Z: -16..0, Y: 0), upper deck (Z: 0..18, Y: 1.6) separated by a jumpable step across X: -16..4,
        // with a side ramp connecting lower and upper only far to the right (X: 4..8, Z: -8..0).
        scene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(-16f, -1f, -16f), new(10f, 0f, 0f), mat));
        scene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(-16f, -1f, 0f),   new(10f, 1.6f, 18f), mat));

        var rampPart = new MeshPart
        {
            Vertices =
            [
                new(4f, 0f,   -8f),
                new(8f, 0f,   -8f),
                new(8f, 0f,    0f),
                new(4f, 0f,    0f),
                new(8f, 1.6f,  0f),
                new(4f, 1.6f,  0f)
            ],
            Primitives =
            [
                new(0, 5, 4, CollisionMaterial.GetFlags(mat), mat),
                new(0, 4, 1, CollisionMaterial.GetFlags(mat), mat),
                new(0, 3, 5, CollisionMaterial.GetFlags(mat), mat),
                new(1, 4, 2, CollisionMaterial.GetFlags(mat), mat),
                new(3, 2, 4, CollisionMaterial.GetFlags(mat), mat),
                new(3, 4, 5, CollisionMaterial.GetFlags(mat), mat),
                new(0, 1, 2, CollisionMaterial.GetFlags(mat), mat),
                new(0, 2, 3, CollisionMaterial.GetFlags(mat), mat)
            ],
            LocalBounds = new(new(4f, 0f, -8f), new(8f, 1.6f, 0f))
        };
        var rampMesh = new Mesh { MeshType = MeshType.FileMesh, LocalBounds = rampPart.LocalBounds };
        rampMesh.Parts.Add(rampPart);
        rampMesh.Instances.Add(new(5, Matrix4x3.Identity, rampPart.LocalBounds, mat, PrimitiveFlags.None, PrimitiveFlags.None));
        scene.Meshes.Add("side-ramp", rampMesh);

        var data = new GroundNavBuilder().Build("test-keep-direct-jump-no-wide-detour", scene, new());

        try
        {
            Assert.True(data.GeneratedUpwardJumpLinkCount > 0, "Expected upward jump links over 1.6m step");

            var planner = new GroundPlanner();
            var path    = planner.Plan(data, LogicalLinkSet.Empty, new(new(-5f, 0.2f, -13f), new(-5f, 1.8f, 15f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, step => step.Action == NavigationActionKind.Jump);
            Assert.All(path.Steps, step => Assert.True(step.End.X <= 2f, $"Unexpected wide lateral detour to X={step.End.X:F2}"));
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerBypassesLongWideStaircaseBalustradeWithoutUndergroundCrossLayerSnap()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Main hall floor (Y=0) and 32m-long, 10m-wide staircase rising along +Z (Z: 0..32, Y: 0..12),
        // with a narrow sloped balustrade along the right edge (X: -14.6..-13.0, +0.75m) exceeding 24m bridge walk,
        // an upper landing turning right (-X), and an underground tunnel directly beneath the floor/stairs (Y=-5.5).
        scene.Meshes.Add("hall-floor", CreateBoxMesh(MeshType.FileMesh, new(-20f, -0.5f, -32f), new(2f, 0f, 0f), mat));
        scene.Meshes.Add("wide-stairs", CreateSlopedBoxZMesh(MeshType.FileMesh, -13f, -3f, 0f, 32f, 0f, 12f, 1.0f, mat));
        scene.Meshes.Add("upper-landing", CreateBoxMesh(MeshType.FileMesh, new(-24f, 11.5f, 32f), new(-3f, 12f, 42f), mat));
        scene.Meshes.Add("balustrade", CreateSlopedBoxZMesh(MeshType.FileMesh, -14.8f, -13.0f, 0f, 32f, 0.85f, 12.85f, 1.85f, mat));

        // Underground ramp on far right (X: -24..-20, Z: -20..-4, Y: 0 -> -5.5) leading to tunnel under the stairs.
        scene.Meshes.Add("underground-entry", CreateBoxMesh(MeshType.FileMesh, new(-24f, -0.5f, -28f), new(-20f, 0f, -20f), mat));
        scene.Meshes.Add("underground-ramp", CreateRampZMesh(MeshType.FileMesh, -24f, -20f, -20f, -4f, 0f, -5.5f, mat));
        scene.Meshes.Add("underground-tunnel", CreateBoxMesh(MeshType.FileMesh, new(-24f, -6.0f, -4f), new(-2f, -5.5f, 36f), mat));

        var data = new GroundNavBuilder().Build("test-long-balustrade-underground", scene, new());

        try
        {
            Assert.True(data.GeneratedUpwardJumpLinkCount > 0, "Expected auto upward jump links");

            var planner = new GroundPlanner();
            var target  = new Vector3(-20f, 12.2f, 37f);

            foreach (var start in new[]
                     {
                         new Vector3(-5f,  0.2f, -28f),
                         new Vector3(-15f, 0.2f, -14f)
                     })
            {
                var path = planner.Plan(data, LogicalLinkSet.Empty, new(start, target));
                Assert.Equal(PathfindStatus.Complete, path.Status);
                Assert.DoesNotContain(path.Steps, s => s.Action is NavigationActionKind.Jump or NavigationActionKind.Drop);
                AssertStepChainContinuous(path.Steps);
                Assert.All(path.Steps, s => Assert.True(s.End.Y >= -0.25f, $"Path unexpectedly dipped into underground layer: {s.End}"));
            }

            // Starting down inside the underground tunnel must walk out via the ramp and up the stairs continuously.
            var fromUnderground = planner.Plan(data, LogicalLinkSet.Empty, new(new(-12f, -5.3f, 8f), target));
            Assert.Equal(PathfindStatus.Complete, fromUnderground.Status);
            AssertStepChainContinuous(fromUnderground.Steps);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerLocalRefinementDoesNotSnapIsolatedUpperDeckAnchorIntoUndergroundRoom()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Lower floor Y=0 (X: -22..0), upper deck Y=1.45 (X: 0..24) reachable ONLY via auto jump at X=0,
        // while an underground room at Y=-4.0 sits directly beneath the upper deck (connected to lower floor via side ramp).
        scene.Meshes.Add("lower", CreateBoxMesh(MeshType.FileMesh, new(-22f, -0.5f, -5f), new(0f, 0f, 5f), mat));
        scene.Meshes.Add("upper", CreateBoxMesh(MeshType.FileMesh, new(0f, 0.9f, -5f), new(24f, 1.45f, 5f), mat));
        scene.Meshes.Add("side-pad", CreateBoxMesh(MeshType.FileMesh, new(-12f, -0.5f, 5f), new(-8f, 0f, 9f), mat));
        scene.Meshes.Add("basement-ramp", CreateRampMesh(MeshType.FileMesh, -8f, 2f, 5f, 9f, 0f, -4.0f, mat));
        scene.Meshes.Add("basement", CreateBoxMesh(MeshType.FileMesh, new(2f, -4.5f, -5f), new(24f, -4.0f, 9f), mat));

        var data = new GroundNavBuilder().Build("test-isolated-deck-over-basement", scene, new());

        try
        {
            var path = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(new(-19f, 0.2f, 0f), new(21f, 1.65f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, s => s.Action == NavigationActionKind.Jump);
            AssertStepChainContinuous(path.Steps);
            Assert.All(path.Steps, s => Assert.True(s.End.Y >= -0.25f, $"Anchor snapped into basement: {s.End}"));
            Assert.True(path.FinalDestination.Y >= 1.35f);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerRejectsOverHeightPostSnapAutoUpwardJumpAndWalksSwitchbackLanding()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Switchback stairs with adjacent flights (Z: 0..7 and Z: 7..14) and a far U-turn landing (detour >20m)
        // so A* strongly prefers jumping across the Z=7 stairwell step unless the post-snap ΔY exceeds safe limits.
        scene.Meshes.Add("lower-deck", CreateBoxMesh(MeshType.FileMesh, new(-30f, -0.5f, -4f), new(0f, 0f, 7f), mat));
        scene.Meshes.Add("side-ramp", CreateSlopedBoxZMesh(MeshType.FileMesh, -29f, -24f, 1f, 7f, 0f, 1.45f, 1.0f, mat));
        scene.Meshes.Add("upper-deck", CreateBoxMesh(MeshType.FileMesh, new(-30f, -0.5f, 7f), new(0f, 1.45f, 14f), mat));

        var data = new GroundNavBuilder().Build("test-switchback-overheight-jump", scene, new());

        try
        {
            var planner = new GroundPlanner();

            // Baseline before post-snap inflation: at X=-4 (far from X=-27.5 ramp), direct 1.45m jump is taken.
            var before = planner.Plan(data, LogicalLinkSet.Empty, new(new(-4f, 0.2f, 2f), new(-4f, 1.65f, 12f)));
            Assert.Equal(PathfindStatus.Complete, before.Status);
            Assert.Contains(before.Steps, s => s.Action == NavigationActionKind.Jump);

            // Simulate Detour sloped-polygon endpoint snapping inflating ΔY to +1.80m
            // (reproducing Mare Lamentorum #09 Jump: (-50.94,-78.21,-370.12) -> (-50.94,-76.41,-367.88), ΔY=+1.80m).
            var inflatedCount = 0;

            for (var t = 0; t < data.Mesh.GetMaxTiles(); ++t)
            {
                var tile = data.Mesh.GetTile(t);

                if (tile?.data?.polys == null)
                    continue;

                for (var p = 0; p < tile.data.header.polyCount; ++p)
                {
                    var poly = tile.data.polys[p];

                    if (poly.GetPolyType() == DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION &&
                        (NavmeshArea)poly.GetArea() == NavmeshArea.GeneratedUpwardJump   &&
                        poly.vertCount >= 2)
                    {
                        var v0Y = tile.data.verts[(poly.verts[0] * 3) + 1];
                        tile.data.verts[(poly.verts[1] * 3) + 1] = v0Y + 1.80f;
                        inflatedCount++;
                    }
                }
            }

            Assert.True(inflatedCount > 0, "Expected upward jump links across stairwell step");

            var after = planner.Plan(data, LogicalLinkSet.Empty, new(new(-4f, 0.2f, 2f), new(-4f, 1.65f, 12f)));
            Assert.Equal(PathfindStatus.Complete, after.Status);
            Assert.DoesNotContain(after.Steps, s => s.Action == NavigationActionKind.Jump);
            AssertStepChainContinuous(after.Steps);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void WaypointProgressionMathDropOvershootAdvancesToLowerPathStep()
    {
        var query = new GroundSpatialQuery();
        var steps = new List<NavigationStep>
        {
            new(NavigationActionKind.Drop, new(0f, 10f, 0f), new(0f, 6f, 3f),  0.5f),
            new(NavigationActionKind.Walk, new(0f, 6f,  3f), new(0f, 6f, 4f),  0.5f),
            new(NavigationActionKind.Drop, new(0f, 6f,  4f), new(0f, 0f, 7f),  0.5f),
            new(NavigationActionKind.Walk, new(0f, 0f,  7f), new(0f, 0f, 15f), 0.5f)
        };

        // Case 1: Overshot the Y=6 mid-cliff perch and landed right on the lower Drop landing (0, 0, 7) -> advance straight to step 3 (Walk 7..15).
        var landedOnBottomEnd = WaypointProgressionMath.TryResolveDropOvershootAdvanceIndex
        (
            query,
            null,
            steps,
            0,
            new(0f, 0.05f, 6.6f),
            out var nextAfterEnd
        );
        Assert.True(landedOnBottomEnd);
        Assert.Equal(3, nextAfterEnd);

        // Case 2: Overshot directly onto the middle of the lower Walk segment (0, 0, 10.5) -> advance straight to step 3.
        var landedOnLowerWalk = WaypointProgressionMath.TryResolveDropOvershootAdvanceIndex
        (
            query,
            null,
            steps,
            0,
            new(0.5f, 0.05f, 10.5f),
            out var nextOnWalk
        );
        Assert.True(landedOnLowerWalk);
        Assert.Equal(3, nextOnWalk);

        // Case 3: Landed at the bottom far off-path -> must return false so executor triggers immediate repath instead of walking back into the cliff.
        var landedOffPath = WaypointProgressionMath.TryResolveDropOvershootAdvanceIndex
        (
            query,
            null,
            steps,
            0,
            new(12f, 0.05f, 6.6f),
            out _
        );
        Assert.False(landedOffPath);

        // Case 4: Still near the mid-cliff perch height (not strictly below End.Y - 1.25m) -> must return false.
        var stillNearPerch = WaypointProgressionMath.TryResolveDropOvershootAdvanceIndex
        (
            query,
            null,
            steps,
            0,
            new(0f, 5.4f, 2.8f),
            out _
        );
        Assert.False(stillNearPerch);
    }

    [Fact]
    public void GroundNavBuilderRejectsBrittleMidCliffDropLinkAndDropsStraightToBottom()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Keep the entire cliff strictly inside tile (32, 32) (X/Z in 0..32) so long 8m drop landings stay inside the tile.
        // High cliff plateau (Y=8, Z: 2..10), a narrow brittle mid-cliff sliver (Y=5, X: 15.4..16.6, Z: 11.5..12.4)
        // that faster walk/sprint drop trajectories overshoot straight past, and wide bottom ground (Y=0, Z: 10..28).
        scene.Meshes.Add("plateau", CreateBoxMesh(MeshType.FileMesh, new(4f, 0f, 2f), new(28f, 8f, 10f), mat));
        scene.Meshes.Add("sliver", CreateBoxMesh(MeshType.FileMesh, new(15.4f, 4.4f, 11.5f), new(16.6f, 5.0f, 12.4f), mat));
        scene.Meshes.Add("bottom", CreateBoxMesh(MeshType.FileMesh, new(4f, -1f, 10f), new(28f, 0f, 28f), mat));

        var data = new GroundNavBuilder().Build("test-reject-brittle-midcliff-drop", scene, new());

        try
        {
            Assert.True(data.GeneratedDropDownLinkCount > 0, "Expected valid drop-down links from plateau to bottom");

            for (var t = 0; t < data.Mesh.GetMaxTiles(); ++t)
            {
                var tile = data.Mesh.GetTile(t);

                if (tile?.data?.polys == null)
                    continue;

                for (var p = 0; p < tile.data.header.polyCount; ++p)
                {
                    var poly = tile.data.polys[p];

                    if (poly.GetPolyType() != DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION ||
                        (NavmeshArea)poly.GetArea() != NavmeshArea.GeneratedDropDown     ||
                        poly.vertCount < 2)
                        continue;

                    var endX = tile.data.verts[(poly.verts[1] * 3) + 0];
                    var endY = tile.data.verts[(poly.verts[1] * 3) + 1];
                    var endZ = tile.data.verts[(poly.verts[1] * 3) + 2];

                    var landsOnMidCliffSliver =
                        endX >= 14.8f && endX <= 17.2f &&
                        endZ >= 10.8f && endZ <= 13.2f &&
                        endY >= 4.0f  && endY <= 5.8f;

                    Assert.False(landsOnMidCliffSliver, $"Brittle mid-cliff drop link should have been rejected: ({endX:F2}, {endY:F2}, {endZ:F2})");
                }
            }

            var path = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(new(16f, 8.2f, 6f), new(16f, 0.2f, 22f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, s => s.Action == NavigationActionKind.Drop);
            Assert.DoesNotContain(path.Steps, s => s.End.Y is >= 4.0f and <= 5.8f);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPerchPrunerRestoresEssentialSteppingStoneAndPrunesRedundantTinyPerch()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Keep strictly inside tile (16, 16) (X/Z in 0..64) so neither perch is split by a tile border.
        // Lower platform (Y=0) and upper platform (Y=2.5, too tall to jump directly >1.65m),
        // bridged ONLY by a small isolated mid-height stepping stone (3.25m x 3.25m -> ~2.0m x 2.0m = ~64 cells walkable
        // after edge erosion, surviving REGION_MIN_AREA=48 and matching GroundPerchPruner's compact nub predicate
        // so RestorePairwise must restore it).
        scene.Meshes.Add("platform-a", CreateBoxMesh(MeshType.FileMesh, new(4f, -1f, 10f), new(14.5f, 0f, 24f), mat));
        scene.Meshes.Add("stepping-stone", CreateBoxMesh(MeshType.FileMesh, new(14.5f, 0.5f, 15.25f), new(17.75f, 1.25f, 18.50f), mat));
        scene.Meshes.Add("platform-b", CreateBoxMesh(MeshType.FileMesh, new(17.75f, 1.5f, 10f), new(29f, 2.5f, 24f), mat));

        // Identical-sized dead-end tiny perch sitting on platform-a: adds no connectivity between normal pieces,
        // so GroundPerchPruner must prune all generated links entering or leaving it.
        scene.Meshes.Add("deadend-perch", CreateBoxMesh(MeshType.FileMesh, new(6.0f, 0f, 15.25f), new(9.25f, 1.25f, 18.50f), mat));

        var data = new GroundNavBuilder().Build("test-perch-restore-and-prune", scene, new());

        try
        {
            var query = new GroundSpatialQuery();
            Assert.True(query.IsPointOnMesh(data, new(16.125f, 1.35f, 16.875f), 0.5f), "Expected stepping stone mesh to survive region filtering");
            Assert.True(query.IsPointOnMesh(data, new(7.625f,  1.35f, 16.875f), 0.5f), "Expected dead-end perch mesh to survive region filtering");

            // Essential stepping stone must be restored so A -> B succeeds via two upward jumps.
            var path = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(new(12.0f, 0.2f, 16.875f), new(23f, 2.7f, 16.875f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.True(path.Steps.Count(s => s.Action == NavigationActionKind.Jump) >= 2,
                $"Expected two jumps via the restored stepping stone, got {path.Steps.Count(s => s.Action == NavigationActionKind.Jump)}");

            // Redundant dead-end tiny perch on platform-a must have all auto jump/drop links pruned.
            for (var t = 0; t < data.Mesh.GetMaxTiles(); ++t)
            {
                var tile = data.Mesh.GetTile(t);

                if (tile?.data?.polys == null)
                    continue;

                for (var p = 0; p < tile.data.header.polyCount; ++p)
                {
                    var poly = tile.data.polys[p];

                    if (poly.GetPolyType() != DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION ||
                        poly.vertCount < 2)
                        continue;

                    var area = (NavmeshArea)poly.GetArea();

                    if (area is not (NavmeshArea.GeneratedDropDown or NavmeshArea.GeneratedUpwardJump))
                        continue;

                    for (var endIdx = 0; endIdx < 2; ++endIdx)
                    {
                        var vx = tile.data.verts[(poly.verts[endIdx] * 3) + 0];
                        var vy = tile.data.verts[(poly.verts[endIdx] * 3) + 1];
                        var vz = tile.data.verts[(poly.verts[endIdx] * 3) + 2];

                        var touchesDeadEndPerch =
                            vx >= 5.8f  && vx <= 9.7f  &&
                            vz >= 15.0f && vz <= 19.0f &&
                            vy >= 0.8f  && vy <= 1.7f;

                        Assert.False(touchesDeadEndPerch, $"Redundant dead-end perch link should have been pruned: ({vx:F2}, {vy:F2}, {vz:F2})");
                    }
                }
            }
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderDropsPhantomFloorInsideClosedSolidShellButKeepsInwardNormalRoom()
    {
        const ulong mat = 0x7005UL;
        var scene = new BuildScene();

        // Large continuous ground floor Y=0.
        scene.Meshes.Add("ground", CreateBoxMesh(MeshType.FileMesh, new(-20f, -1f, -20f), new(20f, 0f, 20f), mat));

        // Closed outward-normal solid rock shell (8m x 5m x 8m) resting on Y=0: interior Y=0 floor is trapped inside solid geometry and must be culled.
        scene.Meshes.Add("solid-rock", CreateBoxMesh(MeshType.FileMesh, new(-10f, -0.5f, -4f), new(-2f, 4.5f, 4f), mat));

        // Closed inward-normal indoor room (8m x 5m x 8m) resting on Y=0: faces point inward toward the room, so its floor must remain walkable.
        scene.Meshes.Add("indoor-room", CreateInwardBoxMesh(MeshType.FileMesh, new(4f, -0.5f, -4f), new(12f, 4.5f, 4f), mat));

        var data = new GroundNavBuilder().Build("test-inside-solid-filter", scene, new());

        try
        {
            var query = new GroundSpatialQuery();

            // Phantom floor trapped inside the closed outward-normal rock must be culled.
            Assert.False(query.IsPointOnMesh(data, new(-6f, 0.1f, 0f), 0.5f),
                "Expected phantom floor inside closed outward-normal solid shell to be culled");

            // Outdoor ground and the roof top of the solid rock must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(-15f, 0.1f, 0f), 0.5f),
                "Expected outdoor ground to remain walkable");
            Assert.True(query.IsPointOnMesh(data, new(-6f, 4.6f, 0f), 0.5f),
                "Expected top of closed rock shell to remain walkable");

            // Floor inside an inward-normal room must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(8f, 0.1f, 0f), 0.5f),
                "Expected floor inside inward-normal indoor room to remain walkable");
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderDropsBuriedTerrainSheetButKeepsOpenBridgeCavernAndThinCeilingRoom()
    {
        const ulong mat = 0x7004UL;
        var scene = new BuildScene();

        // Keep everything cleanly inside tile (16, 16) [0..64 x 0..64].
        // 1. Flat single-sided Terrain surface at Y=6.0 (X: 2..62, Z: 2..62).
        scene.Meshes.Add("terrain-surface", CreateQuadMesh(MeshType.Terrain, 2f, 62f, 2f, 62f, 6.0f, 0x7007UL));

        // 2. Buried sunken Terrain rock-skirt at Y=2.0 (X: 14..30, Z: 14..30) directly under the flat terrain surface,
        //    with open void on all 4 horizontal sides (like Shaaloani tr*.pcb sunken mesa skirts). Must be culled.
        scene.Meshes.Add("buried-terrain-skirt", CreateQuadMesh(MeshType.Terrain, 14f, 30f, 14f, 30f, 2.0f, mat));

        // 3. Real subterranean cavern at Y=2.0 (X: 38..54, Z: 14..30) beneath the same flat terrain, WITH a downward-facing
        //    cavern ceiling at Y=5.2 (front-face hit from below). Must remain walkable.
        scene.Meshes.Add("cavern-floor", CreateQuadMesh(MeshType.Terrain, 38f, 54f, 14f, 30f, 2.0f, mat));
        scene.Meshes.Add("cavern-ceiling", CreateDownwardQuadMesh(MeshType.Terrain, 36f, 56f, 12f, 32f, 5.2f, mat));

        // 4. Open-air paper-thin single-sided bridge at Y=9.5 (X: 8..24, Z: 38..54) above the Y=6.0 terrain:
        //    ground underneath connects walkably to open sky and must remain walkable.
        scene.Meshes.Add("thin-bridge", CreateQuadMesh(MeshType.FileMesh, 8f, 24f, 38f, 54f, 9.5f, mat));

        // 5. Sealed inward-normal room (X: 36..52, Z: 38..54, Y: 6..9.5) with inward walls and a paper-thin single-sided
        //    FileMesh ceiling (no downward-facing ceiling): must remain walkable because walls face inward (not Terrain).
        scene.Meshes.Add("thin-ceiling-room-walls", CreateInwardOpenTopBoxMesh(MeshType.FileMesh, new(36f, 5.5f, 38f), new(52f, 9.5f, 54f), mat));
        scene.Meshes.Add("thin-ceiling-room-roof", CreateQuadMesh(MeshType.FileMesh, 36f, 52f, 38f, 54f, 9.5f, mat));

        var data = new GroundNavBuilder().Build("test-buried-terrain-and-overhangs", scene, new());

        try
        {
            var query = new GroundSpatialQuery();

            // Buried single-sided terrain skirt under flat terrain must be culled.
            Assert.False(query.IsPointOnMesh(data, new(22f, 2.1f, 22f), 0.5f),
                "Expected buried terrain skirt underneath flat terrain to be culled");

            // Upper flat terrain directly above the buried skirt must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(22f, 6.1f, 22f), 0.5f),
                "Expected surface terrain above buried skirt to remain walkable");

            // Real cavern with downward-facing ceiling beneath terrain must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(46f, 2.1f, 22f), 0.5f),
                "Expected cavern floor under downward-facing ceiling to remain walkable");

            // Ground underneath an open-air single-sided bridge and the bridge top must both remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(16f, 6.1f, 46f), 0.5f),
                "Expected walkable ground underneath open-air thin bridge to remain walkable");
            Assert.True(query.IsPointOnMesh(data, new(16f, 9.6f, 46f), 0.5f),
                "Expected top of thin bridge to remain walkable");

            // Inward-normal room even with a single-sided FileMesh ceiling must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(44f, 6.1f, 46f), 0.5f),
                "Expected inward-normal room with single-sided FileMesh ceiling to remain walkable");
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderDropsPhantomFloorInsideWideSolidRockBeyond16m()
    {
        const ulong mat = 0x7004UL;
        var scene = new BuildScene();

        // Tile (16, 16) ground Y=0 with a 36m x 36m closed outward-normal rock shell (> 16m half-width).
        scene.Meshes.Add("ground", CreateQuadMesh(MeshType.Terrain, 2f, 62f, 2f, 62f, 0f, 0x7007UL));
        scene.Meshes.Add("wide-rock", CreateBoxMesh(MeshType.FileMesh, new(14f, -0.5f, 14f), new(50f, 6.0f, 50f), mat));

        var data = new GroundNavBuilder().Build("test-wide-solid-rock", scene, new());

        try
        {
            var query = new GroundSpatialQuery();

            // Center of 36m x 36m solid rock is 18m from every wall (> old 16m ray reach); must still be culled.
            Assert.False(query.IsPointOnMesh(data, new(32f, 0.1f, 32f), 0.5f),
                "Expected phantom floor inside 36m-wide solid rock shell to be culled");

            // Exterior ground and rock roof top must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(8f, 0.1f, 32f), 0.5f),
                "Expected exterior ground to remain walkable");
            Assert.True(query.IsPointOnMesh(data, new(32f, 6.1f, 32f), 0.5f),
                "Expected top of 36m-wide rock shell to remain walkable");
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderDropsDeepBuriedObjectUnderTerrainButKeepsCavernAndHighRoofBridge()
    {
        const ulong rockMat  = 0x7004UL;
        const ulong floorMat = 0x7001UL;
        var scene = new BuildScene();

        // Everything inside tile (16, 16) [0..64 x 0..64], plus overlapping terrain margins (like FFXIV tr*.pcb).
        // 1. Upper forest terrain surface at Y=+35.0 spanning the full tile + neighbor overlap.
        scene.Meshes.Add("upper-forest", CreateQuadMesh(MeshType.Terrain, -64f, 128f, -64f, 128f, 35.0f, 0x7002UL));

        // 2. Real underground cavern at Y=-18.0 (X: 8..26, Z: 8..26) WITH a downward-facing ceiling at Y=-11.0
        //    (modeled after Rak'tika n4f5 underground ruins, 53m beneath the upper forest). Must remain walkable.
        scene.Meshes.Add("cavern-floor", CreateQuadMesh(MeshType.Terrain, 8f, 26f, 8f, 26f, -18.0f, floorMat));
        scene.Meshes.Add("cavern-ceiling", CreateDownwardQuadMesh(MeshType.Terrain, 6f, 28f, 6f, 28f, -11.0f, rockMat));

        // 3. Buried rock prop sitting at Y=-18.0 (X: 38..48, Z: 10..20) OUTSIDE the cavern walls, 53m beneath
        //    the single-sided upper forest terrain (no downward ceiling above it). Must be culled.
        scene.Meshes.Add("buried-rock-prop", CreateBoxMesh(MeshType.FileMesh, new(38f, -20.0f, 10f), new(48f, -18.0f, 20f), rockMat));

        // 4. Separate tile (18, 16) [128..192 x 0..64]: real city bridge at Y=44.0 (X: 157..163, Z: 10..24)
        //    with front-face side railings (5.6m wide) sitting 32m beneath a finite Y=76.0 single-sided
        //    tower roof cap (modeled after Limsa Lominsa Upper Decks Mizzenmast bridge). Must remain walkable.
        scene.Meshes.Add("city-bridge", CreateBoxMesh(MeshType.FileMesh, new(157f, 43.0f, 10f), new(163f, 44.0f, 24f), rockMat));
        scene.Meshes.Add("city-rail-w", CreateBoxMesh(MeshType.FileMesh, new(156.5f, 44.0f, 10f), new(157.2f, 48.0f, 24f), 0x2000UL));
        scene.Meshes.Add("city-rail-e", CreateBoxMesh(MeshType.FileMesh, new(162.8f, 44.0f, 10f), new(163.5f, 48.0f, 24f), 0x2000UL));
        scene.Meshes.Add("city-tower-roof", CreateQuadMesh(MeshType.Terrain, 140f, 180f, 14f, 54f, 76.0f, rockMat));

        var data = new GroundNavBuilder().Build("test-deep-buried-rock-and-city-bridge", scene, new());

        try
        {
            var query = new GroundSpatialQuery();

            // Buried rock prop 53m beneath single-sided forest terrain must be culled.
            Assert.False(query.IsPointOnMesh(data, new(43f, -17.9f, 15f), 0.5f),
                "Expected deep buried rock prop beneath single-sided terrain to be culled");

            // Real cavern floor beneath downward-facing ceiling and upper forest surface must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(17f, -17.9f, 17f), 0.5f),
                "Expected real underground cavern floor under downward-facing ceiling to remain walkable");
            Assert.True(query.IsPointOnMesh(data, new(43f, 35.1f, 15f), 0.5f),
                "Expected upper forest surface terrain to remain walkable");

            // High city bridge beneath finite single-sided tower roof cap must remain walkable.
            Assert.True(query.IsPointOnMesh(data, new(160f, 44.1f, 17f), 0.5f),
                "Expected city bridge with front-face railings beneath high tower roof to remain walkable");
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void CollisionMaterialShouldIncludeCollisionBoxFollowsClientRules()
    {
        const ulong staticSolid = 0x2000UL;
        const ulong staticWall  = 0x202411UL; // has both 0x400 and 0x10 -> NOT conditional
        const ulong condBody    = 0x2400UL;   // has 0x400 without 0x10 -> conditional body
        const ulong mapRange0   = 0x2002000UL;

        Assert.False(CollisionMaterial.IsConditional(staticSolid));
        Assert.False(CollisionMaterial.IsConditional(staticWall));
        Assert.True(CollisionMaterial.IsConditional(condBody));
        Assert.True(CollisionMaterial.IsConditionalBody(condBody));

        // IDA-verified: 0x2000000 (MapRange0) is only conditional on ContentDirector trigger tables, NOT unconditionally unwalkable.
        Assert.Equal(PrimitiveFlags.None, CollisionMaterial.GetFlags(mapRange0));

        // Static colliders follow live IsColliderActive + layer bit 0 when loaded, and ActiveByDefault when unloaded.
        Assert.True(CollisionMaterial.ShouldIncludeCollisionBox(staticWall, true,  true,  1UL,  true,  false));
        Assert.True(CollisionMaterial.ShouldIncludeCollisionBox(staticWall, true,  true,  0x43UL, true, false));
        Assert.False(CollisionMaterial.ShouldIncludeCollisionBox(staticWall, true, false, 1UL,  true,  false));
        Assert.False(CollisionMaterial.ShouldIncludeCollisionBox(staticWall, true, true,  2UL,  true,  false));
        Assert.True(CollisionMaterial.ShouldIncludeCollisionBox(staticSolid, false, false, 0UL, true,  false));
        Assert.False(CollisionMaterial.ShouldIncludeCollisionBox(staticSolid, false, false, 0UL, false, false));

        // Conditional (0x400) body colliders: live state when loaded, closed-door-only when unloaded, never baked for dynamic CE arenas.
        Assert.True(CollisionMaterial.ShouldIncludeCollisionBox(condBody, true,  true,  1UL, true,  false));
        Assert.False(CollisionMaterial.ShouldIncludeCollisionBox(condBody, true, false, 1UL, true,  false));
        Assert.True(CollisionMaterial.ShouldIncludeCollisionBox(condBody, false, false, 0UL, true,  isClosedDoor: true));
        Assert.False(CollisionMaterial.ShouldIncludeCollisionBox(condBody, false, false, 0UL, true, isClosedDoor: false));
        Assert.False(CollisionMaterial.ShouldIncludeCollisionBox(condBody, true, true,  1UL, true,  false, isDynamicEncounterArena: true));
    }

    [Fact]
    public void GroundNavBuilderGeneratesDropDownAcrossSteepUnwalkableBevel()
    {
        const ulong mat = 0x7006UL;
        var scene = new BuildScene();

        // Reproduces The Underkeep (x6d7) Boss 1 exit ledge:
        // upper flat arena (Y=0, Z: 4..16), a 59° unwalkable bevel (Y: 0 -> -1.40 over dZ=0.84m, steeper than 55.1°
        // but dropping < MAX_CLIMB_HEIGHT per 0.25m voxel), and a lower walkable deck (Y=-1.40, Z: 16.84..28).
        scene.Meshes.Add("upper-arena", CreateBoxMesh(MeshType.FileMesh, new(8f, -2f, 4f), new(20f, 0f, 16f), mat));
        scene.Meshes.Add("steep-bevel", CreateSlopedBoxZMesh(MeshType.FileMesh, 11f, 17f, 16f, 16.84f, 0f, -1.40f, 1.0f, mat));
        scene.Meshes.Add("lower-deck",  CreateBoxMesh(MeshType.FileMesh, new(8f, -2.5f, 16.84f), new(20f, -1.40f, 28f), mat));

        // Guard curb (0.40m tall) blocking the outer side sections (X: 8..11 and X: 17..20) along Z=16 must still block drops.
        scene.Meshes.Add("curb-west", CreateBoxMesh(MeshType.FileMesh, new(8f,  0f, 15.85f), new(11f, 0.40f, 16.15f), 0x2000UL));
        scene.Meshes.Add("curb-east", CreateBoxMesh(MeshType.FileMesh, new(17f, 0f, 15.85f), new(20f, 0.40f, 16.15f), 0x2000UL));

        var data = new GroundNavBuilder().Build("test-drop-across-steep-bevel", scene, new());

        try
        {
            Assert.True(data.GeneratedDropDownLinkCount > 0, "Expected drop-down links across 59° unwalkable bevel");

            var foundChuteDrop = false;

            for (var t = 0; t < data.Mesh.GetMaxTiles(); ++t)
            {
                var tile = data.Mesh.GetTile(t);

                if (tile?.data?.polys == null)
                    continue;

                for (var p = 0; p < tile.data.header.polyCount; ++p)
                {
                    var poly = tile.data.polys[p];

                    if (poly.GetPolyType() != DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION ||
                        (NavmeshArea)poly.GetArea() != NavmeshArea.GeneratedDropDown     ||
                        poly.vertCount < 2)
                        continue;

                    var startX = tile.data.verts[(poly.verts[0] * 3) + 0];
                    var startZ = tile.data.verts[(poly.verts[0] * 3) + 2];
                    var endZ   = tile.data.verts[(poly.verts[1] * 3) + 2];

                    if (startZ is >= 14.5f and <= 16.5f && endZ > 16.5f)
                    {
                        Assert.InRange(startX, 10.75f, 17.25f);
                        foundChuteDrop = true;
                    }
                }
            }

            Assert.True(foundChuteDrop, "Expected at least one drop-down link through the open 59° bevel chute");

            var path = new GroundPlanner().Plan(data, LogicalLinkSet.Empty, new(new(14f, 0.2f, 10f), new(14f, -1.2f, 24f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.Contains(path.Steps, s => s.Action == NavigationActionKind.Drop);
            AssertStepChainContinuous(path.Steps);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void ClientPathWithBlockedEntryPadWalksToEdgeAndDrivesIntoTriggerCenter()
    {
        // 模拟宇宙探索飞线出发台：前后两条通道中间是绿色触发踏板，被 ForceUnwalkable 盒阻挡，
        // 普通短路径不得直接穿过出发踏板；需要乘飞线前往远端落台时，先走到坡道前沿，再直驱踏板中心触发。
        var scene = new BuildScene();
        scene.Meshes["pad_lane"] = CreateBoxMesh(MeshType.FileMesh, new(-1.4f, -0.5f, -6f), new(1.4f, 0f, 6f), 0x2000UL);
        scene.Meshes["blocker"]  = CreateBoxMesh(MeshType.AnalyticShape, new(-1.5f, -2.3f, -3.41f), new(1.5f, 5.2f, 0.19f), 0x2000UL);
        scene.Meshes["blocker"].Instances[0].ForceSetPrimFlags = PrimitiveFlags.ForceUnwalkable;
        scene.Meshes["arrival"]  = CreateBoxMesh(MeshType.FileMesh, new(36f, -0.5f, -29f), new(44f, 0f, -21f), 0x2000UL);

        var options = new GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = false
        };
        var data = new GroundNavBuilder().Build("test-cosmoliner-blocked-pad", scene, options);

        try
        {
            var padCenter = new Vector3(0f, 0f, -1.06f);
            var arrival   = new Vector3(40f, 0f, -25f);
            var links     = new LogicalLinkSet([new(1001, padCenter, arrival, LogicalLinkKind.ClientPath, false, 0f, 0.5f)]);
            var query     = new GroundSpatialQuery();
            var planner   = new GroundPlanner();

            Assert.True(query.IsPointOnMesh(data, new(0f, 0.1f, 4.5f)));
            Assert.True(query.IsPointOnMesh(data, new(0f, 0.1f, -4.5f)));
            Assert.False(query.IsPointOnMesh(data, padCenter));

            // 1) 普通短路径不能直接穿过被阻挡的绿色踏板
            var walkAcross = planner.Plan(data, links, new(new(0f, 0.1f, 4.5f), new(0f, 0.1f, -4.5f)));
            Assert.NotEqual(PathfindStatus.Complete, walkAcross.Status);

            // 2) 前往远端落台应正常走 ClientPath：Walk 停在阻挡盒前沿，随后 ClientPath.Start 指向触发踏板正中心
            var ride = planner.Plan(data, links, new(new(0f, 0.1f, 4.5f), arrival));
            Assert.Equal(PathfindStatus.Complete, ride.Status);

            var clientPathIdx = -1;
            for (var i = 0; i < ride.Steps.Count; ++i)
            {
                if (ride.Steps[i].Action == NavigationActionKind.ClientPath)
                {
                    clientPathIdx = i;
                    break;
                }
            }

            Assert.True(clientPathIdx > 0, "Expected Walk step before ClientPath step");
            var walkBefore = ride.Steps[clientPathIdx - 1];
            var rideStep   = ride.Steps[clientPathIdx];

            Assert.Equal(NavigationActionKind.Walk, walkBefore.Action);
            Assert.True(walkBefore.End.Z > 0.2f, $"Expected approach walk to stop before blocked pad, got Z={walkBefore.End.Z:F2}");
            Assert.InRange(rideStep.Start.X, padCenter.X - 0.05f, padCenter.X + 0.05f);
            Assert.InRange(rideStep.Start.Z, padCenter.Z - 0.05f, padCenter.Z + 0.05f);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundPlannerShortcutHeuristicFindsOptimalMultiHopClientPathAndKeepsDirectWalkWhenFaster()
    {
        // 构建类似宇宙探索的多站点星网：4 个相距数百米的站台由多条双向 ClientPath 连接，
        // 验证快捷边感知启发式能精准找到最优多跳飞线，且近距离直走更快时不会误绕飞线。
        var scene = new BuildScene();
        scene.Meshes["station_w"]  = CreateBoxMesh(MeshType.FileMesh, new(-210f, -0.5f, -15f), new(-190f, 0f, 15f), 0x2000UL);
        scene.Meshes["station_c"]  = CreateBoxMesh(MeshType.FileMesh, new(-15f,  -0.5f, -15f), new(15f,   0f, 15f), 0x2000UL);
        scene.Meshes["station_n"]  = CreateBoxMesh(MeshType.FileMesh, new(-15f,  -0.5f, -215f), new(15f,  0f, -185f), 0x2000UL);
        scene.Meshes["station_e"]  = CreateBoxMesh(MeshType.FileMesh, new(185f,  -0.5f, -15f), new(260f,  0f, 90f), 0x2000UL);

        var options = new GroundBuildOptions
        {
            GenerateDropDownLinks   = false,
            GenerateUpwardJumpLinks = false
        };
        var data = new GroundNavBuilder().Build("test-shortcut-heuristic", scene, options);

        try
        {
            var links = new LogicalLinkSet
            ([
                // W <-> C
                new(1, new(-195f, 0f, 0f),  new(-5f,  0f, 0f),    LogicalLinkKind.ClientPath, false, 0f, 0.5f),
                new(2, new(-5f,   0f, 5f),  new(-195f, 0f, 5f),   LogicalLinkKind.ClientPath, false, 0f, 0.5f),
                // C <-> N（干扰分支）
                new(3, new(0f,    0f, -5f), new(0f,   0f, -195f), LogicalLinkKind.ClientPath, false, 0f, 0.5f),
                new(4, new(5f,    0f, -195f), new(5f, 0f, -5f),   LogicalLinkKind.ClientPath, false, 0f, 0.5f),
                // C <-> E（目标分支）
                new(5, new(5f,    0f, 0f),  new(195f, 0f, 0f),    LogicalLinkKind.ClientPath, false, 0f, 0.5f),
                new(6, new(195f,  0f, 5f),  new(5f,   0f, 5f),    LogicalLinkKind.ClientPath, false, 0f, 0.5f),
                // E 站内部一条代价更高但非最优的短途绕行（验证直走优于飞线时不误选）
                new(7, new(200f,  0f, 0f),  new(240f, 0f, 60f),   LogicalLinkKind.ClientPath, false, 0f, 90f)
            ]);

            var planner = new GroundPlanner();

            // 1) W -> E 远端目标（需两跳 W->C->E 再步行至 (250, 0, 80)）
            var multiHop = planner.Plan(data, links, new(new(-205f, 0.1f, 0f), new(250f, 0.1f, 80f)));
            Assert.Equal(PathfindStatus.Complete, multiHop.Status);
            var rideIds = multiHop.Steps
                                  .Where(s => s.Action == NavigationActionKind.ClientPath)
                                  .Select(s => s.MetadataID)
                                  .ToArray();
            Assert.Equal([1, 5], rideIds);

            // 2) E 站内部步行约 72m < 90 惩罚的 ClientPath 7 -> 保持直走，证明启发式严格可采纳
            var localWalk = planner.Plan(data, links, new(new(198f, 0.1f, 0f), new(240f, 0.1f, 60f)));
            Assert.Equal(PathfindStatus.Complete, localWalk.Status);
            Assert.DoesNotContain(localWalk.Steps, s => s.Action == NavigationActionKind.ClientPath);
        }
        finally
        {
            data.Release();
        }
    }

    [Fact]
    public void GroundNavBuilderPreservesSmallElevatedBalconyAndPrunesSliverLinks()
    {
        // 1) Reproduces d2f1 (Dravanian Forelands, ID:398) sightseeing vista balcony (BgPart 0x4E09A3, 2.75m x 3.31m)
        //    protruding from the Gnath tower wall (BgPart 0x4E0943 analytic cylinder overlapping the cliff side).
        //    After wall/cliff erosion ~21 cells (~1.31 m^2) remain and must produce landable ground navmesh.
        var balconyScene = new BuildScene();

        var inst7 = CreateEulerTransform(new(248.3910f, 13.8103f, 689.5042f), new(MathF.PI, -1.1610487f, MathF.PI), Vector3.One);
        var shape7 = CreateEulerTransform(new(0f, 0.1f, 0f), Vector3.Zero, new(0.6f, 0.1f, 0.9f));
        var bbMin7 = new Vector3(-2.7399f, -1.3746f, -0.0224f);
        var bbMax7 = new Vector3(2.7706f,   0.2662f,  3.0280f);
        var mb7    = Matrix4x4.CreateScale((bbMax7 - bbMin7) * 0.5f);
        mb7.Translation = (bbMin7 + bbMax7) * 0.5f;
        var full7 = mb7 * shape7 * inst7;
        balconyScene.Meshes.Add("d2f1-obj07-balcony", CreateTransformedUnitBox(MeshType.AnalyticShape, full7, 0x6005UL));

        var inst4  = CreateEulerTransform(new(247.9368f, 15.8771f, 689.2126f), new(MathF.PI, -1.0614376f, MathF.PI), Vector3.One);
        var shape4 = CreateEulerTransform(new(0f, -0.7f, 0f), new(MathF.PI * 0.5f, 0f, 0f), new(0.7f, 0.1f, 0.5f));
        var bbMin4 = new Vector3(-3.5479f, -4.6795f, -3.5588f);
        var bbMax4 = new Vector3(3.6085f,   3.3449f,  0.7205f);
        var sv4    = (bbMax4 - bbMin4) * 0.5f;
        sv4.Z = sv4.X;
        var mb4 = Matrix4x4.CreateScale(sv4);
        mb4.Translation = (bbMin4 + bbMax4) * 0.5f;
        var full4 = mb4 * shape4 * inst4;
        balconyScene.Meshes.Add("d2f1-obj04-wall", CreateTransformedUnitCylinder(MeshType.CylinderMesh, full4, 0x206000UL));

        // Ground far below so flight volume covers the tower region cleanly.
        balconyScene.Meshes.Add("valley-floor", CreateQuadMesh(MeshType.Terrain, 210f, 290f, 650f, 730f, -10f, 0x7004UL));

        // Small 2.0m x 2.0m freestanding boulder cap (~0.5m x 0.5m = 4 cells after erosion) must stay filtered out.
        balconyScene.Meshes.Add("tiny-boulder", CreateBoxMesh(MeshType.FileMesh, new(230f, 0f, 670f), new(232f, 4f, 672f), 0x6005UL));

        var options = new GroundBuildOptions { ClassifyUnlandableGround = true };
        var ground  = new GroundNavBuilder().Build("test-d2f1-balcony", balconyScene, options);
        var flight  = new FlightNavBuilder().Build("test-d2f1-balcony", balconyScene, new());

        try
        {
            var query = new GroundSpatialQuery();
            var vista = new Vector3(246.87f, 13.94f, 688.70f);
            Assert.True(query.IsPointOnMesh(ground, vista, 0.5f), "Expected d2f1 sightseeing balcony to generate walkable navmesh");
            Assert.False(query.IsPointOnMesh(ground, new(231f, 4.1f, 671f), 0.5f), "Expected 2m x 2m tiny boulder cap to stay filtered out");

            var navData = new NavData("test-d2f1-balcony", ground, flight, LogicalLinkSet.Empty);
            var plan    = CreateHybridPlanner().Plan(navData, new(new(235f, 22f, 682f), vista, true, 0.5f, AllowGroundFallback: false, StartInFlight: true));
            Assert.Equal(PathfindStatus.Complete, plan.Status);
            Assert.Contains(plan.Steps, s => s.Action == NavigationActionKind.Land);
        }
        finally
        {
            ground.Release();
        }

        // 2) Elongated dead-end mid-cliff sliver (2.0m x 5.0m -> ~0.50m x 3.50m = ~1.75 m^2 after erosion, extent 3.5m > 2.25m)
        //    survives REGION_MIN_AREA=16 for direct landing/queries, but GroundPerchPruner must still prune redundant
        //    auto-generated drop/jump links targeting it.
        var sliverScene = new BuildScene();
        sliverScene.Meshes.Add("ground", CreateBoxMesh(MeshType.FileMesh, new(4f, -1f, 8f), new(24f, 0f, 28f), 0x7005UL));
        sliverScene.Meshes.Add("sliver", CreateBoxMesh(MeshType.FileMesh, new(12f, 0f, 13f), new(14f, 1.25f, 18f), 0x7005UL));

        var sliverData = new GroundNavBuilder().Build("test-elongated-sliver-prune", sliverScene, new());

        try
        {
            var query = new GroundSpatialQuery();
            Assert.True(query.IsPointOnMesh(sliverData, new(13f, 1.3f, 15.5f), 0.5f), "Expected elongated 2m x 5m ledge to retain walkable mesh");

            for (var t = 0; t < sliverData.Mesh.GetMaxTiles(); ++t)
            {
                var tile = sliverData.Mesh.GetTile(t);

                if (tile?.data?.polys == null)
                    continue;

                for (var p = 0; p < tile.data.header.polyCount; ++p)
                {
                    var poly = tile.data.polys[p];

                    if (poly.GetPolyType() != DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION ||
                        poly.vertCount < 2)
                        continue;

                    var area = (NavmeshArea)poly.GetArea();

                    if (area is not (NavmeshArea.GeneratedDropDown or NavmeshArea.GeneratedUpwardJump))
                        continue;

                    for (var endIdx = 0; endIdx < 2; ++endIdx)
                    {
                        var vx = tile.data.verts[(poly.verts[endIdx] * 3) + 0];
                        var vy = tile.data.verts[(poly.verts[endIdx] * 3) + 1];
                        var vz = tile.data.verts[(poly.verts[endIdx] * 3) + 2];

                        var touchesSliver =
                            vx >= 11.8f && vx <= 14.2f &&
                            vz >= 12.8f && vz <= 18.2f &&
                            vy >= 0.8f  && vy <= 1.7f;

                        Assert.False(touchesSliver, $"Redundant elongated sliver link should have been pruned: ({vx:F2}, {vy:F2}, {vz:F2})");
                    }
                }
            }
        }
        finally
        {
            sliverData.Release();
        }

        static Matrix4x4 CreateEulerTransform(Vector3 translation, Vector3 rotation, Vector3 scale) =>
            Matrix4x4.CreateScale(scale) *
            Matrix4x4.CreateRotationX(rotation.X) *
            Matrix4x4.CreateRotationY(rotation.Y) *
            Matrix4x4.CreateRotationZ(rotation.Z) *
            Matrix4x4.CreateTranslation(translation);

        static Matrix4x3 ToMatrix4x3(Matrix4x4 m) =>
            new(new(m.M11, m.M12, m.M13), new(m.M21, m.M22, m.M23), new(m.M31, m.M32, m.M33), new(m.M41, m.M42, m.M43));

        static AABB ComputeBounds(List<Vector3> verts, Matrix4x3 m)
        {
            var min = new Vector3(float.MaxValue);
            var max = new Vector3(float.MinValue);

            foreach (var v in verts)
            {
                var w = m.TransformCoordinate(v);
                min = Vector3.Min(min, w);
                max = Vector3.Max(max, w);
            }

            return new(min, max);
        }

        static Mesh CreateTransformedUnitBox(MeshType meshType, Matrix4x4 world, ulong material)
        {
            var xform = ToMatrix4x3(world);
            var mesh  = CreateBoxMesh(meshType, new(-1f, -1f, -1f), new(1f, 1f, 1f), material);
            var bounds = ComputeBounds(mesh.Parts[0].Vertices, xform);
            mesh.Instances.Clear();
            mesh.Instances.Add(new(1, xform, bounds, material, PrimitiveFlags.None, PrimitiveFlags.None, ulong.MaxValue));
            return mesh;
        }

        static Mesh CreateTransformedUnitCylinder(MeshType meshType, Matrix4x4 world, ulong material)
        {
            const int segments = 16;
            var       flags    = CollisionMaterial.GetFlags(material);
            var       part     = new MeshPart();

            for (var i = 0; i < segments; ++i)
            {
                var angle = 2f * MathF.PI * i / segments;
                var x     = MathF.Cos(angle);
                var z     = MathF.Sin(angle);
                part.Vertices.Add(new(x, -1f, z));
                part.Vertices.Add(new(x,  1f, z));
            }

            var botCenter = part.Vertices.Count;
            part.Vertices.Add(new(0f, -1f, 0f));
            var topCenter = part.Vertices.Count;
            part.Vertices.Add(new(0f, 1f, 0f));

            for (var i = 0; i < segments; ++i)
            {
                var next = (i + 1) % segments;
                var b0   = i    * 2;
                var t0   = b0   + 1;
                var b1   = next * 2;
                var t1   = b1   + 1;
                part.Primitives.Add(new(b0, t0, b1, flags, material));
                part.Primitives.Add(new(t0, t1, b1, flags, material));
                part.Primitives.Add(new(botCenter, b0, b1, flags, material));
                part.Primitives.Add(new(topCenter, t1, t0, flags, material));
            }

            part.LocalBounds = new(new(-1f, -1f, -1f), new(1f, 1f, 1f));
            var xform  = ToMatrix4x3(world);
            var bounds = ComputeBounds(part.Vertices, xform);
            var mesh = new Mesh
            {
                MeshType    = meshType,
                LocalBounds = part.LocalBounds
            };
            mesh.Parts.Add(part);
            mesh.Instances.Add(new(2, xform, bounds, material, PrimitiveFlags.None, PrimitiveFlags.None, ulong.MaxValue));
            return mesh;
        }
    }

    private static Mesh CreateInwardBoxMesh
    (
        MeshType meshType,
        Vector3  min,
        Vector3  max,
        ulong    material
    )
    {
        var box = CreateBoxMesh(meshType, min, max, material);

        foreach (var part in box.Parts)
        {
            for (var i = 0; i < part.Primitives.Count; ++i)
            {
                var p = part.Primitives[i];
                part.Primitives[i] = new(p.V1, p.V3, p.V2, p.Flags, p.Material);
            }
        }

        return box;
    }

    private static Mesh CreateInwardOpenTopBoxMesh
    (
        MeshType meshType,
        Vector3  min,
        Vector3  max,
        ulong    material
    )
    {
        var box = CreateInwardBoxMesh(meshType, min, max, material);

        foreach (var part in box.Parts)
        {
            part.Primitives.RemoveAll(p =>
                MathF.Abs(part.Vertices[p.V1].Y - max.Y) < 1e-4f &&
                MathF.Abs(part.Vertices[p.V2].Y - max.Y) < 1e-4f &&
                MathF.Abs(part.Vertices[p.V3].Y - max.Y) < 1e-4f);
        }

        return box;
    }

    private static void AssertStepChainContinuous
    (
        IReadOnlyList<NavigationStep> steps
    )
    {
        for (var i = 0; i < steps.Count - 1; ++i)
        {
            var gap = Vector3.Distance(steps[i].End, steps[i + 1].Start);
            Assert.True(gap <= 1e-3f, $"Expected continuous step chain at {i}->{i + 1}, got End={steps[i].End} vs Start={steps[i + 1].Start} (gap={gap:F4}m)");
        }
    }
}
