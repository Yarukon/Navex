using System.Numerics;
using Navex.Core.Build;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Flight;
using Navex.Core.Build.Ground;
using Navex.Core.Build.Models;
using Navex.Core.Data;
using Navex.Core.Geometry;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query.Flight;
using Navex.Core.Query.Ground;
using Navex.Core.Query.Hybrid;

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

        var groundData = new GroundNavBuilder().Build("test-unlandable", scene, new());

        try
        {
            var groundPlanner = new GroundPlanner();
            var groundQuery   = new GroundSpatialQuery();

            var path = groundPlanner.Plan(groundData, LogicalLinkSet.Empty, new(new(-6f, 0.5f, 0f), new(6f, 0.5f, 0f)));
            Assert.Equal(PathfindStatus.Complete, path.Status);
            Assert.NotEmpty(path.Steps);

            Assert.False(groundQuery.IsPointOnMesh(groundData, new(36f, 0.5f, 0f)));
            Assert.False(groundQuery.IsPointOnMesh(groundData, new(56f, 0.5f, 0f)));
        }
        finally
        {
            groundData.Release();
        }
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
    }

    [Fact]
    public void FlightBuilderHandlesFlatSlopedVerticalAndSplitRegions()
    {
        var scene = new BuildScene();
        scene.Meshes.Add("flat-floor", CreateQuadMesh(MeshType.Terrain, -16f, 16f, -12f, 12f, 0f, 0x2000UL));
        scene.Meshes.Add("slope-ramp", CreateRampMesh(MeshType.Terrain, 2f, 10f, -6f, 6f, 0f, 4f, 0x2000UL));
        scene.Meshes.Add("wall-left", CreateBoxMesh(MeshType.FileMesh, new(-0.5f, 0f, -12f), new(0.5f, 8f, -2.5f), 0x2000UL));
        scene.Meshes.Add("wall-right", CreateBoxMesh(MeshType.FileMesh, new(-0.5f, 0f, 2.5f), new(0.5f, 8f, 12f), 0x2000UL));
        scene.Meshes.Add("water-surface", CreateQuadMesh(MeshType.FileMesh, -16f, 16f, -12f, 12f, 5f, 0x402000UL));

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
}
