using System.Buffers.Binary;
using System.Numerics;
using System.Text;
using Navex.Core.Build;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Flight;
using Navex.Core.Build.Ground;
using Navex.Core.Build.Models;
using Navex.Core.Codec;
using Navex.Core.Data;
using Navex.Core.Data.Flight;
using Navex.Core.Geometry;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query.Flight;
using Navex.Core.Query.Ground;

namespace Navex.Tests;

public sealed class NavmeshBuildAndSerializationTests
{
    [Fact]
    public void GroundAndFlightRoundTripThroughIndependentCodecs()
    {
        var scene = CreateFlatGround();
        var groundOptions = new GroundBuildOptions
        {
            CustomizationVersion = 1
        };
        var flightOptions = new FlightBuildOptions
        {
            CustomizationVersion = 1
        };

        var groundBuilder = new GroundNavBuilder();
        var flightBuilder = new FlightNavBuilder();
        var groundCodec   = new GroundNavCodec();
        var flightCodec   = new FlightNavCodec();

        var groundData = groundBuilder.Build("flat-ground", scene, groundOptions);
        var flightData = flightBuilder.Build("flat-ground", scene, flightOptions);

        try
        {
            Assert.NotNull(groundData.Fingerprint);
            Assert.NotNull(flightData.Fingerprint);

            using var groundStream = new MemoryStream();

            using (var writer = new BinaryWriter(groundStream, Encoding.UTF8, true))
                groundCodec.Write(writer, groundData);

            groundStream.Position = 0;
            using var groundReader   = new BinaryReader(groundStream, Encoding.UTF8, true);
            var       restoredGround = groundCodec.TryRead(groundReader, groundOptions.CustomizationVersion, groundOptions.ComputeBuildSignature());

            Assert.NotNull(restoredGround);
            Assert.Equal(groundData.Metadata.BuildSignature, restoredGround.Data.Metadata.BuildSignature);
            Assert.NotEqual(0, restoredGround.Data.Mesh.GetMaxTiles());
            Assert.NotNull(restoredGround.Data.Fingerprint);
            Assert.Equal(groundData.Fingerprint.SceneHash, restoredGround.Data.Fingerprint.SceneHash);
            restoredGround.Data.Release();

            using var flightStream = new MemoryStream();

            using (var writer = new BinaryWriter(flightStream, Encoding.UTF8, true))
                flightCodec.Write(writer, flightData);

            flightStream.Position = 0;
            using var flightReader   = new BinaryReader(flightStream, Encoding.UTF8, true);
            var       restoredFlight = flightCodec.TryRead(flightReader, flightOptions.CustomizationVersion, FlightBuildOptions.ComputeBuildSignature());

            Assert.NotNull(restoredFlight);
            Assert.Equal(flightData.Metadata.BuildSignature, restoredFlight.Data.Metadata.BuildSignature);
            Assert.Equal(flightData.Graph.Nodes.Length,      restoredFlight.Data.Graph.Nodes.Length);
            Assert.NotNull(restoredFlight.Data.Fingerprint);
            Assert.Equal(flightData.Fingerprint.SceneHash, restoredFlight.Data.Fingerprint.SceneHash);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void LegacyV3GroundAndFlightCacheFormatsStillDeserialize()
    {
        var scene         = CreateFlatGround();
        var groundOptions = new GroundBuildOptions { CustomizationVersion = 1 };
        var flightOptions = new FlightBuildOptions { CustomizationVersion = 1 };
        var groundCodec   = new GroundNavCodec();
        var flightCodec   = new FlightNavCodec();

        var groundData = new GroundNavBuilder().Build("v3-ground", scene, groundOptions);
        var flightData = new FlightNavBuilder().Build("v3-flight", scene, flightOptions);

        try
        {
            var groundNoFp = new GroundNavData
            (
                groundData.Metadata,
                groundData.Mesh,
                groundData.GeneratedDropDownLinkCount,
                groundData.GeneratedUpwardJumpLinkCount,
                groundData.DiveLayer
            );

            using var groundStream = new MemoryStream();

            using (var writer = new BinaryWriter(groundStream, Encoding.UTF8, true))
                groundCodec.Write(writer, groundNoFp);

            var groundBytes = groundStream.ToArray();
            BinaryPrimitives.WriteInt32LittleEndian(groundBytes.AsSpan(4, 4), 3);

            using var v3GroundStream = new MemoryStream(groundBytes);
            using var v3GroundReader = new BinaryReader(v3GroundStream, Encoding.UTF8, true);
            var       restoredGround = groundCodec.TryRead(v3GroundReader, groundOptions.CustomizationVersion, groundOptions.ComputeBuildSignature());

            Assert.NotNull(restoredGround);
            Assert.Equal(3, restoredGround.Data.Metadata.FormatVersion);
            Assert.Null(restoredGround.Data.Fingerprint);
            Assert.NotEqual(0, restoredGround.Data.Mesh.GetMaxTiles());
            restoredGround.Data.Release();

            var flightNoFp = new FlightNavData(flightData.Metadata, flightData.Volume, flightData.Graph);

            using var flightStream = new MemoryStream();

            using (var writer = new BinaryWriter(flightStream, Encoding.UTF8, true))
                flightCodec.Write(writer, flightNoFp);

            var flightBytes = flightStream.ToArray();
            BinaryPrimitives.WriteInt32LittleEndian(flightBytes.AsSpan(4, 4), 3);

            using var v3FlightStream = new MemoryStream(flightBytes);
            using var v3FlightReader = new BinaryReader(v3FlightStream, Encoding.UTF8, true);
            var       restoredFlight = flightCodec.TryRead(v3FlightReader, flightOptions.CustomizationVersion, FlightBuildOptions.ComputeBuildSignature());

            Assert.NotNull(restoredFlight);
            Assert.Equal(3, restoredFlight.Data.Metadata.FormatVersion);
            Assert.Null(restoredFlight.Data.Fingerprint);
            Assert.Equal(flightData.Graph.Nodes.Length, restoredFlight.Data.Graph.Nodes.Length);
        }
        finally
        {
            groundData.Release();
        }
    }

    [Fact]
    public void SceneGeometryHasherIgnoresInstanceIdsAndOrdering()
    {
        var partA = CreateQuadPart(new(-8f, 0f, -8f), new(8f, 0f, 8f));
        var partB = CreateQuadPart(new(152f, 0f, -8f), new(168f, 0f, 8f));

        var scene1 = new BuildScene();
        AddMesh(scene1, "a", partA, [CreateInstance(1, Matrix4x3.Identity, partA.LocalBounds)]);
        AddMesh(scene1, "b", partB, [CreateInstance(2, Matrix4x3.Identity, partB.LocalBounds), CreateInstance(3, Matrix4x3.Identity, partB.LocalBounds)]);

        var scene2 = new BuildScene();
        AddMesh(scene2, "b", partB, [CreateInstance(999, Matrix4x3.Identity, partB.LocalBounds), CreateInstance(1000, Matrix4x3.Identity, partB.LocalBounds)]);
        AddMesh(scene2, "a", partA, [CreateInstance(777, Matrix4x3.Identity, partA.LocalBounds)]);

        var sceneSingleDup = new BuildScene();
        AddMesh(sceneSingleDup, "a", partA, [CreateInstance(1, Matrix4x3.Identity, partA.LocalBounds)]);
        AddMesh(sceneSingleDup, "b", partB, [CreateInstance(2, Matrix4x3.Identity, partB.LocalBounds)]);

        var g1 = SceneGeometryHasher.ComputeGroundFingerprint(scene1);
        var g2 = SceneGeometryHasher.ComputeGroundFingerprint(scene2);
        var g3 = SceneGeometryHasher.ComputeGroundFingerprint(sceneSingleDup);

        Assert.Equal(g1.SceneHash, g2.SceneHash);
        Assert.NotEqual(g1.SceneHash, g3.SceneHash);

        var f1 = SceneGeometryHasher.ComputeFlightFingerprint(scene1);
        var f2 = SceneGeometryHasher.ComputeFlightFingerprint(scene2);
        var f3 = SceneGeometryHasher.ComputeFlightFingerprint(sceneSingleDup);

        Assert.Equal(f1.SceneHash, f2.SceneHash);
        Assert.NotEqual(f1.SceneHash, f3.SceneHash);
    }

    [Fact]
    public void GroundIncrementalBuildReusesUnchangedTilesAndRebuildsDirtyTiles()
    {
        var tempDir = Directory.CreateDirectory(Path.Combine(Path.GetTempPath(), $"navex-inc-ground-{Guid.NewGuid():N}"));

        try
        {
            var options = new GroundBuildOptions { CustomizationVersion = 1 };
            var builder = new GroundNavBuilder();
            var codec   = new GroundNavCodec();
            var sig     = options.ComputeBuildSignature();

            var baseScene = new BuildScene();
            AddPlatform(baseScene, "plat-a", 0f, 0f, 10f);
            AddPlatform(baseScene, "plat-b", 160f, 0f, 10f);

            var basePath = Path.Combine(tempDir.FullName, "base.ground.nvx");
            builder.BuildIncrementalToFile("base", baseScene, options, basePath, null);
            Assert.NotNull(builder.LastBuildProfile);
            Assert.Equal(0, builder.LastBuildProfile.ReusedTiles);
            var baseTileCount = builder.LastBuildProfile.NonEmptyTiles;
            Assert.True(baseTileCount >= 2);

            // 零变更：全部瓦片复用
            var samePath = Path.Combine(tempDir.FullName, "same.ground.nvx");
            builder.BuildIncrementalToFile("same", baseScene, options, samePath, basePath);
            Assert.Equal(baseTileCount, builder.LastBuildProfile!.ReusedTiles);

            // 修改 plat-b：添加一堵高墙阻断 x=160；plat-a 应保持复用
            var modifiedScene = new BuildScene();
            AddPlatform(modifiedScene, "plat-a", 0f, 0f, 10f);
            AddPlatform(modifiedScene, "plat-b", 160f, 0f, 10f);
            AddSolidWall(modifiedScene, "wall-b", 160f, 0f, 1.5f, 4f, 24f);

            var modifiedPath = Path.Combine(tempDir.FullName, "modified.ground.nvx");
            builder.BuildIncrementalToFile("modified", modifiedScene, options, modifiedPath, basePath);
            Assert.True(builder.LastBuildProfile!.ReusedTiles > 0);
            Assert.True(builder.LastBuildProfile.ReusedTiles < builder.LastBuildProfile.NonEmptyTiles);

            using (var modStream = File.OpenRead(modifiedPath))
            using (var modReader = new BinaryReader(modStream, Encoding.UTF8, true))
            {
                var loaded = codec.TryRead(modReader, options.CustomizationVersion, sig);
                Assert.NotNull(loaded);
                Assert.NotNull(loaded.Data.Fingerprint);

                try
                {
                    var planner     = new GroundPlanner();
                    var platAResult = planner.Plan(loaded.Data, LogicalLinkSet.Empty, new(new(-5f, 0f, 0f), new(5f, 0f, 0f)));
                    Assert.Equal(PathfindStatus.Complete, platAResult.Status);

                    var platBResult = planner.Plan(loaded.Data, LogicalLinkSet.Empty, new(new(153f, 0f, 0f), new(167f, 0f, 0f)));
                    Assert.NotEqual(PathfindStatus.Complete, platBResult.Status);
                }
                finally
                {
                    loaded.Data.Release();
                }
            }

            // 新增 plat-c 后再移除
            var addedScene = new BuildScene();
            AddPlatform(addedScene, "plat-a", 0f, 0f, 10f);
            AddPlatform(addedScene, "plat-b", 160f, 0f, 10f);
            AddPlatform(addedScene, "plat-c", -160f, 0f, 10f);

            var addedPath = Path.Combine(tempDir.FullName, "added.ground.nvx");
            builder.BuildIncrementalToFile("added", addedScene, options, addedPath, basePath);
            Assert.True(builder.LastBuildProfile!.ReusedTiles >= baseTileCount);
            Assert.True(builder.LastBuildProfile.NonEmptyTiles > baseTileCount);

            var removedPath = Path.Combine(tempDir.FullName, "removed.ground.nvx");
            builder.BuildIncrementalToFile("removed", baseScene, options, removedPath, addedPath);
            Assert.Equal(baseTileCount, builder.LastBuildProfile!.ReusedTiles);
            Assert.Equal(baseTileCount, builder.LastBuildProfile.NonEmptyTiles);
        }
        finally
        {
            tempDir.Delete(true);
        }
    }

    [Fact]
    public void FlightIncrementalBuildReusesUnchangedRegionsAndRebuildsDirtyRegions()
    {
        var tempDir = Directory.CreateDirectory(Path.Combine(Path.GetTempPath(), $"navex-inc-flight-{Guid.NewGuid():N}"));

        try
        {
            var options = new FlightBuildOptions { CustomizationVersion = 1 };
            var builder = new FlightNavBuilder();
            var codec   = new FlightNavCodec();
            var sig     = FlightBuildOptions.ComputeBuildSignature();

            var baseScene = new BuildScene();
            AddPlatform(baseScene, "plat-a", 0f, 0f, 8f);
            AddPlatform(baseScene, "plat-b", 160f, 0f, 8f);

            var baseFlight = builder.Build("flight-base", baseScene, options);
            var basePath   = Path.Combine(tempDir.FullName, "base.flight.nvx");

            using (var fs = File.Create(basePath))
            using (var bw = new BinaryWriter(fs, Encoding.UTF8, true))
                codec.Write(bw, baseFlight);

            FlightVolume?           baseVolume;
            FlightSceneFingerprint? baseFingerprint;

            using (var fs = File.OpenRead(basePath))
            {
                var reuse = FlightNavCodec.TryReadVolumeForReuse(fs, options.CustomizationVersion, sig);
                Assert.NotNull(reuse);
                baseVolume      = reuse.Value.Volume;
                baseFingerprint = reuse.Value.Fingerprint;
            }

            // 在 plat-b 上方增加大障碍物，plat-a 所在 L0 区域应被复用
            var dirtyScene = new BuildScene();
            AddPlatform(dirtyScene, "plat-a", 0f, 0f, 8f);
            AddPlatform(dirtyScene, "plat-b", 160f, 0f, 8f);
            AddSolidWall(dirtyScene, "wall-b", 160f, 10f, 2f, 20f, 20f);

            var dirtyFlight = builder.Build("flight-dirty", dirtyScene, options, baseVolume, baseFingerprint);
            Assert.NotNull(builder.LastBuildProfile);
            Assert.True(builder.LastBuildProfile.ReusedRegions > 0);
            Assert.True(builder.LastBuildProfile.ReusedRegions < builder.LastBuildProfile.TotalActiveRegions);

            var dirtyPath = Path.Combine(tempDir.FullName, "dirty.flight.nvx");

            using (var fs = File.Create(dirtyPath))
            using (var bw = new BinaryWriter(fs, Encoding.UTF8, true))
                codec.Write(bw, dirtyFlight);

            using var readFs   = File.OpenRead(dirtyPath);
            using var reader   = new BinaryReader(readFs, Encoding.UTF8, true);
            var       restored = codec.TryRead(reader, options.CustomizationVersion, sig);
            Assert.NotNull(restored);
            Assert.NotNull(restored.Data.Fingerprint);

            var planner = new FlightPlanner();
            var result  = planner.Plan(restored.Data, new(new(152f, 10f, 0f), new(168f, 10f, 0f)));
            Assert.True(result.Succeeded);

            foreach (var step in result.Steps)
            {
                // 不应穿过 x∈[159,161], y∈[0,20], z∈[-10,10] 的实体墙
                var mid = (step.Start + step.End) * 0.5f;
                var insideWall = mid.X is > 159.5f and < 160.5f &&
                                 mid.Y is > 1f and < 19f &&
                                 mid.Z is > -9.5f and < 9.5f;
                Assert.False(insideWall);
            }
        }
        finally
        {
            tempDir.Delete(true);
        }
    }

    private static BuildScene CreateFlatGround()
    {
        var scene = new BuildScene();
        AddPlatform(scene, "flat-ground", 0f, 0f, 8f);
        return scene;
    }

    private static void AddPlatform
    (
        BuildScene scene,
        string     name,
        float      centerX,
        float      y,
        float      halfSize
    )
    {
        var part = CreateQuadPart
        (
            new(centerX - halfSize, y, -halfSize),
            new(centerX + halfSize, y, halfSize)
        );
        AddMesh(scene, name, part, [CreateInstance(1, Matrix4x3.Identity, part.LocalBounds)]);
    }

    private static void AddSolidWall
    (
        BuildScene scene,
        string     name,
        float      centerX,
        float      minY,
        float      thicknessX,
        float      heightY,
        float      depthZ
    )
    {
        var x0 = centerX - (thicknessX * 0.5f);
        var x1 = centerX + (thicknessX * 0.5f);
        var y0 = minY;
        var y1 = minY + heightY;
        var z0 = -depthZ * 0.5f;
        var z1 = depthZ * 0.5f;

        var part = new MeshPart
        {
            Vertices =
            [
                new(x0, y0, z0),
                new(x1, y0, z0),
                new(x1, y1, z0),
                new(x0, y1, z0),
                new(x0, y0, z1),
                new(x1, y0, z1),
                new(x1, y1, z1),
                new(x0, y1, z1)
            ],
            Primitives =
            [
                // -X
                new(0, 4, 7, PrimitiveFlags.None), new(0, 7, 3, PrimitiveFlags.None),
                // +X
                new(1, 2, 6, PrimitiveFlags.None), new(1, 6, 5, PrimitiveFlags.None),
                // -Z
                new(0, 3, 2, PrimitiveFlags.None), new(0, 2, 1, PrimitiveFlags.None),
                // +Z
                new(4, 5, 6, PrimitiveFlags.None), new(4, 6, 7, PrimitiveFlags.None),
                // +Y
                new(3, 7, 6, PrimitiveFlags.None), new(3, 6, 2, PrimitiveFlags.None),
                // -Y
                new(0, 1, 5, PrimitiveFlags.None), new(0, 5, 4, PrimitiveFlags.None)
            ],
            LocalBounds = new(new(x0, y0, z0), new(x1, y1, z1))
        };

        AddMesh(scene, name, part, [CreateInstance(1, Matrix4x3.Identity, part.LocalBounds)]);
    }

    private static MeshPart CreateQuadPart
    (
        Vector3 min,
        Vector3 max
    ) =>
        new()
        {
            Vertices =
            [
                new(min.X, min.Y, min.Z),
                new(max.X, min.Y, min.Z),
                new(max.X, max.Y, max.Z),
                new(min.X, max.Y, max.Z)
            ],
            Primitives =
            [
                new(0, 2, 1, PrimitiveFlags.None),
                new(0, 3, 2, PrimitiveFlags.None)
            ],
            LocalBounds = new(min, max)
        };

    private static MeshInstance CreateInstance
    (
        ulong     id,
        Matrix4x3 transform,
        AABB      bounds
    ) =>
        new(id, transform, bounds, 0, PrimitiveFlags.None, PrimitiveFlags.None);

    private static void AddMesh
    (
        BuildScene         scene,
        string             name,
        MeshPart           part,
        List<MeshInstance> instances
    )
    {
        var mesh = new Mesh
        {
            MeshType    = MeshType.Terrain,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.AddRange(instances);
        scene.Meshes.Add(name, mesh);
    }
}
