using System.Numerics;
using System.Runtime.InteropServices;
using Navex.Core.Build.Enums;
using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Customization.Extensions;
using Navex.Game.Scene;
using AABB = Navex.Core.Geometry.AABB;

namespace Navex.Customization.Implementations.Territory.CosmicExploration;

[CustomizationTerritory(1319)]
internal class Z1319奥克塞西亚行星 : NavmeshCustomization
{
    public override int Version => 5;

    public override void CustomizeScene
    (
        SceneExtractor scene
    )
    {
        string[] doubleLiners =
        [
            "bg/ffxiv/cos_c1/hou/c1w4/collision/c1w4_03_t200a.pcb",
            "bg/ffxiv/cos_c1/hou/c1w4/collision/c1w4_03_t300a.pcb"
        ];

        // 避免被飞线旁边卡脚
        foreach (var liner in doubleLiners)
        {
            if (scene.Meshes.TryGetValue(liner, out var mesh) &&
                49 < mesh.Parts.Count                         &&
                85 < mesh.Parts[49].Vertices.Count)
            {
                var departVerts = CollectionsMarshal.AsSpan(mesh.Parts[49].Vertices);
                departVerts[81].Y += 1;
                departVerts[85].Y += 1;
                mesh.RecalculateBounds();
            }
        }

        if (scene.Meshes.TryGetValue("bg/ffxiv/cos_c1/hou/c1w4/collision/c1w4_t0_rck03f.pcb", out var mesh0))
        {
            if (mesh0.ResolveInstance(0xBF844300000000ul, 297) is { } instance0)
            {
                mesh0.UpdateInstanceTransform
                (
                    instance0,
                    new()
                    {
                        Row0 = new(1.0589386f, -0.03719455f, -0.56326336f),
                        Row1 = new(0.06595986f, 2.8984663f, -0.06739247f),
                        Row2 = new(0.56382984f, 0.011797147f, 1.0592246f),
                        Row3 = new(528.0706f, 245.4566f, 468.9046f)
                    }
                );
            }
        }

        scene.InsertAABoxCollider
        (
            new AABB
            {
                Min = new(13.586f, 181.09999f, -0.30716705f),
                Max = new(18.786001f, 189.7f, 4.3928328f)
            },
            PrimitiveFlags.ForceUnwalkable
        );
        scene.InsertCylinderCollider
        (
            new AABB
            {
                Min = new(81.235f, 157.9646f, -117.259f),
                Max = new(104.634995f, 173.16461f, -93.959f)
            },
            PrimitiveFlags.ForceUnwalkable
        );
        scene.InsertAABoxCollider
        (
            new AABB
            {
                Min = new(543.34247f, 240.5433f, 464.7541f),
                Max = new(568.1495f, 248.57132f, 475.38806f)
            },
            PrimitiveFlags.ForceUnwalkable
        );

        scene.InsertCylinderCollider
        (
            new Vector3(1, 10, 1),
            new(-572.3f, 200, -480),
            PrimitiveFlags.ForceUnwalkable
        );
        scene.InsertCylinderCollider
        (
            new Vector3(3, 10, 3),
            new(-556.5f, 200, -498.4f),
            PrimitiveFlags.ForceUnwalkable
        );
        scene.InsertCylinderCollider
        (
            new Vector3(3, 10, 3),
            new(-559, 200, -448.5f),
            PrimitiveFlags.ForceUnwalkable
        );
    }
}
