using Navex.Core.Build.Enums;
using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Customization.Extensions;
using Navex.Game.Scene;
using AABB = Navex.Core.Geometry.AABB;

namespace Navex.Customization.Implementations.Territory.CosmicExploration;

[CustomizationTerritory(1310)]
internal class Z1310俄匊斯行星 : NavmeshCustomization
{
    public override int Version => 6;

    public override void CustomizeScene
    (
        SceneExtractor scene
    )
    {
        if (scene.Meshes.TryGetValue("bg/ffxiv/cos_c1/hou/c1w3/collision/c1w3_03_t200a.pcb", out var mesh0) &&
            29 < mesh0.Parts.Count)
        {
            var part = mesh0.Parts[29];

            if (133 < part.Vertices.Count)
            {
                part.Vertices[129] = new(7.4296174f, 1.6966519f, 5.3007555f);
                part.Vertices[130] = new(7.4453645f, 1.7093903f, 5.7623405f);
                part.Vertices[132] = new(7.4882116f, 1.4999946f, 7.285237f);
                part.Vertices[133] = new(7.4882116f, 1.4999946f, 4.714626f);
                mesh0.RecalculateBounds();
            }
        }

        scene.InsertAABoxCollider
        (
            new AABB
            {
                Min = new(-131.259f, -195.082f, -840.71716f),
                Max = new(-128.37198f, -188.6f, -831.78186f)
            },
            PrimitiveFlags.ForceUnwalkable
        );
        scene.InsertAABoxCollider
        (
            new AABB
            {
                Min = new(-152.32198f, -193.773f, -933.42145f),
                Max = new(-142.62202f, -190.537f, -923.9085f)
            },
            PrimitiveFlags.ForceUnwalkable
        );
    }
}
