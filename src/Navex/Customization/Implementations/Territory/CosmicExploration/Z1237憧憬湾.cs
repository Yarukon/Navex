using System.Numerics;
using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Customization.Extensions;
using Navex.Game.Scene;

namespace Navex.Customization.Implementations.Territory.CosmicExploration;

[CustomizationTerritory(1237)]
internal class Z1237憧憬湾 : NavmeshCustomization
{
    public override int Version => 9;

    public override void CustomizeScene
    (
        SceneExtractor scene
    )
    {
        // annoying rock
        scene.InsertCylinderCollider(new Vector3(2, 10, 2), new Vector3(-206.5f, 29, 301.5f));

        if (scene.Meshes.TryGetValue("bg/ffxiv/cos_c1/hou/common/collision/c1w0_00_bx00d.pcb", out var mesh2))
        {
            foreach (var inst in mesh2.Instances)
            {
                var transform = inst.WorldTransform;
                transform.Row1.Y *= 2;
                mesh2.UpdateInstanceTransform(inst, transform);
            }
        }
    }
}
