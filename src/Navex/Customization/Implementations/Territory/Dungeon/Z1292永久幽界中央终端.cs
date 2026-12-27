using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Customization.Extensions;
using Navex.Game.Scene;

namespace Navex.Customization.Implementations.Territory.Dungeon;

[CustomizationTerritory(1292)]
internal class Z1292永久幽界中央终端 : NavmeshCustomization
{
    public override int Version => 2;

    public override void CustomizeScene
    (
        SceneExtractor scene
    )
    {
        if (scene.Meshes.TryGetValue("<box>", out var mesh0))
        {
            // 老一后门口
            var index = mesh0.ResolveInstanceIndex(0xB2CBAC1D000000ul, 12);
            if (index >= 0)
                mesh0.Instances.RemoveAt(index);
        }

        if (scene.Meshes.TryGetValue("bg/ex5/01_xkt_x6/dun/x6d8/collision/x6d8_a3_rub01.pcb", out var mesh1))
        {
            // 老二后门槛
            var index = mesh1.ResolveInstanceIndex(0xB3B5031C000000ul, 0);
            if (index >= 0)
                mesh1.Instances.RemoveAt(index);
        }
    }

    public override void CustomizeOffMeshConnections
    (
        OffMeshConnectionBuilder builder
    )
    {
        // 老一/老二后连接
        builder.AddOffMeshConnection(new(-20.41367f, -484.79788f, -170.51857f), new(-20.281109f, -484.9981f, -166.43034f), bidirectional: true);
        builder.AddOffMeshConnection(new(270.5428f, -582.79987f, -33.563747f),  new(270.5667f, -582.9989f, -37.213562f),   bidirectional: true);

        // 上行传送由 ClientPath 自动解析；下行返回无独立 ClientPath，保留手动连接
        // 老一后传送·下
        builder.AddClientPathConnection(new(251.81793f, -498.9004f, -45.98494f), new(261.6262f, -581.89984f, -41.988052f));

        // 老二后传送·下
        builder.AddClientPathConnection(new(-152.33615f, -398.9f, 115.94488f), new(-68.12604f, -483.9f, -145.6464f));
    }
}
