using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;

namespace Navex.Customization.Implementations.Territory.Overworld;

[CustomizationTerritory(613)]
internal class Z0613红玉海 : NavmeshCustomization
{
    public override int Version => 4;

    public override void CustomizeOffMeshConnections
    (
        OffMeshConnectionBuilder builder
    )
    {
        // 碧玉水喷泉
        builder.AddClientPathConnection(new(565.74817f, -60.55099f, -135.02992f), new(617.6802f, 1.8672085f, -81.71452f));
    }
}
