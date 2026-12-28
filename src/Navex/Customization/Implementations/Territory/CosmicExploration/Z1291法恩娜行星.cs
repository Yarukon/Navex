using System.Runtime.InteropServices;
using Navex.Core.Build.Enums;
using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Customization.Extensions;
using Navex.Game.Scene;

namespace Navex.Customization.Implementations.Territory.CosmicExploration;

[CustomizationTerritory(1291)]
internal class Z1291法恩娜行星 : NavmeshCustomization
{
    public override int Version => 10;

    public override void CustomizeScene
    (
        SceneExtractor scene
    )
    {
        if (scene.Meshes.TryGetValue("bg/ffxiv/cos_c1/hou/c1w2/collision/c1w2_03_t200a.pcb", out var cl) &&
            29  < cl.Parts.Count                                                                         &&
            133 < cl.Parts[29].Vertices.Count)
        {
            // 防止从绿色飞线坡道侧面攀爬
            var departVerts = CollectionsMarshal.AsSpan(cl.Parts[29].Vertices);
            departVerts[129].Y += 1;
            departVerts[130].Y += 1;
            departVerts[132].Y += 1;
            departVerts[133].Y += 1;
            cl.RecalculateBounds();
        }

        if (scene.Meshes.TryGetValue("bg/ffxiv/cos_c1/hou/c1w2/collision/c1w2_t0_roc31.pcb", out var rock) &&
            rock.Parts.Count > 0)
        {
            // 标记凸起岩顶 (-1, *, -0.5) 不可行走，避免改部件数量导致编辑器无法导入
            var part   = rock.Parts[0];
            var verts  = CollectionsMarshal.AsSpan(part.Vertices);
            var prims  = CollectionsMarshal.AsSpan(part.Primitives);

            for (var i = 0; i < prims.Length; ++i)
            {
                ref var prim     = ref prims[i];
                var     centroid = (verts[prim.V1] + verts[prim.V2] + verts[prim.V3]) / 3f;
                if (centroid.X is >= -1.6f and <= -0.4f &&
                    centroid.Z is >= -1.1f and <= 0.1f)
                    prim.Flags |= PrimitiveFlags.ForceUnwalkable;
            }
        }

        if (scene.Meshes.TryGetValue("bg/ffxiv/cos_c1/hou/c1w2/collision/c1w2_t0_roc32.pcb", out var rock2))
        {
            foreach (var inst in rock2.Instances)
            {
                var transform = inst.WorldTransform;
                transform.Row1.Y *= 2;
                rock2.UpdateInstanceTransform(inst, transform);
            }
        }
    }
}
