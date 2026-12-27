using System.Globalization;
using System.Numerics;
using System.Reflection;
using Dalamud.Bindings.ImGui;
using Navex.Core.Build.Ground.Models;
using Navex.Editor.Draft;
using Navex.Game;
using Navex.UI;
using Shape = Navex.Editor.Draft.DraftSceneColliderInsertionKind;

namespace Navex.Editor.View;

internal sealed class DraftInspector
(
    GameWorldState worldState
)
{
    private static readonly Dictionary<Type, FieldInfo[]> Fields  = [];
    private static readonly Dictionary<Type, object[]>    Choices = [];

    private static readonly Dictionary<string, string> Labels = new()
    {
        ["Enabled"]             = "启用",
        ["Kind"]                = "类型",
        ["Note"]                = "备注",
        ["MeshKey"]             = "网格键",
        ["MeshKeyContains"]     = "网格键包含",
        ["Min"]                 = "最小坐标",
        ["Max"]                 = "最大坐标",
        ["Start"]               = "起点",
        ["End"]                 = "终点",
        ["Radius"]              = "半径",
        ["RotationDegrees"]     = "水平旋转 (°)",
        ["DoubleSided"]         = "双面",
        ["Bidirectional"]       = "双向",
        ["Area"]                = "区域类型",
        ["Flags"]               = "标记",
        ["UserId"]              = "用户 ID",
        ["TraversalProfile"]    = "通行代价",
        ["InstanceId"]          = "实例 ID (十六进制)",
        ["InstanceIndex"]       = "实例索引",
        ["Count"]               = "数量",
        ["Offset"]              = "重复间距",
        ["Material"]            = "材质 (十六进制)",
        ["ForceSetPrimFlags"]   = "强制设置",
        ["ForceClearPrimFlags"] = "强制清除",
        ["PartIndex"]           = "部件索引",
        ["VertexIndex"]         = "顶点索引",
        ["PrimitiveIndex"]      = "三角形索引",
        ["Position"]            = "局部坐标",
        ["V1"]                  = "第一顶点",
        ["V2"]                  = "第二顶点",
        ["V3"]                  = "第三顶点",
        ["WorldTransform"]      = "世界变换",
        ["Aabb"]                = "轴对齐盒",
        ["Cylinder"]            = "圆柱",
        ["OrientedCylinder"]    = "定向圆柱",
        ["OrientedBox"]         = "旋转盒",
        ["Sphere"]              = "球体",
        ["Wall"]                = "墙面",
        ["Ramp"]                = "斜坡",
        ["WalkableFloor"]       = "可行走地板",
        ["RemoveInstances"]     = "范围移除",
        ["SetInstanceFlags"]    = "范围标记",
        ["Points"]              = "传送连接",
        ["ClientPath"]          = "客户端路径",
        ["Shortcut"]            = "移动捷径",
        ["ClearInstances"]      = "清空实例",
        ["RemoveInstance"]      = "移除实例",
        ["Insert"]              = "插入实例",
        ["Transform"]           = "变换实例",
        ["SetFlags"]            = "实例标记",
        ["Vertex"]              = "顶点",
        ["PrimitiveFlags"]      = "三角形标记",
        ["PrimitiveEdit"]       = "编辑三角形",
        ["ForceWalkable"]       = "强制可走",
        ["ForceUnwalkable"]     = "禁止通行",
        ["FlyThrough"]          = "允许飞越",
        ["Unlandable"]          = "禁止降落",
        ["Fishable"]            = "允许垂钓",
        ["VolumeOnly"]          = "仅飞行体积",
        ["Ignore"]              = "忽略",
        ["Ground"]              = "地面",
        ["GeneratedDropDown"]   = "自动下落",
        ["GeneratedUpwardJump"] = "自动向上跳",
        ["ManualOffMesh"]       = "手动离网",
        ["Teleport"]            = "传送",
        ["Unreachable"]         = "不可达",
        ["None"]                = "无",
        ["Null"]                = "无效"
    };

    private readonly Dictionary<FieldInfo, string> hexInputs = [];

    public static string Label(object value)
    {
        var name = value.ToString()!;
        return Labels.GetValueOrDefault(name, name);
    }

    public void Draw(DraftDocument document, object target, WorldEditor world, string filter = "")
    {
        var type = target.GetType();
        if (!Fields.TryGetValue(type, out var fields))
            Fields[type] = fields = type.GetFields(BindingFlags.Instance | BindingFlags.Public);

        ImGui.PushID(type.Name);

        foreach (var field in fields)
        {
            if (!Visible(target, field.Name))
                continue;

            if (target is DraftSceneColliderInsertion { Kind: Shape.WalkableFloor or Shape.Wall or Shape.OrientedBox or Shape.Ramp } orientedShape)
            {
                if (field.Name == "Max")
                    continue;

                if (field.Name == "Min")
                {
                    DrawOrientedBounds(document, orientedShape, world, filter);
                    continue;
                }
            }

            var name = field.Name.EndsWith("Override", StringComparison.Ordinal) ?
                           field.Name[..^8] :
                           field.Name;
            var title = Label(name);
            if (!title.Contains(filter, StringComparison.OrdinalIgnoreCase) &&
                !name.Contains(filter, StringComparison.OrdinalIgnoreCase))
                continue;

            ImGui.PushID(field.Name);
            var value    = field.GetValue(target);
            var nullable = Nullable.GetUnderlyingType(field.FieldType);

            if (value is bool boolVal && nullable == null)
            {
                if (NavexTheme.DrawToggle("##bool_toggle", title, ref boolVal))
                {
                    if (!ImGui.IsAnyItemActive())
                        document.EndGesture();
                    document.Edit(field);
                    field.SetValue(target, boolVal);
                }

                if (ImGui.IsItemHovered())
                    ImGui.SetTooltip(field.Name);

                ImGui.PopID();
                continue;
            }

            if (nullable != null)
            {
                var enabled = value != null;

                if (ImGui.Checkbox("##override", ref enabled))
                {
                    document.Edit();
                    value = enabled && nullable == typeof(NavmeshLinkTraversalProfile) ?
                                new NavmeshLinkTraversalProfile(1, 0) :
                                null;
                    field.SetValue(target, value);
                }

                ImGui.SameLine();
            }

            ImGui.AlignTextToFramePadding();
            ImGui.TextUnformatted(title);
            if (ImGui.IsItemHovered())
                ImGui.SetTooltip(field.Name);

            switch (value)
            {
                case null:
                    ImGui.SameLine();
                    ImGui.TextDisabled("自动");
                    ImGui.PopID();
                    continue;
                case bool:
                    ImGui.SameLine();
                    break;
            }

            if (value is Vector3 &&
                name is "Start" or "End" or "Min" or "Max")
            {
                ImGui.SameLine();

                if (ImGui.SmallButton("拾取"))
                {
                    world.Pick
                    (
                        title,
                        point =>
                        {
                            document.Edit();
                            field.SetValue(target, point);
                        }
                    );
                }

                ImGui.SameLine();

                if (ImGui.SmallButton("当前位置"))
                {
                    document.Edit();
                    value = worldState.ReferencePosition;
                    field.SetValue(target, value);
                }
            }

            ImGui.PushItemWidth(-1);
            var next = EditValue(field, value);
            ImGui.PopItemWidth();

            if (!Equals(next, value))
            {
                if (!ImGui.IsAnyItemActive())
                    document.EndGesture();
                document.Edit(field);
                field.SetValue(target, next);
            }

            ImGui.PopID();
        }

        ImGui.PopID();
    }

    private void DrawOrientedBounds
    (
        DraftDocument               document,
        DraftSceneColliderInsertion shape,
        WorldEditor                 world,
        string                      filter
    )
    {
        var boundsMin = Vector3.Min(shape.Min, shape.Max);
        var boundsMax = Vector3.Max(shape.Min, shape.Max);
        var center    = (boundsMin + boundsMax) * 0.5f;
        var size      = boundsMax - boundsMin;

        bool MatchesFilter(string title, string[] tokens) =>
            string.IsNullOrEmpty(filter)                               ||
            title.Contains(filter, StringComparison.OrdinalIgnoreCase) ||
            tokens.Any(t => t.Contains(filter, StringComparison.OrdinalIgnoreCase));

        void ApplyCenterAndSize(Vector3 nextCenter, Vector3 nextSize)
        {
            var clamped = shape.Kind switch
            {
                Shape.WalkableFloor => new Vector3(Math.Max(nextSize.X, 0.1f), 0f, Math.Max(nextSize.Z, 0.1f)),
                Shape.Wall          => new Vector3(Math.Max(nextSize.X, 0.01f), Math.Max(nextSize.Y, 0.01f), 0f),
                _                   => Vector3.Max(nextSize, new Vector3(0.01f))
            };
            var half = clamped * 0.5f;
            shape.Min = nextCenter - half;
            shape.Max = nextCenter + half;
        }

        if (MatchesFilter("中心坐标", ["Center", "Min", "Max", "X", "Y", "Z"]))
        {
            ImGui.PushID("OrientedCenter");
            ImGui.AlignTextToFramePadding();
            ImGui.TextUnformatted("中心坐标");
            if (ImGui.IsItemHovered())
                ImGui.SetTooltip("Center (X, Y, Z)");

            ImGui.SameLine();
            if (ImGui.SmallButton("拾取"))
            {
                world.Pick
                (
                    "中心坐标",
                    point =>
                    {
                        var curMin  = Vector3.Min(shape.Min, shape.Max);
                        var curMax  = Vector3.Max(shape.Min, shape.Max);
                        var curSize = curMax - curMin;
                        document.Edit();
                        ApplyCenterAndSize(point, curSize);
                    }
                );
            }

            ImGui.SameLine();
            if (ImGui.SmallButton("当前位置"))
            {
                center = worldState.ReferencePosition;
                document.Edit();
                ApplyCenterAndSize(center, size);
            }

            ImGui.PushItemWidth(-1);
            if (ImGui.DragFloat3("##value", ref center, 0.05f) &&
                float.IsFinite(center.LengthSquared()))
            {
                if (!ImGui.IsAnyItemActive())
                    document.EndGesture();
                document.Edit((shape, "OrientedCenter"));
                ApplyCenterAndSize(center, size);
            }

            ImGui.PopItemWidth();
            ImGui.PopID();
        }

        switch (shape.Kind)
        {
            case Shape.WalkableFloor:
                if (MatchesFilter("尺寸 (长 X, 宽 Z)", ["Size", "Width", "Length", "Min", "Max", "XZ"]))
                {
                    ImGui.PushID("OrientedSizeXZ");
                    ImGui.AlignTextToFramePadding();
                    ImGui.TextUnformatted("尺寸 (长 X, 宽 Z)");
                    if (ImGui.IsItemHovered())
                        ImGui.SetTooltip("局部尺寸：X 为沿朝向长度，Z 为横向宽度");

                    var sizeXZ = new Vector2(Math.Max(size.X, 0.1f), Math.Max(size.Z, 0.1f));
                    ImGui.PushItemWidth(-1);
                    if (ImGui.DragFloat2("##value", ref sizeXZ, 0.05f, 0.1f, 10000f) &&
                        float.IsFinite(sizeXZ.LengthSquared()))
                    {
                        if (!ImGui.IsAnyItemActive())
                            document.EndGesture();
                        document.Edit((shape, "OrientedSize"));
                        ApplyCenterAndSize(center, new(sizeXZ.X, 0f, sizeXZ.Y));
                    }

                    ImGui.PopItemWidth();
                    ImGui.PopID();
                }

                break;
            case Shape.Wall:
                if (MatchesFilter("尺寸 (宽 X, 高 Y)", ["Size", "Width", "Height", "Min", "Max", "XY"]))
                {
                    ImGui.PushID("OrientedSizeXY");
                    ImGui.AlignTextToFramePadding();
                    ImGui.TextUnformatted("尺寸 (宽 X, 高 Y)");
                    if (ImGui.IsItemHovered())
                        ImGui.SetTooltip("局部尺寸：X 为墙宽，Y 为墙高");

                    var sizeXY = new Vector2(Math.Max(size.X, 0.01f), Math.Max(size.Y, 0.01f));
                    ImGui.PushItemWidth(-1);
                    if (ImGui.DragFloat2("##value", ref sizeXY, 0.05f, 0.01f, 10000f) &&
                        float.IsFinite(sizeXY.LengthSquared()))
                    {
                        if (!ImGui.IsAnyItemActive())
                            document.EndGesture();
                        document.Edit((shape, "OrientedSize"));
                        ApplyCenterAndSize(center, new(sizeXY.X, sizeXY.Y, 0f));
                    }

                    ImGui.PopItemWidth();
                    ImGui.PopID();
                }

                break;
            default:
                if (MatchesFilter("尺寸 (长 X, 高 Y, 宽 Z)", ["Size", "Width", "Height", "Length", "Min", "Max", "XYZ"]))
                {
                    ImGui.PushID("OrientedSizeXYZ");
                    ImGui.AlignTextToFramePadding();
                    ImGui.TextUnformatted("尺寸 (长 X, 高 Y, 宽 Z)");
                    if (ImGui.IsItemHovered())
                        ImGui.SetTooltip("局部尺寸：X 为沿朝向长度，Y 为高度，Z 为横向宽度");

                    var sizeXYZ = Vector3.Max(size, new Vector3(0.01f));
                    ImGui.PushItemWidth(-1);
                    if (ImGui.DragFloat3("##value", ref sizeXYZ, 0.05f, 0.01f, 10000f) &&
                        float.IsFinite(sizeXYZ.LengthSquared()))
                    {
                        if (!ImGui.IsAnyItemActive())
                            document.EndGesture();
                        document.Edit((shape, "OrientedSize"));
                        ApplyCenterAndSize(center, sizeXYZ);
                    }

                    ImGui.PopItemWidth();
                    ImGui.PopID();
                }

                break;
        }
    }

    private object EditValue(FieldInfo field, object value)
    {
        const string CONTROL = "##value";

        switch (value)
        {
            case bool toggle:
                if (NavexTheme.DrawToggle(CONTROL, toggle ? "启用" : "停用", ref toggle))
                    return toggle;
                break;
            case int number:
                if (ImGui.InputInt(CONTROL, ref number))
                    return number;
                break;
            case ulong bits:
                if (!hexInputs.TryGetValue(field, out var hex))
                    hex = bits.ToString("X", CultureInfo.InvariantCulture);
                var changed = ImGui.InputText(CONTROL, ref hex);
                if (ImGui.IsItemActive())
                    hexInputs[field] = hex;
                else
                    hexInputs.Remove(field);

                if (changed &&
                    ulong.TryParse(hex, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out var parsed))
                    return parsed;
                break;
            case float scalar:
                var speed = field.Name == "RotationDegrees" ? 0.5f : 0.01f;
                if (ImGui.DragFloat(CONTROL, ref scalar, speed) &&
                    float.IsFinite(scalar))
                    return scalar;
                break;
            case Vector3 point:
                if (ImGui.DragFloat3(CONTROL, ref point, 0.05f) &&
                    float.IsFinite(point.LengthSquared()))
                    return point;
                break;
            case string text:
                if (ImGui.InputText(CONTROL, ref text))
                    return text;
                break;
            case DraftMatrix4x3 matrix:
                var position = matrix.Translation;
                var scale    = matrix.GetScale();
                ImGui.TextDisabled("平移");
                var moved = ImGui.DragFloat3("##position", ref position, 0.05f);
                ImGui.TextDisabled("缩放");
                var scaled = ImGui.DragFloat3("##scale", ref scale, 0.01f);
                if (moved ||
                    scaled)
                    matrix.SetTranslationScale(position, scale);

                if (ImGui.TreeNode("基向量"))
                {
                    ImGui.DragFloat3("##row0", ref matrix.Row0, 0.01f);
                    ImGui.DragFloat3("##row1", ref matrix.Row1, 0.01f);
                    ImGui.DragFloat3("##row2", ref matrix.Row2, 0.01f);
                    ImGui.TreePop();
                }

                return matrix;
            case NavmeshLinkTraversalProfile(var distance, var penalty):
                ImGui.DragFloat("##distance", ref distance, 0.01f, 0, 100000, "距离倍率 %.3f");
                ImGui.DragFloat("##penalty",  ref penalty,  0.01f, 0, 100000, "固定代价 %.3f");
                return new NavmeshLinkTraversalProfile(distance, penalty);
            case Enum choice:
                var type  = choice.GetType();
                var flags = type.IsDefined(typeof(FlagsAttribute), false);
                var summary = flags ?
                                  string.Join("、", choice.ToString().Split(", ").Select(Label)) :
                                  Label(choice);
                if (!ImGui.BeginCombo(CONTROL, summary))
                    break;

                if (!Choices.TryGetValue(type, out var choices))
                    Choices[type] = choices = [.. Enum.GetValues(type).Cast<object>()];

                foreach (var option in choices)
                {
                    if (!flags)
                    {
                        if (ImGui.Selectable(Label(option), choice.Equals(option)))
                            value = option;
                        continue;
                    }

                    var mask = Convert.ToUInt64(option);
                    if (!BitOperations.IsPow2(mask))
                        continue;

                    var raw      = Convert.ToUInt64(value);
                    var selected = (raw & mask) != 0;
                    if (ImGui.Checkbox(Label(option), ref selected))
                        value = Enum.ToObject(type, raw ^ mask);
                }

                ImGui.EndCombo();
                break;
        }

        return value;
    }

    private static bool Visible(object target, string name) => target switch
    {
        DraftSceneColliderInsertion shape => name switch
        {
            "Min" or "Max"                               => shape.Kind != Shape.OrientedCylinder,
            "Start" or "End" or "Radius"                 => shape.Kind == Shape.OrientedCylinder,
            "DoubleSided"                                => shape.Kind == Shape.Wall,
            "RotationDegrees"                            => shape.Kind is Shape.Ramp or Shape.Wall or Shape.OrientedBox or Shape.WalkableFloor,
            "MeshKeyContains"                            => shape.Kind is Shape.RemoveInstances or Shape.SetInstanceFlags,
            "ForceSetPrimFlags" or "ForceClearPrimFlags" => shape.Kind != Shape.RemoveInstances,
            _                                            => true
        },
        DraftSceneInstancePatch patch => name switch
        {
            "InstanceId" or "InstanceIndex"              => patch.Kind is not (DraftSceneInstancePatchKind.ClearInstances or DraftSceneInstancePatchKind.Insert),
            "WorldTransform"                             => patch.Kind is DraftSceneInstancePatchKind.Transform or DraftSceneInstancePatchKind.Insert,
            "Material" or "Count" or "Offset"            => patch.Kind == DraftSceneInstancePatchKind.Insert,
            "ForceSetPrimFlags" or "ForceClearPrimFlags" => patch.Kind is DraftSceneInstancePatchKind.SetFlags or DraftSceneInstancePatchKind.Insert,
            _                                            => true
        },
        DraftScenePartPatch patch => name switch
        {
            "Position" or "VertexIndex"                  => patch.Kind == DraftScenePartPatchKind.Vertex,
            "Flags" or "PrimitiveIndex"                  => patch.Kind != DraftScenePartPatchKind.Vertex,
            "V1" or "V2" or "V3" or "Material"           => patch.Kind == DraftScenePartPatchKind.PrimitiveEdit,
            "ForceSetPrimFlags" or "ForceClearPrimFlags" => false,
            _                                            => true
        },
        _ => true
    };
}
