namespace Navex.Core.Build;

public readonly record struct GeometryHash128
(
    ulong Lo,
    ulong Hi
) : IComparable<GeometryHash128>
{
    public static readonly GeometryHash128 Zero = new(0UL, 0UL);

    public bool IsZero =>
        Lo == 0UL &&
        Hi == 0UL;

    public int CompareTo
    (
        GeometryHash128 other
    )
    {
        var cmp = Hi.CompareTo(other.Hi);
        return cmp != 0 ?
                   cmp :
                   Lo.CompareTo(other.Lo);
    }

    public void Write
    (
        BinaryWriter writer
    )
    {
        writer.Write(Lo);
        writer.Write(Hi);
    }

    public static GeometryHash128 Read
    (
        BinaryReader reader
    ) =>
        new(reader.ReadUInt64(), reader.ReadUInt64());

    public override string ToString() =>
        $"{Hi:X16}{Lo:X16}";
}
