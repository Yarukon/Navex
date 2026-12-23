using System.Buffers;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Navex.Core.Build;
using Navex.Core.Data;
using Navex.Core.Data.Flight;
using ZstdSharp;

namespace Navex.Core.Codec;

public sealed class FlightNavCodec : IFlightNavCodec
{
    public const uint MAGIC = 0x4658564Eu;

    public const uint FOOTER_MAGIC = 0x4646584Eu;

    public const int FORMAT_VERSION = 4;

    private const int TRAILER_BYTES = sizeof(long) + sizeof(uint);

    private const int ZSTD_COMPRESSION_LEVEL = 2;

    private const int CHUNK_RAW_BYTES = 512 * 1024;

    private const int CHUNK_ENTRY_BYTES = sizeof(long) + sizeof(int) + sizeof(int) + sizeof(int) + sizeof(int);

    private const int TARGET_L0_CELLS        = 0;
    private const int TARGET_L1_CELLS        = 1;
    private const int TARGET_L2_BITS         = 2;
    private const int TARGET_NODES           = 3;
    private const int TARGET_PORTALS         = 4;
    private const int TARGET_L0_NODE_INDEX   = 5;
    private const int TARGET_L1_NODE_INDEX   = 6;
    private const int TARGET_L2_SPLIT_RANGES = 7;
    private const int TARGET_L2_SPLIT_SEEDS  = 8;

    private readonly record struct SliceSpec
    (
        int TargetArray,
        int TargetByteOffset,
        int Length
    );

    private readonly record struct CompressedChunk
    (
        byte[] Data,
        int    CompressedBytes,
        int    UncompressedBytes,
        int    TargetArray,
        int    TargetByteOffset
    );

    private readonly record struct ChunkEntry
    (
        long Offset,
        int  CompressedBytes,
        int  UncompressedBytes,
        int  TargetArray,
        int  TargetByteOffset
    );

    public void Write
    (
        BinaryWriter  writer,
        FlightNavData data
    )
    {
        ArgumentNullException.ThrowIfNull(writer);
        ArgumentNullException.ThrowIfNull(data);
        EnsureLittleEndian();

        var volume = data.Volume;
        var graph  = data.Graph;
        var specs  = new List<SliceSpec>();

        AddSliceSpecs(specs, TARGET_L0_CELLS,        volume.L0Cells.Length      * sizeof(int));
        AddSliceSpecs(specs, TARGET_L1_CELLS,        volume.L1Cells.Length      * sizeof(int));
        AddSliceSpecs(specs, TARGET_L2_BITS,         volume.L2Bits.Length       * sizeof(ulong));
        AddSliceSpecs(specs, TARGET_NODES,           graph.Nodes.Length         * Unsafe.SizeOf<FlightNode>());
        AddSliceSpecs(specs, TARGET_PORTALS,         graph.Portals.Length       * Unsafe.SizeOf<FlightPortal>());
        AddSliceSpecs(specs, TARGET_L0_NODE_INDEX,   graph.L0NodeLookup.Length  * sizeof(int));
        AddSliceSpecs(specs, TARGET_L1_NODE_INDEX,   graph.L1NodeLookup.Length  * sizeof(int));
        AddSliceSpecs(specs, TARGET_L2_SPLIT_RANGES, graph.L2SplitRanges.Length * Unsafe.SizeOf<FlightGraph.SplitRange>());
        AddSliceSpecs(specs, TARGET_L2_SPLIT_SEEDS,  graph.L2SplitSeeds.Length  * Unsafe.SizeOf<FlightGraph.SplitSeed>());

        var chunks      = new CompressedChunk[specs.Count];
        var concurrency = Math.Clamp(Environment.ProcessorCount, 1, 8);

        if (specs.Count > 0)
        {
            Parallel.For
            (
                0,
                specs.Count,
                new ParallelOptions
                {
                    MaxDegreeOfParallelism = concurrency
                },
                () => new Compressor(ZSTD_COMPRESSION_LEVEL),
                (i, _, compressor) =>
                {
                    var spec       = specs[i];
                    var source     = GetSourceBytes(volume, graph, spec.TargetArray).Slice(spec.TargetByteOffset, spec.Length);
                    var compressed = CompressChunk(compressor, source);
                    chunks[i] = new(compressed, compressed.Length, spec.Length, spec.TargetArray, spec.TargetByteOffset);
                    return compressor;
                },
                compressor => compressor.Dispose()
            );
        }

        writer.Write(MAGIC);
        writer.Write(FORMAT_VERSION);
        writer.Write(data.Metadata.CacheKey);
        writer.Write(data.Metadata.CustomizationVersion);
        writer.Write(data.Metadata.BuildSignature);

        writer.Write(volume.BoundsMin.X);
        writer.Write(volume.BoundsMin.Y);
        writer.Write(volume.BoundsMin.Z);
        writer.Write(volume.LeafCellSize);
        writer.Write(volume.LeafCellHeight);
        writer.Write(volume.L0CountX);
        writer.Write(volume.L0CountY);
        writer.Write(volume.L0CountZ);
        writer.Write(graph.ComponentCount);

        writer.Write(volume.L0Cells.Length);
        writer.Write(volume.L1Cells.Length);
        writer.Write(volume.L2Bits.Length);
        writer.Write(graph.Nodes.Length);
        writer.Write(graph.Portals.Length);
        writer.Write(graph.L0NodeLookup.Length);
        writer.Write(graph.L1NodeLookup.Length);
        writer.Write(graph.L2SplitRanges.Length);
        writer.Write(graph.L2SplitSeeds.Length);
        writer.Write(chunks.Length);

        var payloadCursor = writer.BaseStream.Position + ((long)chunks.Length * CHUNK_ENTRY_BYTES);

        foreach (var chunk in chunks)
        {
            writer.Write(payloadCursor);
            writer.Write(chunk.CompressedBytes);
            writer.Write(chunk.UncompressedBytes);
            writer.Write(chunk.TargetArray);
            writer.Write(chunk.TargetByteOffset);
            payloadCursor += chunk.CompressedBytes;
        }

        foreach (var chunk in chunks)
            writer.BaseStream.Write(chunk.Data, 0, chunk.CompressedBytes);

        if (data.Fingerprint != null)
            WriteFooter(writer, data.Fingerprint);
    }

    public static bool IsSupportedFormatVersion
    (
        int formatVersion
    ) =>
        formatVersion is >= 3 and <= FORMAT_VERSION;

    public NavCodecReadResult<FlightNavData>? TryRead
    (
        BinaryReader      reader,
        int               expectedCustomizationVersion,
        string            expectedBuildSignature,
        CancellationToken cancel = default
    ) =>
        TryReadCore(reader, expectedCustomizationVersion, expectedBuildSignature, true, cancel);

    public NavCodecReadResult<FlightNavData>? TryReadWithoutVersionCheck
    (
        BinaryReader      reader,
        CancellationToken cancel = default
    ) =>
        TryReadCore(reader, 0, string.Empty, false, cancel);

    public static FlightSceneFingerprint? TryReadFingerprint
    (
        Stream stream,
        int    expectedCustomizationVersion,
        string expectedBuildSignature
    )
    {
        ArgumentNullException.ThrowIfNull(stream);
        EnsureLittleEndian();

        if (!stream.CanSeek || stream.Length < sizeof(uint) + sizeof(int))
            return null;

        stream.Position = 0;
        using var reader = new BinaryReader(stream, System.Text.Encoding.UTF8, true);

        var magic         = reader.ReadUInt32();
        var formatVersion = reader.ReadInt32();

        if (magic != MAGIC || formatVersion != FORMAT_VERSION)
            return null;

        _ = reader.ReadString();
        var customizationVersion = reader.ReadInt32();
        var buildSignature       = reader.ReadString();

        if (customizationVersion != expectedCustomizationVersion ||
            !string.Equals(buildSignature, expectedBuildSignature, StringComparison.Ordinal))
            return null;

        return TryReadFooter(stream, reader);
    }

    public static (FlightVolume Volume, FlightSceneFingerprint Fingerprint)? TryReadVolumeForReuse
    (
        Stream            stream,
        int               expectedCustomizationVersion,
        string            expectedBuildSignature,
        CancellationToken cancel = default
    )
    {
        ArgumentNullException.ThrowIfNull(stream);
        EnsureLittleEndian();

        if (!stream.CanSeek || stream.Length < sizeof(uint) + sizeof(int) + TRAILER_BYTES)
            return null;

        stream.Position = 0;
        using var reader = new BinaryReader(stream, System.Text.Encoding.UTF8, true);

        var magic         = reader.ReadUInt32();
        var formatVersion = reader.ReadInt32();

        if (magic != MAGIC || formatVersion != FORMAT_VERSION)
            return null;

        _ = reader.ReadString();
        var customizationVersion = reader.ReadInt32();
        var buildSignature       = reader.ReadString();

        if (customizationVersion != expectedCustomizationVersion ||
            !string.Equals(buildSignature, expectedBuildSignature, StringComparison.Ordinal))
            return null;

        var boundsMin      = new Vector3(reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle());
        var leafCellSize   = reader.ReadSingle();
        var leafCellHeight = reader.ReadSingle();
        var l0CountX       = reader.ReadInt32();
        var l0CountY       = reader.ReadInt32();
        var l0CountZ       = reader.ReadInt32();
        _ = reader.ReadInt32();

        var l0Len = reader.ReadInt32();
        var l1Len = reader.ReadInt32();
        var l2Len = reader.ReadInt32();
        _ = reader.ReadInt32();
        _ = reader.ReadInt32();
        _ = reader.ReadInt32();
        _ = reader.ReadInt32();
        _ = reader.ReadInt32();
        _ = reader.ReadInt32();
        var chunkCount = reader.ReadInt32();

        if (l0CountX <= 0 || l0CountY <= 0 || l0CountZ <= 0 || chunkCount < 0)
            return null;

        var volumeEntries = new List<ChunkEntry>();

        for (var i = 0; i < chunkCount; ++i)
        {
            var entry = new ChunkEntry
            (
                reader.ReadInt64(),
                reader.ReadInt32(),
                reader.ReadInt32(),
                reader.ReadInt32(),
                reader.ReadInt32()
            );

            if (entry.TargetArray is TARGET_L0_CELLS or TARGET_L1_CELLS or TARGET_L2_BITS)
                volumeEntries.Add(entry);
        }

        var fingerprint = TryReadFooter(stream, reader);

        if (fingerprint == null ||
            fingerprint.L0CountX != l0CountX ||
            fingerprint.L0CountY != l0CountY ||
            fingerprint.L0CountZ != l0CountZ)
            return null;

        var l0Cells = l0Len > 0 ?
                          GC.AllocateUninitializedArray<int>(l0Len) :
                          [];
        var l1Cells = l1Len > 0 ?
                          GC.AllocateUninitializedArray<int>(l1Len) :
                          [];
        var l2Bits = l2Len > 0 ?
                         GC.AllocateUninitializedArray<ulong>(l2Len) :
                         [];

        if (volumeEntries.Count > 0)
        {
            var blockStart = volumeEntries[0].Offset;
            var blockEnd   = volumeEntries[0].Offset + volumeEntries[0].CompressedBytes;

            for (var i = 1; i < volumeEntries.Count; ++i)
            {
                blockStart = Math.Min(blockStart, volumeEntries[i].Offset);
                blockEnd   = Math.Max(blockEnd,   volumeEntries[i].Offset + volumeEntries[i].CompressedBytes);
            }

            var blockLength    = checked((int)(blockEnd - blockStart));
            var compressedPool = ArrayPool<byte>.Shared.Rent(blockLength);

            try
            {
                stream.Position = blockStart;
                stream.ReadExactly(compressedPool.AsSpan(0, blockLength));

                var concurrency = Math.Clamp(Environment.ProcessorCount / 2, 1, 4);

                Parallel.For
                (
                    0,
                    volumeEntries.Count,
                    new ParallelOptions
                    {
                        MaxDegreeOfParallelism = concurrency,
                        CancellationToken      = cancel
                    },
                    () => new Decompressor(),
                    (i, _, decompressor) =>
                    {
                        var entry       = volumeEntries[i];
                        var localOffset = checked((int)(entry.Offset - blockStart));
                        var src         = compressedPool.AsSpan(localOffset, entry.CompressedBytes);
                        var dst = entry.TargetArray switch
                        {
                            TARGET_L0_CELLS => MemoryMarshal.AsBytes(l0Cells.AsSpan()),
                            TARGET_L1_CELLS => MemoryMarshal.AsBytes(l1Cells.AsSpan()),
                            TARGET_L2_BITS  => MemoryMarshal.AsBytes(l2Bits.AsSpan()),
                            _               => throw new ArgumentOutOfRangeException(nameof(entry.TargetArray))
                        };
                        DecompressChunk(decompressor, src, dst.Slice(entry.TargetByteOffset, entry.UncompressedBytes));
                        return decompressor;
                    },
                    decompressor => decompressor.Dispose()
                );
            }
            finally
            {
                ArrayPool<byte>.Shared.Return(compressedPool);
            }
        }

        var volume = new FlightVolume(boundsMin, leafCellSize, leafCellHeight, l0CountX, l0CountY, l0CountZ, l0Cells, l1Cells, l2Bits);
        return (volume, fingerprint);
    }

    private NavCodecReadResult<FlightNavData>? TryReadCore
    (
        BinaryReader      reader,
        int               expectedCustomizationVersion,
        string            expectedBuildSignature,
        bool              validateVersion,
        CancellationToken cancel
    )
    {
        ArgumentNullException.ThrowIfNull(reader);
        EnsureLittleEndian();

        var startTimestamp = Stopwatch.GetTimestamp();

        if (reader.BaseStream.Length - reader.BaseStream.Position < sizeof(uint) + sizeof(int))
            return null;

        var magic         = reader.ReadUInt32();
        var formatVersion = reader.ReadInt32();

        if (magic != MAGIC || !IsSupportedFormatVersion(formatVersion))
            return null;

        var cacheKey             = reader.ReadString();
        var customizationVersion = reader.ReadInt32();
        var buildSignature       = reader.ReadString();

        if (validateVersion &&
            (customizationVersion != expectedCustomizationVersion ||
             !string.Equals(buildSignature, expectedBuildSignature, StringComparison.Ordinal)))
            return null;

        var boundsMin      = new Vector3(reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle());
        var leafCellSize   = reader.ReadSingle();
        var leafCellHeight = reader.ReadSingle();
        var l0CountX       = reader.ReadInt32();
        var l0CountY       = reader.ReadInt32();
        var l0CountZ       = reader.ReadInt32();
        var componentCount = reader.ReadInt32();

        var l0Len           = reader.ReadInt32();
        var l1Len           = reader.ReadInt32();
        var l2Len           = reader.ReadInt32();
        var nodeLen         = reader.ReadInt32();
        var portalLen       = reader.ReadInt32();
        var l0LookupLen     = reader.ReadInt32();
        var l1LookupLen     = reader.ReadInt32();
        var l2SplitRangeLen = reader.ReadInt32();
        var l2SplitSeedLen  = reader.ReadInt32();
        var chunkCount      = reader.ReadInt32();

        if (l0CountX   <= 0 ||
            l0CountY   <= 0 ||
            l0CountZ   <= 0 ||
            chunkCount < 0)
            return null;

        var entries         = new ChunkEntry[chunkCount];
        var compressedTotal = 0L;
        var rawTotal        = 0L;

        for (var i = 0; i < chunkCount; ++i)
        {
            var entry = new ChunkEntry
            (
                reader.ReadInt64(),
                reader.ReadInt32(),
                reader.ReadInt32(),
                reader.ReadInt32(),
                reader.ReadInt32()
            );
            entries[i]      =  entry;
            compressedTotal += entry.CompressedBytes;
            rawTotal        += entry.UncompressedBytes;
        }

        var l0Cells = l0Len > 0 ?
                          GC.AllocateUninitializedArray<int>(l0Len) :
                          [];
        var l1Cells = l1Len > 0 ?
                          GC.AllocateUninitializedArray<int>(l1Len) :
                          [];
        var l2Bits = l2Len > 0 ?
                         GC.AllocateUninitializedArray<ulong>(l2Len) :
                         [];
        var nodes = nodeLen > 0 ?
                        GC.AllocateUninitializedArray<FlightNode>(nodeLen) :
                        [];
        var portals = portalLen > 0 ?
                          GC.AllocateUninitializedArray<FlightPortal>(portalLen) :
                          [];
        var l0NodeLookup = l0LookupLen > 0 ?
                               GC.AllocateUninitializedArray<int>(l0LookupLen) :
                               [];
        var l1NodeLookup = l1LookupLen > 0 ?
                               GC.AllocateUninitializedArray<int>(l1LookupLen) :
                               [];
        var l2SplitRanges = l2SplitRangeLen > 0 ?
                                GC.AllocateUninitializedArray<FlightGraph.SplitRange>(l2SplitRangeLen) :
                                [];
        var l2SplitSeeds = l2SplitSeedLen > 0 ?
                               GC.AllocateUninitializedArray<FlightGraph.SplitSeed>(l2SplitSeedLen) :
                               [];

        if (chunkCount > 0)
        {
            var source         = reader.BaseStream;
            var blockStart     = entries[0].Offset;
            var blockLength    = checked((int)compressedTotal);
            var compressedPool = ArrayPool<byte>.Shared.Rent(blockLength);

            try
            {
                source.Position = blockStart;
                source.ReadExactly(compressedPool.AsSpan(0, blockLength));

                var concurrency = Math.Clamp(Environment.ProcessorCount / 2, 1, 4);

                Parallel.For
                (
                    0,
                    chunkCount,
                    new ParallelOptions
                    {
                        MaxDegreeOfParallelism = concurrency,
                        CancellationToken      = cancel
                    },
                    () => new Decompressor(),
                    (i, _, decompressor) =>
                    {
                        var entry       = entries[i];
                        var localOffset = checked((int)(entry.Offset - blockStart));
                        var src         = compressedPool.AsSpan(localOffset, entry.CompressedBytes);
                        var dst = GetTargetBytes
                        (
                            entry.TargetArray,
                            l0Cells,
                            l1Cells,
                            l2Bits,
                            nodes,
                            portals,
                            l0NodeLookup,
                            l1NodeLookup,
                            l2SplitRanges,
                            l2SplitSeeds
                        ).Slice(entry.TargetByteOffset, entry.UncompressedBytes);
                        DecompressChunk(decompressor, src, dst);
                        return decompressor;
                    },
                    decompressor => decompressor.Dispose()
                );
            }
            finally
            {
                ArrayPool<byte>.Shared.Return(compressedPool);
            }
        }

        FlightSceneFingerprint? fingerprint = null;

        if (formatVersion >= 4 && reader.BaseStream.CanSeek)
            fingerprint = TryReadFooter(reader.BaseStream, reader);

        var volume   = new FlightVolume(boundsMin, leafCellSize, leafCellHeight, l0CountX, l0CountY, l0CountZ, l0Cells, l1Cells, l2Bits);
        var graph    = new FlightGraph(nodes, portals, l0NodeLookup, l1NodeLookup, l2SplitRanges, l2SplitSeeds, componentCount);
        var metadata = new NavDataMetadata(cacheKey, formatVersion, customizationVersion, buildSignature);
        var flight = new FlightNavData(metadata, volume, graph)
        {
            Fingerprint = fingerprint
        };
        var duration = Stopwatch.GetElapsedTime(startTimestamp);
        return new(flight, compressedTotal, rawTotal, duration);
    }

    private static void WriteFooter
    (
        BinaryWriter           writer,
        FlightSceneFingerprint fingerprint
    )
    {
        var footerOffset = writer.BaseStream.Position;
        fingerprint.SceneHash.Write(writer);
        writer.Write(fingerprint.L0CountX);
        writer.Write(fingerprint.L0CountY);
        writer.Write(fingerprint.L0CountZ);
        writer.Write(fingerprint.ActiveRegions.Length);

        if (fingerprint.ActiveRegions.Length > 0)
        {
            using var compressor = new Compressor(ZSTD_COMPRESSION_LEVEL);
            var       rawBytes   = MemoryMarshal.AsBytes(fingerprint.ActiveRegions.AsSpan());
            var       compressed = CompressChunk(compressor, rawBytes);
            writer.Write(compressed.Length);
            writer.Write(rawBytes.Length);
            writer.BaseStream.Write(compressed, 0, compressed.Length);
        }

        writer.Write(footerOffset);
        writer.Write(FOOTER_MAGIC);
    }

    private static FlightSceneFingerprint? TryReadFooter
    (
        Stream       stream,
        BinaryReader reader
    )
    {
        var length = stream.Length;

        if (length < TRAILER_BYTES)
            return null;

        stream.Position = length - TRAILER_BYTES;
        var footerOffset = reader.ReadInt64();
        var footerMagic  = reader.ReadUInt32();

        if (footerMagic != FOOTER_MAGIC ||
            footerOffset <= 0 ||
            footerOffset >= length - TRAILER_BYTES)
            return null;

        stream.Position = footerOffset;
        var sceneHash    = GeometryHash128.Read(reader);
        var l0CountX     = reader.ReadInt32();
        var l0CountY     = reader.ReadInt32();
        var l0CountZ     = reader.ReadInt32();
        var activeCount  = reader.ReadInt32();

        if (l0CountX <= 0 || l0CountY <= 0 || l0CountZ <= 0 || activeCount < 0)
            return null;

        FlightRegionHash[] activeRegions;

        if (activeCount == 0)
            activeRegions = [];
        else
        {
            var compBytes = reader.ReadInt32();
            var rawBytes  = reader.ReadInt32();

            if (compBytes <= 0 ||
                rawBytes != activeCount * Unsafe.SizeOf<FlightRegionHash>() ||
                stream.Position + compBytes > length - TRAILER_BYTES)
                return null;

            using var decompressor = new Decompressor();
            var       compPool     = ArrayPool<byte>.Shared.Rent(compBytes);
            var       rawPool      = ArrayPool<byte>.Shared.Rent(rawBytes);

            try
            {
                stream.ReadExactly(compPool.AsSpan(0, compBytes));
                DecompressChunk(decompressor, compPool.AsSpan(0, compBytes), rawPool.AsSpan(0, rawBytes));
                activeRegions = GC.AllocateUninitializedArray<FlightRegionHash>(activeCount);
                rawPool.AsSpan(0, rawBytes).CopyTo(MemoryMarshal.AsBytes(activeRegions.AsSpan()));
            }
            finally
            {
                ArrayPool<byte>.Shared.Return(rawPool);
                ArrayPool<byte>.Shared.Return(compPool);
            }
        }

        return new(sceneHash, l0CountX, l0CountY, l0CountZ, activeRegions);
    }

    private static void AddSliceSpecs
    (
        List<SliceSpec> specs,
        int             targetArray,
        int             totalBytes
    )
    {
        var offset = 0;

        while (offset < totalBytes)
        {
            var length = Math.Min(CHUNK_RAW_BYTES, totalBytes - offset);
            specs.Add(new(targetArray, offset, length));
            offset += length;
        }
    }

    private static ReadOnlySpan<byte> GetSourceBytes
    (
        FlightVolume volume,
        FlightGraph  graph,
        int          targetArray
    ) =>
        targetArray switch
        {
            TARGET_L0_CELLS        => MemoryMarshal.AsBytes(volume.L0Cells.AsSpan()),
            TARGET_L1_CELLS        => MemoryMarshal.AsBytes(volume.L1Cells.AsSpan()),
            TARGET_L2_BITS         => MemoryMarshal.AsBytes(volume.L2Bits.AsSpan()),
            TARGET_NODES           => MemoryMarshal.AsBytes(graph.Nodes.AsSpan()),
            TARGET_PORTALS         => MemoryMarshal.AsBytes(graph.Portals.AsSpan()),
            TARGET_L0_NODE_INDEX   => MemoryMarshal.AsBytes(graph.L0NodeLookup.AsSpan()),
            TARGET_L1_NODE_INDEX   => MemoryMarshal.AsBytes(graph.L1NodeLookup.AsSpan()),
            TARGET_L2_SPLIT_RANGES => MemoryMarshal.AsBytes(graph.L2SplitRanges.AsSpan()),
            TARGET_L2_SPLIT_SEEDS  => MemoryMarshal.AsBytes(graph.L2SplitSeeds.AsSpan()),
            _                      => throw new ArgumentOutOfRangeException(nameof(targetArray))
        };

    private static Span<byte> GetTargetBytes
    (
        int                      targetArray,
        int[]                    l0Cells,
        int[]                    l1Cells,
        ulong[]                  l2Bits,
        FlightNode[]             nodes,
        FlightPortal[]           portals,
        int[]                    l0NodeLookup,
        int[]                    l1NodeLookup,
        FlightGraph.SplitRange[] l2SplitRanges,
        FlightGraph.SplitSeed[]  l2SplitSeeds
    ) =>
        targetArray switch
        {
            TARGET_L0_CELLS        => MemoryMarshal.AsBytes(l0Cells.AsSpan()),
            TARGET_L1_CELLS        => MemoryMarshal.AsBytes(l1Cells.AsSpan()),
            TARGET_L2_BITS         => MemoryMarshal.AsBytes(l2Bits.AsSpan()),
            TARGET_NODES           => MemoryMarshal.AsBytes(nodes.AsSpan()),
            TARGET_PORTALS         => MemoryMarshal.AsBytes(portals.AsSpan()),
            TARGET_L0_NODE_INDEX   => MemoryMarshal.AsBytes(l0NodeLookup.AsSpan()),
            TARGET_L1_NODE_INDEX   => MemoryMarshal.AsBytes(l1NodeLookup.AsSpan()),
            TARGET_L2_SPLIT_RANGES => MemoryMarshal.AsBytes(l2SplitRanges.AsSpan()),
            TARGET_L2_SPLIT_SEEDS  => MemoryMarshal.AsBytes(l2SplitSeeds.AsSpan()),
            _                      => throw new ArgumentOutOfRangeException(nameof(targetArray))
        };

    private static byte[] CompressChunk
    (
        Compressor         compressor,
        ReadOnlySpan<byte> input
    )
    {
        var maxBound = Compressor.GetCompressBound(input.Length);
        var rented   = ArrayPool<byte>.Shared.Rent(maxBound);

        try
        {
            var written = compressor.Wrap(input, rented);
            var result  = GC.AllocateUninitializedArray<byte>(written);
            Buffer.BlockCopy(rented, 0, result, 0, written);
            return result;
        }
        finally
        {
            ArrayPool<byte>.Shared.Return(rented);
        }
    }

    private static void DecompressChunk
    (
        Decompressor       decompressor,
        ReadOnlySpan<byte> compressed,
        Span<byte>         destination
    )
    {
        var written = decompressor.Unwrap(compressed, destination);

        if (written != destination.Length)
            throw new InvalidOperationException($"飞行缓存块解压字节数不匹配: 期望 {destination.Length}, 实际 {written}");
    }

    private static void EnsureLittleEndian()
    {
        if (!BitConverter.IsLittleEndian)
            throw new PlatformNotSupportedException("缓存格式仅支持小端架构");
    }
}
