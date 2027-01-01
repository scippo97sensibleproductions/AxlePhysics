using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Reflection.Metadata;
using System.Reflection.Metadata.Ecma335;
using System.Reflection.PortableExecutable;
namespace AxlePhysics.CodeGen;

/// <summary>Takes the first letter off the names of physics messages that take one of our types, in a compiled assembly: OnCollisionEnter becomes nCollisionEnter.</summary>
/// <remarks>Unity checks methods with its own message names and reports an error when the parameter is not its own type. ScriptMessage finds both names.
/// A name is a position in a list of texts, so moving that position one letter on is enough: nothing else in the file changes, and its debug information stays valid.</remarks>
internal static class MessageNames
{
    private const string OurNamespace = "AxlePhysics.Unity";
    private static readonly Dictionary<string, string> ParameterOf = new()
    {
        ["OnCollisionEnter"] = "Collision", ["OnCollisionStay"] = "Collision", ["OnCollisionExit"] = "Collision",
        ["OnTriggerEnter"] = "Collider", ["OnTriggerStay"] = "Collider", ["OnTriggerExit"] = "Collider",
        ["OnControllerColliderHit"] = "ControllerColliderHit",
    };

    /// <summary>The changed copy, or null when the assembly has no such method.</summary>
    public static byte[] Rename(byte[] assembly)
    {
        using var pe = new PEReader(ImmutableArray.Create(assembly));
        MetadataReader reader = pe.GetMetadataReader();
        int start = pe.PEHeaders.MetadataStartOffset, name = reader.GetHeapSize(HeapIndex.String) > ushort.MaxValue ? 4 : 2, blob = reader.GetHeapSize(HeapIndex.Blob) > ushort.MaxValue ? 4 : 2;
        byte[] changed = null;
        // A method row is: code address (4), two flags (2 + 2), name, ... A reference row is: type, name, signature.
        foreach (MethodDefinitionHandle h in reader.MethodDefinitions)
        {
            MethodDefinition m = reader.GetMethodDefinition(h);
            if (IsMessage(reader, m.Name, m.Signature)) Move(TableIndex.MethodDef, MetadataTokens.GetRowNumber(h), 8, m.Name);
        }
        int inReference = reader.GetTableRowSize(TableIndex.MemberRef) - blob - name;
        foreach (MemberReferenceHandle h in reader.MemberReferences)
        {
            MemberReference m = reader.GetMemberReference(h);
            if (IsMessage(reader, m.Name, m.Signature)) Move(TableIndex.MemberRef, MetadataTokens.GetRowNumber(h), inReference, m.Name);
        }
        return changed;

        void Move(TableIndex table, int row, int column, StringHandle text)
        {
            changed ??= (byte[])assembly.Clone();
            Span<byte> at = changed.AsSpan(start + reader.GetTableMetadataOffset(table) + (row - 1) * reader.GetTableRowSize(table) + column, name);
            int next = reader.GetHeapOffset(text) + 1;
            if (name == 4) BitConverter.TryWriteBytes(at, next); else BitConverter.TryWriteBytes(at, (ushort)next);
        }
    }

    private static bool IsMessage(MetadataReader reader, StringHandle name, BlobHandle signature)
    {
        if (!ParameterOf.TryGetValue(reader.GetString(name), out string parameter)) return false;
        BlobReader s = reader.GetBlobReader(signature);
        if (s.ReadByte() != (byte)SignatureAttributes.Instance || s.ReadCompressedInteger() != 1) return false;
        if (s.ReadSignatureTypeCode() is SignatureTypeCode.TypeHandle) s.ReadTypeHandle(); // IEnumerator; void has no more bytes
        if (s.ReadSignatureTypeCode() is not SignatureTypeCode.TypeHandle) return false;
        EntityHandle type = s.ReadTypeHandle();
        if (type.Kind != HandleKind.TypeReference) return false;
        TypeReference t = reader.GetTypeReference((TypeReferenceHandle)type);
        return reader.StringComparer.Equals(t.Name, parameter) && reader.StringComparer.Equals(t.Namespace, OurNamespace);
    }
}
