using System; using System.Collections.Generic; using System.IO;
using System.Linq; using System.Reflection; using System.Runtime.Loader; using System.Text;
using AxlePhysics.CodeGen; using Microsoft.CodeAnalysis; using Microsoft.CodeAnalysis.CSharp; using Microsoft.CodeAnalysis.Emit; using Xunit;
namespace AxlePhysics.Tests;

/// <summary>MessageNames.Rename takes the first letter off physics message names in a compiled assembly.</summary>
public sealed class MessageNamesTests
{
    const BindingFlags All = BindingFlags.Instance | BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly;
    static readonly MetadataReference[] Trusted = ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")).Split(Path.PathSeparator)
        .Select(p => (MetadataReference)MetadataReference.CreateFromFile(p)).ToArray();
    static readonly (string Name, string Param)[] Messages =
    {
        ("OnCollisionEnter", "Collision"), ("OnCollisionStay", "Collision"), ("OnCollisionExit", "Collision"),
        ("OnTriggerEnter", "Collider"), ("OnTriggerStay", "Collider"), ("OnTriggerExit", "Collider"), ("OnControllerColliderHit", "ControllerColliderHit"),
    };
    static byte[] Compile(string name, string source, params byte[][] references)
    {
        var refs = new List<MetadataReference>(Trusted);
        foreach (byte[] r in references) refs.Add(MetadataReference.CreateFromImage(r));
        var compilation = CSharpCompilation.Create(name, new[] { CSharpSyntaxTree.ParseText(source) }, refs, new CSharpCompilationOptions(OutputKind.DynamicallyLinkedLibrary));
        using var stream = new MemoryStream(); EmitResult result = compilation.Emit(stream);
        Assert.True(result.Success, string.Join("\n", result.Diagnostics.Select(d => d.ToString())));
        return stream.ToArray();
    }
    static byte[] Fake() => Compile("AxlePhysics.Unity", "namespace AxlePhysics.Unity{public class Collision{}public class Collider{}public class ControllerColliderHit{}}" +
        "namespace Other{public class Collision{}}");
    sealed class Ctx : AssemblyLoadContext
    {
        readonly List<Assembly> loaded = new();
        public Ctx() : base("MessageNames-" + Guid.NewGuid().ToString("N"), true) { Resolving += (_, n) => loaded.FirstOrDefault(a => a.GetName().Name == n.Name); }
        public Assembly Load(byte[] bytes) { Assembly a = LoadFromStream(new MemoryStream(bytes)); loaded.Add(a); return a; }
    }
    static string[] Names(Type type) => type.GetMethods(All).Select(m => m.Name).ToArray();
    static int Field(object o, string name) => (int)o.GetType().GetField(name).GetValue(o);
    static Assembly LoadPair(Ctx ctx, byte[] a, byte[] b)
    { byte[] ra = MessageNames.Rename(a), rb = MessageNames.Rename(b); Assert.NotNull(ra); Assert.NotNull(rb); ctx.Load(ra); return ctx.Load(rb); }
    [Fact] public void Every_message_loses_its_first_letter_private_public_and_IEnumerator()
    {
        byte[] fake = Fake();
        string Methods(string mod, string ret, string body) =>
            string.Join("", Messages.Select(m => $"{mod} {ret} {m.Name}(AxlePhysics.Unity.{m.Param} c){body}"));
        string source = "namespace T{public class Pub{" + Methods("public", "void", "{}") + "}public class Priv{" +
            Methods("private", "void", "{}") + "}public class ERet{" + Methods("public", "System.Collections.IEnumerator", "{yield return null;}") + "}}";
        byte[] renamed = MessageNames.Rename(Compile("Messages", source, fake));
        Assert.NotNull(renamed);
        var ctx = new Ctx(); ctx.Load(fake);
        Assembly asm = ctx.Load(renamed);
        foreach (string tn in new[] { "Pub", "Priv", "ERet" }) foreach ((string name, string _) in Messages)
        { string[] names = Names(asm.GetType("T." + tn)); Assert.Contains(name[1..], names); Assert.DoesNotContain(name, names); }
    }
    [Fact] public void Non_messages_keep_their_name_and_an_only_non_messages_assembly_returns_null()
    {
        byte[] fake = Fake();
        const string keepers = "public void OnCollisionEnter(){}public void OnCollisionStay(int x){}" +
            "public void OnCollisionExit(Other.Collision c){}public void OnTriggerEnter(AxlePhysics.Unity.Collider c,int x){}" +
            "public static void OnTriggerStay(AxlePhysics.Unity.Collider c){}public void Foo(AxlePhysics.Unity.Collider c){}";
        Assert.Null(MessageNames.Rename(Compile("OnlyKeepers", "namespace T{public class Keep{" + keepers + "}}", fake)));
        string mixed = "namespace T{public class Mixed{" + keepers + "public void OnCollisionEnter(AxlePhysics.Unity.Collision c){}}}";
        byte[] renamed = MessageNames.Rename(Compile("Mixed", mixed, fake));
        Assert.NotNull(renamed);
        var ctx = new Ctx(); ctx.Load(fake);
        string[] names = Names(ctx.Load(renamed).GetType("T.Mixed"));
        Assert.Contains("nCollisionEnter", names);
        foreach (string keep in new[] { "OnCollisionEnter", "OnCollisionStay", "OnCollisionExit", "OnTriggerEnter", "OnTriggerStay", "Foo" })
            Assert.Contains(keep, names);
        Assert.DoesNotContain("nCollisionStay", names); Assert.DoesNotContain("nFoo", names);
    }
    [Fact] public void Base_and_derived_calls_still_work_after_renaming()
    {
        byte[] fake = Fake();
        byte[] a = Compile("A", "namespace A{public class Base{public int N;" +
            "protected virtual void OnCollisionEnter(AxlePhysics.Unity.Collision c)=>N++;" +
            "public void Hit()=>OnCollisionEnter(new AxlePhysics.Unity.Collision());}}", fake);
        byte[] b = Compile("B", "namespace B{public class Derived:A.Base{" +
            "protected override void OnCollisionEnter(AxlePhysics.Unity.Collision c){base.OnCollisionEnter(c);N+=10;}}}", fake, a);
        var ctx = new Ctx(); ctx.Load(fake);
        Type derived = LoadPair(ctx, a, b).GetType("B.Derived");
        object instance = Activator.CreateInstance(derived); derived.GetMethod("Hit").Invoke(instance, null);
        Assert.Equal(11, Field(instance, "N"));
    }
    [Fact] public void Generic_base_and_interface_implementation_still_match_after_renaming()
    {
        byte[] fake = Fake();
        byte[] a = Compile("A", "namespace A{public class Base<T>{public int N;" +
            "protected virtual void OnCollisionEnter(AxlePhysics.Unity.Collision c)=>N++;" +
            "public void Hit()=>OnCollisionEnter(new AxlePhysics.Unity.Collision());}" +
            "public interface IHit{void OnTriggerEnter(AxlePhysics.Unity.Collider c);}}", fake);
        byte[] b = Compile("B", "namespace B{public class Derived:A.Base<int>{" +
            "protected override void OnCollisionEnter(AxlePhysics.Unity.Collision c){base.OnCollisionEnter(c);N+=10;}}" +
            "public class Impl:A.IHit{public int M;" +
            "public void OnTriggerEnter(AxlePhysics.Unity.Collider c)=>M++;" +
            "public static void Call(A.IHit h,AxlePhysics.Unity.Collider c)=>h.OnTriggerEnter(c);}}", fake, a);
        var ctx = new Ctx();
        Assembly fakeAsm = ctx.Load(fake); Assembly bAsm = LoadPair(ctx, a, b);
        Type derived = bAsm.GetType("B.Derived");
        object d = Activator.CreateInstance(derived); derived.GetMethod("Hit").Invoke(d, null);
        Assert.Equal(11, Field(d, "N"));
        Type impl = bAsm.GetType("B.Impl");
        object o = Activator.CreateInstance(impl); object collider = Activator.CreateInstance(fakeAsm.GetType("AxlePhysics.Unity.Collider"));
        impl.GetMethod("Call").Invoke(null, new[] { o, collider }); Assert.Equal(1, Field(o, "M"));
    }
    [Fact] public void Large_assembly_with_four_byte_string_offsets_is_renamed_and_still_runs()
    {
        byte[] fake = Fake();
        var source = new StringBuilder("namespace T{public class Big{public int N;");
        for (int i = 0; i < 4000; i++)
            source.Append($"public int Method{i:D4}WithAVeryLongDescriptiveNameToFillTheStringHeap{i}()=>{i};");
        source.Append("public void OnCollisionEnter(AxlePhysics.Unity.Collision c)=>N++;" +
            "public void Hit()=>OnCollisionEnter(new AxlePhysics.Unity.Collision());}}");
        byte[] renamed = MessageNames.Rename(Compile("Big", source.ToString(), fake));
        Assert.NotNull(renamed);
        var ctx = new Ctx(); ctx.Load(fake);
        Type big = ctx.Load(renamed).GetType("T.Big"); string[] names = Names(big);
        Assert.Contains("nCollisionEnter", names); Assert.DoesNotContain("OnCollisionEnter", names);
        object instance = Activator.CreateInstance(big); big.GetMethod("Hit").Invoke(instance, null);
        Assert.Equal(1, Field(instance, "N"));
    }
    [Fact] public void Renaming_preserves_the_assembly_length()
    {
        byte[] fake = Fake();
        byte[] bytes = Compile("Sized", "namespace T{public class C{" +
            "public void OnTriggerEnter(AxlePhysics.Unity.Collider c){}}}", fake);
        byte[] renamed = MessageNames.Rename(bytes);
        Assert.NotNull(renamed); Assert.Equal(bytes.Length, renamed.Length);
    }
}
