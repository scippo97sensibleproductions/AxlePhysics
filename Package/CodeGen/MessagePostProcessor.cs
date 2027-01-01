using System;
using System.Collections.Generic;
using System.IO;
using Unity.CompilationPipeline.Common.Diagnostics;
using Unity.CompilationPipeline.Common.ILPostProcessing;
namespace AxlePhysics.CodeGen;

/// <summary>Unity runs this after it compiled an assembly; see <see cref="MessageNames"/>.</summary>
internal sealed class MessagePostProcessor : ILPostProcessor
{
    private const string Runtime = "AxlePhysics.Unity";

    public override ILPostProcessor GetInstance() => this;

    public override bool WillProcess(ICompiledAssembly assembly) =>
        assembly.Name != Runtime && Array.Exists(assembly.References, r => Path.GetFileNameWithoutExtension(r) is Runtime or Runtime + ".ref");

    public override ILPostProcessResult Process(ICompiledAssembly assembly)
    {
        byte[] changed = WillProcess(assembly) ? MessageNames.Rename(assembly.InMemoryAssembly.PeData) : null;
        return changed == null ? null : new ILPostProcessResult(new InMemoryAssembly(changed, assembly.InMemoryAssembly.PdbData), new List<DiagnosticMessage>());
    }
}
