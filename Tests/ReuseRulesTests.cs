using System.Collections.Generic; using System.Linq; using System.Reflection; using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Keeps the library reusable and Jolt easy to update. See README.md.</summary>
public class ReuseRulesTests
{
    static readonly Assembly Lib = typeof(WorldContext).Assembly;

    [Fact] public void LibraryNeedsOnlyDotNet() =>
        Assert.Empty(Lib.GetReferencedAssemblies().Select(a => a.Name).Where(n => !n.StartsWith("System")));

    [Fact] public void PublicApiShowsNoBindingTypes()
    {
        const BindingFlags all = BindingFlags.Public | BindingFlags.Instance | BindingFlags.Static | BindingFlags.DeclaredOnly;
        var leaks = new List<string>();
        foreach (var type in Lib.GetExportedTypes().Where(t => t.Namespace?.StartsWith("AxlePhysics") == true))
        {
            var used = type.GetFields(all).Select(f => (f.Name, f.FieldType))
                .Concat(type.GetProperties(all).Select(p => (p.Name, p.PropertyType)))
                .Concat(type.GetMethods(all).SelectMany(m => m.GetParameters().Select(p => (m.Name, p.ParameterType)).Append((m.Name, m.ReturnType))))
                .Concat(type.GetConstructors(all).SelectMany(c => c.GetParameters().Select(p => (c.Name, p.ParameterType))));
            leaks.AddRange(used.Where(u => IsBinding(u.Item2)).Select(u => $"{type.Name}.{u.Item1}"));
        }
        Assert.Empty(leaks);
    }
    static bool IsBinding(System.Type t) => t.HasElementType ? IsBinding(t.GetElementType())
        : t.Namespace?.StartsWith("Evergine") == true || t.GetGenericArguments().Any(IsBinding);
}
