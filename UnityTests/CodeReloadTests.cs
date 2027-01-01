using System;
using System.Linq;
using System.Reflection;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class CodeReloadTests
{
    /// <summary>
    /// On a code reload Unity saves and restores private fields as well (Manual/script-serialization-how-unity-uses.html), but not pointers or engine objects.
    /// Half-restored runtime state once handed Jolt an empty pointer and crashed the Editor, so such state must be [NonSerialized].
    /// </summary>
    [Fact]
    public void RuntimeFieldsAreNotKeptAcrossACodeReload()
    {
        string[] bad = typeof(Collider).Assembly.GetTypes()
            .Where(t => t.Namespace == "AxlePhysics.Unity" && (typeof(MonoBehaviour).IsAssignableFrom(t) || typeof(ScriptableObject).IsAssignableFrom(t)))
            .SelectMany(t => t.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly))
            .Where(f => !f.IsInitOnly && !f.IsNotSerialized && f.GetCustomAttribute<SerializeField>() == null && !f.Name.StartsWith('<') && !typeof(Delegate).IsAssignableFrom(f.FieldType))
            .Select(f => f.DeclaringType!.Name + "." + f.Name).ToArray();
        Assert.True(bad.Length == 0, "Neither [SerializeField] nor [NonSerialized]: " + string.Join(", ", bad));
    }
}
