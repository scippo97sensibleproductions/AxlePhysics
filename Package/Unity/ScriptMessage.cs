using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Finds one named message method on script types once and calls it without boxing or allocation.</summary>
internal sealed class ScriptMessage<TArg>(string method)
{
    private static readonly MethodInfo WrapVoidMethod = typeof(ScriptMessage<TArg>).GetMethod(nameof(WrapVoid), BindingFlags.NonPublic | BindingFlags.Static);
    private static readonly MethodInfo WrapCoroutineMethod = typeof(ScriptMessage<TArg>).GetMethod(nameof(WrapCoroutine), BindingFlags.NonPublic | BindingFlags.Static);
    private static readonly MethodInfo WrapNoArgVoidMethod = typeof(ScriptMessage<TArg>).GetMethod(nameof(WrapNoArgVoid), BindingFlags.NonPublic | BindingFlags.Static);
    private static readonly MethodInfo WrapNoArgCoroutineMethod = typeof(ScriptMessage<TArg>).GetMethod(nameof(WrapNoArgCoroutine), BindingFlags.NonPublic | BindingFlags.Static);
    private readonly string _compiledName = method.Substring(1); // what CodeGen/MessageNames.cs makes of it
    private readonly Dictionary<Type, Handler> _cache = new();

    /// <summary>True when the script type declares or inherits a usable method with this name.</summary>
    public bool Handles(Type type) => Get(type) != null;

    public void Send(MonoBehaviour target, TArg arg)
    {
        if (target == null) return;
        Get(target.GetType())?.Invoke(target, arg);
    }

    private Handler Get(Type type)
    {
        if (_cache.TryGetValue(type, out Handler handler)) return handler;
        handler = Build(type);
        _cache.Add(type, handler);
        return handler;
    }

    private Handler Build(Type type)
    {
        for (Type t = type; t != null && t != typeof(MonoBehaviour); t = t.BaseType)
        {
            // DeclaredOnly walks the chain one type at a time, so the most derived match wins.
            // A hiding (new) method shadows a base method of the other signature: the first
            // match by name decides, and a bad signature logs once and leaves the slot empty.
            MethodInfo[] methods = t.GetMethods(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly);
            for (int i = 0; i < methods.Length; i++)
            {
                if (methods[i].Name != method && methods[i].Name != _compiledName) continue;
                return MakeHandler(methods[i]);
            }
        }
        return null;
    }

    private Handler MakeHandler(MethodInfo m)
    {
        Type declaring = m.DeclaringType;
        if (declaring == null) return null;
        Type returnType = m.ReturnType;
        bool isVoid = returnType == typeof(void);
        bool isCoroutine = returnType == typeof(IEnumerator);
        if (!isVoid && !isCoroutine)
        {
            LogBad(m, "return type must be void or IEnumerator, found " + returnType.Name);
            return null;
        }
        ParameterInfo[] ps = m.GetParameters();
        if (ps.Length == 0)
        {
            if (isVoid)
            {
                var noArgMethod = (MethodInfo)WrapNoArgVoidMethod.MakeGenericMethod(declaring);
                var noArgVoid = (Action<MonoBehaviour>)noArgMethod.Invoke(null, new object[] { m });
                return new Handler(noArgVoid, null, null, null);
            }
            var noArgCoroutineMethod = (MethodInfo)WrapNoArgCoroutineMethod.MakeGenericMethod(declaring);
            var noArgCoroutine = (Func<MonoBehaviour, IEnumerator>)noArgCoroutineMethod.Invoke(null, new object[] { m });
            return new Handler(null, null, null, noArgCoroutine);
        }
        if (ps.Length != 1)
        {
            LogBad(m, "expected 0 or 1 parameters, found " + ps.Length);
            return null;
        }
        Type param = ps[0].ParameterType;
        if (param != typeof(TArg) && (typeof(TArg).IsValueType || !param.IsAssignableFrom(typeof(TArg)))) // a delegate cannot box
        {
            LogBad(m, "expected parameter of type " + typeof(TArg).Name + " (or a base of it), found " + param.FullName);
            return null;
        }
        if (isVoid)
        {
            var voidMethod = (MethodInfo)WrapVoidMethod.MakeGenericMethod(declaring);
            var voidHandler = (Action<MonoBehaviour, TArg>)voidMethod.Invoke(null, new object[] { m });
            return new Handler(null, voidHandler, null, null);
        }
        var coroutineMethod = (MethodInfo)WrapCoroutineMethod.MakeGenericMethod(declaring);
        var coroutine = (Func<MonoBehaviour, TArg, IEnumerator>)coroutineMethod.Invoke(null, new object[] { m });
        return new Handler(null, null, coroutine, null);
    }

    private static void LogBad(MethodInfo m, string what)
    {
        Debug.LogError($"{m.DeclaringType.FullName}.{m.Name}: {what}");
    }

    // Closed-over open-instance delegate: the (TScript) cast still dispatches virtuals to the real object's override.
    private static Action<MonoBehaviour, TArg> WrapVoid<TScript>(MethodInfo m) where TScript : MonoBehaviour
    {
        var d = m.CreateDelegate<Action<TScript, TArg>>();
        return (target, arg) => d((TScript)target, arg);
    }

    private static Func<MonoBehaviour, TArg, IEnumerator> WrapCoroutine<TScript>(MethodInfo m) where TScript : MonoBehaviour
    {
        var d = m.CreateDelegate<Func<TScript, TArg, IEnumerator>>();
        return (target, arg) => d((TScript)target, arg);
    }

    private static Action<MonoBehaviour> WrapNoArgVoid<TScript>(MethodInfo m) where TScript : MonoBehaviour
    {
        var d = m.CreateDelegate<Action<TScript>>();
        return target => d((TScript)target);
    }

    private static Func<MonoBehaviour, IEnumerator> WrapNoArgCoroutine<TScript>(MethodInfo m) where TScript : MonoBehaviour
    {
        var d = m.CreateDelegate<Func<TScript, IEnumerator>>();
        return target => d((TScript)target);
    }

    private sealed class Handler
    {
        private readonly Action<MonoBehaviour> _noArgVoid;
        private readonly Action<MonoBehaviour, TArg> _void;
        private readonly Func<MonoBehaviour, TArg, IEnumerator> _coroutine;
        private readonly Func<MonoBehaviour, IEnumerator> _noArgCoroutine;

        public Handler(Action<MonoBehaviour> noArgVoid, Action<MonoBehaviour, TArg> voidHandler, Func<MonoBehaviour, TArg, IEnumerator> coroutine, Func<MonoBehaviour, IEnumerator> noArgCoroutine)
        {
            _noArgVoid = noArgVoid;
            _void = voidHandler;
            _coroutine = coroutine;
            _noArgCoroutine = noArgCoroutine;
        }

        public void Invoke(MonoBehaviour target, TArg arg)
        {
            if (_noArgVoid != null) { _noArgVoid(target); return; }
            if (_void != null) { _void(target, arg); return; }
            if (_coroutine != null) { IEnumerator e = _coroutine(target, arg); if (e != null && target.isActiveAndEnabled) target.StartCoroutine(e); return; }
            if (_noArgCoroutine != null) { IEnumerator e = _noArgCoroutine(target); if (e != null && target.isActiveAndEnabled) target.StartCoroutine(e); }
        }
    }
}
