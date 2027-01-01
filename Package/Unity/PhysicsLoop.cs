using System;
using UnityEngine;
using UnityEngine.LowLevel;
namespace AxlePhysics.Unity;

/// <summary>Runs the physics from Unity's player loop, in the slots Unity's own physics uses.</summary>
internal static partial class PhysicsLoop
{
    /// <summary>Does the interpolation reset, before FixedUpdate.</summary>
    internal struct ResetPoses;
    /// <summary>Does the physics step, after scripts' FixedUpdate.</summary>
    internal struct Simulate;
    /// <summary>Does interpolation, before Update; also steps in Update mode.</summary>
    internal struct Interpolate;

    /// <summary>
    /// Unity's own physics slots are replaced in place; where one is missing,
    /// ours go to the same neighbourhood: reset at the end of EarlyUpdate, the step
    /// right after scripts' FixedUpdate, interpolation at the start of PreUpdate.
    /// </summary>
    public static void Install()
    {
        if (!Application.isPlaying) return;
        var loop = PlayerLoop.GetCurrentPlayerLoop();
        loop.subSystemList ??= Array.Empty<PlayerLoopSystem>();
        ref var early = ref Find(ref loop, typeof(UnityEngine.PlayerLoop.EarlyUpdate));
        if (early.subSystemList is null)
        {
            early.subSystemList = new[]
            {
                Make(typeof(UnityEngine.PlayerLoop.EarlyUpdate.PhysicsResetInterpolatedTransformPosition), RunResetPoses)
            };
        }
        else
        {
            ReplaceOrInsert(ref early, typeof(UnityEngine.PlayerLoop.EarlyUpdate.PhysicsResetInterpolatedTransformPosition), typeof(ResetPoses), RunResetPoses, useExistingAfter: null, insertAtEnd: true);
        }
        ref var fx = ref Find(ref loop, typeof(UnityEngine.PlayerLoop.FixedUpdate));
        if (fx.subSystemList is null)
        {
            fx.subSystemList = new[]
            {
                Make(typeof(UnityEngine.PlayerLoop.FixedUpdate.PhysicsFixedUpdate), RunSimulate)
            };
        }
        else
        {
            ReplaceOrInsert(ref fx, typeof(UnityEngine.PlayerLoop.FixedUpdate.PhysicsFixedUpdate), typeof(Simulate), RunSimulate, useExistingAfter: typeof(UnityEngine.PlayerLoop.FixedUpdate.ScriptRunBehaviourFixedUpdate), insertAtEnd: false);
        }
        ref var pre = ref Find(ref loop, typeof(UnityEngine.PlayerLoop.PreUpdate));
        if (pre.subSystemList is null)
        {
            pre.subSystemList = new[]
            {
                Make(typeof(UnityEngine.PlayerLoop.PreUpdate.PhysicsUpdate), RunInterpolate)
            };
        }
        else
        {
            ReplaceOrInsert(ref pre, typeof(UnityEngine.PlayerLoop.PreUpdate.PhysicsUpdate), typeof(Interpolate), RunInterpolate, useExistingAfter: null, insertAtEnd: false);
        }
        PlayerLoop.SetPlayerLoop(loop);
    }

    /// <summary>Removes our systems from the current loop, leaving Unity's in place.</summary>
    public static void Uninstall()
    {
        var loop = PlayerLoop.GetCurrentPlayerLoop();
        if (loop.subSystemList is null) return;
        bool changed = false;
        for (int i = 0; i < loop.subSystemList.Length; i++)
        {
            var subs = loop.subSystemList[i].subSystemList;
            if (subs is null) continue;
            var kept = FilterOut(subs);
            if (kept.Length != subs.Length)
            {
                if (kept.Length > 0) loop.subSystemList[i].subSystemList = kept;
                else loop.subSystemList[i].subSystemList = Array.Empty<PlayerLoopSystem>();
                changed = true;
            }
        }
        if (changed) PlayerLoop.SetPlayerLoop(loop);
    }

    static PlayerLoopSystem Make(Type type, PlayerLoopSystem.UpdateFunction fn) => new() { type = type, updateDelegate = fn };

    static ref PlayerLoopSystem Find(ref PlayerLoopSystem root, Type parentType)
    {
        for (int i = 0; i < root.subSystemList.Length; i++)
            if (root.subSystemList[i].type == parentType) return ref root.subSystemList[i];
        throw new InvalidOperationException($"PlayerLoop has no {parentType.FullName} phase.");
    }

    static void ReplaceOrInsert(ref PlayerLoopSystem parent, Type unitySlot, Type marker, PlayerLoopSystem.UpdateFunction fn, Type useExistingAfter, bool insertAtEnd)
    {
        var list = parent.subSystemList;
        // Already ours, possibly twice: keep the first, swallow the rest.
        for (int i = 0; i < list.Length; i++)
        {
            if (list[i].type != marker) continue;
            var kept = new PlayerLoopSystem[list.Length];
            int n = 0;
            for (int j = 0; j < list.Length; j++)
            {
                if (j == i || (j > i && list[j].type == marker))
                {
                    if (j == i) kept[n++] = Make(marker, fn);
                    continue;
                }
                kept[n++] = list[j];
            }
            if (n != kept.Length) Array.Resize(ref kept, n);
            parent.subSystemList = kept;
            return;
        }
        for (int i = 0; i < list.Length; i++)
        {
            if (list[i].type != unitySlot) continue;
            list[i] = Make(marker, fn);
            return;
        }
        int at = useExistingAfter is null
            ? (insertAtEnd ? list.Length : 0)
            : IndexAfter(list, useExistingAfter);
        parent.subSystemList = InsertAt(list, at, Make(marker, fn));
    }

    static int IndexAfter(PlayerLoopSystem[] list, Type anchor)
    {
        for (int i = 0; i < list.Length; i++)
            if (list[i].type == anchor) return i + 1;
        return list.Length;
    }

    static PlayerLoopSystem[] InsertAt(PlayerLoopSystem[] list, int at, PlayerLoopSystem item)
    {
        var next = new PlayerLoopSystem[list.Length + 1];
        Array.Copy(list, 0, next, 0, at);
        next[at] = item;
        Array.Copy(list, at, next, at + 1, list.Length - at);
        return next;
    }

    static PlayerLoopSystem[] FilterOut(PlayerLoopSystem[] list)
    {
        int count = 0;
        for (int i = 0; i < list.Length; i++)
            if (!IsOurs(list[i].type)) count++;
        if (count == list.Length) return list;
        var next = new PlayerLoopSystem[count];
        int n = 0;
        for (int i = 0; i < list.Length; i++)
            if (!IsOurs(list[i].type)) next[n++] = list[i];
        return next;
    }

    static bool IsOurs(Type t) =>
        t == typeof(ResetPoses) || t == typeof(Simulate) || t == typeof(Interpolate);

    static void RunResetPoses()
    {
        try
        {
            if (Physics.simulationMode != SimulationMode.FixedUpdate) return;
            // A little early rather than one step late: scripts in FixedUpdate must see the true poses.
            if (Time.timeAsDouble - Time.fixedTimeAsDouble >= Time.fixedDeltaTime * 0.99) PoseSync.ResetInterpolated();
        }
        catch (Exception e) { Handle(e); }
    }

    static void RunSimulate()
    {
        try
        {
            if (Physics.simulationMode == SimulationMode.FixedUpdate) PhysicsRuntime.Step(Time.fixedDeltaTime);
        }
        catch (Exception e) { Handle(e); }
    }

    static void RunInterpolate()
    {
        try
        {
            var mode = Physics.simulationMode;
            if (mode == SimulationMode.Update)
            {
                float dt = Time.deltaTime;
                if (dt > 0f) PhysicsRuntime.Step(dt);
                return;
            }
            if (mode != SimulationMode.FixedUpdate) return;
            float alpha = Mathf.Clamp01((float)((Time.timeAsDouble - Time.fixedTimeAsDouble) / Time.fixedDeltaTime));
            PoseSync.Interpolate(alpha);
        }
        catch (Exception e) { Handle(e); }
    }

    static void Handle(Exception e)
    {
        try { Debug.LogException(e); } catch { /* nothing left to do; the loop must keep running */ }
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void OnLoad()
    {
        if (!Application.isPlaying) return;
        Application.quitting -= OnQuitting;
        Application.quitting += OnQuitting;
        Install();
    }

    static void OnQuitting() => PhysicsRuntime.Shutdown();

    // Before a code reload.
    [global::Unity.Scripting.LifecycleManagement.OnCodeUnloading]
    static void OnCodeUnloading() => PhysicsRuntime.Shutdown();
}

#if UNITY_EDITOR
/// <summary>Editor-side subscriptions: installs on play-mode entry, shuts down and restores the loop on exit.</summary>
internal static partial class PhysicsLoop
{
    [UnityEditor.InitializeOnLoadMethod]
    static void EditorInit()
    {
        UnityEditor.EditorApplication.playModeStateChanged -= OnEditorPlayModeChanged;
        UnityEditor.EditorApplication.playModeStateChanged += OnEditorPlayModeChanged;
    }

    static void OnEditorPlayModeChanged(UnityEditor.PlayModeStateChange change)
    {
        if (change == UnityEditor.PlayModeStateChange.ExitingPlayMode)
        {
            try { PhysicsRuntime.Shutdown(); }
            catch (Exception e) { Handle(e); }
            Uninstall();
        }
        else if (change == UnityEditor.PlayModeStateChange.ExitingEditMode)
        {
            try { PhysicsRuntime.Shutdown(); }
            catch (Exception e) { Handle(e); }
        }
        else if (change == UnityEditor.PlayModeStateChange.EnteredPlayMode)
        {
            Install();
        }
    }
}
#endif
