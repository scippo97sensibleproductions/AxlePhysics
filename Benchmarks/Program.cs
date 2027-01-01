using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace AxlePhysics.Benchmarks;

public static class Program
{
    public static int Main(string[] args)
    {
        int steps = 300;
        string only = null;
        int workers = new WorldSettings().WorkerThreads;
        string jsonPath = null;
        for (int i = 0; i < args.Length; i++)
        {
            string arg = args[i];
            string next = i + 1 < args.Length ? args[i + 1] : null;
            switch (arg)
            {
                case "--steps":
                    if (next == null || !int.TryParse(next, NumberStyles.Integer, CultureInfo.InvariantCulture, out steps) || steps < 1)
                        return Fail("--steps needs a positive whole number");
                    i++;
                    break;
                case "--only":
                    if (string.IsNullOrEmpty(next)) return Fail("--only needs a scene name");
                    only = next;
                    i++;
                    break;
                case "--workers":
                    if (next == null || !int.TryParse(next, NumberStyles.Integer, CultureInfo.InvariantCulture, out workers) || workers < 0)
                        return Fail("--workers needs a non-negative integer");
                    i++;
                    break;
                case "--json":
                    if (string.IsNullOrEmpty(next)) return Fail("--json needs a file path");
                    jsonPath = next;
                    i++;
                    break;
                default:
                    return Fail($"unknown argument: {arg}");
            }
        }
        var selected = new List<(string Name, Func<int, int, SceneResult> Run)>();
        foreach (var scene in SceneCatalog.All)
        {
            if (only == null || string.Equals(scene.Name, only, StringComparison.OrdinalIgnoreCase)) selected.Add(scene);
        }
        if (selected.Count == 0)
            return Fail($"unknown scene: {only}. Scenes: {string.Join(", ", Names())}");
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "AxlePhysics benchmarks: {0} scene(s), {1} steps each, {2} worker thread(s)", selected.Count, steps, workers));
        PrintHeader();
        var results = new List<SceneResult>();
        int exit = 0;
        foreach (var scene in selected)
        {
            SceneResult result;
            try
            {
                result = scene.Run(steps, workers);
            }
            catch (Exception ex)
            {
                result = new SceneResult { Name = scene.Name, Passed = false, Detail = $"{ex.GetType().Name}: {ex.Message}" };
            }
            results.Add(result);
            PrintRow(result);
            if (!result.Passed) exit = 1;
        }
        if (jsonPath != null)
        {
            try
            {
                File.WriteAllText(jsonPath, ToJson(results, steps, workers));
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine($"could not write {jsonPath}: {ex.Message}");
                exit = 1;
            }
        }
        return exit;
    }

    static int Fail(string message)
    {
        Console.Error.WriteLine(message);
        Console.Error.WriteLine("usage: AxlePhysics.Benchmarks [--steps N] [--only name] [--workers N] [--json file]");
        Console.Error.WriteLine($"scenes: {string.Join(", ", Names())}");
        return 1;
    }

    static string[] Names()
    {
        var names = new string[SceneCatalog.All.Length];
        for (int i = 0; i < names.Length; i++) names[i] = SceneCatalog.All[i].Name;
        return names;
    }

    static void PrintHeader()
    {
        Console.WriteLine();
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "{0,-15} {1,7} {2,6} {3,10} {4,9} {5,9} {6,9} {7,12}  {8}",
            "scene", "bodies", "steps", "median ms", "p95 ms", "p99 ms", "worst ms", "bytes/step", "check"));
    }

    static void PrintRow(SceneResult r)
    {
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "{0,-15} {1,7} {2,6} {3,10:0.000} {4,9:0.000} {5,9:0.000} {6,9:0.000} {7,12:0}  {8}",
            r.Name, r.Bodies, r.Steps, r.MedianMs, r.P95Ms, r.P99Ms, r.WorstMs, r.BytesPerStep,
            r.Passed ? "ok" : "FAILED"));
        if (!string.IsNullOrEmpty(r.Detail))
            Console.WriteLine(r.Passed ? $"  check:  {r.Detail}" : $"  FAILED: {r.Detail}");
    }

    static string ToJson(List<SceneResult> results, int steps, int workers)
    {
        var sb = new StringBuilder();
        sb.Append("{\n");
        sb.AppendFormat(CultureInfo.InvariantCulture, "  \"steps\": {0},\n", steps);
        sb.AppendFormat(CultureInfo.InvariantCulture, "  \"workers\": {0},\n", workers);
        sb.Append("  \"scenes\": [\n");
        for (int i = 0; i < results.Count; i++)
        {
            SceneResult r = results[i];
            sb.Append("    {\"name\": \"").Append(Escape(r.Name)).Append("\"");
            sb.AppendFormat(CultureInfo.InvariantCulture, ", \"bodies\": {0}, \"steps\": {1}", r.Bodies, r.Steps);
            sb.AppendFormat(CultureInfo.InvariantCulture, ", \"medianMs\": {0:0.####}, \"p95Ms\": {1:0.####}", r.MedianMs, r.P95Ms);
            sb.AppendFormat(CultureInfo.InvariantCulture, ", \"p99Ms\": {0:0.####}, \"worstMs\": {1:0.####}", r.P99Ms, r.WorstMs);
            sb.AppendFormat(CultureInfo.InvariantCulture, ", \"bytesPerStep\": {0:0.##}", r.BytesPerStep);
            sb.Append(", \"passed\": ").Append(r.Passed ? "true" : "false");
            sb.Append(", \"detail\": \"").Append(Escape(r.Detail ?? string.Empty)).Append("\"}");
            sb.Append(i + 1 < results.Count ? ",\n" : "\n");
        }
        sb.Append("  ]\n}\n");
        return sb.ToString();
    }

    static string Escape(string s)
    {
        var sb = new StringBuilder(s.Length + 8);
        foreach (char c in s)
        {
            switch (c)
            {
                case '\\': sb.Append("\\\\"); break;
                case '"': sb.Append("\\\""); break;
                case '\n': sb.Append("\\n"); break;
                case '\r': sb.Append("\\r"); break;
                case '\t': sb.Append("\\t"); break;
                default:
                    if (c < ' ') sb.AppendFormat(CultureInfo.InvariantCulture, "\\u{0:x4}", (int)c);
                    else sb.Append(c);
                    break;
            }
        }
        return sb.ToString();
    }
}
