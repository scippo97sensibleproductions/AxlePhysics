using System;
using System.Linq;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>TerrainCollider facts stated in the brief, one short test each.</summary>
public sealed class TerrainColliderTests : World
{
    sealed class Recorder : MonoBehaviour
    {
        internal int Enters;
        void OnCollisionEnter(Collision c) => Enters++;
    }

    /// <summary>A 33-sample hill of size (64, 10, 64): at sample (16,16) the height is 1.</summary>
    static TerrainData HillData()
    {
        var data = new TerrainData();
        data.heightmapResolution = 33;
        data.size = new Vector3(64f, 10f, 64f);
        var heights = new float[33, 33];
        for (int z = 0; z < 33; z++)
            for (int x = 0; x < 33; x++)
            {
                float nx = x / 16f - 1f, nz = z / 16f - 1f;
                heights[z, x] = MathF.Max(0f, 1f - (nx * nx + nz * nz) * 0.5f);
            }
        data.SetHeights(0, 0, heights);
        return data;
    }

    static TerrainData FlatData()
    {
        var data = new TerrainData();
        data.heightmapResolution = 33;
        data.size = new Vector3(64f, 10f, 64f);
        var heights = new float[33, 33];
        for (int z = 0; z < 33; z++)
            for (int x = 0; x < 33; x++)
                heights[z, x] = 0.25f;
        data.SetHeights(0, 0, heights);
        return data;
    }

    static int TriangleIndexOf(RaycastHit hit) => hit.triangleIndex;

    [Fact]
    public void CreateCarriesOurColliderOnlyAndRayHitsAtSampleHeights()
    {
        TerrainData data = HillData();
        GameObject made = PhysicsTerrain.Create(data);
        Assert.Null(made.GetComponent<BuiltInCollider>());
        TerrainCollider terrainCollider = made.GetComponent<TerrainCollider>();
        Assert.NotNull(terrainCollider);
        Assert.NotNull(made.GetComponent<Terrain>());

        made.transform.position = new Vector3(100f, 5f, -40f);
        Steps(1);

        // Several sample points: peak, mid-slope and a corner.
        (int X, int Z, float Height01)[] samples =
        {
            (16, 16, 1f),
            (16, 8, 0.875f),
            (8, 16, 0.875f),
            (24, 24, 0.75f),
            (0, 0, 0f),
        };
        foreach (var (x, z, h01) in samples)
        {
            float worldX = 100f + x / 32f * 64f;
            float worldZ = -40f + z / 32f * 64f;
            float expectedY = 5f + h01 * 10f;
            Assert.True(Physics.Raycast(new Vector3(worldX, 30f, worldZ), Vector3.down, out RaycastHit hit, 50f),
                $"no hit at sample ({x},{z})");
            Assert.Same(terrainCollider, hit.collider);
            Assert.True(MathF.Abs(hit.point.y - expectedY) <= 0.01f,
                $"sample ({x},{z}): expected y {expectedY}, got {hit.point.y} at ({hit.point.x}, {hit.point.z})");
            Assert.Equal(-1, TriangleIndexOf(hit));
        }
    }

    [Fact]
    public void BoxAndSphereRestOnFlatGroundAndGetEnter()
    {
        TerrainData data = FlatData();
        GameObject made = PhysicsTerrain.Create(data);
        made.transform.position = Vector3.zero;
        Steps(1);

        // The terrain spans x, z in [0, 64]; drop over its interior.
        Rigidbody box = DynamicBox("Box", new Vector3(32f, 5f, 32f));
        Recorder boxRec = box.gameObject.AddComponent<Recorder>();
        Steps(200);
        Assert.Equal(1, boxRec.Enters);
        // Flat height 0.25 * 10 = 2.5 m; a 1 m box rests with its centre 0.5 m above.
        Near(new Vector3(32f, 3f, 32f), box.transform.position, 0.05f);

        var sphereGo = new GameObject("Sphere");
        sphereGo.transform.position = new Vector3(37f, 5f, 32f);
        SphereCollider sphere = sphereGo.AddComponent<SphereCollider>();
        sphere.radius = 0.5f;
        Rigidbody sphereBody = sphereGo.AddComponent<Rigidbody>();
        Recorder sphereRec = sphereGo.AddComponent<Recorder>();
        Steps(200);
        Assert.Equal(1, sphereRec.Enters);
        Near(new Vector3(37f, 3f, 32f), sphereBody.transform.position, 0.05f);
    }

    [Fact]
    public void ScaleChangesNothing()
    {
        TerrainData data = HillData();
        GameObject made = PhysicsTerrain.Create(data);
        TerrainCollider terrainCollider = made.GetComponent<TerrainCollider>();
        made.transform.position = new Vector3(100f, 5f, -40f);
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(132f, 30f, -8f), Vector3.down, out RaycastHit before, 50f));
        float beforeY = before.point.y;
        Assert.Same(terrainCollider, before.collider);

        made.transform.localScale = new Vector3(2f, 2f, 2f);
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(132f, 30f, -8f), Vector3.down, out RaycastHit after, 50f));
        Assert.Same(terrainCollider, after.collider);
        Assert.InRange(after.point.y, beforeY - 0.01f, beforeY + 0.01f);
        // Outside the unscaled extent there is still nothing (scale did not stretch it).
        Assert.False(Physics.Raycast(new Vector3(100f + 70f, 30f, -40f + 32f), Vector3.down, out _, 50f));
    }

    [Fact]
    public void SetHeightsChangesWhatRayHits()
    {
        TerrainData data = FlatData();
        GameObject made = PhysicsTerrain.Create(data);
        TerrainCollider terrainCollider = made.GetComponent<TerrainCollider>();
        made.transform.position = Vector3.zero;
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out RaycastHit before, 50f));
        Assert.InRange(before.point.y, 2.5f - 0.01f, 2.5f + 0.01f);
        Assert.Same(terrainCollider, before.collider);

        var raised = new float[33, 33];
        for (int z = 0; z < 33; z++)
            for (int x = 0; x < 33; x++)
                raised[z, x] = 0.5f;
        data.SetHeights(0, 0, raised);
        Steps(1);

        Assert.True(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out RaycastHit after, 50f));
        Assert.InRange(after.point.y, 5f - 0.01f, 5f + 0.01f);
        Assert.Same(terrainCollider, after.collider);
    }

    [Fact]
    public void HoleLetsRayThroughAtThatCellOnly()
    {
        TerrainData data = FlatData();
        var holes = new bool[32, 32];
        for (int z = 0; z < 32; z++)
            for (int x = 0; x < 32; x++)
                holes[z, x] = true;
        holes[16, 16] = false;
        data.SetHoles(0, 0, holes);

        GameObject made = PhysicsTerrain.Create(data);
        made.transform.position = Vector3.zero;
        Steps(1);

        // Cell (16,16) covers x in [32,34], z in [32,34]; its centre falls through.
        Assert.False(Physics.Raycast(new Vector3(33f, 30f, 33f), Vector3.down, out _, 50f));
        // A neighbouring cell still hits at the flat height.
        Assert.True(Physics.Raycast(new Vector3(29f, 30f, 29f), Vector3.down, out RaycastHit hit, 50f));
        Assert.InRange(hit.point.y, 2.5f - 0.01f, 2.5f + 0.01f);

        // Filling the hole while the terrain lives takes effect.
        holes[16, 16] = true;
        data.SetHoles(0, 0, holes);
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(33f, 30f, 33f), Vector3.down, out _, 50f));
    }

    [Fact]
    public void AllHolesGivesNoHitAndNoError()
    {
        TerrainData data = FlatData();
        var holes = new bool[32, 32];
        data.SetHoles(0, 0, holes);

        GameObject made = PhysicsTerrain.Create(data);
        made.transform.position = Vector3.zero;
        Steps(1);
        Assert.False(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out _, 50f));
    }

    [Fact]
    public void TwoCollidersShareDataDestroyingOneKeepsTheOther()
    {
        TerrainData data = FlatData();
        GameObject first = PhysicsTerrain.Create(data);
        var second = new GameObject("SecondTerrain");
        Terrain secondTerrain = second.AddComponent<Terrain>();
        secondTerrain.terrainData = data;
        TerrainCollider secondCollider = second.AddComponent<TerrainCollider>();
        secondCollider.terrainData = data;
        second.transform.position = new Vector3(100f, 0f, 0f);
        Steps(1);

        Assert.True(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out RaycastHit hit1, 50f));
        Assert.Same(first.GetComponent<TerrainCollider>(), hit1.collider);
        Assert.True(Physics.Raycast(new Vector3(132f, 30f, 32f), Vector3.down, out RaycastHit hit2, 50f));
        Assert.Same(secondCollider, hit2.collider);

        Object.Destroy(first);
        Object.FlushDestroyed();
        Steps(1);

        Assert.True(Physics.Raycast(new Vector3(132f, 30f, 32f), Vector3.down, out RaycastHit hit2After, 50f));
        Assert.Same(secondCollider, hit2After.collider);
        Assert.InRange(hit2After.point.y, 2.5f - 0.01f, 2.5f + 0.01f);
        Assert.False(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out _, 50f));
    }

    [Fact]
    public void ClosestPointLogsErrorAndDynamicTerrainLogsConcaveError()
    {
        ErrorsExpected = true;
        TerrainData data = FlatData();
        GameObject made = PhysicsTerrain.Create(data);
        TerrainCollider terrainCollider = made.GetComponent<TerrainCollider>();
        made.transform.position = Vector3.zero;
        Steps(1);

        Vector3 point = new Vector3(10f, 3f, 10f);
        Vector3 closest = terrainCollider.ClosestPoint(point);
        Near(point, closest, 0.001f);

        var dynamicGo = new GameObject("DynamicTerrain");
        dynamicGo.transform.position = new Vector3(100f, 0f, 0f);
        TerrainCollider dynamicCollider = dynamicGo.AddComponent<TerrainCollider>();
        dynamicCollider.terrainData = data;
        Rigidbody body = dynamicGo.AddComponent<Rigidbody>();
        Steps(3);

        string[] errors = Debug.Entries.Where(e => e.Kind != "Log").Select(e => e.Text).ToArray();
        Assert.Contains(errors, e => e.Contains("ClosestPoint is not supported"));
        Assert.Contains(errors, e => e.Contains("is concave"));
        Assert.True(body != null);
    }

    [Fact]
    public void DisableEnableKeepsWorkingAndNullDataGivesNoHit()
    {
        TerrainData data = FlatData();
        GameObject made = PhysicsTerrain.Create(data);
        TerrainCollider terrainCollider = made.GetComponent<TerrainCollider>();
        made.transform.position = Vector3.zero;
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out _, 50f));

        terrainCollider.enabled = false;
        Steps(1);
        Assert.False(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out _, 50f));

        terrainCollider.enabled = true;
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out RaycastHit hit, 50f));
        Assert.Same(terrainCollider, hit.collider);

        terrainCollider.terrainData = null;
        Steps(1);
        Assert.False(Physics.Raycast(new Vector3(32f, 30f, 32f), Vector3.down, out _, 50f));
    }
}
