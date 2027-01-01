using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>
/// A car whose script makes its own tyre forces: casts for the ground, moves frictionless wheel colliders with
/// the springs and writes velocities. The engine may neither add grip nor take it away.
/// </summary>
public sealed class TyreForceTests : World
{
    const float Mass = 280f, Radius = 0.35f, Travel = 0.3f, Grip = 1f;

    sealed class Car : MonoBehaviour
    {
        public Rigidbody Body;
        public Transform[] Wheels;
        public Vector3[] Mounts;
        public int Grounded;
        readonly RaycastHit[] _hits = new RaycastHit[16];

        void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;
            Vector3 velocity = Body.linearVelocity, spin = Body.angularVelocity, center = Body.worldCenterOfMass;
            Vector3 force = Vector3.zero, torque = Vector3.zero, up = Body.rotation * Vector3.up;
            Grounded = 0;
            for (int i = 0; i < 4; i++)
            {
                Vector3 mount = Body.position + Body.rotation * Mounts[i];
                int count = Physics.SphereCastNonAlloc(mount - up * (Radius - 0.1f), 0.1f, -up, _hits, Travel + 0.02f, ~0, QueryTriggerInteraction.Ignore);
                int best = -1;
                for (int h = 0; h < count; h++)
                    if (_hits[h].rigidbody != Body && _hits[h].distance > 0.0001f && (best < 0 || _hits[h].distance < _hits[best].distance)) best = h;
                float length = best < 0 ? Travel : MathF.Min(_hits[best].distance, Travel);
                Wheels[i].localPosition = Mounts[i] - Vector3.up * length;
                if (best < 0) continue;
                Grounded++;
                Vector3 arm = _hits[best].point - center, normal = _hits[best].normal;
                Vector3 at = velocity + Vector3.Cross(spin, arm);
                float load = MathF.Max(0f, (Travel - length) * 9000f - Vector3.Dot(at, normal) * 1100f);
                Vector3 slide = at - normal * Vector3.Dot(at, normal);
                float speed = slide.magnitude;
                Vector3 push = normal * load;
                if (speed > 1e-4f) push -= slide / speed * MathF.Min(Grip * load, speed * Mass / 4f / dt * 0.5f);
                force += push;
                torque += Vector3.Cross(arm, push);
            }
            Body.linearVelocity = velocity + force / Mass * dt;
            Vector3 local = Body.rotation.Inverted() * torque, inertia = Body.inertiaTensor;
            Body.angularVelocity = spin + Body.rotation * new Vector3(local.x / inertia.x, local.y / inertia.y, local.z / inertia.z) * dt;
        }
    }

    static Mesh Cylinder()
    {
        var vertices = new Vector3[24];
        var triangles = new int[72];
        for (int i = 0; i < 12; i++)
        {
            float a = i * MathF.PI / 6f, r = Radius * 0.95f;
            vertices[i] = new Vector3(-0.1f, MathF.Cos(a) * r, MathF.Sin(a) * r);
            vertices[i + 12] = vertices[i] + new Vector3(0.2f, 0, 0);
            int n = (i + 1) % 12;
            new[] { i, n, i + 12, n, n + 12, i + 12 }.CopyTo(triangles, i * 6);
        }
        return new Mesh { vertices = vertices, triangles = triangles };
    }

    static Car Build(Vector3 position)
    {
        Rigidbody body = DynamicBox("Car", position);
        body.GetComponent<BoxCollider>().size = new Vector3(1.4f, 0.3f, 2.2f);
        body.mass = Mass;
        body.automaticCenterOfMass = false;
        body.automaticInertiaTensor = false;
        body.centerOfMass = Vector3.zero;
        body.inertiaTensorRotation = Quaternion.identity;
        body.inertiaTensor = new Vector3(227f, 308f, 140f);
        body.angularDamping = 0f;
        var car = body.gameObject.AddComponent<Car>();
        car.Body = body;
        car.Mounts = new[] { new Vector3(-0.9f, 0, 1.2f), new Vector3(0.9f, 0, 1.2f), new Vector3(-0.9f, 0, -1.2f), new Vector3(0.9f, 0, -1.2f) };
        car.Wheels = new Transform[4];
        for (int i = 0; i < 4; i++)
        {
            var go = new GameObject("Collider");
            go.transform.SetParent(body.transform);
            go.transform.localPosition = car.Mounts[i] - Vector3.up * Travel;
            var wheel = go.AddComponent<MeshCollider>();
            wheel.convex = true;
            wheel.material.frictionCombine = PhysicsMaterialCombine.Minimum;
            wheel.material.staticFriction = 0;
            wheel.material.dynamicFriction = 0;
            wheel.hasModifiableContacts = true;
            wheel.sharedMesh = Cylinder();
            car.Wheels[i] = go.transform;
        }
        return car;
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void ASlidingCarStopsInTheDistanceItsTyresAllow(bool terrain, bool sideways)
    {
        if (terrain)
        {
            var data = new TerrainData { heightmapResolution = 33 };
            data.size = new Vector3(64f, 10f, 64f);
            data.SetHeights(0, 0, new float[33, 33]);
            PhysicsTerrain.Create(data).transform.position = new Vector3(-32f, 0, -32f);
        }
        else Floor();
        Car car = Build(new Vector3(0, 0.6f, 0));
        Steps(150);
        Assert.Equal(4, car.Grounded);
        Vector3 direction = sideways ? Vector3.right : Vector3.forward, start = car.Body.position;
        car.Body.linearVelocity = direction * 10f;
        Steps(100);
        float distance = Vector3.Dot(car.Body.position - start, direction), ideal = 100f / (2f * 9.81f * Grip);
        Assert.True(MathF.Abs(distance - ideal) < ideal * 0.08f, $"stopped after {distance} m, tyres allow {ideal} m; grounded {car.Grounded}, speed {car.Body.linearVelocity}, height {car.Body.position.y}");
    }

    /// <summary>A ground of 1 m triangles; height gives the ground at (x, z).</summary>
    static void MeshGround(Func<float, float, float> height)
    {
        const int N = 81;
        var vertices = new Vector3[N * N];
        var triangles = new int[(N - 1) * (N - 1) * 6];
        for (int z = 0; z < N; z++)
            for (int x = 0; x < N; x++) vertices[z * N + x] = new Vector3(x - 40, height(x - 40, z - 40), z - 40);
        int t = 0;
        for (int z = 0; z < N - 1; z++)
            for (int x = 0; x < N - 1; x++)
            {
                int a = z * N + x;
                new[] { a, a + N, a + 1, a + 1, a + N, a + N + 1 }.CopyTo(triangles, t);
                t += 6;
            }
        new GameObject("Ground").AddComponent<MeshCollider>().sharedMesh = new Mesh { vertices = vertices, triangles = triangles };
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(0.06f)]
    public void ASlidingCarStopsOnTriangles(float bump)
    {
        MeshGround((x, z) => bump * MathF.Sin(x * 1.3f) * MathF.Sin(z * 1.1f));
        Car car = Build(new Vector3(0, 0.7f, -10));
        Steps(150);
        Vector3 start = car.Body.position;
        car.Body.linearVelocity = Vector3.forward * 10f;
        Steps(125);
        float distance = car.Body.position.z - start.z, ideal = 100f / (2f * 9.81f * Grip);
        Assert.True(MathF.Abs(distance - ideal) < ideal * 0.2f, $"stopped after {distance} m, tyres allow {ideal} m; speed {car.Body.linearVelocity}, height {car.Body.position.y}");
    }

    [Fact]
    public void AParkedCarHoldsOnASlope()
    {
        float slope = MathF.Tan(25f * MathF.PI / 180f);
        MeshGround((x, z) => z * slope);
        Car car = Build(new Vector3(0, 0.75f, 0));
        car.Body.rotation = new Quaternion(MathF.Sin(-12.5f * MathF.PI / 180f), 0, 0, MathF.Cos(12.5f * MathF.PI / 180f));
        car.transform.rotation = car.Body.rotation;
        Steps(100);
        Vector3 start = car.Body.position;
        Steps(100);
        float crept = (car.Body.position - start).magnitude;
        Assert.True(car.Grounded == 4 && crept < 0.5f, $"crept {crept} m, grounded {car.Grounded}");
    }
}
