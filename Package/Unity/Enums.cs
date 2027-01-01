using System;
namespace AxlePhysics.Unity;

// Same names and values as Unity's enums, so serialized numbers and casts keep working.
public enum ForceMode { Force = 0, Impulse = 1, VelocityChange = 2, Acceleration = 5 }
public enum RigidbodyInterpolation { None = 0, Interpolate = 1, Extrapolate = 2 }
public enum CollisionDetectionMode { Discrete = 0, Continuous = 1, ContinuousDynamic = 2, ContinuousSpeculative = 3 }
public enum QueryTriggerInteraction { UseGlobal = 0, Ignore = 1, Collide = 2 }
public enum PhysicsMaterialCombine { Average = 0, Multiply = 1, Minimum = 2, Maximum = 3 }
public enum SimulationMode { FixedUpdate = 0, Update = 1, Script = 2 }
[Flags] public enum RigidbodyConstraints { None = 0, FreezePositionX = 2, FreezePositionY = 4, FreezePositionZ = 8, FreezeRotationX = 16, FreezeRotationY = 32, FreezeRotationZ = 64, FreezePosition = 14, FreezeRotation = 112, FreezeAll = 126 }
[Flags] public enum MeshColliderCookingOptions { None = 0, CookForFasterSimulation = 2, EnableMeshCleaning = 4, WeldColocatedVertices = 8, UseFastMidphase = 16 }
