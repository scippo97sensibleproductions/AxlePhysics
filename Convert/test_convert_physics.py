import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import convert_physics as cp

GUIDS = {
    "Rigidbody": "aaaaaaaaaaaa00000000000000000001",
    "BoxCollider": "bbbbbbbbbbbb00000000000000000002",
    "MeshCollider": "cccccccccccc00000000000000000003",
    "SphereCollider": "dddddddddddd00000000000000000004",
    "CapsuleCollider": "eeeeeeeeeeee00000000000000000005",
    "CharacterController": "11111111111100000000000000000007",
    "WheelCollider": "22222222222200000000000000000008",
    "TerrainCollider": "33333333333300000000000000000009",
    "HingeJoint": "4444444444440000000000000000000a",
    "FixedJoint": "5555555555550000000000000000000b",
    "CharacterJoint": "6666666666660000000000000000000c",
    "SpringJoint": "7777777777770000000000000000000d",
    "ConfigurableJoint": "8888888888880000000000000000000e",
    "PhysicsMaterial": "ffffffffffff00000000000000000006",
}

PACKAGE_UNITY = os.path.abspath(os.path.join(
    HERE, "..", "Package", "Unity"))

BOX_INPUT = "\n".join([
    "%YAML 1.1",
    "%TAG !u! tag:unity3d.com,2011:",
    "--- !u!65 &400645190",
    "BoxCollider:",
    "  m_ObjectHideFlags: 0",
    "  m_CorrespondingSourceObject: {fileID: 0}",
    "  m_PrefabInstance: {fileID: 0}",
    "  m_PrefabAsset: {fileID: 0}",
    "  m_GameObject: {fileID: 400645186}",
    "  m_Material: {fileID: 0}",
    "  m_IncludeLayers:",
    "    serializedVersion: 2",
    "    m_Bits: 0",
    "  m_ExcludeLayers:",
    "    serializedVersion: 2",
    "    m_Bits: 0",
    "  m_LayerOverridePriority: 0",
    "  m_IsTrigger: 0",
    "  m_ProvidesContacts: 0",
    "  m_Enabled: 1",
    "  serializedVersion: 3",
    "  m_Size: {x: 1, y: 1, z: 1}",
    "  m_Center: {x: 0, y: 0, z: 0}",
    "",
])

BOX_EXPECTED = "\n".join([
    "%YAML 1.1",
    "%TAG !u! tag:unity3d.com,2011:",
    "--- !u!114 &400645190",
    "MonoBehaviour:",
    "  m_ObjectHideFlags: 0",
    "  m_CorrespondingSourceObject: {fileID: 0}",
    "  m_PrefabInstance: {fileID: 0}",
    "  m_PrefabAsset: {fileID: 0}",
    "  m_GameObject: {fileID: 400645186}",
    "  m_Enabled: 1",
    "  m_EditorHideFlags: 0",
    "  m_Script: {fileID: 11500000, guid: %s, type: 3}" % GUIDS["BoxCollider"],
    "  m_Name: ",
    "  m_EditorClassIdentifier: ",
    "  m_Material: {fileID: 0}",
    "  m_IncludeLayers:",
    "    serializedVersion: 2",
    "    m_Bits: 0",
    "  m_ExcludeLayers:",
    "    serializedVersion: 2",
    "    m_Bits: 0",
    "  m_LayerOverridePriority: 0",
    "  m_IsTrigger: 0",
    "  m_ProvidesContacts: 0",
    "  m_Size: {x: 1, y: 1, z: 1}",
    "  m_Center: {x: 0, y: 0, z: 0}",
    "",
])


def convert_text(text, path="test.prefab"):
    conv = cp.Converter(GUIDS, scripts_dir=PACKAGE_UNITY)
    raw = text.encode("utf-8")
    new_raw, rep = conv.convert_bytes(path, raw)
    return (new_raw.decode("utf-8") if new_raw is not None else None), rep


class ConvertTests(unittest.TestCase):
    def test_box_collider_example(self):
        out, rep = convert_text(BOX_INPUT)
        self.assertEqual(out, BOX_EXPECTED)
        self.assertEqual(rep["docs"][65], 1)

    def test_rigidbody(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!54 &123",
            "Rigidbody:",
            "  m_ObjectHideFlags: 0",
            "  m_CorrespondingSourceObject: {fileID: 0}",
            "  m_PrefabInstance: {fileID: 0}",
            "  m_PrefabAsset: {fileID: 0}",
            "  m_GameObject: {fileID: 999}",
            "  m_Mass: 1",
            "  serializedVersion: 3",
            "  m_UseGravity: 1",
            "",
        ])
        out, _ = convert_text(text, "r.prefab")
        self.assertIn("--- !u!114 &123\n", out)
        self.assertIn("MonoBehaviour:\n", out)
        self.assertIn("  m_GameObject: {fileID: 999}\n  m_Enabled: 1\n"
                      "  m_EditorHideFlags: 0\n", out)
        self.assertIn("m_Script: {fileID: 11500000, guid: %s, type: 3}\n"
                      % GUIDS["Rigidbody"], out)
        self.assertIn("  m_Name: \n", out)
        self.assertNotIn("serializedVersion", out)
        self.assertNotIn("Rigidbody:", out)

    def test_stripped(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!54 &123 stripped",
            "Rigidbody:",
            "  m_CorrespondingSourceObject: {fileID: 0}",
            "  m_PrefabInstance: {fileID: 0}",
            "  m_PrefabAsset: {fileID: 0}",
            "",
        ])
        out, _ = convert_text(text, "s.prefab")
        self.assertIn("--- !u!114 &123 stripped\n", out)
        self.assertIn("MonoBehaviour:\n", out)
        self.assertIn("  m_GameObject: {fileID: 0}\n", out)
        self.assertIn("  m_Enabled: 1\n", out)
        self.assertIn("  m_Script: {fileID: 11500000, guid: %s, type: 3}\n"
                      % GUIDS["Rigidbody"], out)

    def test_negative_ids(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!135 &-98765",
            "SphereCollider:",
            "  m_GameObject: {fileID: -1}",
            "  m_Enabled: 0",
            "  m_Radius: 0.5",
            "",
        ])
        out, rep = convert_text(text, "n.prefab")
        self.assertIn("--- !u!114 &-98765\n", out)
        self.assertEqual(rep["docs"][135], 1)

    def test_crlf_and_bom_kept(self):
        text = "\r\n".join(BOX_INPUT.split("\n"))
        conv = cp.Converter(GUIDS)
        raw = b"\xef\xbb\xbf" + text.encode("utf-8")
        new_raw, _ = conv.convert_bytes("b.prefab", raw)
        self.assertTrue(new_raw.startswith(b"\xef\xbb\xbf"))
        self.assertIn(b"--- !u!114 &400645190\r\n", new_raw)
        self.assertNotIn(b"\nMonoBehaviour:", new_raw.replace(b"\r\n", b""))
        self.assertTrue(new_raw.endswith(b"\r\n"))

    def test_untouched_documents_byte_for_byte(self):
        other = "\n".join([
            "--- !u!1 &111",
            "GameObject:",
            "  m_Name: KeepMe",
            "  m_Component:",
            "  - component: {fileID: 222}",
            "",
        ])
        text = "%YAML 1.1\n" + other + BOX_INPUT.split("\n", 2)[2]
        out, _ = convert_text(text, "u.prefab")
        self.assertIn(other, out)
        self.assertIn(BOX_EXPECTED.split("\n", 2)[2], out)

    def test_idempotence(self):
        once, _ = convert_text(BOX_INPUT)
        twice, rep2 = convert_text(once)
        self.assertIsNone(twice)
        self.assertEqual(rep2["docs"][114] if 114 in rep2["docs"] else 0, 0)

    def test_layer_override_kept_not_dropped(self):
        # Renamed from test_dropped_override_reported: layer overrides are
        # ours now, so component values and prefab overrides survive.
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!1001 &777",
            "PrefabInstance:",
            "  m_Modifications:",
            "  - target: {fileID: 400645190, guid: abc123, type: 3}",
            "    propertyPath: m_LayerOverridePriority",
            "    value: 5",
            "    objectReference: {fileID: 0}",
            "",
        ]) + "\n" + BOX_INPUT.split("\n", 2)[2]
        out, rep = convert_text(text, "o.prefab")
        self.assertIsNotNone(out)
        self.assertIn("m_LayerOverridePriority: 0\n", out)
        self.assertIn("  m_IncludeLayers:\n    serializedVersion: 2\n"
                      "    m_Bits: 0\n", out)
        self.assertFalse(rep["dropped_overrides"])
        self.assertIn("propertyPath: m_LayerOverridePriority", out)

    def test_prefab_override_on_include_layers_bits_survives(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!1001 &777",
            "PrefabInstance:",
            "  m_Modifications:",
            "  - target: {fileID: 400645190, guid: abc123, type: 3}",
            "    propertyPath: m_IncludeLayers.m_Bits",
            "    value: 8",
            "    objectReference: {fileID: 0}",
            "",
        ]) + "\n" + BOX_INPUT.split("\n", 2)[2]
        out, rep = convert_text(text, "o.prefab")
        self.assertIn("propertyPath: m_IncludeLayers.m_Bits", out)
        self.assertFalse(rep["dropped_overrides"])

    def test_character_controller_converts(self):
        # Renamed from test_character_controller_reported: it converts now.
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!143 &55",
            "CharacterController:",
            "  m_ObjectHideFlags: 0",
            "  m_GameObject: {fileID: 1}",
            "  m_Enabled: 1",
            "  m_Height: 2",
            "  m_Radius: 0.5",
            "  m_SlopeLimit: 45",
            "  m_StepOffset: 0.3",
            "  m_SkinWidth: 0.08",
            "  m_MinMoveDistance: 0.001",
            "  m_Center: {x: 0, y: 0.5, z: 0}",
            "  m_IncludeLayers:",
            "    serializedVersion: 2",
            "    m_Bits: 32",
            "  m_ExcludeLayers:",
            "    serializedVersion: 2",
            "    m_Bits: 0",
            "  m_LayerOverridePriority: 3",
            "",
        ])
        out, rep = convert_text(text, "cc.prefab")
        self.assertIsNotNone(out)
        self.assertEqual(rep["docs"][143], 1)
        self.assertNotIn(rep["unconverted"][143] if 143 in rep["unconverted"] else 0, [1])
        self.assertIn("--- !u!114 &55\n", out)
        self.assertIn("MonoBehaviour:\n", out)
        self.assertIn("m_Script: {fileID: 11500000, guid: %s, type: 3}\n"
                      % GUIDS["CharacterController"], out)
        self.assertIn("  m_Height: 2\n", out)
        self.assertIn("  m_IncludeLayers:\n    serializedVersion: 2\n"
                      "    m_Bits: 32\n", out)
        self.assertIn("  m_ExcludeLayers:\n    serializedVersion: 2\n"
                      "    m_Bits: 0\n", out)
        self.assertIn("  m_LayerOverridePriority: 3\n", out)
        self.assertNotIn("CharacterController:", out)
        twice, rep2 = convert_text(out, "cc.prefab")
        self.assertIsNone(twice)

    def test_configurable_joint_drives_and_limits(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!153 &9001",
            "ConfigurableJoint:",
            "  m_ObjectHideFlags: 0",
            "  m_GameObject: {fileID: 7}",
            "  m_Enabled: 1",
            "  m_ConnectedBody: {fileID: 8}",
            "  m_Anchor: {x: 0, y: 0, z: 0}",
            "  m_Axis: {x: 1, y: 0, z: 0}",
            "  m_BreakForce: Infinity",
            "  m_XMotion: 2",
            "  m_YMotion: 1",
            "  m_XDrive:",
            "    m_PositionSpring: 100",
            "    m_PositionDamper: 10",
            "    m_MaximumForce: 1000",
            "    m_UseAcceleration: 0",
            "  m_LinearLimit:",
            "    m_Limit: 0.5",
            "    m_Bounciness: 0",
            "    m_ContactDistance: 0",
            "  m_ConnectedArticulationBody: {fileID: 0}",
            "",
        ])
        out, rep = convert_text(text, "cj.prefab")
        self.assertIsNotNone(out)
        self.assertEqual(rep["docs"][153], 1)
        self.assertIn("m_Script: {fileID: 11500000, guid: %s, type: 3}\n"
                      % GUIDS["ConfigurableJoint"], out)
        self.assertIn("  m_XDrive:\n    m_PositionSpring: 100\n"
                      "    m_PositionDamper: 10\n"
                      "    m_MaximumForce: 1000\n"
                      "    m_UseAcceleration: 0\n", out)
        self.assertIn("  m_LinearLimit:\n    m_Limit: 0.5\n", out)
        self.assertNotIn("m_ConnectedArticulationBody", out)
        self.assertEqual(rep["left_out"]["ConfigurableJoint."
                                      "m_ConnectedArticulationBody"], 1)

    def test_terrain_collider_keeps_terrain_data(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!154 &314",
            "TerrainCollider:",
            "  m_GameObject: {fileID: 2}",
            "  m_Enabled: 1",
            "  m_TerrainData: {fileID: 12345, guid: abcdef0123456789abcdef0123456789, type: 2}",
            "  m_EnableTreeColliders: 1",
            "",
        ])
        out, rep = convert_text(text, "tc.prefab")
        self.assertIsNotNone(out)
        self.assertEqual(rep["docs"][154], 1)
        self.assertIn("m_Script: {fileID: 11500000, guid: %s, type: 3}\n"
                      % GUIDS["TerrainCollider"], out)
        self.assertIn("  m_TerrainData: {fileID: 12345, guid: "
                      "abcdef0123456789abcdef0123456789, type: 2}\n", out)
        self.assertIn("  m_EnableTreeColliders: 1\n", out)

    def test_wheel_collider_friction_keys_renamed(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!146 &2718",
            "WheelCollider:",
            "  m_GameObject: {fileID: 3}",
            "  m_Enabled: 1",
            "  m_Center: {x: 0, y: 0, z: 0}",
            "  m_Radius: 0.35",
            "  m_SuspensionSpring:",
            "    spring: 35000",
            "    damper: 4500",
            "    targetPosition: 0.5",
            "  m_ForwardFriction:",
            "    extremumSlip: 0.4",
            "    extremumValue: 1",
            "    asymptoteSlip: 0.8",
            "    asymptoteValue: 0.5",
            "    stiffness: 1",
            "  m_SidewaysFriction:",
            "    m_ExtremumSlip: 0.2",
            "    m_ExtremumValue: 1",
            "    m_AsymptoteSlip: 0.5",
            "    m_AsymptoteValue: 0.75",
            "    m_Stiffness: 1",
            "",
        ])
        out, rep = convert_text(text, "wc.prefab")
        self.assertIsNotNone(out)
        self.assertEqual(rep["docs"][146], 1)
        self.assertIn("m_Script: {fileID: 11500000, guid: %s, type: 3}\n"
                      % GUIDS["WheelCollider"], out)
        self.assertIn("  m_SuspensionSpring:\n    spring: 35000\n"
                      "    damper: 4500\n    targetPosition: 0.5\n", out)
        self.assertIn("  m_ForwardFriction:\n    m_ExtremumSlip: 0.4\n"
                      "    m_ExtremumValue: 1\n    m_AsymptoteSlip: 0.8\n"
                      "    m_AsymptoteValue: 0.5\n    m_Stiffness: 1\n", out)
        self.assertIn("  m_SidewaysFriction:\n    m_ExtremumSlip: 0.2\n"
                      "    m_ExtremumValue: 1\n    m_AsymptoteSlip: 0.5\n"
                      "    m_AsymptoteValue: 0.75\n    m_Stiffness: 1\n", out)
        self.assertNotIn("    extremumSlip:", out)
        twice, _ = convert_text(out, "wc.prefab")
        self.assertIsNone(twice)

    def test_unknown_field_left_out_and_reported(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!59 &6001",
            "HingeJoint:",
            "  m_GameObject: {fileID: 4}",
            "  m_Enabled: 1",
            "  m_Spring:",
            "    spring: 10",
            "    damper: 1",
            "    targetPosition: 0",
            "  m_ConnectedArticulationBody: {fileID: 0}",
            "",
        ])
        out, rep = convert_text(text, "hj.prefab")
        self.assertIsNotNone(out)
        self.assertEqual(rep["docs"][59], 1)
        self.assertNotIn("m_ConnectedArticulationBody", out)
        self.assertEqual(rep["left_out"]["HingeJoint."
                                      "m_ConnectedArticulationBody"], 1)

    def test_cloth_still_unconvertible(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!183 &7001",
            "Cloth:",
            "  m_GameObject: {fileID: 5}",
            "",
        ])
        out, rep = convert_text(text, "cloth.prefab")
        self.assertIsNone(out)
        self.assertEqual(rep["unconverted"][183], 1)

    def test_binary_skipped(self):
        conv = cp.Converter(GUIDS)
        new_raw, rep = conv.convert_bytes("bin.asset", b"\x00\x01\x02not yaml")
        self.assertIsNone(new_raw)
        self.assertTrue(rep["skipped"])


class MaterialTests(unittest.TestCase):
    def test_material_conversion(self):
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!134 &13400000",
            "PhysicMaterial:",
            "  m_ObjectHideFlags: 0",
            "  m_Name: Bouncy",
            "  dynamicFriction: 0.5",
            "  staticFriction: 0.25",
            "  bounciness: 0.8",
            "  frictionCombine: 1",
            "  bounceCombine: 2",
            "",
        ])
        conv = cp.Converter(GUIDS)
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "Bouncy.physicMaterial")
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)
            with open(path + ".meta", "w", encoding="utf-8") as f:
                f.write("guid: deadbeefdeadbeefdeadbeefdeadbeef\n"
                        "mainObjectFileID: 13400000\n")
            new_path, new_raw, meta_new, rep = conv.convert_material(
                path, text.encode("utf-8"))
            self.assertTrue(new_path.endswith("Bouncy.asset"))
            out = new_raw.decode("utf-8")
            self.assertIn("--- !u!114 &11400000", out)
            self.assertIn("MonoBehaviour:", out)
            self.assertIn("  m_Name: Bouncy\n", out)
            self.assertIn("  m_DynamicFriction: 0.5\n", out)
            self.assertIn("  m_BounceCombine: 2\n", out)
            self.assertIn("m_Script: {fileID: 11500000, guid: %s, type: 3}"
                          % GUIDS["PhysicsMaterial"], out)
            self.assertIn(b"mainObjectFileID: 11400000", meta_new)
            self.assertIn(b"guid: deadbeefdeadbeefdeadbeefdeadbeef", meta_new)


class CliTests(unittest.TestCase):
    def make_scripts(self, td):
        scripts = os.path.join(td, "scripts")
        os.makedirs(scripts)
        for name, guid in GUIDS.items():
            with open(os.path.join(scripts, name + ".cs.meta"), "w") as f:
                f.write("fileFormatVersion: 2\nguid: %s\n" % guid)
        # Real field lists for the converted scripts.
        for fname in ("Collider", "Joint", "HingeJoint", "SpringJoint",
                      "CharacterJoint", "ConfigurableJoint",
                      "CharacterController", "TerrainCollider",
                      "WheelCollider", "Rigidbody", "BoxCollider",
                      "MeshCollider", "SphereCollider", "CapsuleCollider",
                      "JointTypes", "HingeTypes", "WheelTypes"):
            src = os.path.join(PACKAGE_UNITY, fname + ".cs")
            if os.path.isfile(src):
                shutil.copyfile(src, os.path.join(scripts, fname + ".cs"))
        with open(os.path.join(scripts, "FixedJoint.cs"), "w") as f:
            f.write("public sealed class FixedJoint : Joint { }\n")
        with open(os.path.join(scripts, "FixedJoint.cs.meta"), "w") as f:
            f.write("fileFormatVersion: 2\nguid: %s\n" % GUIDS["FixedJoint"])
        return scripts

    def run_cli(self, *args):
        return subprocess.run(
            [sys.executable, os.path.join(HERE, "convert_physics.py"),
             *args], capture_output=True, text=True)

    def test_dry_run_writes_nothing(self):
        with tempfile.TemporaryDirectory() as td:
            scripts = self.make_scripts(td)
            target = os.path.join(td, "a.prefab")
            original = BOX_INPUT.encode("utf-8")
            with open(target, "wb") as f:
                f.write(original)
            r = self.run_cli("--scripts", scripts, target)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("dry run", r.stdout)
            self.assertIn("65 BoxCollider: 1", r.stdout)
            with open(target, "rb") as f:
                self.assertEqual(f.read(), original)

    def test_write_mode_and_idempotence(self):
        with tempfile.TemporaryDirectory() as td:
            scripts = self.make_scripts(td)
            target = os.path.join(td, "a.prefab")
            with open(target, "wb") as f:
                f.write(BOX_INPUT.encode("utf-8"))
            r = self.run_cli("--scripts", scripts, "--write", target)
            self.assertEqual(r.returncode, 0, r.stderr)
            with open(target, "rb") as f:
                first = f.read()
            self.assertEqual(first.decode("utf-8"), BOX_EXPECTED)
            r2 = self.run_cli("--scripts", scripts, "--write", target)
            self.assertEqual(r2.returncode, 0, r2.stderr)
            with open(target, "rb") as f:
                self.assertEqual(f.read(), first)

    def test_missing_guid(self):
        # Missing guid is a warning unless a file actually needs that script:
        # a BoxCollider file converts fine, a Rigidbody file fails naming it.
        with tempfile.TemporaryDirectory() as td:
            scripts = self.make_scripts(td)
            os.remove(os.path.join(scripts, "Rigidbody.cs.meta"))
            target = os.path.join(td, "a.prefab")
            with open(target, "wb") as f:
                f.write(BOX_INPUT.encode("utf-8"))
            r = self.run_cli("--scripts", scripts, target)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("Rigidbody", r.stdout + r.stderr)
            rb = os.path.join(td, "b.prefab")
            with open(rb, "wb") as f:
                f.write("\n".join([
                    "%YAML 1.1",
                    "--- !u!54 &123",
                    "Rigidbody:",
                    "  m_GameObject: {fileID: 999}",
                    "  m_Mass: 1",
                    "",
                ]).encode("utf-8"))
            r2 = self.run_cli("--scripts", scripts, rb)
            self.assertNotEqual(r2.returncode, 0)
            self.assertIn("Rigidbody", r2.stdout + r2.stderr)

    def test_report_lists_converted_character_controller(self):
        # Renamed from test_report_lists_character_controller: the report
        # now lists it as converted, with its fields kept.
        text = "\n".join([
            "%YAML 1.1",
            "--- !u!143 &55",
            "CharacterController:",
            "  m_GameObject: {fileID: 1}",
            "  m_Enabled: 1",
            "  m_Height: 2",
            "  m_IncludeLayers:",
            "    serializedVersion: 2",
            "    m_Bits: 32",
            "",
        ])
        with tempfile.TemporaryDirectory() as td:
            scripts = self.make_scripts(td)
            target = os.path.join(td, "cc.prefab")
            with open(target, "w", encoding="utf-8") as f:
                f.write(text)
            r = self.run_cli("--scripts", scripts, target)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("143 CharacterController: 1", r.stdout)
            self.assertNotIn("unconvertible classes found", r.stdout)

    def tearDown(self):
        pass


class ProjectRulesTests(unittest.TestCase):
    """switch_assemblies.py with --project-rules on a small made-up project."""

    def make_project(self, td):
        game = os.path.join(td, "Assets", "Game")
        vendor = os.path.join(td, "Assets", "ThirdParty", "Vendor")
        os.makedirs(os.path.join(game, "Core"))
        os.makedirs(vendor)
        with open(os.path.join(game, "Game.asmdef"), "w", encoding="utf-8") as f:
            f.write('{\n    "name": "Game",\n    "references": []\n}\n')
        with open(os.path.join(vendor, "Vendor.asmdef"), "w", encoding="utf-8") as f:
            f.write('{\n    "name": "Vendor",\n    "references": []\n}\n')
        with open(os.path.join(game, "Player.cs"), "w", encoding="utf-8") as f:
            f.write("using UnityEngine;\npublic class Player : MonoBehaviour\n{\n"
                    "    Rigidbody body;\n    PhysicsMaterial m = new PhysicsMaterial();\n}\n")
        with open(os.path.join(game, "Core", "Patched.cs"), "w", encoding="utf-8") as f:
            f.write("using UnityEngine;\npublic class Patched : MonoBehaviour\n{\n"
                    "    Rigidbody body;\n    void Go() { var s = gameObject.scene.GetPhysicsScene(); }\n}\n")
        with open(os.path.join(vendor, "VendorBody.cs"), "w", encoding="utf-8") as f:
            f.write("using UnityEngine;\npublic class VendorBody : MonoBehaviour { Rigidbody body; }\n")
        return game, vendor

    def run_switch(self, *args):
        return subprocess.run(
            [sys.executable, os.path.join(HERE, "switch_assemblies.py"), *args],
            capture_output=True, text=True)

    def write_rules(self, td, data):
        import json
        path = os.path.join(td, "rules.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f)
        return path

    def test_project_rules_dry_run_writes_nothing(self):
        with tempfile.TemporaryDirectory() as td:
            project = os.path.join(td, "proj")
            self.make_project(project)
            rules = self.write_rules(td, {
                "skipAssemblies": [],
                "patches": [{"file": "Core/Patched.cs",
                             "find": r"scene\.GetPhysicsScene\(\)",
                             "replace": "Physics.defaultPhysicsScene"}],
                "aliases": ["global using MyPhysics = AxlePhysics.Unity.Physics;"],
            })
            before = {}
            for root, _, names in os.walk(project):
                for n in names:
                    p = os.path.join(root, n)
                    with open(p, "rb") as f:
                        before[p] = f.read()
            r = self.run_switch(project, "--project-rules", rules)
            self.assertEqual(r.returncode, 0, r.stderr)
            for p, data in before.items():
                with open(p, "rb") as f:
                    self.assertEqual(f.read(), data, p)
            self.assertFalse(os.path.exists(
                os.path.join(project, "Assets", "Game", "AxlePhysicsTypes.cs")))

    def test_project_rules_write(self):
        with tempfile.TemporaryDirectory() as td:
            project = os.path.join(td, "proj")
            game, vendor = self.make_project(project)
            rules = self.write_rules(td, {
                "skipAssemblies": ["^Vendor$"],
                "patches": [{"file": "Core/Patched.cs",
                             "find": r"scene\.GetPhysicsScene\(\)",
                             "replace": "Physics.defaultPhysicsScene"}],
                "aliases": ["global using MyPhysics = AxlePhysics.Unity.Physics;"],
            })
            r = self.run_switch(project, "--write", "--project-rules", rules)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("1 assemblies: Game", r.stdout)
            with open(os.path.join(game, "AxlePhysicsTypes.cs"), encoding="utf-8") as f:
                alias = f.read()
            self.assertIn("global using Rigidbody = AxlePhysics.Unity.Rigidbody;\n", alias)
            self.assertIn("global using MyPhysics = AxlePhysics.Unity.Physics;\n", alias)
            with open(os.path.join(game, "Game.asmdef"), encoding="utf-8") as f:
                self.assertIn("AxlePhysics.Unity", f.read())
            with open(os.path.join(game, "Core", "Patched.cs"), encoding="utf-8") as f:
                patched = f.read()
            self.assertIn("Physics.defaultPhysicsScene", patched)
            self.assertNotIn("scene.GetPhysicsScene()", patched)
            with open(os.path.join(game, "Player.cs"), encoding="utf-8") as f:
                player = f.read()
            self.assertIn("PhysicsMaterial.Create(", player)
            self.assertNotIn("new PhysicsMaterial(", player)
            with open(os.path.join(vendor, "Vendor.asmdef"), encoding="utf-8") as f:
                self.assertNotIn("AxlePhysics.Unity", f.read())
            self.assertFalse(os.path.exists(os.path.join(vendor, "AxlePhysicsTypes.cs")))
            with open(os.path.join(vendor, "VendorBody.cs"), encoding="utf-8") as f:
                self.assertNotIn("PhysicsPrimitives", f.read())

    def test_project_rules_without_rules_leave_project_patches_alone(self):
        with tempfile.TemporaryDirectory() as td:
            project = os.path.join(td, "proj")
            game, _ = self.make_project(project)
            r = self.run_switch(project, "--write")
            self.assertEqual(r.returncode, 0, r.stderr)
            with open(os.path.join(game, "Core", "Patched.cs"), encoding="utf-8") as f:
                self.assertIn("scene.GetPhysicsScene()", f.read())
            with open(os.path.join(game, "AxlePhysicsTypes.cs"), encoding="utf-8") as f:
                self.assertNotIn("MyPhysics", f.read())

    def test_missing_patch_text_is_an_error_naming_the_file(self):
        with tempfile.TemporaryDirectory() as td:
            project = os.path.join(td, "proj")
            self.make_project(project)
            rules = self.write_rules(td, {
                "patches": [{"file": "Core/Patched.cs",
                             "find": "ThisTextIsNotInTheFile",
                             "replace": "Whatever"}],
            })
            r = self.run_switch(project, "--write", "--project-rules", rules)
            self.assertNotEqual(r.returncode, 0)
            self.assertIn("Patched.cs", r.stdout + r.stderr)
            self.assertFalse(os.path.exists(
                os.path.join(project, "Assets", "Game", "AxlePhysicsTypes.cs")))

    def test_existing_skip_option_still_works(self):
        with tempfile.TemporaryDirectory() as td:
            project = os.path.join(td, "proj")
            game, vendor = self.make_project(project)
            r = self.run_switch(project, "--write", "--skip", "^Vendor$")
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("1 assemblies: Game", r.stdout)
            self.assertFalse(os.path.exists(os.path.join(vendor, "AxlePhysicsTypes.cs")))


if __name__ == "__main__":
    unittest.main(verbosity=2)
