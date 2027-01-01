"""Convert Unity YAML physics components to AxlePhysics MonoBehaviours.

Reads ``<Name>.cs.meta`` files from a scripts folder for the guids of every
script in CONVERT_CLASSES plus PhysicsMaterial, and ``<Name>.cs`` files for
the serialized field names of those scripts and of the structs they use.
Each physics document (classes 54, 65, 64, 135, 136, 143, 146, 154, 59, 138,
144, 145, 153) is rewritten as ``!u!114`` MonoBehaviour keeping its fileID
and every field the new script has, with the new m_Script reference
inserted. Top-level fields the script does not have are left out and
counted as ``left out: <Class>.<field>``; fields the file lacks keep the
script default. Physics materials (class 134) become ``.asset``
MonoBehaviours (fileID 11400000) and their ``.meta`` files move along;
references to them are updated. Everything else stays byte for byte.
Without ``--write`` nothing is written, only a report is printed.
"""

import argparse
import functools
import os
import re
import sys
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor

CONVERT_CLASSES = {
    54: ("Rigidbody", "Rigidbody"),
    65: ("BoxCollider", "BoxCollider"),
    64: ("MeshCollider", "MeshCollider"),
    135: ("SphereCollider", "SphereCollider"),
    136: ("CapsuleCollider", "CapsuleCollider"),
    143: ("CharacterController", "CharacterController"),
    146: ("WheelCollider", "WheelCollider"),
    154: ("TerrainCollider", "TerrainCollider"),
    59: ("HingeJoint", "HingeJoint"),
    138: ("FixedJoint", "FixedJoint"),
    144: ("CharacterJoint", "CharacterJoint"),
    145: ("SpringJoint", "SpringJoint"),
    153: ("ConfigurableJoint", "ConfigurableJoint"),
}
UNCONVERTIBLE = {183: "Cloth", 171741748: "ArticulationBody"}
# Only the component's own top-level serializedVersion line is dropped;
# the layer override fields are ours now and copy whole, blocks included.
DROPPED_FIELDS = {"serializedVersion"}
# Names from before Unity 6; files that were never saved since still use them.
OLD_FIELDS = {"m_Drag": "m_LinearDamping", "m_AngularDrag": "m_AngularDamping"}
DROP_OVERRIDE_PREFIXES = ()
SCRIPT_NAMES = ["Rigidbody", "BoxCollider", "MeshCollider", "SphereCollider",
                "CapsuleCollider", "CharacterController", "WheelCollider",
                "TerrainCollider", "HingeJoint", "FixedJoint",
                "CharacterJoint", "SpringJoint", "ConfigurableJoint",
                "PhysicsMaterial"]
# Base classes of the converted scripts, read once at start for their fields.
BASE_CLASS_FILES = {"BoxCollider": "Collider", "MeshCollider": "Collider",
                    "SphereCollider": "Collider", "CapsuleCollider": "Collider",
                    "CharacterController": "Collider",
                    "TerrainCollider": "Collider", "WheelCollider": "Collider",
                    "HingeJoint": "Joint", "SpringJoint": "Joint",
                    "CharacterJoint": "Joint", "ConfigurableJoint": "Joint",
                    "FixedJoint": "Joint"}
# FileID of the class header line of the document (UnityEngine.Object).
_HEADER_FIELDS = ("m_ObjectHideFlags", "m_CorrespondingSourceObject",
                  "m_PrefabInstance", "m_PrefabAsset", "m_GameObject",
                  "m_Enabled", "m_Script", "m_Name", "m_EditorClassIdentifier")
SERIALIZE_RE = re.compile(r"\[SerializeField\][^;\n{]*?([A-Za-z_][A-Za-z0-9_]*)\s*(?:,[^=,{;]*)?(?:=|;)", re.M)
CLASS_RE = re.compile(r"class\s+([A-Za-z_][A-Za-z0-9_]*)\s*(?::[^{;]*)?\{")
NESTED_KEY_RE = re.compile(r"^(\s*)([A-Za-z0-9_]+):")
PHYSIC_FILEID = 13400000

DOC_RE = re.compile(r"^--- !u!(\d+) &(-?\d+)( stripped)?\r?$")
FIELD_RE = re.compile(r"^  ([A-Za-z0-9_]+):(.*)$")
GUID_RE = re.compile(r"^guid:\s*(.+?)\s*$")
OVERRIDE_TARGET_RE = re.compile(r"^\s*-\s*target:\s*\{fileID:\s*(-?\d+)")
OVERRIDE_PROP_RE = re.compile(r"^\s*propertyPath:\s*(.*?)\s*$")
FILEID_REF_RE = re.compile(r"\{fileID:\s*(-?\d+)([^}]*)\}")


def _read_meta_guid(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                m = GUID_RE.match(line.rstrip("\r\n"))
                if m:
                    return m.group(1).strip() or None
    except OSError:
        pass
    return None


def read_guids(scripts_dir):
    """Guids from <Name>.cs.meta; a missing one is only fatal if a file needs it."""
    guids = {}
    for name in SCRIPT_NAMES:
        path = os.path.join(scripts_dir, name + ".cs.meta")
        guid = _read_meta_guid(path)
        if guid:
            guids[name] = guid
        else:
            print("warning: missing guid for %s (looked in %s)"
                  % (name, scripts_dir), file=sys.stderr)
    return guids


def _read_cs(scripts_dir, fname):
    try:
        with open(os.path.join(scripts_dir, fname + ".cs"),
                  "r", encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return ""


def _body_after(text, start):
    depth, j = 1, start
    while j < len(text) and depth:
        if text[j] == "{":
            depth += 1
        elif text[j] == "}":
            depth -= 1
            if depth == 0:
                break
        j += 1
    return text[start:j]


def _field_names(body):
    out = []
    for m in re.finditer(r"\[SerializeField\]", body):
        # Segment to the terminating ;, skipping braces in initializers.
        depth, j = 0, m.end()
        while j < len(body):
            if body[j] == "{":
                depth += 1
            elif body[j] == "}":
                depth -= 1
            elif body[j] == ";" and depth == 0:
                break
            j += 1
        seg = body[m.end():j]
        # Split declarators on commas outside braces; each declarator's
        # name is the last identifier before its initializer (if any).
        parts, depth, cur = [], 0, ""
        for ch in seg:
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
            if ch == "," and depth == 0:
                parts.append(cur)
                cur = ""
            else:
                cur += ch
        parts.append(cur)
        for part in parts:
            head = part.split("=")[0]
            nm = re.search(r"([A-Za-z_][A-Za-z0-9_]*)\s*$", head.strip())
            if nm:
                out.append(nm.group(1))
    return out


def _struct_field_types(body):
    types = []
    for m in re.finditer(
            r"\[SerializeField\]\s*(?:internal|public)\s+(?:global::)?"
            r"([A-Za-z_][\w.]*)"
            r"\s+[A-Za-z_][A-Za-z0-9_]*\s*(?:[,;=])", body):
        t = m.group(1).rsplit(".", 1)[-1]
        if t not in types:
            types.append(t)
    return types


def _class_info(text, cls):
    m = re.search(r"class\s+" + re.escape(cls) + r"\s*(?::[^{;]*)?\{", text)
    if not m:
        return [], []
    body = _body_after(text, m.end())
    return _field_names(body), _struct_field_types(body)


def _struct_fields(text, sname):
    m = re.search(r"struct\s+" + re.escape(sname) + r"\s*\{", text)
    if not m:
        return []
    body = _body_after(text, m.end())
    out = _field_names(body)
    for line in body.splitlines():
        s = line.strip()
        if not s.startswith("public"):
            continue
        # public float spring, damper, targetPosition;
        names = re.findall(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*(?:[,;=])", s)
        for n in names:
            if n in ("public", "float", "int", "bool", "static", "readonly",
                     "get", "set"):
                continue
            if n not in out and (("float" in s or "int" in s)
                                  and "{" not in s):
                out.append(n)
    return sorted(set(out))


def _field_types_in(body):
    """field name -> type name for [SerializeField] internal fields."""
    out = {}
    for m in re.finditer(r"\[SerializeField\]", body):
        depth, j = 0, m.end()
        while j < len(body):
            if body[j] == "{":
                depth += 1
            elif body[j] == "}":
                depth -= 1
            elif body[j] == ";" and depth == 0:
                break
            j += 1
        seg = body[m.end():j]
        # Declarators: split on commas outside braces, drop initializers.
        parts, depth, cur = [], 0, ""
        for ch in seg:
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
            if ch == "," and depth == 0:
                parts.append(cur)
                cur = ""
            else:
                cur += ch
        parts.append(cur)
        tm = re.search(r"(?:internal|public)\s+(?:global::)?([A-Za-z_][\w.]*)\s+"
                       r"([A-Za-z_][A-Za-z0-9_]*)", parts[0].split("=")[0])
        if not tm:
            continue
        tname = tm.group(1).rsplit(".", 1)[-1]
        out[tm.group(2)] = tname
        for part in parts[1:]:
            nm = re.search(r"([A-Za-z_][A-Za-z0-9_]*)",
                           part.split("=")[0].strip())
            if nm:
                out[nm.group(1)] = tname
    return out


@functools.lru_cache(maxsize=None)
def _field_type_table(scripts_dir):
    """field name -> struct type name, from every converted script and base."""
    files = []
    for c in CONVERT_CLASSES.values():
        if c[0] not in files:
            files.append(c[0])
    for b in ("Collider", "Joint"):
        if b not in files:
            files.append(b)
    files += ["ConfigurableJoint"]
    table = {}
    for fname in files:
        text = _read_cs(scripts_dir, fname)
        if not text:
            continue
        for cls in re.findall(r"class\s+([A-Za-z_][A-Za-z0-9_]*)", text):
            m = re.search(r"class\s+" + re.escape(cls) +
                          r"\s*(?::[^{;]*)?\{", text)
            if not m:
                continue
            body = _body_after(text, m.end())
            for k, v in _field_types_in(body).items():
                table.setdefault(k, v)
    return table


@functools.lru_cache(maxsize=None)
def _script_types(scripts_dir):
    """script name -> (serialized fields, {struct type: [field names]})."""
    cache = {}

    def info_of(fname, cls):
        if fname not in cache:
            cache[fname] = _read_cs(scripts_dir, fname)
        return _class_info(cache[fname], cls), cache[fname]

    result = {}
    for c in CONVERT_CLASSES.values():
        name = c[0]
        (fields, types), text = info_of(name, name)
        if not fields and not types:
            found = None
            for fname in ("Collider", "Joint", "ConfigurableJoint",
                          "HingeJoint", "SpringJoint", "CharacterJoint"):
                if fname == name:
                    continue
                (f2, t2), txt2 = info_of(fname, name)
                if f2 or t2 or name in txt2:
                    found, fields, types, text = fname, f2, t2, txt2
                    break
        all_fields = list(fields)
        all_types = list(types)
        base_file = BASE_CLASS_FILES.get(name)
        if base_file:
            base_cls = "Collider" if "Collider" in base_file or \
                name in ("CharacterController", "TerrainCollider",
                         "WheelCollider", "BoxCollider", "MeshCollider",
                         "SphereCollider", "CapsuleCollider") else "Joint"
            (bf, bt), _ = info_of(base_file, base_cls)
            all_fields += bf
            all_types += [t for t in bt if t not in all_types]
        smap = {}
        for t in all_types:
            for fname in (name, "JointTypes", "HingeTypes", "WheelTypes",
                          "Joint", "Collider"):
                if fname not in cache:
                    cache[fname] = _read_cs(scripts_dir, fname)
                fl = _struct_fields(cache[fname], t)
                if fl:
                    smap[t] = fl
                    break
        result[name] = (sorted(set(all_fields)), smap)
    return result


def split_lines(raw):
    """Return (BOM, lines keeping endings) or (BOM, None) if not YAML."""
    bom = raw[:3] if raw.startswith(b"\xef\xbb\xbf") else b""
    body = raw[len(bom):]
    if not body.startswith(b"%YAML"):
        return bom, None
    text = body.decode("utf-8", errors="surrogateescape")
    lines = []
    start = 0
    n = len(text)
    while start < n:
        idx = text.find("\n", start)
        if idx < 0:
            lines.append(text[start:])
            break
        lines.append(text[start:idx + 1])
        start = idx + 1
    return bom, lines


def line_text(line):
    return line.rstrip("\r\n")


def detect_newline(lines):
    for line in lines:
        if line.endswith("\r\n"):
            return "\r\n"
        if line.endswith("\n"):
            return "\n"
    return "\n"


def parse_document(lines, i):
    """Parse the document starting at line index i (a DOC_RE line)."""
    m = DOC_RE.match(line_text(lines[i]))
    if not m:
        return None
    cls = int(m.group(1))
    fileid = int(m.group(2))
    stripped = bool(m.group(3))
    j = i + 1
    while j < len(lines) and line_text(lines[j]).strip() == "":
        j += 1
    type_idx = j
    fields = []  # (name, value_text, first_idx, end_idx_exclusive)
    k = j + 1
    while k < len(lines):
        t = line_text(lines[k])
        if DOC_RE.match(t):
            break
        fm = FIELD_RE.match(t)
        if fm:
            fields.append((fm.group(1), fm.group(2), k, k + 1))
            k += 1
            continue
        if fields and (t.startswith(" ") or t.strip() == ""):
            name, val, first, _ = fields[-1]
            fields[-1] = (name, val, first, k + 1)
            k += 1
            continue
        break
    end = fields[-1][3] if fields else type_idx + 1
    return {"cls": cls, "fileid": fileid, "stripped": stripped,
            "start": i, "type_idx": type_idx, "fields": fields, "end": end}


def collect_docs(lines):
    docs = []
    i = 0
    n = len(lines)
    while i < n:
        if DOC_RE.match(line_text(lines[i])):
            d = parse_document(lines, i)
            if d is None:
                i += 1
                continue
            docs.append(d)
            i = d["end"]
        else:
            i += 1
    return docs


def replace_refs(line, mat_guid_set):
    def sub(m):
        gm = re.search(r"guid:\s*([0-9a-fA-F]+)", m.group(2))
        tm = re.search(r"type:\s*(\d+)", m.group(2))
        if int(m.group(1)) == PHYSIC_FILEID and gm and tm \
                and tm.group(1) == "2" \
                and gm.group(1).lower() in mat_guid_set:
            return "{fileID: 11400000, guid: %s, type: 2}" % gm.group(1)
        return m.group(0)
    return FILEID_REF_RE.sub(sub, line)


class Converter:
    def __init__(self, guids, extra_mat_guids=(), scripts_dir=None):
        self.guids = dict(guids)
        self.mat_guids = set()
        if "PhysicsMaterial" in self.guids:
            self.mat_guids.add(self.guids["PhysicsMaterial"].lower())
        for g in extra_mat_guids:
            self.mat_guids.add(str(g).lower())
        self.scripts_dir = scripts_dir
        self._fields = None  # lazy: read from .cs once, only if a file needs it

    def _guid(self, script_name):
        if script_name not in self.guids:
            raise SystemExit("error: missing guid for %s" % script_name)
        return self.guids[script_name]

    def _script_fields(self):
        if self._fields is None:
            if self.scripts_dir:
                self._fields = _script_types(self.scripts_dir)
            else:
                self._fields = {}
        return self._fields

    def _script_block(self, guid, newline, enabled_line):
        return [
            enabled_line,
            "  m_EditorHideFlags: 0" + newline,
            "  m_Script: {fileID: 11500000, guid: %s, type: 3}" % guid + newline,
            "  m_Name: " + newline,
            "  m_EditorClassIdentifier: " + newline,
        ]

    def _rename_nested(self, raw_line, struct_fields):
        """Rename a nested key only by a leading m_ and first-letter case."""
        if not struct_fields:
            return raw_line
        m = NESTED_KEY_RE.match(raw_line)
        if not m:
            return raw_line
        indent, key = m.group(1), m.group(2)
        if key in struct_fields:
            return raw_line
        short = key[2:] if key.startswith("m_") else key
        for cand in struct_fields:
            cshort = cand[2:] if cand.startswith("m_") else cand
            if short == cshort:
                return indent + cand + raw_line[m.end(2):]
            if short and cshort and short[0].lower() == cshort[0].lower() \
                    and short[1:] == cshort[1:]:
                return indent + cand + raw_line[m.end(2):]
        return raw_line

    def _build_doc(self, lines, d, newline, rep):
        script_name = CONVERT_CLASSES[d["cls"]][0]
        guid = self._guid(script_name)
        known = self._script_fields().get(script_name)
        if known:
            allowed, struct_map = known
            allowed_set = set(allowed) | set(_HEADER_FIELDS) | \
                {"m_GameObject", "m_Enabled", "m_EditorHideFlags"}
        else:
            allowed_set, struct_map = None, {}
        by_name = {}
        for f in d["fields"]:
            by_name.setdefault(f[0], f)
        has_gameobject = "m_GameObject" in by_name
        if "m_Enabled" in by_name:
            suffix = by_name["m_Enabled"][1]
            if not suffix.strip():
                suffix = " 1"
            enabled_line = "  m_Enabled:" + suffix + newline
        else:
            enabled_line = "  m_Enabled: 1" + newline
        block = self._script_block(guid, newline, enabled_line)

        header = lines[d["start"]]
        eol = "\r\n" if header.endswith("\r\n") else (
            "\n" if header.endswith("\n") else newline)
        suffix = " stripped" if d["stripped"] else ""
        new_lines = ["--- !u!114 &%d%s%s" % (d["fileid"], suffix, eol)]
        for idx in range(d["start"] + 1, d["type_idx"]):
            new_lines.append(lines[idx])
        type_line = lines[d["type_idx"]]
        type_eol = "\r\n" if type_line.endswith("\r\n") else (
            "\n" if type_line.endswith("\n") else newline)
        new_lines.append("MonoBehaviour:" + type_eol)

        # Field name -> struct field names, for nested renames.
        nested_by_field = {}
        if allowed_set is not None:
            nested_by_field = self._nested_map(script_name)

        emitted_block = False
        for f in d["fields"]:
            name = OLD_FIELDS.get(f[0], f[0])
            # m_EditorHideFlags is emitted by the script block when present
            # below m_GameObject; never emit it twice.
            if f[0] in DROPPED_FIELDS or f[0] == "m_Enabled" \
                    or f[0] == "m_EditorHideFlags":
                continue
            if allowed_set is not None and name not in allowed_set:
                key = "%s.%s" % (script_name, f[0])
                rep["left_out"][key] += 1
                continue
            struct_fields = nested_by_field.get(f[0]) or \
                nested_by_field.get(name)
            for idx in range(f[2], f[3]):
                line = lines[idx]
                if idx == f[2] and f[0] in OLD_FIELDS:
                    line = line.replace(f[0] + ":", OLD_FIELDS[f[0]] + ":", 1)
                elif idx > f[2]:
                    line = self._rename_nested(line, struct_fields)
                new_lines.append(line)
            if f[0] == "m_GameObject":
                new_lines.extend(block)
                emitted_block = True
            elif f[0] == "m_PrefabAsset" and not has_gameobject:
                new_lines.append("  m_GameObject: {fileID: 0}" + newline)
                new_lines.extend(block)
                emitted_block = True
        if not emitted_block:
            if not has_gameobject:
                new_lines.append("  m_GameObject: {fileID: 0}" + newline)
            new_lines.extend(block)
        return new_lines

    def _nested_map(self, script_name):
        """field name -> struct field names, from the .cs type table."""
        known = self._script_fields().get(script_name)
        if not known or self.scripts_dir is None:
            return {}
        _, smap = known
        if not smap:
            return {}
        # Field-name -> struct type recorded while reading the .cs files.
        table = getattr(self, "_field_types", None)
        if table is None:
            table = _field_type_table(self.scripts_dir)
            self._field_types = table
        out = {}
        for field, tname in table.items():
            if tname in smap:
                out[field] = smap[tname]
        return out

    def _scan_overrides(self, lines, docs, path, rep):
        for d in docs:
            if d["cls"] != 1001:
                type_name = line_text(lines[d["type_idx"]]).rstrip(":")
                if type_name != "PrefabInstance":
                    continue
            cur_target = False
            for idx in range(d["type_idx"], d["end"]):
                t = line_text(lines[idx])
                if OVERRIDE_TARGET_RE.match(t):
                    cur_target = True
                    continue
                pm = OVERRIDE_PROP_RE.match(t)
                if pm and cur_target:
                    prop = pm.group(1)
                    if any(prop.startswith(p)
                           for p in DROP_OVERRIDE_PREFIXES):
                        rep["dropped_overrides"].append((path, prop))
                    cur_target = False

    def convert_bytes(self, path, raw):
        rep = {"docs": Counter(), "unconverted": Counter(),
               "unconverted_files": {}, "dropped_overrides": [],
               "left_out": Counter()}
        bom, lines = split_lines(raw)
        if lines is None:
            rep["skipped"] = True
            return None, rep
        newline = detect_newline(lines)
        n = len(lines)
        docs = collect_docs(lines)
        for d in docs:
            cls = d["cls"]
            if cls in UNCONVERTIBLE:
                rep["unconverted"][cls] += 1
                rep["unconverted_files"].setdefault(cls, set()).add(path)
            elif cls in CONVERT_CLASSES:
                rep["docs"][cls] += 1
        self._scan_overrides(lines, docs, path, rep)
        replacements = {}
        for d in docs:
            if d["cls"] in CONVERT_CLASSES:
                replacements[d["start"]] = (d["end"],
                                            self._build_doc(
                                                lines, d, newline, rep))
        result = []
        idx = 0
        mat = self.mat_guids
        while idx < n:
            if idx in replacements:
                end, new_doc_lines = replacements[idx]
                for l in new_doc_lines:
                    result.append(replace_refs(l, mat))
                idx = end
            else:
                result.append(replace_refs(lines[idx], mat))
                idx += 1
        new_raw = bom + "".join(result).encode("utf-8",
                                                errors="surrogateescape")
        if new_raw == raw:
            return None, rep
        return new_raw, rep

    def convert_material(self, path, raw):
        rep = {"docs": Counter()}
        bom, lines = split_lines(raw)
        if lines is None:
            rep["skipped"] = True
            return None, None, None, rep
        newline = detect_newline(lines)
        docs = collect_docs(lines)
        mat_docs = [d for d in docs if d["cls"] == 134]
        if not mat_docs:
            return None, None, None, rep
        rep["docs"][134] += 1
        d = mat_docs[0]
        by_name = {}
        for f in d["fields"]:
            by_name.setdefault(f[0], []).append(f)

        def scalar(names, default="0"):
            for nm in names:
                if nm in by_name:
                    v = by_name[nm][0][1].strip()
                    return v if v else default
            return default

        out = []
        out.append("%YAML 1.1" + newline + "%TAG !u! tag:unity3d.com,2011:" + newline)  # Unity refuses the file without it
        out.append("--- !u!114 &11400000" + newline)
        out.append("MonoBehaviour:" + newline)
        out.append("  m_ObjectHideFlags: " +
                   scalar(["m_ObjectHideFlags"], "0") + newline)
        for nm in ("m_CorrespondingSourceObject", "m_PrefabInstance",
                   "m_PrefabAsset"):
            if nm in by_name:
                f = by_name[nm][0]
                out.append(line_text(lines[f[2]]) + newline)
            else:
                out.append("  %s: {fileID: 0}" % nm + newline)
        out.append("  m_GameObject: {fileID: 0}" + newline)
        out.append("  m_Enabled: 1" + newline)
        out.append("  m_EditorHideFlags: 0" + newline)
        out.append("  m_Script: {fileID: 11500000, guid: %s, type: 3}"
                   % self._guid("PhysicsMaterial") + newline)
        out.append("  m_Name: " + scalar(["m_Name"], "") + newline)
        out.append("  m_EditorClassIdentifier: " + newline)
        mapping = [
            ("m_DynamicFriction", ("m_DynamicFriction", "dynamicFriction")),
            ("m_StaticFriction", ("m_StaticFriction", "staticFriction")),
            ("m_Bounciness", ("m_Bounciness", "bounciness")),
            ("m_FrictionCombine", ("m_FrictionCombine", "frictionCombine")),
            ("m_BounceCombine", ("m_BounceCombine", "bounceCombine")),
        ]
        for new_name, old_names in mapping:
            out.append("  %s: %s" % (new_name, scalar(old_names)) + newline)
        body = "".join(out + lines[d["end"]:])
        new_raw = bom + body.encode("utf-8", errors="surrogateescape")

        low = path.lower()
        cut = len(".physicMaterial") if low.endswith(".physicmaterial") \
            else len(".physicsMaterial")
        new_path = path[:-cut] + ".asset"
        meta_new = None
        meta_path = path + ".meta"
        if os.path.isfile(meta_path):
            with open(meta_path, "rb") as fh:
                meta_raw = fh.read()
            text = meta_raw.decode("utf-8", errors="surrogateescape")
            new_text = re.sub(r"(?m)^mainObjectFileID:\s*13400000\s*$",
                              "mainObjectFileID: 11400000", text)
            meta_new = new_text.encode("utf-8", errors="surrogateescape")
        return new_path, new_raw, meta_new, rep


def process_file(task):
    path, guids, extra_guids = task[:3]
    scripts_dir = task[3] if len(task) > 3 else None
    lower = path.lower()
    conv = Converter(guids, extra_guids, scripts_dir)
    if lower.endswith((".physicmaterial", ".physicsmaterial")):
        with open(path, "rb") as f:
            raw = f.read()
        new_path, new_raw, meta_new, rep = conv.convert_material(path, raw)
        return {"path": path, "kind": "material", "new_path": new_path,
                "new_bytes": new_raw, "meta_new_bytes": meta_new,
                "docs": dict(rep["docs"].items()),
                "skipped_binary": bool(rep.get("skipped"))}
    if not lower.endswith((".prefab", ".unity", ".asset")):
        return {"path": path, "kind": "other"}
    with open(path, "rb") as f:
        raw = f.read()
    new_raw, rep = conv.convert_bytes(path, raw)
    return {"path": path, "kind": "yaml", "new_bytes": new_raw,
            "docs": dict(rep["docs"].items()),
            "unconverted": {str(k): v for k, v in rep["unconverted"].items()},
            "unconverted_files": {str(k): sorted(v) for k, v in
                                  rep["unconverted_files"].items()},
            "dropped_overrides": rep["dropped_overrides"],
            "left_out": dict(rep.get("left_out", {}).items()),
            "skipped_binary": bool(rep.get("skipped"))}


def collect_targets(inputs):
    files = []
    exts = (".prefab", ".unity", ".asset", ".physicmaterial",
            ".physicsmaterial")
    for inp in inputs:
        if os.path.isdir(inp):
            for root, dirs, names in os.walk(inp):
                dirs.sort()
                for nm in sorted(names):
                    if nm.lower().endswith(exts):
                        files.append(os.path.join(root, nm))
        elif os.path.isfile(inp):
            files.append(inp)
        else:
            print("warning: no such path: %s" % inp, file=sys.stderr)
    return files


def atomic_write(path, data):
    directory = os.path.dirname(os.path.abspath(path)) or "."
    fd, tmp = tempfile.mkstemp(prefix=".convert-physics-", dir=directory)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scripts", required=True,
                        help="folder with <Name>.cs.meta files")
    parser.add_argument("--write", action="store_true",
                        help="actually write changes (default: dry run)")
    parser.add_argument("targets", nargs="+")
    args = parser.parse_args(argv)

    guids = read_guids(args.scripts)
    files = collect_targets(args.targets)
    scripts_dir = os.path.abspath(args.scripts)

    extra_guids = []
    for path in files:
        if path.lower().endswith((".physicmaterial", ".physicsmaterial")):
            meta = path + ".meta"
            if os.path.isfile(meta):
                try:
                    with open(meta, "r", encoding="utf-8-sig",
                              errors="replace") as f:
                        for line in f:
                            m = GUID_RE.match(line.rstrip("\r\n"))
                            if m:
                                extra_guids.append(m.group(1).strip())
                                break
                except OSError:
                    pass
    extra_guids = tuple(sorted(set(g.lower() for g in extra_guids)))

    tasks = [(f, guids, extra_guids, scripts_dir) for f in files]

    state = {}

    def reset_state(write):
        state.clear()
        state.update({
            "docs_total": Counter(), "material_docs": 0, "files_changed": 0,
            "skipped": [], "dropped_overrides": [], "left_out": Counter(),
            "unconverted_counts": Counter(), "unconverted_files": {},
        })

    reset_state(args.write)

    def handle(result):
        if result.get("kind") == "material":
            if result.get("skipped_binary"):
                state["skipped"].append(result["path"])
            if result.get("new_bytes") is not None:
                state["material_docs"] += 1
                if args.write:
                    atomic_write(result["new_path"], result["new_bytes"])
                    if result.get("meta_new_bytes") is not None:
                        atomic_write(result["new_path"] + ".meta",
                                     result["meta_new_bytes"])
                        try:
                            os.unlink(result["path"] + ".meta")
                        except OSError:
                            pass
                    try:
                        os.unlink(result["path"])
                    except OSError:
                        pass
            return
        if result.get("kind") != "yaml":
            return
        for cls, count in result.get("docs", {}).items():
            state["docs_total"][int(cls)] += count
        for cls_s, count in result.get("unconverted", {}).items():
            cls = int(cls_s)
            state["unconverted_counts"][cls] += count
            for p in result.get("unconverted_files", {}).get(cls_s, []):
                state["unconverted_files"].setdefault(cls, set()).add(p)
        state["dropped_overrides"].extend(result.get("dropped_overrides", []))
        for key, count in result.get("left_out", {}).items():
            state["left_out"][key] += count
        if result.get("skipped_binary"):
            state["skipped"].append(result["path"])
        if result.get("new_bytes") is not None:
            state["files_changed"] += 1
            if args.write:
                atomic_write(result["path"], result["new_bytes"])

    workers = min(8, os.cpu_count() or 1)
    try:
        if workers > 1 and len(tasks) > 1:
            with ProcessPoolExecutor(max_workers=workers) as ex:
                for result in ex.map(process_file, tasks, chunksize=16):
                    handle(result)
        else:
            for t in tasks:
                handle(process_file(t))
    except Exception:
        reset_state(args.write)
        for t in tasks:
            handle(process_file(t))

    docs_total = state["docs_total"]
    material_docs = state["material_docs"]
    files_changed = state["files_changed"] + material_docs
    skipped = state["skipped"]
    dropped_overrides = state["dropped_overrides"]
    left_out = state.get("left_out", Counter())
    unconverted_counts = state["unconverted_counts"]
    unconverted_files = state["unconverted_files"]

    print("=== AxlePhysics physics conversion report ===")
    print("mode: %s" % ("WRITE" if args.write else "dry run (nothing written)"))
    print("scripts folder: %s" % args.scripts)
    print("files scanned: %d" % len(files))
    print("documents converted:" if args.write else
          "documents that would be converted:")
    for cls in sorted(CONVERT_CLASSES):
        print("  %d %s: %d" % (cls, CONVERT_CLASSES[cls][0],
                              docs_total.get(cls, 0)))
    print("  134 PhysicsMaterial: %d" % material_docs)
    print("files %s: %d" % ("changed" if args.write else "that would change",
                            files_changed))
    if skipped:
        print("skipped (binary/not YAML):")
        for p in skipped:
            print("  %s" % p)
    else:
        print("skipped: none")
    if dropped_overrides:
        print("prefab overrides of dropped fields:")
        for path, prop in dropped_overrides:
            print("  %s: %s" % (path, prop))
    else:
        print("prefab overrides of dropped fields: none")
    if left_out:
        print("left out fields (no counterpart in the AxlePhysics script):")
        for key in sorted(left_out):
            print("  left out: %s: %d" % (key, left_out[key]))
    else:
        print("left out fields: none")
    if unconverted_counts:
        print("unconvertible classes found:")
        for cls in sorted(unconverted_counts):
            print("  %d %s: %d document(s) in %d file(s)"
                  % (cls, UNCONVERTIBLE.get(cls, "?"),
                     unconverted_counts[cls],
                     len(unconverted_files.get(cls, set()))))
            for p in sorted(unconverted_files.get(cls, set())):
                print("    %s" % p)
    else:
        print("unconvertible classes: none")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
