"""Points the assemblies of a Unity project at AxlePhysics.

For every assembly whose code names a physics type this writes one alias file (AxlePhysicsTypes.cs) that makes the bare
names (Rigidbody, BoxCollider, Physics, ...) mean the AxlePhysics types, adds the AxlePhysics.Unity reference to the
assembly definition, and fixes the calls a global alias cannot reach: fully qualified UnityEngine. names, `using`
lines inside a namespace, GameObject.CreatePrimitive and Terrain.CreateTerrainGameObject. Assembly names to leave
alone, extra source patches and extra alias lines come from an optional JSON file given with --project-rules
(see README.md in this folder).

    python switch_assemblies.py <Unity project> [--write | --out <folder>] [--skip <regex of assembly names>]
                                [--project-rules <file.json>]

Without --write and --out the project is only read and the changed files are printed. --out writes the changed files
there instead, for a trial compile.
"""
import argparse, json, os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ALIAS = 'AxlePhysicsTypes.cs'
WRITTEN = '// Physics types come from AxlePhysics, not from Unity. Written by switch_assemblies.py.\n'
PATCH_MARK = '// SWITCHED BY switch_assemblies.py'
# (end of path, regex, replacement) - every project needs these two
PATCHES = [
    ('.cs', r'\bnew PhysicsMaterial\(', r'PhysicsMaterial.Create('),
    ('.cs', r'(?m)^([ \t]*using PhysicsMaterial = UnityEngine\.PhysicsMaterial;)', PATCH_MARK + r': named in AxlePhysicsTypes.cs. \1'),
]

def read(path):
    with open(path, encoding='utf-8-sig', errors='surrogateescape', newline='') as f: return f.read()

def type_names():
    folder, found = os.path.join(HERE, '..', 'Package', 'Unity'), set()
    for f in os.listdir(folder):
        # Unity keeps the types of LowLevelPhysics in a namespace of their own, and so do we: beat_unity renames that one.
        if f.endswith('.cs') and re.search(r'(?m)^namespace AxlePhysics\.Unity;', read(os.path.join(folder, f))): found |= set(re.findall(r'^(?:\[\w+\] )?public (?:static |sealed |abstract |readonly |partial |unsafe )*(?:class|struct|enum) (\w+)', read(os.path.join(folder, f)), re.M))
    # PhysicsSceneExtensions is not a Unity type name; it must not be aliased.
    return sorted(found - {'PhysicsSceneExtensions'})

def beat_unity(text, names):
    """The alias file loses to a full name and to a using inside a namespace, so those are changed in place."""
    text = re.sub(r'(?<![\w.])UnityEngine\.LowLevelPhysics\b', 'AxlePhysics.Unity.LowLevelPhysics', text)
    text = re.sub(r'(?<![\w.])UnityEngine\.(' + '|'.join(names) + r')\b(?!;)', r'AxlePhysics.Unity.\1', text)
    text = re.sub(r'(?m)^(?![ \t]*//)([^\n]*?)(?<![\w.])(?:UnityEngine\.)?GameObject\.CreatePrimitive\(', r'\1PhysicsPrimitives.Create(', text)
    text = re.sub(r'(?m)^(?![ \t]*//)([^\n]*?)(?<![\w.])(?:UnityEngine\.)?Terrain\.CreateTerrainGameObject\(', r'\1PhysicsTerrain.Create(', text)
    space = re.search(r'(?m)^[ \t]*namespace ', text)
    def add(m):
        if not space or m.start() < space.start(): return m.group()
        used = [n for n in names if re.search(r'\b%s\b' % n, text) and f'using {n} = ' not in text]
        return m.group() + ''.join(f'{m[1]}using {n} = AxlePhysics.Unity.{n}; {PATCH_MARK}{m[2]}' for n in used)
    return re.sub(r'(?m)^([ \t]*)using UnityEngine;[^\r\n]*(\r?\n)', add, text)

def load_rules(path):
    """skipAssemblies: regexes of assembly names to skip; patches: [{file, find, replace}]; aliases: extra alias lines."""
    rules = {'skipAssemblies': [], 'patches': [], 'aliases': [], 'defineConstraints': [], 'compilerOptions': []}
    if not path: return rules
    with open(path, encoding='utf-8-sig') as f: data = json.load(f)
    for key in rules:
        if key in data: rules[key] = data[key] or []
    return rules

def apply_patch(text, pattern, new):
    return re.sub(pattern, new, text, flags=re.S if r'\{)' in pattern or 'private void' in pattern else 0)

def plan(project, skip, rules=None):
    """Returns {path: new text} and the assemblies switched."""
    rules = rules or load_rules(None)
    names, owner, sources = type_names(), {}, {}
    word = re.compile(r'\b(?:' + '|'.join(names) + r'|\w*Joint|TerrainCollider|CharacterController|WheelCollider|CreatePrimitive|CreateTerrainGameObject)\b')
    for base in ('Assets', 'Packages'):
        for d, dirs, files in os.walk(os.path.join(project, base)):
            dirs[:] = sorted(x for x in dirs if not x.endswith('~') and not x.startswith('.'))
            d = d.replace('\\', '/'); own = [f for f in files if f.endswith('.asmdef')]
            owner[d] = d + '/' + own[0] if own else owner.get(os.path.dirname(d))
            for f in files:
                if f.endswith('.cs') and f != ALIAS and owner[d]: sources.setdefault(owner[d], []).append(d + '/' + f)
    skip_patterns = ([skip] if skip else []) + list(rules.get('skipAssemblies', []))
    alias_extra = ''.join(line + '\n' for line in rules.get('aliases', []))
    rule_patches = [(p['file'], p['find'], p['replace']) for p in rules.get('patches', [])]
    out, switched, patched_files = {}, [], set()
    for path, files in sources.items():
        j = json.loads(read(path)); name = j['name']
        if any(re.search(p, name) for p in skip_patterns) or not any(word.search(read(f)) for f in files): continue
        switched.append(name); folder = os.path.dirname(path)
        out[folder + '/' + ALIAS] = WRITTEN + ''.join(f'global using {n} = AxlePhysics.Unity.{n};\n' for n in names) + alias_extra
        for key, value in [('references', 'AxlePhysics.Unity')] + [('defineConstraints', c) for c in rules.get('defineConstraints', [])]:
            if value not in j.setdefault(key, []): j[key].append(value)
        out[path] = json.dumps(j, indent=4, ensure_ascii=False) + '\n'
        rsp = folder + '/csc.rsp'; text = read(rsp) if os.path.exists(rsp) else ''
        for line in rules.get('compilerOptions', []):
            if line not in text: text += ('\n' if text and not text.endswith('\n') else '') + line + '\n'
        if text: out[rsp] = text
        for f in files:
            before = after = read(f)
            for end, pattern, new in PATCHES:
                if f.endswith(end): after = apply_patch(after, pattern, new)
            after = beat_unity(after, names)
            for end, pattern, new in rule_patches:
                if f.endswith(end):
                    patched_files.add(f)
                    if re.search(pattern, after): after = apply_patch(after, pattern, new)
                    elif new not in after:
                        raise SystemExit('error: patch text not found in %s: %r' % (f, pattern))
            if after != before: out[f] = after
    # A patch whose target file was not part of a switched assembly is still checked.
    for end, pattern, new in rule_patches:
        if not any(p.endswith(end) for p in patched_files):
            raise SystemExit('error: patch target not found: %s' % end)
    return {p: t for p, t in out.items() if not os.path.exists(p) or read(p) != t}, switched

if __name__ == '__main__':
    a = argparse.ArgumentParser(); a.add_argument('project'); a.add_argument('--write', action='store_true'); a.add_argument('--out'); a.add_argument('--skip'); a.add_argument('--project-rules')
    a = a.parse_args()
    rules = load_rules(a.project_rules)
    changes, switched = plan(a.project, a.skip, rules)
    for path, text in changes.items() if a.write or a.out else ():
        target = path if a.write else os.path.join(a.out, os.path.relpath(path, a.project)); os.makedirs(os.path.dirname(target), exist_ok=True)
        with open(target, 'w', encoding='utf-8', errors='surrogateescape', newline='') as f: f.write(text)
    print(len(switched), 'assemblies:', ', '.join(sorted(switched)))
    for p in sorted(changes): print('  ', os.path.relpath(p, a.project)) if not p.endswith((ALIAS, '.asmdef', '.rsp')) else None
