"""Gives every file and folder of the package a .meta file with a fixed guid, so prefabs can refer to its scripts before Unity has seen it."""
import hashlib, os
ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Package'))
made = 0
for d, dirs, files in os.walk(ROOT):
    dirs[:] = [n for n in dirs if not n.endswith('~')]  # Unity does not import these
    for name in dirs + [f for f in files if not f.endswith('.meta')]:
        path = os.path.join(d, name)
        if os.path.exists(path + '.meta'): continue
        guid = hashlib.md5(('com.axlephysics/' + os.path.relpath(path, ROOT).replace('\\', '/')).encode()).hexdigest()
        with open(path + '.meta', 'w', newline='\n') as f: f.write('fileFormatVersion: 2\nguid: %s\n%s' % (guid, 'folderAsset: yes\n' if os.path.isdir(path) else ''))
        made += 1
print(made, 'meta files written')
