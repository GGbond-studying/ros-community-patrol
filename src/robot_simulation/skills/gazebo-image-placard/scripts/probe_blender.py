"""在独立 Blender 后台进程中检查建模能力和 MCP 插件。"""

import argparse
import json
import shutil
import sys
import time
from pathlib import Path

import bpy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--addon-source')
    parser.add_argument('--install', action='store_true')
    args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:])
    scripts = Path(bpy.utils.user_resource('SCRIPTS'))
    target = scripts / 'addons' / 'blender_mcp.py'
    if args.install and not target.exists():
        if not args.addon_source:
            raise RuntimeError('Missing bundled addon source')
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(args.addon_source, target)
    sys.path.insert(0, str(target.parent))
    sys.path.insert(0, str(scripts / 'modules'))
    bpy.utils.refresh_script_paths()
    # 创建临时网格，证明 bpy 可用；不读写用户的 .blend 文件。
    mesh = bpy.data.meshes.new('dependency_probe')
    mesh.from_pydata([(0, 0, 0), (1, 0, 0), (0, 1, 0)], [], [(0, 1, 2)])
    mesh.update()
    assert len(mesh.polygons) == 1
    bpy.data.meshes.remove(mesh)
    result = {'version': bpy.app.version_string, 'scripts': str(scripts),
              'addon': str(target), 'addon_ok': False, 'enabled': False}
    try:
        import blender_mcp
        result['enabled'] = 'blender_mcp' in bpy.context.preferences.addons
        if not result['enabled']:
            bpy.ops.preferences.addon_enable(module='blender_mcp')
            if 'blender_mcp' not in bpy.context.preferences.addons:
                raise RuntimeError('Addon did not enable')
            if args.install:
                prefs = Path(bpy.utils.user_resource('CONFIG')) / 'userpref.blend'
                if prefs.exists():
                    shutil.copy2(prefs, str(prefs) + '.backup-' + str(time.time_ns()))
                bpy.ops.wm.save_userpref()
                result['enabled'] = True
        result['addon_ok'] = True
        result['protocol'] = getattr(blender_mcp, 'ADDON_PROTOCOL_VERSION', None)
    except Exception as exc:
        result['addon_error'] = '{}: {}'.format(type(exc).__name__, exc)
    print('DEPENDENCY_PROBE=' + json.dumps(result))


if __name__ == '__main__':
    main()
