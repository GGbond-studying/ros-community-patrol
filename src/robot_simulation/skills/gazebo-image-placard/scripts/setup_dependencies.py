#!/usr/bin/env python3
"""安装并检查 Gazebo 图片建模依赖（Linux，Python 3.8+）。"""

import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import socket
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.request
from pathlib import Path


SCRIPTS = Path(__file__).resolve().parent
DEFAULT_PREFIX = Path.home() / '.local/share/gazebo-image-placard'
BLENDER_ARCHIVE = 'blender-4.5.3-linux-x64.tar.xz'
BLENDER_SHA256 = '975c58fcb244273838534bba771e64ad87739216b0f9b39a888531a49a72d845'
BLENDER_BASES = ('https://download.blender.org/release/Blender4.5/',
                 'https://mirrors.ocf.berkeley.edu/blender/release/Blender4.5/')
MCP_PACKAGE = 'mcp-for-blender==2.1.9'


def run(command, timeout=180, env=None):
    result = subprocess.run([str(part) for part in command], capture_output=True,
                            text=True, timeout=timeout, env=env)
    if result.returncode:
        raise RuntimeError('{} failed ({}): {}'.format(
            Path(str(command[0])).name, result.returncode,
            (result.stderr or result.stdout)[-1800:].strip()))
    return result.stdout


def download(url, path):
    # curl 能兼容部分 CDN 对 Python urllib 的限制；失败后不留下完整文件名。
    partial = path.with_suffix(path.suffix + '.part')
    try:
        if shutil.which('curl'):
            run(['curl', '-fL', '--retry', '2', '--connect-timeout', '20',
                 '--max-time', '900', '-o', partial, url], timeout=930)
        else:
            req = urllib.request.Request(url, headers={'User-Agent': 'gazebo-image-placard/1'})
            with urllib.request.urlopen(req, timeout=30) as response, partial.open('wb') as output:
                shutil.copyfileobj(response, output)
        partial.replace(path)
    finally:
        if partial.exists():
            partial.unlink()


def extract_verified(archive, destination, expected_hash):
    digest = hashlib.sha256()
    with archive.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    if digest.hexdigest() != expected_hash:
        raise ValueError('Blender SHA256 mismatch; archive was not extracted')
    with tarfile.open(archive) as bundle:
        base = destination.resolve()
        for member in bundle.getmembers():
            target = (base / member.name).resolve()
            if base not in target.parents and target != base:
                raise ValueError('Unsafe archive path')
            if member.issym() or member.islnk():
                parent = target.parent if member.issym() else base
                link = (parent / member.linkname).resolve()
                if base not in link.parents and link != base:
                    raise ValueError('Unsafe archive link')
            elif not (member.isfile() or member.isdir()):
                raise ValueError('Unsupported archive member')
        bundle.extractall(destination)


def find_blender(explicit, prefix):
    if explicit:
        candidate = Path(explicit).expanduser().resolve()
        if not candidate.is_file():
            raise FileNotFoundError(candidate)
        return candidate
    candidates = [shutil.which('blender')]
    for root in (prefix, Path.home() / '桌面', Path.home() / 'Desktop',
                 Path.home() / '.local/opt', Path('/opt')):
        candidates.extend(sorted(root.glob('blender*/blender'), reverse=True))
    for candidate in candidates:
        if candidate and os.access(str(candidate), os.X_OK):
            return Path(candidate).resolve()
    return None


def install_blender(prefix):
    if platform.system() != 'Linux' or platform.machine() not in ('x86_64', 'AMD64'):
        raise RuntimeError('Automatic Blender download supports Linux x86_64; use --blender PATH')
    prefix.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='blender-install-', dir=str(prefix)) as scratch:
        archive = Path(scratch) / BLENDER_ARCHIVE
        errors = []
        for base in BLENDER_BASES:
            try:
                download(base + BLENDER_ARCHIVE, archive)
                extract_verified(archive, Path(scratch), BLENDER_SHA256)
                source = Path(scratch) / BLENDER_ARCHIVE[:-7]
                target = prefix / source.name
                if target.exists():
                    raise FileExistsError('Incomplete installation exists: ' + str(target))
                source.rename(target)
                return target / 'blender'
            except (OSError, RuntimeError, ValueError, tarfile.TarError) as exc:
                errors.append(str(exc))
        raise RuntimeError('; '.join(errors))


def ensure_uv(prefix, check):
    executable = shutil.which('uv') or str(prefix / 'bin/uv')
    if not Path(executable).is_file():
        if check:
            raise FileNotFoundError('uv missing; run without --check')
        prefix.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory() as scratch:
            installer = Path(scratch) / 'uv-install.sh'
            download('https://astral.sh/uv/0.12.23/install.sh', installer)
            env = dict(os.environ, UV_UNMANAGED_INSTALL=str(prefix / 'bin'),
                       UV_NO_MODIFY_PATH='1')
            run(['sh', installer], timeout=240, env=env)
    run([executable, '--version'])
    return Path(executable).resolve()


def ensure_python(uv, prefix, check):
    python = prefix / 'venv/bin/python'
    if not python.exists():
        if check:
            raise FileNotFoundError('Managed Python environment missing; run without --check')
        run([uv, 'venv', '--python', '3.11', prefix / 'venv'], timeout=600)
    if not check:
        run([uv, 'pip', 'install', '--python', python, MCP_PACKAGE, 'Pillow>=10,<13'], timeout=600)
    code = ('import PIL, mcp, blender_mcp; from importlib.metadata import version; '
            'from blender_mcp.addon_manager import get_bundled_addon_path, EXPECTED_ADDON_PROTOCOL_VERSION; '
            'import json; print(json.dumps(dict(pillow=PIL.__version__, '
            'mcp=version("mcp-for-blender"), addon=str(get_bundled_addon_path()), '
            'protocol=EXPECTED_ADDON_PROTOCOL_VERSION)))')
    return python, json.loads(run([python, '-c', code]))


def marker(output):
    for line in output.splitlines():
        if line.startswith('DEPENDENCY_PROBE='):
            return json.loads(line.split('=', 1)[1])
    raise RuntimeError('Process returned no diagnostic result')


def probe_blender(blender, install=False, addon_source=None):
    command = [blender, '--background', '--python-exit-code', '1',
               '--python', SCRIPTS / 'probe_blender.py', '--']
    if install:
        command.append('--install')
    if addon_source:
        command.extend(['--addon-source', addon_source])
    return marker(run(command, timeout=90))


def live_bridge(host, port):
    # 仅使用读取场景信息的命令，不发送 execute_code。
    deadline = time.monotonic() + 8
    with socket.create_connection((host, port), timeout=3) as client:
        client.sendall(json.dumps({'type': 'get_scene_info', 'params': {}}).encode())
        data = bytearray()
        while time.monotonic() < deadline and len(data) < 8 * 1024 * 1024:
            client.settimeout(max(0.1, deadline - time.monotonic()))
            packet = client.recv(65536)
            if not packet:
                break
            data.extend(packet)
            try:
                result = json.loads(data)
            except (ValueError, UnicodeDecodeError):
                continue
            if not isinstance(result, dict) or result.get('status') != 'success' or not isinstance(result.get('result'), dict):
                raise RuntimeError('Port responded but Blender scene query failed')
            return result['result']
    raise RuntimeError('Port responded but did not return a complete Blender response')


def gazebo_check():
    server = shutil.which('gzserver')
    gz = shutil.which('gz')
    if not server or not gz:
        raise FileNotFoundError('Gazebo Classic missing; optionally use --with-gazebo on Ubuntu/Debian')
    # Gazebo 11 的 --version 会打印版本后返回 255；还需实际解析 SDF 才算正常。
    result = subprocess.run([server, '--version'], capture_output=True, text=True, timeout=20)
    match = re.search(r'Gazebo multi-robot simulator, version (\d+\.\d+\.\d+)',
                      result.stdout + result.stderr)
    if not match or result.returncode not in (0, 255):
        raise RuntimeError('gzserver version probe failed')
    version = match.group(0)
    with tempfile.TemporaryDirectory() as scratch:
        sdf = Path(scratch) / 'probe.sdf'
        sdf.write_text('<sdf version="1.6"><model name="probe"><static>true</static>'
                       '<link name="body"/></model></sdf>')
        run([gz, 'sdf', '-k', sdf])
    return version


def install_system():
    if not shutil.which('apt-get'):
        raise RuntimeError('--with-gazebo requires an apt-based system')
    privilege = [] if os.geteuid() == 0 else ['sudo', '-n']
    # 不添加软件源或更改发行版；没有候选包时明确失败。
    run(privilege + ['apt-get', 'update'], timeout=600)
    run(privilege + ['apt-get', 'install', '-y', 'gazebo', 'libgl1', 'libxrender1',
                     'libxi6', 'libxkbcommon0', 'libsm6'], timeout=900)


class Report:
    def __init__(self):
        self.rows = []

    def add(self, name, status, detail):
        self.rows.append({'name': name, 'status': status, 'detail': str(detail)})
        print('[{}] {}: {}'.format(status, name, detail), flush=True)

    def step(self, name, action, failure='FAIL'):
        print('[CHECK] ' + name, flush=True)
        try:
            return action()
        except (OSError, RuntimeError, ValueError, tarfile.TarError, subprocess.SubprocessError) as exc:
            self.add(name, failure, str(exc))
            return None

    def finish(self, json_path=None, require_live=False):
        failed = any(row['status'] == 'FAIL' for row in self.rows)
        live = any(row['name'] == 'Blender connection' and row['status'] == 'OK' for row in self.rows)
        code = 1 if failed else (2 if require_live and not live else 0)
        print('\n结果：{}；实时 Blender 连接：{}；退出码：{}'.format(
            '存在失败项' if failed else '安装/检查完成（请查看 WARN 项）',
            '正常' if live else '未确认', code))
        if json_path:
            try:
                Path(json_path).write_text(json.dumps({'exit_code': code, 'checks': self.rows},
                                                     ensure_ascii=False, indent=2), encoding='utf-8')
            except OSError as exc:
                print('[FAIL] JSON output: ' + str(exc), file=sys.stderr)
                return 1
        return code


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='仅诊断，不下载、安装或保存配置')
    parser.add_argument('--prefix', type=Path, default=DEFAULT_PREFIX)
    parser.add_argument('--blender', help='指定已有 Blender 可执行文件')
    parser.add_argument('--with-gazebo', action='store_true', help='缺少 Gazebo Classic 时尝试 apt 安装')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=9876)
    parser.add_argument('--require-live', action='store_true', help='未连接 Blender 时返回退出码 2')
    parser.add_argument('--json', type=Path, help='额外输出 JSON 状态文件')
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535:
        parser.error('--port must be between 1 and 65535')
    args.prefix = args.prefix.expanduser().resolve()
    report = Report()
    print('模式：{}；安装目录：{}'.format('只检查' if args.check else '安装缺失依赖并检查', args.prefix), flush=True)
    uv = report.step('uv', lambda: ensure_uv(args.prefix, args.check))
    python, packages = None, None
    if uv:
        report.add('uv', 'OK', uv)
        result = report.step('Python / Pillow / MCP', lambda: ensure_python(uv, args.prefix, args.check))
        if result:
            python, packages = result
            report.add('Python / Pillow / MCP', 'OK', '{}; Pillow {}; MCP {}'.format(
                python, packages['pillow'], packages['mcp']))
    blender = report.step('Blender discovery', lambda: find_blender(args.blender, args.prefix))
    if not blender and not args.blender and not args.check:
        blender = report.step('Blender download (SHA256 verified)', lambda: install_blender(args.prefix))
    if blender:
        info = report.step('Blender bpy / addon', lambda: probe_blender(
            blender, not args.check and bool(packages), packages['addon'] if packages else None))
        if info:
            report.add('Blender bpy', 'OK', '{} ({})'.format(blender, info['version']))
            if not info['addon_ok'] and not args.check and python:
                # requests 安装到 Blender 用户模块目录，不改 Blender 自带 Python。
                modules = Path(info['scripts']) / 'modules'
                repaired = report.step('Blender requests', lambda: run([
                    uv, 'pip', 'install', '--python', python, '--target', modules, 'requests>=2.31,<3']))
                if repaired is not None:
                    info = report.step('Blender addon recheck', lambda: probe_blender(blender, True, packages['addon']))
            if info:
                report.add('Blender addon', 'OK' if info['addon_ok'] else 'FAIL',
                           info.get('addon_error', info['addon']))
                if info['addon_ok'] and not info['enabled']:
                    report.add('Addon activation', 'WARN', '插件可加载但未持久启用；运行安装模式')
                if packages and info.get('protocol') != packages['protocol']:
                    report.add('Addon protocol', 'WARN',
                               '现有插件协议 {}，安装的 MCP 期望 {}；保留现有插件，未覆盖。'.format(
                                   info.get('protocol'), packages['protocol']))
    else:
        report.add('Blender', 'FAIL', '未找到；运行安装模式，或使用 --blender PATH')
    if python:
        managed = {'command': str(python.parent / 'mcp-for-blender'), 'args': [],
                   'env': {'DISABLE_TELEMETRY': 'true', 'BLENDER_HOST': args.host, 'BLENDER_PORT': str(args.port)}}
        result = report.step('MCP stdio handshake', lambda: marker(run([
            python, SCRIPTS / 'probe_mcp.py', json.dumps(managed)], timeout=60)))
        if result:
            report.add('MCP stdio handshake', 'OK', '{} tools; initialize + tools/list passed'.format(result['tools']))
        print('MCP 客户端 stdio 配置：' + json.dumps(managed, ensure_ascii=False), flush=True)
    scene = report.step('Blender connection', lambda: live_bridge(args.host, args.port), failure='WARN')
    if scene is not None:
        report.add('Blender connection', 'OK', '{}:{}; get_scene_info 成功'.format(args.host, args.port))
    else:
        print('连接提示：打开 Blender，在侧栏 MCP for Blender 中启动服务；后台建模无需实时 MCP 连接。', flush=True)
    if args.with_gazebo and not args.check and not shutil.which('gzserver'):
        report.step('Gazebo installation', install_system)
    version = report.step('Gazebo Classic / SDF', gazebo_check,
                          failure='FAIL' if args.with_gazebo else 'WARN')
    if version:
        report.add('Gazebo Classic / SDF', 'OK', version)
    return report.finish(args.json, args.require_live)


if __name__ == '__main__':
    sys.exit(main())
