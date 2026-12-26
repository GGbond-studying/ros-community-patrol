import contextlib
import hashlib
import io
import json
from pathlib import Path
import tarfile
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import setup_dependencies as setup


class DependencySetupTest(unittest.TestCase):
    def setUp(self):
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)

    def archive(self, name='bundle/blender', link=None):
        path = self.root / 'archive.tar'
        with tarfile.open(path, 'w') as bundle:
            info = tarfile.TarInfo(name)
            if link:
                info.type = tarfile.SYMTYPE
                info.linkname = link
                bundle.addfile(info)
            else:
                info.size = 2
                bundle.addfile(info, io.BytesIO(b'ok'))
        return path, hashlib.sha256(path.read_bytes()).hexdigest()

    def test_verified_archive_extracts(self):
        archive, digest = self.archive()
        setup.extract_verified(archive, self.root / 'output', digest)
        self.assertEqual((self.root / 'output/bundle/blender').read_bytes(), b'ok')

    def test_hash_mismatch_does_not_extract(self):
        archive, _ = self.archive()
        with self.assertRaisesRegex(ValueError, 'SHA256'):
            setup.extract_verified(archive, self.root / 'output', '0' * 64)
        self.assertFalse((self.root / 'output').exists())

    def test_archive_path_traversal_is_rejected(self):
        archive, digest = self.archive('../outside')
        with self.assertRaisesRegex(ValueError, 'Unsafe archive path'):
            setup.extract_verified(archive, self.root / 'output', digest)
        self.assertFalse((self.root / 'outside').exists())

    def test_archive_external_symlink_is_rejected(self):
        archive, digest = self.archive('link', '/etc')
        with self.assertRaisesRegex(ValueError, 'Unsafe archive link'):
            setup.extract_verified(archive, self.root / 'output', digest)

    def test_discovery_preserves_explicit_path_with_spaces(self):
        binary = self.root / 'Blender 中文 path'
        binary.touch()
        self.assertEqual(setup.find_blender(str(binary), self.root), binary)
        with self.assertRaises(FileNotFoundError):
            setup.find_blender(str(binary) + '-missing', self.root)

    def test_check_mode_never_bootstraps_uv(self):
        with patch.object(setup.shutil, 'which', return_value=None), patch.object(setup, 'download') as download:
            with self.assertRaises(FileNotFoundError):
                setup.ensure_uv(self.root / 'new', True)
            download.assert_not_called()
        self.assertFalse((self.root / 'new').exists())

    def test_check_mode_never_creates_python_environment(self):
        with patch.object(setup, 'run') as run:
            with self.assertRaises(FileNotFoundError):
                setup.ensure_python(Path('/uv'), self.root, True)
            run.assert_not_called()

    def test_existing_environment_is_reused_and_checked(self):
        python = self.root / 'venv/bin/python'
        python.parent.mkdir(parents=True)
        python.touch()
        with patch.object(setup, 'run', return_value='{"mcp":"2.1.9"}') as run:
            actual, info = setup.ensure_python('/uv', self.root, True)
            self.assertEqual(actual, python)
            self.assertEqual(info['mcp'], '2.1.9')
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args[0][0][1], '-c')

    def test_fragmented_live_reply_is_assembled_without_scene_mutation(self):
        client = MagicMock()
        client.recv.side_effect = [b'{"status":"success",', b'"result":{"objects":[]}}']
        with patch.object(setup.socket, 'create_connection') as connect:
            connect.return_value.__enter__.return_value = client
            self.assertEqual(setup.live_bridge('127.0.0.1', 9876), {'objects': []})
        command = json.loads(client.sendall.call_args[0][0])
        self.assertEqual(command, {'type': 'get_scene_info', 'params': {}})

    def test_open_port_with_wrong_protocol_is_not_healthy(self):
        client = MagicMock()
        client.recv.side_effect = [b'{"status":"error"}']
        with patch.object(setup.socket, 'create_connection') as connect:
            connect.return_value.__enter__.return_value = client
            with self.assertRaises(RuntimeError):
                setup.live_bridge('127.0.0.1', 9876)

    def test_summary_exit_status_and_json(self):
        with contextlib.redirect_stdout(io.StringIO()):
            report = setup.Report()
            report.add('Blender connection', 'WARN', 'not running')
            self.assertEqual(report.finish(), 0)
            self.assertEqual(report.finish(require_live=True), 2)
            report.add('Python', 'FAIL', 'missing')
            output = self.root / 'status.json'
            self.assertEqual(report.finish(output, True), 1)
            self.assertEqual(json.loads(output.read_text())['exit_code'], 1)

    def test_blender_crash_without_marker_cannot_pass(self):
        with self.assertRaises(RuntimeError):
            setup.marker('Blender quit without running script')

    def test_install_blender_uses_verified_staging_and_reuses_no_partial_output(self):
        def fake_extract(archive, target, digest):
            self.assertEqual(digest, setup.BLENDER_SHA256)
            binary = target / setup.BLENDER_ARCHIVE[:-7] / 'blender'
            binary.parent.mkdir()
            binary.touch()
        with patch.object(setup.platform, 'system', return_value='Linux'), \
                patch.object(setup.platform, 'machine', return_value='x86_64'), \
                patch.object(setup, 'download'), \
                patch.object(setup, 'extract_verified', side_effect=fake_extract):
            executable = setup.install_blender(self.root)
            self.assertTrue(executable.is_file())
            self.assertEqual(executable.parent.parent, self.root)

    def test_download_failure_removes_partial_file(self):
        target = self.root / 'download'
        partial = self.root / 'download.part'
        partial.write_text('incomplete')
        with patch.object(setup.shutil, 'which', return_value='/curl'), \
                patch.object(setup, 'run', side_effect=RuntimeError('network failed')):
            with self.assertRaises(RuntimeError):
                setup.download('https://example.test/file', target)
        self.assertFalse(partial.exists())
        self.assertFalse(target.exists())

    def test_gazebo_255_version_exit_still_requires_valid_sdf(self):
        version = MagicMock(returncode=255, stdout='',
                            stderr='Gazebo multi-robot simulator, version 11.15.1')
        with patch.object(setup.shutil, 'which', side_effect=lambda name: '/usr/bin/' + name), \
                patch.object(setup.subprocess, 'run', return_value=version), \
                patch.object(setup, 'run', return_value='Check complete') as run:
            self.assertIn('11.15.1', setup.gazebo_check())
            self.assertEqual(run.call_args[0][0][1:3], ['sdf', '-k'])
            run.side_effect = RuntimeError('SDF error')
            with self.assertRaises(RuntimeError):
                setup.gazebo_check()

    def test_gazebo_missing_reports_failure(self):
        with patch.object(setup.shutil, 'which', return_value=None):
            with self.assertRaises(FileNotFoundError):
                setup.gazebo_check()

    def test_installer_cli_check_does_not_request_mutations(self):
        python = self.root / 'venv/bin/python'
        packages = {'pillow': '12', 'mcp': '2', 'addon': '/addon.py', 'protocol': 13}
        info = {'version': '5.2', 'scripts': '/scripts', 'addon': '/addon.py',
                'addon_ok': True, 'enabled': True, 'protocol': 13}
        with patch.object(setup, 'ensure_uv', return_value=Path('/uv')) as uv, \
                patch.object(setup, 'ensure_python', return_value=(python, packages)) as ensure_python, \
                patch.object(setup, 'find_blender', return_value=Path('/blender')), \
                patch.object(setup, 'probe_blender', return_value=info) as blender, \
                patch.object(setup, 'run', return_value='DEPENDENCY_PROBE={"tools":9}'), \
                patch.object(setup, 'live_bridge', return_value={}), \
                patch.object(setup, 'gazebo_check', return_value='Gazebo 11'), \
                patch.object(setup, 'install_system') as system, \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(setup.main(['--check', '--with-gazebo', '--prefix', str(self.root)]), 0)
            self.assertTrue(uv.call_args[0][1])
            self.assertTrue(ensure_python.call_args[0][2])
            self.assertFalse(blender.call_args[0][1])
            system.assert_not_called()

    def test_dependency_failure_still_prints_other_diagnostics(self):
        with patch.object(setup, 'ensure_uv', side_effect=RuntimeError('offline')), \
                patch.object(setup, 'find_blender', return_value=None), \
                patch.object(setup, 'live_bridge', side_effect=OSError('not running')), \
                patch.object(setup, 'gazebo_check', side_effect=FileNotFoundError('missing')), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(setup.main(['--check']), 1)
            self.assertIn('Blender connection', output.getvalue())
            self.assertIn('Gazebo Classic', output.getvalue())

    def test_process_failure_is_not_silenced(self):
        result = MagicMock(returncode=1, stderr='error message', stdout='')
        with patch.object(setup.subprocess, 'run', return_value=result):
            with self.assertRaisesRegex(RuntimeError, 'error message'):
                setup.run(['/binary', 'path with spaces'])

    def test_uv_bootstrap_is_user_scoped(self):
        with patch.object(setup.shutil, 'which', return_value=None), \
                patch.object(setup, 'download') as download, \
                patch.object(setup, 'run', return_value='uv') as run:
            actual = setup.ensure_uv(self.root, False)
            self.assertEqual(actual, self.root / 'bin/uv')
            self.assertEqual(download.call_count, 1)
            install_call = run.call_args_list[0]
            self.assertEqual(install_call.kwargs['env']['UV_UNMANAGED_INSTALL'], str(self.root / 'bin'))

    def test_system_install_uses_noninteractive_sudo(self):
        with patch.object(setup.shutil, 'which', return_value='/usr/bin/apt-get'), \
                patch.object(setup.os, 'geteuid', return_value=1000), \
                patch.object(setup, 'run') as run:
            setup.install_system()
            self.assertEqual(run.call_args_list[0].args[0], ['sudo', '-n', 'apt-get', 'update'])
            self.assertIn('gazebo', run.call_args_list[1].args[0])

    def test_blender_probe_requests_nonzero_exit_on_python_error(self):
        with patch.object(setup, 'run', return_value='DEPENDENCY_PROBE={"addon_ok":true}') as run:
            self.assertTrue(setup.probe_blender('/blender', True, '/source.py')['addon_ok'])
            command = run.call_args.args[0]
            self.assertIn('--python-exit-code', command)
            self.assertIn('--install', command)

    def test_install_environment_requests_pinned_package(self):
        with patch.object(setup, 'run', side_effect=['', '', '{"mcp":"2.1.9"}']) as run:
            setup.ensure_python('/uv', self.root, False)
            self.assertIn('3.11', run.call_args_list[0].args[0])
            self.assertIn(setup.MCP_PACKAGE, run.call_args_list[1].args[0])


if __name__ == '__main__':
    unittest.main()
