#!/usr/bin/env python3
"""
AMR-POLEBOT Modular "Lego" Plugin Manager (v1.0.0)

Loads built-in algorithms from `config/plugins_registry.yaml` and automatically
discovers third-party / student ROS 2 plugin manifests dropped into
`config/plugins.d/*.yaml` without requiring edits to core AMR Brain files.

Supports 4 isolated modular slots:
  - motion_control     (Local Controller -> /cmd_vel)
  - path_planning      (Global Planner   -> /planned_path or /plan)
  - obstacle_avoidance (Reactive Layer   -> /cmd_vel or costmap)
  - slam_method        (SLAM / Mapping   -> /map + map->odom TF)

CLI Usage:
  ros2 run polebot_bringup plugin_manager.py list
  ros2 run polebot_bringup plugin_manager.py validate
  ros2 run polebot_bringup plugin_manager.py activate motion_control pid_scurve
  ros2 run polebot_bringup plugin_manager.py reset
"""

import glob
import json
import os
import signal
import subprocess
import sys
import threading

import yaml

VALID_CATEGORIES = (
    'motion_control',
    'path_planning',
    'obstacle_avoidance',
    'slam_method',
)


def _find_bringup_config_dir() -> str:
    """Locate `polebot_bringup/config` (prefers live source dir for hot drop-in)."""
    env_dir = os.environ.get('POLEBOT_PLUGIN_CONFIG_DIR')
    if env_dir and os.path.isdir(env_dir):
        return env_dir

    # Walk upward from this script to check workspace source tree first
    cur = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        direct = os.path.join(cur, 'config', 'plugins_registry.yaml')
        if os.path.isfile(direct):
            return os.path.join(cur, 'config')
        src_cand = os.path.join(cur, 'src', 'polebot_bringup', 'config', 'plugins_registry.yaml')
        if os.path.isfile(src_cand):
            return os.path.join(cur, 'src', 'polebot_bringup', 'config')
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent

    # Fallback to installed ament share directory
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('polebot_bringup'), 'config')
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')


class PolebotPluginManager:
    """Thread-safe registry loader & isolated process manager for modular plugins."""

    def __init__(self, sim_mode: bool = False, config_dir: str = None):
        self.sim_mode = bool(sim_mode)
        self.config_dir = config_dir or _find_bringup_config_dir()
        self._lock = threading.RLock()
        self._categories = {}
        self._plugins = {}      # {category: {id: manifest_dict}}
        self._warnings = []
        self._active = {}       # {category: plugin_id}
        self._processes = {}    # {category: subprocess.Popen}
        self.reload()

    def reload(self):
        """Reload core registry + all drop-in manifests in `plugins.d/*.yaml`."""
        with self._lock:
            warnings = []
            categories = {}
            plugins = {cat: {} for cat in VALID_CATEGORIES}

            reg_path = os.path.join(self.config_dir, 'plugins_registry.yaml')
            if os.path.isfile(reg_path):
                try:
                    with open(reg_path, 'r', encoding='utf-8') as f:
                        reg = yaml.safe_load(f) or {}
                    categories = reg.get('categories', {}) or {}
                    for raw in reg.get('plugins', []) or []:
                        self._register_manifest(raw, reg_path, plugins, warnings, is_core=True)
                except Exception as exc:
                    warnings.append(f'Failed to parse {reg_path}: {exc}')
            else:
                warnings.append(f'Core plugin registry not found at {reg_path}')

            # Load drop-in manifests from config/plugins.d/*.yaml and *.yml
            dropin_dir = os.path.join(self.config_dir, 'plugins.d')
            if os.path.isdir(dropin_dir):
                files = sorted(
                    glob.glob(os.path.join(dropin_dir, '*.yaml'))
                    + glob.glob(os.path.join(dropin_dir, '*.yml'))
                )
                for mf_path in files:
                    try:
                        with open(mf_path, 'r', encoding='utf-8') as f:
                            doc = yaml.safe_load(f)
                        if not doc:
                            continue
                        items = doc.get('plugins', [doc]) if isinstance(doc, dict) else (doc if isinstance(doc, list) else [])
                        for raw in items:
                            self._register_manifest(raw, mf_path, plugins, warnings, is_core=False)
                    except Exception as exc:
                        warnings.append(f'Skipped malformed manifest {os.path.basename(mf_path)}: {exc}')

            self._categories = categories
            self._plugins = plugins
            self._warnings = warnings

            # Initialize active defaults cleanly without disturbing already-active valid plugins
            for cat in VALID_CATEGORIES:
                default_id = (categories.get(cat) or {}).get('default_id')
                if not default_id and plugins[cat]:
                    default_id = next(iter(plugins[cat].keys()))
                cur_active = self._active.get(cat)
                if cur_active not in plugins[cat]:
                    self._active[cat] = default_id

    def _register_manifest(self, raw, source_path: str, plugins_map: dict, warnings: list, is_core: bool):
        if not isinstance(raw, dict):
            warnings.append(f'{os.path.basename(source_path)}: entry is not a mapping')
            return
        pid = str(raw.get('id', '')).strip()
        cat = str(raw.get('category', '')).strip()
        mode = str(raw.get('mode', 'launch')).strip().lower()

        if not pid:
            warnings.append(f'{os.path.basename(source_path)}: missing required field `id`')
            return
        if cat not in VALID_CATEGORIES:
            warnings.append(f'{os.path.basename(source_path)} ({pid}): invalid category `{cat}`')
            return
        if mode == 'launch':
            if not raw.get('package') or not raw.get('launch_file'):
                warnings.append(
                    f'{os.path.basename(source_path)} ({pid}): mode=launch requires `package` and `launch_file`'
                )
                return
        elif mode == 'executable':
            if not raw.get('package') or not raw.get('executable'):
                warnings.append(
                    f'{os.path.basename(source_path)} ({pid}): mode=executable requires `package` and `executable`'
                )
                return
        elif mode != 'native':
            warnings.append(f'{os.path.basename(source_path)} ({pid}): unsupported mode `{mode}`')
            return

        # Protect built-in core entries from accidental overwrite by drop-in files
        existing = plugins_map[cat].get(pid)
        if existing and existing.get('builtin') and not is_core:
            warnings.append(
                f'{os.path.basename(source_path)} ({pid}): cannot override core built-in plugin `{pid}`'
            )
            return

        entry = {
            'id': pid,
            'category': cat,
            'name': str(raw.get('name', pid)),
            'badge': str(raw.get('badge', 'Core Standard' if is_core else 'Drop-in Plugin')),
            'author': str(raw.get('author', 'Unknown')),
            'version': str(raw.get('version', '0.1.0')),
            'builtin': bool(raw.get('builtin', is_core)),
            'mode': mode,
            'package': raw.get('package', ''),
            'launch_file': raw.get('launch_file', ''),
            'executable': raw.get('executable', ''),
            'launch_args': raw.get('launch_args', {}) or {},
            'supports_sim_time': bool(raw.get('supports_sim_time', True)),
            'description': str(raw.get('description', '')),
            'params': raw.get('params', {}) or {},
            'source_file': os.path.basename(source_path),
        }
        plugins_map[cat][pid] = entry

    def _prune_exited(self):
        for cat, proc in list(self._processes.items()):
            if proc is not None and proc.poll() is not None:
                self._processes[cat] = None

    def _stop_category_locked(self, category: str):
        proc = self._processes.get(category)
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=2.5)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        self._processes[category] = None

    def get_catalog(self, reload_disk: bool = True) -> dict:
        """Return JSON-serializable snapshot of all categories, plugins, and active states."""
        with self._lock:
            if reload_disk:
                self.reload()
            self._prune_exited()
            cats_out = {}
            for cat in VALID_CATEGORIES:
                meta = self._categories.get(cat, {})
                proc = self._processes.get(cat)
                running = proc is not None and proc.poll() is None
                cats_out[cat] = {
                    'title': meta.get('title', cat),
                    'description': meta.get('description', ''),
                    'default_id': meta.get('default_id', ''),
                    'standard_topics': meta.get('standard_topics', {}),
                    'active_id': self._active.get(cat, ''),
                    'process_running': running,
                    'plugins': list(self._plugins.get(cat, {}).values()),
                }
            return {
                'config_dir': self.config_dir,
                'dropin_dir': os.path.join(self.config_dir, 'plugins.d'),
                'sim_mode': self.sim_mode,
                'categories': cats_out,
                'warnings': list(self._warnings),
            }

    def build_command(self, plugin: dict) -> list:
        mode = plugin['mode']
        if mode == 'native':
            return []
        if mode == 'launch':
            cmd = ['ros2', 'launch', plugin['package'], plugin['launch_file']]
            for k, v in (plugin.get('launch_args') or {}).items():
                cmd.append(f'{k}:={v}')
            if plugin.get('supports_sim_time', True):
                cmd.append(f'use_sim_time:={"true" if self.sim_mode else "false"}')
            return cmd
        if mode == 'executable':
            cmd = ['ros2', 'run', plugin['package'], plugin['executable']]
            if plugin.get('supports_sim_time', True) and self.sim_mode:
                cmd.extend(['--ros-args', '-p', 'use_sim_time:=true'])
            return cmd
        return []

    def activate(self, category: str, plugin_id: str) -> dict:
        """Stop previous plugin in `category` and start `plugin_id` in its own process group."""
        with self._lock:
            self.reload()
            if category not in VALID_CATEGORIES:
                return {'status': 'error', 'message': f'Unknown category: {category}'}
            plugin = self._plugins.get(category, {}).get(plugin_id)
            if not plugin:
                return {'status': 'error', 'message': f'Plugin `{plugin_id}` not found in `{category}`'}

            # Always stop any existing external process in this category first
            self._stop_category_locked(category)

            cmd = self.build_command(plugin)
            if cmd:
                try:
                    self._processes[category] = subprocess.Popen(cmd, preexec_fn=os.setsid)
                except Exception as exc:
                    default_id = (self._categories.get(category) or {}).get('default_id', '')
                    self._active[category] = default_id
                    return {'status': 'error', 'message': f'Failed to launch plugin `{plugin_id}`: {exc}'}

            self._active[category] = plugin_id
            return {
                'status': 'success',
                'category': category,
                'active_id': plugin_id,
                'command': cmd,
                'message': f'Activated {category} -> {plugin["name"]} ({plugin_id})',
            }

    def stop_category(self, category: str) -> dict:
        with self._lock:
            if category not in VALID_CATEGORIES:
                return {'status': 'error', 'message': f'Unknown category: {category}'}
            self._stop_category_locked(category)
            default_id = (self._categories.get(category) or {}).get('default_id', '')
            self._active[category] = default_id
            return {
                'status': 'success',
                'category': category,
                'active_id': default_id,
                'message': f'Reverted {category} to core default ({default_id})',
            }

    def reset_all(self) -> dict:
        """Emergency/clean reset: stop all external plugins and restore Core Standard OK."""
        with self._lock:
            for cat in VALID_CATEGORIES:
                self._stop_category_locked(cat)
                self._active[cat] = (self._categories.get(cat) or {}).get('default_id', '')
            return {
                'status': 'success',
                'active': dict(self._active),
                'message': 'All external plugins stopped. Reverted to Core Standard OK.',
            }

    def shutdown(self):
        self.reset_all()


def _print_cli_list(catalog: dict):
    print('========================================================================')
    print('  AMR-POLEBOT Modular Plugin Registry')
    print(f"  Drop-in folder: {catalog['dropin_dir']}")
    print('========================================================================')
    for cat, info in catalog['categories'].items():
        print(f"\n[{cat}] — {info['title']}")
        for p in info['plugins']:
            tag = 'CORE  ' if p['builtin'] else 'DROPIN'
            mode = p['mode']
            pkg = f" ({p['package']}/{p['launch_file'] or p['executable']})" if p['package'] else ''
            print(f"  - {p['id']:22s} [{tag}] ({mode}) {p['name']}{pkg}")
    if catalog['warnings']:
        print('\nWarnings:')
        for w in catalog['warnings']:
            print(f'  ! {w}')
    print('========================================================================')


def main():
    args = sys.argv[1:]
    sim_mode = os.environ.get('POLEBOT_SIM_MODE', '0').lower() in ('1', 'true', 'yes') or '--sim' in args
    args = [a for a in args if a != '--sim']
    as_json = '--json' in args
    args = [a for a in args if a != '--json']

    cmd = args[0] if args else 'list'
    mgr = PolebotPluginManager(sim_mode=sim_mode)

    if cmd == 'list':
        cat = mgr.get_catalog()
        if as_json:
            print(json.dumps(cat, indent=2))
        else:
            _print_cli_list(cat)
        return

    if cmd == 'validate':
        cat = mgr.get_catalog()
        if cat['warnings']:
            print('Validation FAILED with warnings:')
            for w in cat['warnings']:
                print(f'  - {w}')
            sys.exit(1)
        total = sum(len(c['plugins']) for c in cat['categories'].values())
        print(f'Validation OK: {total} plugin(s) registered across {len(cat["categories"])} categories.')
        return

    if cmd == 'activate' and len(args) >= 3:
        category, plugin_id = args[1], args[2]
        res = mgr.activate(category, plugin_id)
        print(json.dumps(res, indent=2) if as_json else res['message'])
        if res.get('status') == 'success' and res.get('command'):
            print('Plugin running in foreground (Ctrl+C to stop and revert to core)...')
            try:
                mgr._processes[category].wait()
            except KeyboardInterrupt:
                mgr.reset_all()
        return

    if cmd == 'reset':
        res = mgr.reset_all()
        print(json.dumps(res, indent=2) if as_json else res['message'])
        return

    print('Usage: plugin_manager.py [list|validate|activate <category> <plugin_id>|reset] [--sim] [--json]')
    sys.exit(2)


if __name__ == '__main__':
    main()
