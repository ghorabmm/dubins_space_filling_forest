#!/usr/bin/env python3
"""Prepare and run one standalone Dubins SFF* mission; never invoke DTSP."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import fcntl
import math
import os
from pathlib import Path
import resource
import shutil
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MISSION = ROOT.parent / 'motion_planning/dtsp_obstacle_vg/mission_data/sim/geofence_v3'


def write_yaml(path, data):
    temporary = path.with_suffix('.yaml.tmp')
    temporary.write_text(yaml.safe_dump(data, sort_keys=False))
    temporary.replace(path)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_limited(command, log_path, timeout, memory_bytes):
    """Limit the native process address space and terminate its whole process group."""
    def set_limits():
        resource.setrlimit(resource.RLIMIT_AS, (memory_bytes, memory_bytes))
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))

    start = time.monotonic()
    with log_path.open('w') as log:
        process = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True, preexec_fn=set_limits)
        def terminate_group():
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
        try:
            code = process.wait(timeout=timeout)
            status = 'finished'
        except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
            status = 'timeout' if isinstance(error, subprocess.TimeoutExpired) else 'interrupted'
            terminate_group()
            code = 124 if status == 'timeout' else 130
        except BaseException:
            terminate_group()
            raise
    return code, status, time.monotonic() - start


def plot_result(folder, show=False):
    """Use the supplied plotter, adding equal scaling and a depot marker."""
    os.environ.setdefault('MPLCONFIGDIR', str(folder / 'matplotlib-cache'))
    if not show:
        os.environ['MPLBACKEND'] = 'Agg'
    import runpy
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    files = [folder / 'map.tri', folder / 'goals.tri', folder / 'tour.tri']
    # A failed solver still gets an obstacle/mission plot, with no invented tour.
    if not files[1].exists():
        geometry = yaml.safe_load((folder / 'geometry.yaml').read_text())
        files[1] = folder / 'prepared-goals.tri'
        with files[1].open('w') as stream:
            stream.write('#Cities 2DDubins\n')
            np.savetxt(stream, geometry['cities'], fmt='%.17g')
    files = [p for p in files if p.is_file() and p.stat().st_size > 0]
    geometry = yaml.safe_load((folder / 'geometry.yaml').read_text())
    original_args, original_show = sys.argv, plt.show
    try:
        plt.figure(figsize=(12, 9))
        sys.argv = [str(ROOT / 'tools/plotting.py'), *(str(p) for p in files)]
        plt.show = lambda: None
        runpy.run_path(str(ROOT / 'tools/plotting.py'), run_name='__main__')
        ax = plt.gca()
        ax.set_aspect('equal', adjustable='box')
        ax.get_xaxis().set_visible(True)
        ax.get_yaxis().set_visible(True)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        depot = geometry['cities'][0]
        ax.scatter([depot[0]], [depot[1]], marker='*', s=160, color='crimson', zorder=6)
        raw_fence = np.asarray(geometry.get('raw_geofence', []))
        if raw_fence.size:
            ring = np.vstack([raw_fence, raw_fence[0]])
            ax.plot(ring[:, 0], ring[:, 1], '--', color='orange', linewidth=1)
        validation_path = folder / 'validation.yaml'
        valid = validation_path.exists() and yaml.safe_load(validation_path.read_text()).get('valid', False)
        ax.set_title(f'Dubins SFF*: {geometry.get("mission_id", "mission")}\n'
                     f'{len(geometry["cities"])-1} targets + depot | '
                     + ('validated tour' if valid else 'diagnostic output — not a validated tour'))
        ax.legend(handles=[Patch(color='royalblue', label='Forbidden region (clearance included)'),
                           Line2D([], [], color='black', label='Native SFF* path / targets'),
                           Line2D([], [], marker='*', color='crimson', linestyle='', label='Depot'),
                           Line2D([], [], color='orange', linestyle='--', label='Original geofence')],
                  loc='upper left', fontsize=8)
        plt.savefig(folder / 'tour.png', dpi=170, bbox_inches='tight')
    finally:
        plt.show, sys.argv = original_show, original_args
    if show:
        plt.show()
    else:
        plt.close('all')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mission-dir', type=Path, default=DEFAULT_MISSION)
    parser.add_argument('--output-dir', type=Path, help='New or empty results directory')
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--show', action='store_true', help='Also open the plot window')
    parser.add_argument('--timeout', type=float, default=600)
    parser.add_argument('--memory-gib', type=float, default=4)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--iterations', type=int, default=100000)
    parser.add_argument('--headings', type=int, default=10)
    args = parser.parse_args(argv)
    if (not math.isfinite(args.timeout) or not math.isfinite(args.memory_gib)
            or args.timeout <= 0 or args.memory_gib <= 0 or args.iterations <= 0):
        parser.error('Timeout and memory limits must be finite and positive; iterations must be positive')
    if args.headings < 2 or args.headings % 2:
        parser.error('--headings must be even and at least 2')
    if not 0 <= args.seed < 2**64:
        parser.error('--seed must be an unsigned 64-bit integer')
    mission = args.mission_dir.expanduser().resolve()
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    folder = (args.output_dir or ROOT / 'output' / mission.name / f'run_{stamp}').expanduser().resolve()
    if folder.exists() and any(folder.iterdir()):
        parser.error(f'Refusing to overwrite nonempty results directory: {folder}')
    folder.mkdir(parents=True, exist_ok=True)
    summary = {'mission_dir': str(mission), 'output_dir': str(folder), 'status': 'preparing',
               'baseline_executed': False, 'seed': args.seed, 'heading_count': args.headings,
               'timeout_seconds': args.timeout, 'native_address_space_limit_gib': args.memory_gib,
               'iterations_limit': args.iterations}
    summary_path = folder / 'run-summary.yaml'
    write_yaml(summary_path, summary)
    print(f'Results: {folder}', flush=True)
    try:
        with (folder / 'prepare.log').open('w') as log:
            subprocess.run(['julia', '--startup-file=no', str(ROOT / 'tools/prepare_mission.jl'),
                            '--mission-dir', str(mission), '--output-dir', str(folder)],
                           cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
        config_path = folder / 'mission.yaml'
        config = yaml.safe_load(config_path.read_text())
        config['problem'].update(seed=args.seed, iterations=args.iterations)
        config['algorithm']['dubins-resolution'] = args.headings
        write_yaml(config_path, config)
        geometry_path = folder / 'geometry.yaml'
        geometry = yaml.safe_load(geometry_path.read_text())
        geometry.update(seed=args.seed, heading_count=args.headings)
        write_yaml(geometry_path, geometry)
        summary['source_sha256'] = {str(p.relative_to(ROOT)): sha256(p) for p in
                                    [ROOT / 'tools/run_mission.py', ROOT / 'tools/prepare_mission.jl',
                                     ROOT / 'tools/validate_mission.jl'] if p.exists()}
        summary['config_sha256'] = sha256(config_path)
        summary['git_commit'] = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
        summary['git_dirty'] = bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True))
        if args.prepare_only:
            summary['status'] = 'prepared'
            write_yaml(summary_path, summary)
            print(f'Prepared {config_path}; SFF* and DTSP were not run.')
            return 0
        executable = ROOT / 'release/main'
        if not executable.exists():
            raise RuntimeError('Build the executable first with make -j2 install')
        lkh = ROOT / config['TSP-solver']['path']
        if not lkh.is_file() or not os.access(lkh, os.X_OK):
            raise RuntimeError(f'LKH executable is unavailable: {lkh}; see README.md')
        summary.update(native_executable_sha256=sha256(executable),
                       lkh_executable=str(lkh.resolve()), lkh_executable_sha256=sha256(lkh))
        summary['status'] = 'running'
        write_yaml(summary_path, summary)
        print('Running Dubins SFF* only…', flush=True)
        command = [str(executable), str(config_path)]
        if shutil.which('stdbuf'):
            command = ['stdbuf', '-oL', '-eL', *command]
        (ROOT / 'output').mkdir(exist_ok=True)
        with (ROOT / 'output/.mission-native.lock').open('a') as native_lock:
            try:
                fcntl.flock(native_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError('Another mission runner is using the native solver; wait for it to finish') from error
            code, status, elapsed = run_limited(command,
                                               folder / 'sff.log', args.timeout,
                                               int(args.memory_gib * 1024**3))
        summary.update(solver_exit_code=code, solver_wall_seconds=elapsed)
        if status != 'finished':
            summary['status'] = status
        elif code != 0:
            log = (folder / 'sff.log').read_text(errors='replace')
            summary['status'] = 'memory_limit' if any(s in log for s in ('bad_alloc', 'Cannot allocate memory')) else 'solver_failed'
        else:
            summary['status'] = 'validating'
            with (folder / 'validate.log').open('w') as log:
                validation_process = subprocess.run(
                    ['julia', '--startup-file=no', str(ROOT / 'tools/validate_mission.jl'), '--run-dir', str(folder)],
                    cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            validation_file = folder / 'validation.yaml'
            validation = yaml.safe_load(validation_file.read_text()) if validation_file.exists() else {}
            summary['validation'] = validation
            summary['status'] = 'validated' if validation_process.returncode == 0 and validation.get('valid') else 'invalid_tour'
        if 'validation' not in summary:
            validation = {'valid': False, 'performed': False,
                          'reason': f'Native planner did not complete: {summary["status"]}'}
            summary['validation'] = validation
            write_yaml(folder / 'validation.yaml', validation)
        write_yaml(summary_path, summary)
        try:
            plot_result(folder, args.show)
            summary['plot'] = str(folder / 'tour.png')
        except Exception as error:
            summary['plot_error'] = str(error)
        write_yaml(summary_path, summary)
        print(yaml.safe_dump(summary, sort_keys=False))
        return 0 if summary['status'] == 'validated' else (124 if summary['status'] == 'timeout' else 1)
    except Exception as error:
        summary.update(status='error', error=str(error))
        write_yaml(summary_path, summary)
        print(f'{error}\nSee logs in {folder}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
