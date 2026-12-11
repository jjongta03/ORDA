#!/usr/bin/env python3
"""Unattended 2-lap trial: endpoint -> stack launch -> recorder -> simulator -> wait -> clean up.

Mimics scripts/windows-native.ps1 (endpoint first, then ORDA_Qualifier.exe --result-dir ...).
Development tool only; not part of the submission behaviour.

usage: run_trial.py NAME [--launch drive.launch.py] [--timeout 150] [--no-eval] [launch args k:=v ...]
"""
import argparse
import os
import shutil
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

SIM_DIR = Path('/mnt/c/Users/rnals/OneDrive/바탕 화면/오르다 자율주행/ORDA_Qualifier-Windows/ORDA_Qualifier/simulator')
RESULT_ROOT = Path('/mnt/c/orda_fast_results')
RUN_ROOT = Path.home() / 'fast_runs'
HERE = Path(__file__).resolve().parent


def port_open():
    with socket.socket() as s:
        s.settimeout(0.3)
        return s.connect_ex(('127.0.0.1', 10000)) == 0


def ros(cmd, log):
    # FAST_WS_SETUP: another install (e.g. a clean non-symlink build of a release copy) instead of ~/orda_ws.
    setup = os.environ.get('FAST_WS_SETUP', '~/orda_ws/install/setup.bash')
    return subprocess.Popen(['bash', '-c', 'source /opt/ros/jazzy/setup.bash; '
                             f'source {setup}; exec "$@"', 'x', *cmd],
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                            env={**os.environ, 'ROS_DOMAIN_ID': '42',
                                 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'PYTHONUNBUFFERED': '1'})


def stop(proc, sig=signal.SIGINT, wait=8):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, sig)
        proc.wait(timeout=wait)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


def kill_sim():
    subprocess.run(['taskkill.exe', '/IM', 'ORDA_Qualifier.exe', '/F'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def clean_shm():
    subprocess.run('ros2 daemon stop >/dev/null 2>&1; rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* '
                   '/dev/shm/fast_datasharing*', shell=True)


SHOT_SCRIPT = RESULT_ROOT / 'simshot.ps1'


def screenshot(win_path):
    """Capture the simulator window only (PrintWindow), never the whole desktop."""
    subprocess.Popen(['powershell.exe', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File',
                      r'C:\orda_fast_results\simshot.ps1', win_path],
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('--launch', default='drive.launch.py')
    p.add_argument('--timeout', type=float, default=150.0)
    p.add_argument('--no-eval', action='store_true')
    p.add_argument('--warmup', type=float, default=12.0, help='seconds between stack and simulator start')
    p.add_argument('--shots', type=float, default=0.0, help='screenshot period [s], 0 = only at end')
    p.add_argument('--set', action='append', default=[],
                   help='node.param=value override applied to config/fast.yaml (written to the run dir)')
    p.add_argument('--sim-first', type=float, default=None,
                   help='start the simulator first and the stack this many seconds later (startup tests)')
    p.add_argument('--detect-delay', type=float, default=None,
                   help='launch without object_detection and start it this many seconds after the stack')
    p.add_argument('--no-detect', action='store_true', help='never start object_detection')
    p.add_argument('largs', nargs='*')
    a = p.parse_args()
    import fcntl
    RUN_ROOT.mkdir(exist_ok=True)
    lock = open(RUN_ROOT / '.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit('another trial is running')

    stamp = time.strftime('%m%d_%H%M%S')
    run_dir = RUN_ROOT / f'{stamp}_{a.name}'
    run_dir.mkdir(parents=True)
    res_dir = RESULT_ROOT / run_dir.name
    res_dir.mkdir(parents=True)
    res_win = subprocess.run(['wslpath', '-w', str(res_dir)], capture_output=True, text=True).stdout.strip()

    shutil.copy(HERE / 'simshot.ps1', SHOT_SCRIPT)
    if a.set:
        import yaml
        cfg = yaml.safe_load((HERE.parent / 'config' / 'fast.yaml').read_text())
        for item in a.set:
            key, value = item.split('=', 1)
            node, param = key.split('.', 1)
            cfg[node]['ros__parameters'][param] = yaml.safe_load(value)
        (run_dir / 'params.yaml').write_text(yaml.safe_dump(cfg))
        a.largs.append(f'params_file:={run_dir / "params.yaml"}')
    kill_sim()
    clean_shm()
    if port_open():
        sys.exit('port 10000 busy')
    procs = []
    sim = None
    t0 = time.time()
    try:
        endpoint = ros(['ros2', 'launch', 'orda_runtime', 'runtime.launch.py'], open(run_dir / 'endpoint.log', 'w'))
        procs.append(endpoint)
        deadline = time.time() + 30
        while not port_open():
            if time.time() > deadline or endpoint.poll() is not None:
                sys.exit('endpoint failed')
            time.sleep(0.2)
        rec = ros(['python3', str(HERE / 'fast_recorder.py'), str(run_dir / 'rec.jsonl')],
                  open(run_dir / 'recorder.log', 'w'))
        procs.append(rec)
        largs = list(a.largs)
        if a.no_detect or a.detect_delay is not None:
            largs.append('detection:=false')
        args = [str(SIM_DIR / 'ORDA_Qualifier.exe'), '--result-dir', res_win]
        if not a.no_eval:
            args.append('--evaluation')

        def start_sim():
            proc = subprocess.Popen(args, cwd=str(SIM_DIR), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                    start_new_session=True)
            print(f'[{run_dir.name}] simulator started {time.time() - t0:.1f} s, results -> {res_win}', flush=True)
            return proc

        if a.sim_first is not None:
            sim = start_sim()
            time.sleep(a.sim_first)
        stack = ros(['ros2', 'launch', 'hanyang_autonomy', a.launch, *largs], open(run_dir / 'stack.log', 'w'))
        procs.append(stack)
        print(f'[{run_dir.name}] stack started {time.time() - t0:.1f} s', flush=True)
        t_stack = time.time()
        detect = None
        if a.sim_first is None:
            time.sleep(a.warmup)  # YOLO model load before the car can move
            sim = start_sim()
        t_sim = time.time()
        next_shot = t_sim + (a.shots if a.shots > 0 else 1e9)
        while time.time() - t_sim < a.timeout:
            if time.time() > next_shot:
                screenshot(f'{res_win}\\shot_{time.time() - t_sim:05.0f}.jpg')
                next_shot += a.shots
            if (a.detect_delay is not None and detect is None and not a.no_detect
                    and time.time() - t_stack >= a.detect_delay):
                params = run_dir / 'params.yaml' if a.set else HERE.parent / 'config' / 'fast.yaml'
                detect = ros(['ros2', 'run', 'hanyang_autonomy', 'fast_detection', '--ros-args',
                              '-r', '__node:=object_detection', '--params-file', str(params)],
                             open(run_dir / 'detect.log', 'w'))
                procs.append(detect)
                print(f'[{run_dir.name}] object_detection started {time.time() - t0:.1f} s', flush=True)
            if any(not f.name.startswith('shot_') for f in res_dir.iterdir()):
                time.sleep(2.0)
                print('result file appeared', flush=True)
                break
            if stack.poll() is not None:
                print('stack exited', flush=True)
                break
            if time.time() - t_sim > 100 and 'mode=LANE' not in (run_dir / 'stack.log').read_text(errors='replace'):
                print('simulator start failure (car never left SAFE_STOP in 100 s)', flush=True)
                break
            if sim.poll() is not None:
                print('simulator exited', flush=True)
                break
            time.sleep(0.5)
        else:
            print('timeout', flush=True)
    finally:
        if sim is not None:
            screenshot(f'{res_win}\\shot_end.jpg')
            time.sleep(2.5)
        kill_sim()
        for proc in reversed(procs):
            stop(proc)
        for f in res_dir.iterdir():
            shutil.copy(f, run_dir / f.name)
        player_log = Path('/mnt/c/Users/rnals/AppData/LocalLow/ORDA/ORDA_Autonomous_Sim/Player.log')
        if player_log.exists():          # read-only copy of the simulator's own log
            shutil.copy(player_log, run_dir / 'Player.log')
    (run_dir / 'meta.txt').write_text(
        f'launch={a.launch}\nset={a.set}\nargs={a.largs}\nsim_first={a.sim_first}\ndetect_delay={a.detect_delay}\nno_detect={a.no_detect}\neval={not a.no_eval}\nwall={time.time() - t0:.1f}\n'
        f'commit={subprocess.run(["git", "-C", str(HERE), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()}\n')
    print(run_dir)


if __name__ == '__main__':
    main()
