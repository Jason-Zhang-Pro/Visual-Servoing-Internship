"""可重复的参数扫描及控制器对比，不修改默认配置。

每次试验将机械臂与目标复位，再执行五段相同的阶跃测试。
排名仅适用于当前测试动作和候选参数。"""
import argparse
from .cli import ChineseArgumentParser
import copy
import csv
import itertools
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import shutil
import fcntl
import subprocess
import time
from types import SimpleNamespace

import numpy as np

PHASES = [(0., 0., 0.), (.02, 0., 0.), (0., -.02, 0.), (0., 0., .015), (0., 0., 0.)]


def candidates(base, stage):
    keys, grid = (('gain', 'kd'), ((1., 2., 3.), (0., .08, .15))) if stage == 'image' else (
        ('depth_gain_s_inv', 'depth_kd'), ((.2, .4, .6), (0., .08, .15)))
    result = []
    for pair in itertools.product(*grid):
        item = dict(base)
        item.update(zip(keys, pair))
        result.append(item)
    return result


def metrics(samples, duration, target, period):
    """时间加权统计；排名前检查试验完整性、目标丢失与停滞情况。"""
    if len(samples) < 10:
        return dict(eligible=False, score=None, reason='有效帧数不足')
    t = np.asarray([s['t'] for s in samples])
    dt = np.diff(t, append=duration)
    dt = np.maximum(dt, 0.)
    valid = np.asarray([s['valid'] for s in samples])
    rms = np.asarray([s['rms'] for s in samples])
    depth = np.asarray([s['depth'] for s in samples])
    coverage = float(dt[valid].sum() / duration)
    max_gap = float(np.max(np.diff(t)))
    near_limit = np.asarray([s.get('near_limit', False) for s in samples])
    limit_fraction = float(dt[near_limit].sum() / duration)
    tail_rms, tail_depth, oscillation, settle = [], [], [], []
    for phase in range(len(PHASES)):
        start, end = phase * period, (phase + 1) * period
        tail = (t >= end - period / 3) & (t < end) & valid
        if not tail.any():
            return dict(eligible=False, score=None, reason='缺少测试段末尾数据', coverage=coverage)
        w = dt[tail]
        if w.sum() <= 0:
            return dict(eligible=False, score=None, reason='时间戳无效')
        tail_rms.append(float(np.average(rms[tail], weights=w)))
        tail_depth.append(float(np.average(np.abs(depth[tail] - target), weights=w)))
        # 末段数据相对中位数的离散度用于衡量残余振荡和噪声。
        oscillation.append(float(np.sqrt(np.average((depth[tail] - np.median(depth[tail]))**2, weights=w))))
        indices = np.flatnonzero((t >= start) & (t < end))
        settled = period
        for k in indices:
            window = (t >= t[k]) & (t <= t[k] + 1.) & (t < end)
            if t[window][-1] - t[k] >= .9 and np.all(valid[window] & (rms[window] < 5.) & (np.abs(depth[window] - target) < .01)):
                settled = float(t[k] - start)
                break
        settle.append(settled)
    q = np.asarray([s['q'] for s in samples])
    gaps = np.diff(t)
    usable = gaps > 1e-6
    speed = np.diff(q, axis=0)[usable] / gaps[usable, None]
    acceleration = np.diff(speed, axis=0)
    jitter = float(np.sqrt(np.mean(acceleration**2))) if len(acceleration) else 0.
    singular = float(np.sum(dt * np.asarray([s['singular'] for s in samples])) / duration)
    failures = float(np.sum(dt * np.asarray([s['state'] in ('LIMIT', 'LOST', 'STALE') for s in samples])) / duration)
    eligible = bool(t[-1] >= duration - .3 and coverage >= .95 and max_gap <= 1.
                    and limit_fraction < .05 and failures < .02
                    and max(tail_rms) < 5. and max(tail_depth) < .01)
    score = (np.mean(tail_rms) / 5 + np.mean(tail_depth) / .01
             + np.mean(settle) / period + np.mean(oscillation) / .002
             + jitter / .1 + singular)
    return dict(eligible=eligible, score=float(score), coverage=coverage,
                max_sample_gap_s=max_gap, near_limit_fraction=limit_fraction,
                mean_rms_px=float(np.average(rms[valid], weights=dt[valid])),
                tail_rms_px=float(np.mean(tail_rms)), worst_tail_rms_px=max(tail_rms),
                tail_depth_error_m=float(np.mean(tail_depth)),
                mean_settle_s=float(np.mean(settle)), depth_tail_spread_m=float(np.mean(oscillation)),
                velocity_step_rms_rad_s=jitter, singular_fraction=singular,
                failed_state_fraction=failures)


def main():
    parser = ChineseArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=None)
    parser.add_argument('--stage-seconds', type=float, default=30.)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--compare-controllers', action='store_true')
    parser.add_argument('--repeats', type=int, default=3)
    args = parser.parse_args()
    if args.output is None:
        args.output = Path('logs/pd_lqr_comparison' if args.compare_controllers else 'logs/pd_sweep')
    if args.repeats < 1:
        parser.error('重复次数必须大于零')
    if args.stage_seconds < 6:
        parser.error('每段时间不得少于六秒')
    root = Path(__file__).resolve().parents[1]
    original = json.loads((root / 'config/default.json').read_text())
    base = original['controller'].copy()
    if args.dry_run:
        print(json.dumps(dict(backend='仅运行真实仿真闭环', baseline=base,
                             image_grid=[{k:c[k] for k in ('gain','kd')} for c in candidates(base,'image')],
                             depth_grid=[{k:c[k] for k in ('depth_gain_s_inv','depth_kd')} for c in candidates(base,'depth')],
                             plateau_seconds=args.stage_seconds, target_offsets_m=PHASES,
                             trials=f'{2*args.repeats} 次交替控制器对比' if args.compare_controllers else '一次基线、九组图像参数、九组深度参数、三次复测',
                             modifies_default_config=False), indent=2))
        return
    # 仿真不可访问时，在创建输出或移动模型之前退出。
    services = subprocess.run(['ign', 'service', '-l'], capture_output=True, text=True, timeout=8)
    if services.returncode or '/world/cr7_ibvs/control' not in services.stdout.splitlines():
        parser.exit(1, '仿真服务不可用：' + services.stderr + services.stdout)
    # 另一个指令发布程序会破坏试验条件的一致性。
    processes = subprocess.run(['pgrep', '-af', 'python.*-m gazebo\\.(run|jog_joint)'],
                               capture_output=True, text=True)
    if processes.stdout.strip():
        parser.exit(1, '请先停止已有跟踪或点动程序：\n' + processes.stdout)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from .model import HOME, SETTINGS
    from .run import BRIDGES, stop
    from .servo import Servo
    args.output = args.output.resolve()
    if args.compare_controllers:
        logs = (root / 'logs').resolve()
        if args.output == logs or logs not in args.output.parents:
            parser.error('对比输出必须位于本工程日志目录的子目录中')
        logs.mkdir(exist_ok=True)
        # 在待替换目录之外持有文件锁，避免同时运行两轮对比。
        comparison_lock = (logs / '.controller_comparison.lock').open('a')
        try:
            fcntl.flock(comparison_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.exit(1, '已有控制器对比正在运行，请先停止。\n')
        if args.output.exists():
            marker = args.output / 'protocol.json'
            if not marker.is_file() or not json.loads(marker.read_text()).get('comparison'):
                parser.error('无法确认现有目录属于对比结果，已拒绝删除。')
            shutil.rmtree(args.output)
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.setdefault('ROS_LOG_DIR', str(args.output / 'ros'))
    (args.output / 'original_config.json').write_text(json.dumps(original, indent=2))
    protocol = dict(target_world_pose=original['target']['world_pose'], home_q_rad=HOME.tolist(),
                    phases=PHASES, phase_seconds=args.stage_seconds,
                    comparison=args.compare_controllers, repeats=args.repeats,
                    settle_definition='均方根误差小于五像素且深度误差小于十毫米，连续一秒；未满足时记为该段超时',
                    caveat='物理关节限位与滤波相同，控制器的任务限速和分配方法仍有区别。',
                    source_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
                                   for p in (root/'gazebo').glob('*.py')})
    (args.output / 'protocol.json').write_text(json.dumps(protocol, indent=2))
    bridge_log = (args.output / 'bridge.log').open('w')
    bridge = subprocess.Popen(['ros2','run','ros_gz_bridge','parameter_bridge',*BRIDGES],
                              stdout=bridge_log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    results = []

    def move(offset):
        result = subprocess.run(['/usr/bin/python3','-m','gazebo.move_target',*map(str,offset)],
                                cwd=root, capture_output=True, text=True, timeout=8)
        if result.returncode:
            raise RuntimeError(result.stderr or result.stdout)

    def trial(settings, label, control_mode='pd'):
        folder = args.output / label
        folder.mkdir()
        SETTINGS['controller'] = settings.copy()
        (folder / 'controller.json').write_text(json.dumps(settings, indent=2))
        stream = (folder / 'tracking.csv').open('w', newline='')
        node = Servo(SimpleNamespace(mode='dynamic', depth=base['desired_depth_m'],
                                    duration=None, output=folder, controller=control_mode), stream)
        samples = []
        events = []
        try:
            node.finished = True  # 复位时仍接收关节状态，但不执行视觉反馈。
            move(PHASES[0])
            deadline = time.monotonic() + 60
            stable_since = None
            while time.monotonic() < deadline:
                if bridge.poll() is not None:
                    raise RuntimeError('通信桥接已停止')
                node.send(HOME)
                rclpy.spin_once(node, timeout_sec=.05)
                if node.q is not None and np.max(np.abs(node.q-HOME)) < .01:
                    stable_since = stable_since or time.monotonic()
                    if time.monotonic() - stable_since > .75:
                        break
                else:
                    stable_since = None
            else:
                raise RuntimeError('初始姿态复位超时，本次试验未计入结果')
            node.finished = False
            node.started = time.monotonic()
            started = None
            phase = 0
            last_frames = 0
            duration = args.stage_seconds * len(PHASES)
            wall_deadline = time.monotonic() + duration * 6 + 35
            while time.monotonic() < wall_deadline:
                if bridge.poll() is not None:
                    raise RuntimeError('通信桥接已停止')
                rclpy.spin_once(node, timeout_sec=.05)
                if node.last_stamp is None:
                    if time.monotonic() - node.started > 35:
                        raise RuntimeError('没有收到相机图像')
                    continue
                if node.frames == last_frames:
                    if time.monotonic() - node.last_frame > 5:
                        raise RuntimeError('相机图像停止更新')
                    continue
                last_frames = node.frames
                if started is None:
                    started = node.last_stamp
                    events.append(dict(t=0., offset_m=PHASES[0]))
                t = node.last_stamp - started
                if t >= duration:
                    break
                new_phase = min(int(t / args.stage_seconds), len(PHASES)-1)
                if new_phase != phase:
                    move(PHASES[new_phase]); phase = new_phase
                    events.append(dict(t=t, offset_m=PHASES[phase]))
                valid = node.state in ('TRACKING','HOLD') and node.filtered_depth is not None
                _, _, j = node.robot.camera(node.q)
                j[:3] /= settings['singularity_length_m']
                samples.append(dict(t=t, valid=valid, state=node.state,
                    rms=node.final_rms if valid else 1e4,
                    depth=node.filtered_depth if valid else 0., q=node.q.tolist(),
                    singular=bool(np.linalg.svd(j,compute_uv=False)[-1] < settings['singularity_sigma_threshold']),
                    near_limit=bool(np.min(np.minimum(node.q-node.robot.lower, node.robot.upper-node.q)) < .012)))
            else:
                raise RuntimeError('试验实际运行时间超时')
            result = metrics(samples, duration, base['desired_depth_m'], args.stage_seconds)
        finally:
            if node.q is not None:
                node.send(node.q)
            node.destroy_node(); stream.close()
        (folder / 'samples.json').write_text(json.dumps(samples))
        (folder / 'target_events.json').write_text(json.dumps(events, indent=2))
        result.update(label=label, control_mode=control_mode, controller=settings.copy())
        results.append(result)
        (args.output / 'results.json').write_text(json.dumps(results, indent=2))
        with (args.output / 'results.csv').open('w', newline='') as table:
            fields = [k for k in result if k != 'controller'] + ['gain', 'kd', 'depth_gain_s_inv', 'depth_kd']
            writer = csv.DictWriter(table, fieldnames=fields, extrasaction='ignore')
            writer.writeheader()
            for row in results:
                writer.writerow(dict(row, **{k:row['controller'][k] for k in fields if k in row['controller']}))
        print(f'试验 {label} 完成｜通过={result["eligible"]}｜评分={result.get("score")}｜有效时间比例={result.get("coverage")}', flush=True)
        return result

    def best_or_fallback(group, fallback):
        # 分阶段暂选允许尚未收敛的候选，最终验证仍使用严格条件。
        passed = [r for r in group if r.get('score') is not None
                  and r.get('coverage', 0.) >= .95
                  and r.get('failed_state_fraction', 1.) < .02
                  and r.get('near_limit_fraction', 1.) < .05
                  and r.get('max_sample_gap_s', 2.) <= 1.]
        return min(passed, key=lambda r:r['score'])['controller'].copy() if passed else fallback.copy()

    try:
        if args.compare_controllers:
            settings = base.copy()
            settings['lqr_far_speed_multiplier'] = 1.
            for repeat in range(args.repeats):
                order = ('pd', 'lqr') if repeat % 2 == 0 else ('lqr', 'pd')
                for mode in order:
                    trial(settings, f'{mode}_{repeat+1:02d}', mode)
            comparison = {}
            for mode in ('pd', 'lqr'):
                rows = [r for r in results if r['control_mode'] == mode]
                keys = ('mean_settle_s', 'mean_rms_px', 'tail_rms_px', 'depth_tail_spread_m',
                        'velocity_step_rms_rad_s', 'tail_depth_error_m', 'near_limit_fraction', 'singular_fraction')
                comparison[mode] = dict(passed=sum(r['eligible'] for r in rows), trials=len(rows),
                    metrics={k:dict(mean=float(np.mean([r[k] for r in rows])),
                                    std=float(np.std([r[k] for r in rows]))) for k in keys
                             if all(k in r for r in rows)})
            report = dict(status='comparison_complete', comparison=comparison,
                          notes='未满足收敛、可见性或限位要求时不得判定优胜；此结果不代表真机或连续运动验证。')
            (args.output/'report.json').write_text(json.dumps(report, indent=2))
            print('对比结果已保存：', args.output, flush=True)
            return
        baseline = trial(base, 'baseline')
        image_results = [trial(c, f'image_{i:02d}') for i,c in enumerate(candidates(base,'image'))]
        chosen_image = best_or_fallback(image_results + [baseline], base)
        depth_results = [trial(c, f'depth_{i:02d}') for i,c in enumerate(candidates(chosen_image,'depth'))]
        chosen = best_or_fallback(image_results + depth_results + [baseline], base)
        validation = [trial(chosen, f'validation_{i}') for i in range(3)]
        report = dict(status='validated_candidate' if all(r['eligible'] for r in validation) else 'no_validated_candidate',
                      method='分阶段网格搜索，仅针对五段阶跃测试',
                      notes='深度波动包含测量噪声，尚未完成连续运动或真机验证。',
                      ranked_labels=[r['label'] for r in sorted(results,key=lambda r:(not r['eligible'],r.get('score') or 1e9))])
        if report['status']=='validated_candidate':
            recommendation = copy.deepcopy(original); recommendation['controller']=chosen
            (args.output/'recommended_config.json').write_text(json.dumps(recommendation,indent=2))
        (args.output/'report.json').write_text(json.dumps(report,indent=2))
    finally:
        SETTINGS['controller'] = base
        stop(bridge); bridge_log.close(); rclpy.shutdown()
    print('已完成，原始配置未修改。结果目录：', args.output)


if __name__ == '__main__':
    main()
