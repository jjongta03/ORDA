"""Synthetic code-path checks, NOT a replay of missing pedestrian track histories.

Run with candidate04's hanyang_autonomy package on PYTHONPATH. No ROS nodes or
simulator are started and no planner configuration/source files are changed.
"""
import argparse
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace

from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.fast.pedestrians import PedestrianConfig
from hanyang_autonomy.fast.shaping import ResumeLimiter, ShapingConfig
from hanyang_autonomy.decision import CommandLimiter, Decision, MainConfig, Mode


def planner(z, x, vx, n=8, config=None):
    p = CrossingPlanner(config or PedestrianConfig(), CrossingConfig(
        method='hybrid', runner_slow_factor=1.0, window_margin_sec=0.2))
    p.tracks = [SimpleNamespace(obs=[0, 0], last_t=10.0, committed=False,
                              fit=lambda *args: (z, x, vx, n))]
    p.choose(10.0, 22.2, 0.0, False)
    return p


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output', type=Path)
    args = cli.parse_args()
    p = planner(14.0, 5.3, -5.0)
    chosen_cap, committed, passing = p.cap, p.tracks[0].committed, list(p.passing)
    safe = p.full_speed_safe(10.0, 22.2, 0.0, 0.0)
    gap = 5.3 - 5.75 * 17.5 / 22.2 - 0.9
    assert chosen_cap is None and committed and not safe and -1.0 < gap < 0.0
    strict = planner(14.0, 5.3, -5.0, config=replace(PedestrianConfig(), no_stop_min_gap_m=0.6))
    assert strict.cap == 0.0
    late = planner(11.3, 3.4, -3.3, n=6)
    assert late.cap == 0.0
    assert 22.2**2 / 30 + 22.2 * .2 > 11.3 - 1.0
    warm = planner(14.0, 3.4, -5.0, n=3)
    assert warm.cap is None
    measured = [21.19156837463379]
    base = CommandLimiter(MainConfig(max_speed_mps=22.2, max_acceleration_mps2=5.0))
    base.speed, base.last_tick = 22.2, 0.0
    wrapped = ResumeLimiter(base, ShapingConfig(pass_speed=False), lambda: measured[0])
    low = wrapped.apply(Decision(Mode.LANE, 3.000040964271323), .05)[0]
    high = wrapped.apply(Decision(Mode.LANE, 22.2), .1)[0]
    assert low < 3.01 and high > 21.4
    result = dict(
        evidence_class='Synthetic inputs to preserved candidate04 logic; not exact incident replay',
        pass_before=dict(input=dict(z=14.0,x=5.3,vx=-5.0,n=8,speed=22.2,shift_allowed=False),
                         cap=chosen_cap, committed=committed, predicted_side_gap_m=gap,
                         independent_window_safe=safe, passing=passing,
                         counterfactual_positive_gap_cap=strict.cap),
        late_brake=dict(cap=late.cap,reported_reason=late.reason,
                        existing_model_stop_m=22.2**2/30+22.2*.2,available_front_reach_m=10.3,
                        ideal_20mps2_no_latency_stop_m=22.2**2/40),
        track_warmup=dict(input_points=3,cap=warm.cap,
                         note='Outside the corridor and below four-point moving classification'),
        measured_speed_resume=dict(first_command_mps=low,next_command_mps=high,dt_s=.05,
                                   measured_mps=measured[0]),
        assertions_passed=6)
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
