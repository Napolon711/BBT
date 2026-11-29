#!/usr/bin/env python3
"""Resume a completed BBT match's offline validation without rerunning the match.

The capture, production nodes, adapters and Arena sources are never modified.
A successful verification cache is reused only for exactly the same replay bytes
and matching tick/frame counts, final time and physics digest.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read_json(path):
    return json.loads(path.read_text(), parse_constant=lambda value: (_ for _ in ()).throw(ValueError(f'non-finite JSON: {value}')))


def save_json(path, value):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--arena-root', type=Path, default=Path(os.environ.get('ARENA_ROOT', Path.home() / 'rl_workspace/arena1_sim')))
    parser.add_argument('--force', action='store_true', help='Ignore a valid cache and verify every recorded physics input again')
    args = parser.parse_args()
    folder = args.capture.resolve(strict=True)
    replay_path = folder / 'replay.json'
    result = read_json(folder / 'result.json')
    manifest = read_json(folder / 'source_manifest.json')
    assignments = read_json(folder / 'policy_assignments.json')
    replay = read_json(replay_path)
    metadata = replay['metadata']
    if replay.get('format') != 'rmuc-replay-v4':parser.error('expected a BBT v4 replay')
    if not replay.get('frames') or not replay.get('actions'):parser.error('capture has no recorded physics frames/actions')
    own_team = metadata['own_team']
    controllers = result.get('controllers', {})
    ownership = result.get('control_ownership', {})
    statistics = result.get('statistics', {})
    policy_calls = result.get('policy_calls', {})
    event_counts = result.get('event_counts', {})
    replay_hash = sha256(replay_path)
    report_path = folder / 'replay_verification.json'
    verification = read_json(report_path) if report_path.exists() else {}
    cached = (not args.force and verification.get('passed') is True
        and verification.get('replay_sha256') == replay_hash
        and verification.get('digest') == result.get('digest')
        and verification.get('verified_ticks') == len(replay['actions'])
        and verification.get('verified_frames') == len(replay['frames'])
        and verification.get('final_time_s') == result.get('time'))
    interrupted = False
    if cached:
        print(f'复用已通过的确定性校验：SHA256匹配，{len(replay["actions"])} tick / {len(replay["frames"])}帧。', flush=True)
    else:
        sys.path.insert(0, str(args.arena_root.resolve()))
        from rmuc_arena.engine import Match
        from run_bbt_match import verify_recording
        total = len(replay['actions'])
        started = time.monotonic()
        class ProgressMatch(Match):
            def __init__(self, *positional, **keywords):
                self.checked_ticks = 0
                super().__init__(*positional, **keywords)

            def step(self, commands):
                frame = super().step(commands)
                self.checked_ticks += 1
                if self.checked_ticks % max(1, total // 10) == 0 or self.checked_ticks == total:
                    print(f'离线校验 {self.checked_ticks}/{total} tick ({self.checked_ticks / total:.0%})，已用 {time.monotonic()-started:.1f}s。', flush=True)
                return frame
        print(f'比赛已结束，回放已保存。现在离线重放校验{total}个物理tick；这不会再跑一场策略比赛。', flush=True)
        try:
            verification = verify_recording(replay_path, ProgressMatch)
        except KeyboardInterrupt:
            interrupted = True
            verification = dict(passed=False, interrupted=True, error='Offline verification interrupted; run this tool again to resume validation.')
        except Exception as exc:
            verification = dict(passed=False, error=str(exc))
        verification['replay_sha256'] = replay_hash
        save_json(report_path, verification)
    complete = result.get('status') == 'finished' and (
        result.get('time', 0) >= 419.9 or result.get('reason') not in ('stopped', '', None))
    controller_values = list(controllers.values())
    required = ('chassis_data', 'chassis_mode')
    diagnostics = replay.get('diagnostics', [])
    source_config = Path(manifest['config']['path'])
    checks = dict(
        no_error=result.get('error') is None,
        real_match_complete=complete,
        manual_team_isolation=list(controllers) == [own_team] and ownership.get(own_team, {}).get('7') == 'BBT production ROS+PTY',
        production_node_active=len(controllers) == 1 and all(c.get('ros_rx', {}).get('decision_trace', 0) > 10 and c.get('ros_rx', {}).get('nav_goal', 0) > 0 for c in controller_values),
        production_serial_path_active=len(controllers) == 1 and all(c.get('bad_commands') == 0 and all(c.get('serial_rx', {}).get(key, 0) > 0 for key in required) for c in controller_values),
        nine_independent_existing_policies=len(policy_calls) == 9 and all(count > 10 for count in policy_calls.values()),
        varied_random_strategy_choices=assignments.get('unique_policy_count', 0) >= 5,
        other_robots_moved=bool(statistics) and all(s.get('distance_m', 0) + s.get('drone_distance_m', 0) > .5 for robot_id, s in statistics.items() if robot_id != own_team + '-7'),
        teammate_combat=any(s.get('shots_observed', 0) > 0 for robot_id, s in statistics.items() if not robot_id.endswith('-7')),
        no_policy_errors=result.get('policy_errors') == 0 and not diagnostics,
        no_invalid_engine_actions=event_counts.get('invalid_action', 0) == 0,
        deterministic_replay=verification.get('passed') is True,
        source_config_unchanged=source_config.is_file() and sha256(source_config) == manifest['config']['sha256'],
        saved_result_matches_replay=all(result.get(key) == replay.get('result', {}).get(key) for key in ('digest', 'status', 'time', 'winner', 'reason')),
        final_frame_matches_result=all(replay['frames'][-1].get(key) == result.get(key) for key in ('status', 'time', 'winner', 'reason')),
    )
    diagnostic = bool(metadata.get('test_match', False))
    passed = all(value for key, value in checks.items() if not (diagnostic and key == 'real_match_complete'))
    validation = dict(passed=passed, diagnostic=diagnostic, checks=checks,
        final_time_s=result['time'], winner=result['winner'], reason=result['reason'],
        engine_hash=metadata['engine_hash'], rules_hash=metadata['rules_hash'], replay=str(replay_path),
        replay_sha256=replay_hash, physical_state_edits=False, control_ownership=ownership,
        verification_cache_reused=cached)
    save_json(folder / 'validation.json', validation)
    print(json.dumps(validation, ensure_ascii=False, indent=2), flush=True)
    return 130 if interrupted else 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
