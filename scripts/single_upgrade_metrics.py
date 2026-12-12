#!/usr/bin/env python3
"""Read-only audit of the two single-vehicle methods; derive SI data for the thesis.

From the repository, source ROS and ros2_ws/install/setup.bash before running.
--diagnosis reads the original archives without creating files in them.
The profile is an analytic sample of the archived polynomial, not a second
solver or a substitute for the C++ continuous trajectory certificate.
"""
import argparse
import os
from collections import Counter
from itertools import groupby
from math import ceil, comb, dist, isclose, pi, radians, remainder
from pathlib import Path
from statistics import median

import numpy as np

from paper_matrix import SINGLES, SINGLE_METHODS, content_sha, phase_hash
from paper_control_metrics import derive, EVALUATION_SCHEMA
from paper_report import digest, export_csv, read, write

PURE, MULTI = SINGLE_METHODS
KEY = ('study', 'case_id', 'method_id', 'repeat', 'attempt')
MEASURES = """
planning_wall_s first_certified_s independent_certify_s geometry_s search_s retime_s
internal_certify_s planned_s A_time_s O_time_s S_time_s prepare_s hold_s length_m
forward_ackermann_m reverse_ackermann_m oblique_m spin_angle_rad physical_mode_switches
gear_reversals stop_events preparation_events min_clearance_m maximum_curvature
wheel_speed_peak_mps steer_peak_rad steer_rate_peak_radps steer_accel_peak_radps2
jerk_peak_mps3 goal_position_error_m goal_yaw_error_rad expanded_nodes collision_queries
analytic_attempts feasible_candidates rejected_candidates accepted_shortcuts
""".split()


def check(ok, message):
    if not ok:
        raise ValueError(message)


def wrapped(yaw):
    return np.arctan2(np.sin(yaw), np.cos(yaw))


def clock(u, ramp):
    """Normalized position, velocity, acceleration and jerk of hybrid_clock::state."""
    if ramp == 0:
        return np.array([u**3*(10-15*u+6*u*u), 30*u*u*(1-u)**2,
                         60*u*(1-u)*(1-2*u), 60-360*u+360*u*u])
    r = np.minimum(u, 1-u)/ramp
    q = ramp*r**3*(1-r/2)
    k = 1/(1-ramp)
    law = np.array([np.where(r > 1, (u-ramp/2)*k, np.where(u > .5, 1-k*q, k*q)),
                    np.where(r > 1, k, k*r*r*(3-2*r)),
                    np.where(r > 1, 0, np.sign(.5-u)*6*k*r*(1-r)/ramp),
                    np.where(r > 1, 0, 6*k*(1-2*r)/ramp**2)])
    return law if ramp >= .125 else .875*law+.125*clock(u, .125)


def jet(pieces, z):
    """Evaluate quintic Bernstein curves and local derivatives through order four."""
    loc = z*len(pieces)
    idx = np.clip(loc.astype(int), 0, len(pieces)-1)
    p = np.array(pieces)[idx, :2]
    t = loc-idx
    for degree in range(5, 0, -1):
        weights = np.array([comb(degree, j)*t**j*(1-t)**(degree-j) for j in range(degree+1)])
        yield np.einsum('nij,jn->in', p, weights)
        p = np.diff(p)*degree


def profile(phase, limits):
    """Each phase starts and ends at rest. No stops at interior piece boundaries."""
    d = phase['duration']
    u = np.linspace(0, 1, 1+ceil(d/.05))
    z, dz, ddz, dddz = clock(u, phase.get('cruise_ramp_fraction', 0))
    dz, ddz, dddz = dz/d, ddz/d**2, dddz/d**3
    mode, kind, g = phase['mode'], phase['kind'], phase['gear'][0]
    h = phase['heading0'][0]
    yaw = np.full_like(u, h)
    pieces = phase['pieces']
    (x, y), (tx, ty), (ax, ay), (jx, jy), (sx, sy) = jet(pieces, z)
    xy = (limits['wheelbase']/2, limits['track']/2)
    wx, wy = np.array([(xw, yw) for xw in (xy[0], -xy[0]) for yw in (xy[1], -xy[1])]).T[:, :, None]
    zeros = np.zeros_like(u)
    out = dict(t_s=u*d, x=x, y=y, yaw=yaw, speed_mps=zeros, speed_cap_mps=[None]*len(u),
               curvature=[None]*len(u), yaw_rate_radps=zeros, path_accel_mps2=zeros, jerk_mps3=zeros,
               steer_peak_rad=zeros, steer_rate_peak_radps=zeros, steer_accel_peak_radps2=zeros,
               wheel_speed_peak_mps=zeros, limiter=['']*len(u), reachable_mps=[None]*len(u))
    if kind != 'motion':
        for name in ('steer_peak_rad', 'steer_rate_peak_radps', 'steer_accel_peak_radps2'):
            out[name] = [None]*len(u)
        return out
    if mode == 'S':
        angle = phase['heading1'][0]-h
        out.update(yaw=h+angle*z, yaw_rate_radps=angle*dz,
                   steer_peak_rad=np.full_like(u, np.arctan2(*xy)),
                   wheel_speed_peak_mps=np.hypot(*xy)*abs(angle)*dz)
        return out
    f, a, j = dz*len(pieces), ddz*len(pieces), dddz*len(pieces)
    norm = np.hypot(tx, ty)
    check(np.min(norm)>0, 'singular tangent')
    dn = (tx*ax+ty*ay)/norm
    ddn = (ax*ax+ay*ay+tx*jx+ty*jy-dn*dn)/norm
    h1 = (tx*ay-ty*ax)/norm**2
    h2 = (tx*jy-ty*jx-2*norm*dn*h1)/norm**2
    h3 = (ax*jy-ay*jx+tx*sy-ty*sx-2*(dn*dn+norm*ddn)*h1-4*norm*dn*h2)/norm**2
    speed = norm*f
    out.update(speed_mps=speed, path_accel_mps2=dn*f*f+norm*a,
               jerk_mps3=ddn*f**3+3*dn*f*a+norm*j)
    cap = dict(body=np.full_like(u, limits['speed']),
               lateral=np.sqrt(limits['lateral_acceleration']*norm/np.maximum(abs(h1), 1e-12)))
    if mode == 'A':
        k = g*h1/norm
        dk = (g*h2-k*dn)/norm
        ddk = (g*h3-2*dk*dn-k*ddn)/norm
        out.update(yaw=np.arctan2(g*ty, g*tx), yaw_rate_radps=h1*f, curvature=k)
        den = (1-wy*k)**2+(wx*k)**2
        ds = wx/den
        steer = np.arctan2(wx*k, 1-wy*k)
        rate = ds*dk
        accel = ds*(ddk-2*(-wy*(1-wy*k)+wx*wx*k)*dk**2/den)
        wheel_scale = np.max(np.sqrt(den), axis=0)
        cap['yaw'] = limits['yaw_rate']/np.maximum(abs(k), 1e-12)
    else:
        check(mode=='O', 'unknown mode')
        steer = wrapped(np.arctan2(g*ty, g*tx)-h)[None, :]
        rate, accel = h1[None, :], h2[None, :]
        wheel_scale = np.ones_like(u)
    rate_peak = np.max(abs(rate), axis=0)
    angle_peak = np.max(abs(steer), axis=0)
    cap['wheel'] = limits['wheel_speed']/wheel_scale
    cap['steer_rate'] = limits['steer_rate']*norm/np.maximum(rate_peak, 1e-12)
    if limits['high_steer_speed'] > 0:
        cap['high_steer'] = np.where(angle_peak>limits['high_steer_angle'], limits['high_steer_speed'], np.inf)
    envelopes = np.array(list(cap.values()))
    upper = envelopes.min(axis=0)
    ds = np.hypot(np.diff(x), np.diff(y))
    bound = upper**2
    bound[0] = bound[-1] = 0.
    for indices, step in ((range(len(ds)), 1), (range(len(ds), 0, -1), -1)):
        for i in indices:
            bound[i+step] = min(bound[i+step], bound[i]+2*limits['acceleration']*ds[min(i, i+step)])
    out.update(speed_cap_mps=upper, limiter=np.array(list(cap))[envelopes.argmin(axis=0)],
               reachable_mps=np.sqrt(bound), wheel_speed_peak_mps=speed*wheel_scale,
               steer_peak_rad=angle_peak, steer_rate_peak_radps=rate_peak*f,
               steer_accel_peak_radps2=np.max(abs(accel*f*f+rate*a), axis=0))
    return out


def motion_summary(plan, request, profile_file=None):
    clock_s = 0.
    phases, samples, modes = [], [], []
    breakdown = dict.fromkeys(('A_time_s', 'O_time_s', 'S_time_s', 'prepare_s', 'hold_s'), 0.)
    peaks = {}
    prev = None
    initial = spin = 0.
    for i, p in enumerate(plan):
        mode, kind, gear, duration = p['mode'], p['kind'], p['gear'][0], p['duration']
        moving = kind == 'motion'
        stopped = moving and prev is not None
        reverse = stopped and prev[0] == mode == 'A' and gear != prev[1]
        phases.append(dict(phase_index=i, t_s=clock_s, duration_s=duration, kind=kind, mode=mode, gear=gear,
                           stop_before=int(stopped), reverse_before=int(reverse)))
        breakdown[mode+'_time_s' if moving else kind+'_s'] += duration
        if moving:
            modes.append(mode)
            prev = (mode, gear)
            if mode == 'S':
                spin += abs(p['heading1'][0]-p['heading0'][0])
        elif prev is None and kind == 'prepare':
            initial += duration
        q = profile(p, request['limits'])
        q['t_s'] += clock_s
        for name, col in (('curvature','maximum_curvature'), ('jerk_mps3','jerk_peak_mps3'),
                          ('path_accel_mps2','acceleration_peak_mps2'),
                          ('yaw_rate_radps','yaw_rate_peak_radps'), *((c, c) for c in q if '_peak_' in c)):
            if q[name][0] is not None:
                peaks[col] = max(peaks.get(col, 0.), float(np.max(abs(q[name]))))
        if profile_file:
            for sample_index, values in enumerate(zip(*q.values())):
                if sample_index==len(q['t_s'])-1 and i!=len(plan)-1:
                    break
                samples.append(dict(phase_index=i, mode=mode, kind=kind, gear=gear, **dict(zip(q, values))))
        clock_s += duration
    if profile_file:
        export_csv(profile_file, samples)
    goal = request['goal']['reference']
    return breakdown | peaks | dict(planned_s=clock_s, initial_prepare_s=initial, spin_angle_rad=spin,
        mode_sequence=''.join(modes), stop_events=sum(p['stop_before'] for p in phases),
        physical_mode_switches=sum(a!=b for a,b in zip(modes,modes[1:])),
        gear_reversals=sum(p['reverse_before'] for p in phases),
        preparation_events=sum(p['kind']=='prepare' for p in phases),
        goal_position_error_m=dist(goal[:2], [q['x'][-1],q['y'][-1]]),
        goal_yaw_error_rad=abs(remainder(q['yaw'][-1]-goal[2], 2*pi))), phases


def classify(row):
    raw = row['status']
    if raw in ('passed', 'not_run', 'timeout', 'certification_failed'):
        return raw
    if raw in ('pending', 'running'):
        return 'not_run'
    reason = str(row.get('reason', '')).upper()
    if 'INVALID' in reason or 'INVALID' in str(row.get('raw_status')):
        return 'invalid_input'
    if raw in ('infra_error', 'unsupported'):
        return 'infrastructure_failed'
    if row['section'] == 'single-exe':
        return 'execution_failed'
    if any(s in reason for s in ('TIMEOUT', 'DEADLINE', '_BUDGET')):
        return 'timeout'
    if 'RETIME' in reason:
        return 'retiming_failed'
    if 'CERTIF' in reason:
        return 'certification_failed'
    return 'search_exhausted' if 'EMPTY' in reason or 'EXHAUST' in reason else 'no_solution'


def measured_events(trace):
    """Count stopped intervals in measured odometry, ignoring initial/final rest."""
    t = np.array([s['t_s'] for s in trace])
    bodies = [s['robots']['1'] for s in trace]
    vel = np.array([b['velocity'] for b in bodies])
    stationary = (np.hypot(*vel[:, :2].T)<.01) & (abs(vel[:, 2])<.02)
    mode = [b['mode_observed'] for b in bodies]
    events = []
    for stopped, indices in groupby(range(len(t)), key=lambda i: stationary[i]):
        idx = list(indices)
        a, b = idx[0],idx[-1]
        if stopped and t[b]-t[a] >= .15999:
            tag = 'initial_rest' if a==0 else 'final_rest' if b==len(t)-1 else 'stop'
            events.append(dict(event=tag, begin_s=t[a], end_s=t[b]))
    active = [i for i in range(len(t)) if not stationary[i] and mode[i] in (0,1,2)]
    last = gear = None
    for i in active:
        m = mode[i]
        if last is not None and last != m:
            events.append(dict(event='mode_change', begin_s=t[i], before='AOS'[last], after='AOS'[m]))
            gear = None
        if m == 0 and abs(vel[i, 0])>=.02:
            g = int(np.sign(vel[i, 0]))
            if gear is not None and gear != g:
                events.append(dict(event='gear_reversal', begin_s=t[i], before=gear, after=g))
            gear = g
        last = m
    xy = np.array([(s['x_m'],s['y_m']) for s in bodies])
    ds = np.hypot(*np.diff(xy, axis=0).T)
    pairs = np.diff(t) < .061
    spin = np.array([a==b==2 for a,b in zip(mode[:-1],mode[1:])])
    counts = Counter(e['event'] for e in events)
    stats = dict(actual_length_m=float(sum(ds[pairs])), actual_spin_drift_m=float(sum(ds[pairs & spin])),
                 actual_switches=counts['mode_change'] if active else None,
                 actual_gear_reversals=counts['gear_reversal'] if active else None,
                 actual_stop_events=counts['stop'], skipped_spans=int(sum(~pairs)),
                 covered_path_s=float(sum(np.diff(t)[pairs])), observation_count=len(t))
    return stats, sorted(events, key=lambda e:e['begin_s'])


def aggregate(rows):
    good = [r for r in rows if r['status']=='passed']
    measured = [r for r in rows if r['status'] not in ('infrastructure_failed','not_run')]
    out = dict(planned_n=len(rows), passed_n=len(good), measured_n=len(measured),
               statuses=[r['status'] for r in rows], first_repeat=good[0]['repeat'] if good else None)
    for k in MEASURES+['successful_planning_wall_s']:
        sample = measured if k=='planning_wall_s' else good
        values = [r[k.removeprefix('successful_')] for r in sample if r.get(k.removeprefix('successful_')) is not None]
        out.update({k:median(values) if values else None, k+'_min':min(values, default=None),
                    k+'_max':max(values, default=None), k+'_n':len(values)})
    return out


class Study:
    def __init__(self, batch, legacy=False):
        self.batch = batch
        self.legacy = legacy
        self.out = batch/('diagnosis' if legacy else 'summary')
        self.out.mkdir(parents=True,exist_ok=True)
        self.runs, self.attempts, self.phases, self.execution, self.groups = [], [], [], [], []
        self.sources, self.inputs = {}, {}
        self.clock_comparisons = []
        self.success = {}
        self.frozen = {}
        self.cache = {}

    def source(self, root):
        if root not in self.sources:
            spec = read(root/'protocol.json')
            progress = read(root/'progress.json')
            check(spec['protocol_sha256']==progress['protocol_sha256'], f'{root} protocol mismatch')
            body = {k:v for k,v in spec.items() if k not in ('protocol_sha256','started_at')}
            check(content_sha(body)==spec['protocol_sha256'], f'{root} modified protocol')
            if spec.get('study') in ('single_planner_upgrade','single_budget_sensitivity') and 'single' in spec['cases']:
                check({tuple(pair) for pair in spec['cases']['single']}==
                      {(case,m) for case in SINGLES for m in SINGLE_METHODS},f'{root} method matrix')
                if self.batch in self.sources:
                    baseline = self.sources[self.batch][0]
                    for key in ('build','commit','single_labels','release','timing','hybrid_astar_a'):
                        check(spec.get(key)==baseline.get(key), f'{root} different comparison setting {key}')
            self.sources[root] = spec, progress['slots']
        return self.sources[root]

    def receipt(self, study, root, case, method, repeat, exe=False):
        spec, index = self.source(root)
        stage = 'single-exe' if exe else 'single'
        key = f'{stage}/{case}/{method}/{repeat:02d}'
        slot = index[key]
        stub = dict(study=study, case_id=case, method_id=method, repeat=repeat, run_id=key,
                    source_commit=spec.get('commit'), protocol_sha256=spec['protocol_sha256'],
                    build_hash=spec.get('build'), seed=slot.get('seed'))
        last, row = stub | dict(attempt=None, status='not_run', failure_reason=slot['status']), {}
        for number, rel in enumerate(slot['attempts'], 1):
            path = root/rel
            if not path.exists() and slot['status']=='running':
                continue
            row = read(path)
            check((row['section'],row['case'],row['variant'],row['repeat'],row['attempt_id'])==
                  (stage,case,method,repeat,number), f'{key} receipt mismatch')
            interrupted = row.get('reason')=='interrupted_attempt' and row['status']=='infra_error'
            check(interrupted or row.get('protocol_sha256')==spec['protocol_sha256'], f'{key} changed protocol')
            status = classify(row)
            last = stub | dict(attempt=number, status=status, recorded_status=row['status'],
                               solver_status=row.get('raw_status'), reason=row.get('reason'),
                               failure_reason=None if status=='passed' else row.get('reason'),
                               result_path=str(path), result_sha256=digest(path),
                               build_hash=row.get('build'), phase_sha256=row.get('phase_sha256'))
            self.attempts.append(last.copy())
        return last, row

    def offline(self, study, root, case, method, repeat, budget):
        record, row = self.receipt(study, root, case, method, repeat)
        self.runs.append(record)
        if not row or record['status']=='infrastructure_failed':
            return
        path = Path(record['result_path']).parent
        evidence = read(path/'single.json.gz')
        payload = read(path/'native-input.json.gz')
        request = evidence['request']
        native = evidence['result']
        rid = record['run_id']
        if (root,case) not in self.inputs:
            fixture = root/'fixtures/single'/(case+'.json')
            config = read(fixture)
            sha = config.pop('sha256', None)
            if sha is not None:
                check(sha==content_sha(config), f'{fixture} changed')
            if 'configuration_hashes' in self.sources[root][0]:
                check(sha==self.sources[root][0]['configuration_hashes']['single/'+case], f'{fixture} not frozen')
            map_file = root/'maps'/case/'map.pgm'
            self.inputs[root,case] = dict(study=study,case_id=case,source=str(fixture),
                config_hash=sha or content_sha(config), map_sha256=digest(map_file),
                request_sha256=content_sha(config['request']),fixture_sha256=digest(fixture),
                map_path=str(map_file),budget_s=budget)
        meta = self.inputs[root,case]
        check(meta['map_sha256']==row.get('map_sha256') and meta['request_sha256']==row['request_sha256']
              ==content_sha(request) and request==payload['request'], f'{rid} invalid input')
        check(budget==row['budget_s']==payload['budget_s'], f'{rid} unexpected budget')
        check(self.frozen.setdefault(case,(meta['request_sha256'],meta['map_sha256']))==
              (meta['request_sha256'],meta['map_sha256']), f'{case} protocols use different map or poses')
        if (path/'native.stdout').stat().st_size and row.get('raw_status') not in ('watchdog_timeout', 'process_failed'):
            check(read(path/'native.stdout')==native, f'{rid} native mismatch')
        stages = native.get('stage_times', {})
        wall = row['solve_wall_s']
        record.update(request_sha256=meta['request_sha256'], map_sha256=meta['map_sha256'],
            config_hash=meta['config_hash'], budget_s=budget, planning_wall_s=wall,
            process_elapsed_s=row['planning_s'], process_overhead_s=row['planning_s']-wall,
            search_s=stages.get('search_s'), seed_s=stages.get('seed_s'),
            geometry_s=stages.get('geometry_s'), retime_s=stages.get('retime_s'),
            internal_certify_s=stages.get('internal_certify_s'),
            independent_certify_s=row.get('audit_wall_s'), first_certified_s=row.get('first_certified_s'),
            deadline_overrun_s=max(0.,wall-budget) if budget is not None else None,
            certificate=evidence['certificate'].get('reason'), min_certified_clearance_bound_m=None,
            expanded_nodes=native.get('expanded_nodes',native.get('expansions')),
            artifact=str(path/'single.json.gz'), artifact_sha256=digest(path/'single.json.gz'),
            input_sha256=digest(path/'native-input.json.gz'), native_sha256=digest(path/'native.stdout'),
            **{name:native.get(name) for name in ('collision_queries','analytic_attempts','feasible_candidates',
                'rejected_candidates','accepted_shortcuts')})
        if native.get('candidate_trace') is not None:
            record.update(candidates(native,method,rid))
        if native.get('clock_parent_plan') and native.get('plan'):
            parent = native['clock_parent_plan']
            parent_path = self.out/'clock_profiles'/study/case/method/str(repeat)
            info = clock_pair(parent,native['plan'],request,parent_path)
            self.clock_comparisons.append({k:record[k] for k in KEY}|info)
            record.update(clock_saving_s=info['clock_saving_s'], same_geometry=info['same_geometry'])
        if native.get('candidate_trace') is not None:
            if (path/'candidate_trace.jsonl').is_file():
                record['candidate_trace_sha256'] = digest(path/'candidate_trace.jsonl')
            record['incumbent_trace'] = str(path/'single.json.gz')+'#result.candidate_trace'
        if record['status']!='passed':
            return
        plan = native['plan']
        check(evidence['certificate']['executable'] and row['independently_certified'] and plan
              and phase_hash(plan,1)==row['phase_sha256'], f'{rid} missing certificate or changed trajectory')
        check(budget is None or wall<=budget, f'{rid} overrun incorrectly accepted')
        check(method!=PURE or all(p['mode']=='A' for p in plan if p['kind']=='motion'), f'{rid} non-A')
        first = self.success.setdefault((study,case,method),record) is record
        profile_file = self.out/'profiles'/case/(method+'.csv') if first and study!='S-30' else None
        if profile_file:
            record['profile_path'] = str(profile_file)
        cache_key = record['request_sha256'],record['phase_sha256']
        if cache_key not in self.cache or profile_file:
            self.cache[cache_key] = motion_summary(plan, request, profile_file)
        stats, phases = self.cache[cache_key]
        for field, name in [('planned_s','planned_s'),('physical_mode_switches','switches'),
                            ('gear_reversals','gear_changes'),('A_time_s','a_s'),('O_time_s','o_s'),
                            ('S_time_s','s_s'),('prepare_s','prepare_s'),('hold_s','hold_s')]:
            check(isclose(stats[field],row[name],abs_tol=1e-7), f'{rid} mismatched {name}')
        check(stats['planned_s']<=request['task_duration_cap'], f'{rid} duration')
        check(stats['goal_position_error_m']<=.02 and stats['goal_yaw_error_rad']<=pi/180,
              f'{rid} terminal pose mismatch')
        check(stats.get('maximum_curvature',0.) <= 1/request['limits']['radius']+1e-7, f'{rid} curvature')
        for k, limit in (('steer_peak_rad','steer_angle'),('wheel_speed_peak_mps','wheel_speed'),
                         ('steer_rate_peak_radps','steer_rate'),('steer_accel_peak_radps2','steer_acceleration'),
                         ('acceleration_peak_mps2','acceleration'),('jerk_peak_mps3','jerk')):
            check(stats.get(k,0.)<=request['limits'][limit]+1.e-7, f'{rid} {limit} sample exceeds limit')
        check(isclose(row['path_length_m'],row['a_forward_m']+row['a_reverse_m']+row['o_m']), f'{rid} lengths')
        sample = read(path/'samples.json.gz')
        check(isclose(min(s['physical_gap_m']['robot1'] for s in sample),row['min_clearance_m']),
              f'{rid} recorded gaps')
        record.update(stats, samples_sha256=digest(path/'samples.json.gz'), length_m=row['path_length_m'], forward_ackermann_m=row['a_forward_m'],
                      reverse_ackermann_m=row['a_reverse_m'], oblique_m=row['o_m'],
                      min_clearance_m=row.get('min_clearance_m'))
        self.phases.extend({k:record[k] for k in KEY} | p for p in phases)

    def loop(self, study, root, case, method):
        stage = 'D0-EXE' if self.legacy else 'S-EXE'
        record, row = self.receipt(stage, root, case, method, 1, exe=True)
        self.execution.append(record)
        chosen = self.success.get((study,case,method))
        if chosen:
            record.update({key:chosen.get(key) for key in ('config_hash','map_sha256','request_sha256',
                                                          'planned_s','budget_s')})
            record['reference_repeat'] = chosen['repeat']
        if not row or record['status']=='not_run':
            return
        metrics = row.get('metrics',{})
        elapsed = (row['end_ns']-row['plan_start_ns'])*1e-9 if row.get('end_ns') and row.get('plan_start_ns') else None
        record.update(controller_backend=row.get('observed_controller'), run_clock='Gazebo',
                      failed_elapsed_s=elapsed if record['status']=='execution_failed' else None,
                      protection_status=row.get('reason'), reference_hash=row.get('reference_sha256'),
                      goal_position_error_m=metrics.get('terminal_m'),
                      goal_yaw_error_rad=radians(metrics['terminal_deg']) if metrics.get('terminal_deg') is not None else None,
                      actual_s=row.get('actual_s') if record['status']=='passed' else None,
                      begin_ns=row.get('plan_start_ns'), end_ns=row.get('end_ns'), archive=row.get('archive_path'))
        if not row.get('archive_path') or not chosen:
            check(record['status']!='passed', 'execution without measured archive')
            return
        folder = Path(record['result_path']).parent
        ref = Path(read(folder/'launch.json')['reference'])
        source = read(ref)
        check(digest(ref)==row['reference_sha256'], f'{ref} reference file changed')
        check(source['source']==chosen['run_id'] and source['source_sha256']==chosen['artifact_sha256'] and
              content_sha(source['request'])==chosen['request_sha256'] and source['phase_sha256']==chosen['phase_sha256']
              ==row['expected_phase_sha256']==phase_hash(source['plan'],1), f'{ref} not the first certified reference')
        if record['status']=='passed':
            check(row['simulation_ready'] and row['phase_sha256']==chosen['phase_sha256'] and
                  record['controller_backend']=='baseline' and isclose(record['actual_s'],
                  (row['end_ns']-row['plan_start_ns'])*1e-9), f'{ref} closed-loop mismatch')
        path = folder/'control-evaluation.json'
        quality = read(path) if path.exists() else {}
        if not self.legacy and (quality.get('evaluation_schema')!=EVALUATION_SCHEMA
                                or not (folder/'aligned_control.json.gz').is_file()):
            quality = derive(row, folder, read, write)
            if quality:
                write(path,quality | dict(evaluation_schema=EVALUATION_SCHEMA))
        if (folder/'aligned_control.json.gz').exists():
            aligned = folder/'aligned_control.json.gz'
            trace = read(aligned)
            if trace:
                obs, events = measured_events(trace)
                event_file = self.out/'events'/case/(method+'.json')
                write(event_file, events)
                record.update(obs, mode_and_stop_events=str(event_file), actual_trace=str(aligned),
                              actual_trace_sha256=digest(aligned), tracking_RMSE=quality.get('tracking_position_rmse_m'),
                              min_clearance_m=quality.get('physical_gap_sample_m'),
                              actual_reverse_m=quality.get('actual_reverse_m'),
                              skipped_alignment_times=quality.get('skipped_alignment_times'),
                              aligned_grid_times=quality.get('aligned_grid_times'),
                              coverage_fraction=len(trace)/quality['aligned_grid_times']
                              if quality.get('aligned_grid_times') else None,
                              physical_sample_period_s=quality.get('measured_motion_sample_period_s'))
        record.update(reference_path=str(ref),
                      raw_sha256={f:digest(Path(row['archive_path'])/f) for f in
                      ('result.yaml','metrics/motion.jsonl.gz','timing_trace.jsonl','controller.log.gz',
                       'trajectories/model.json.gz') if (Path(row['archive_path'])/f).is_file()})

    def collect(self, study, method, root, budget, execution=None):
        for case in SINGLES:
            for repeat in (1,2,3):
                self.offline(study,root,case,method,repeat,budget)
            self.groups.append(dict(study=study, case_id=case, method_id=method, budget_s=budget,
                                    **aggregate(self.runs[-3:])))
            if execution:
                self.loop(study,execution,case,method)

    def report(self):
        for rows, columns in ((self.runs, MEASURES+['mode_sequence','deadline_overrun_s','incumbent_trace',
                'certificate','min_certified_clearance_bound_m']), (self.execution, ['actual_s','planned_s',
                'tracking_RMSE','goal_position_error_m','goal_yaw_error_rad','min_clearance_m','actual_reverse_m',
                'actual_trace','actual_stop_events','actual_switches','actual_length_m','actual_gear_reversals',
                'measured_wheel_speed_peak_mps','measured_steer_peak_rad'])):
            for row in rows:
                for col in columns:
                    row.setdefault(col,None)
        for filename, records in (('runs',self.runs), ('by_case',self.groups), ('attempts',self.attempts),
                                  ('execution',self.execution), ('phase_breakdown',self.phases),
                                  ('input_manifest',list(self.inputs.values()))):
            export_csv(self.out/(filename+'.csv'), records)
        if self.clock_comparisons:
            export_csv(self.out/'clock_pairs.csv',self.clock_comparisons)
        bad = [r for r in self.attempts if r['status']!='passed']
        bad.extend(r for r in self.runs+self.execution if r['attempt'] is None)
        if bad:
            export_csv(self.out/'failures.csv',bad)
        else:
            (self.out/'failures.csv').write_text('study,run_id,attempt,status,failure_reason,result_path\n')
        write(self.out/'runs.json', self.runs+self.execution)
        print(self.out, dict(Counter((r['study'],r['status']) for r in self.runs+self.execution)))
        if self.legacy:
            diagnosis(self)
            return
        compare(self)
        if (self.batch/'diagnosis/runs.json').exists():
            regression(self)
        (self.out/'definitions.md').write_text(DEFINITIONS)


def gain(a, b):
    return 100*(a-b)/a if a and b is not None else None


def compare(report):
    """Aggregate only the shared successful cases and retain every other receipt."""
    studies = {}
    comparisons = []
    for study, data in groupby(report.groups+[dict(r,passed_n=int(r['status']=='passed'),study='S-EXE',
                                    planned_n=1, measured_n=int(r['status'] not in ('infrastructure_failed','not_run')))
                                    for r in report.execution],key=lambda r:r['study']):
        groups = {(r['case_id'],r['method_id']):r for r in data}
        paired = [case for case in SINGLES if all(groups[case,m]['passed_n'] for m in SINGLE_METHODS)]
        stable = [case for case in paired if all(groups[case,m]['passed_n']==groups[case,m]['planned_n']
                                                 for m in SINGLE_METHODS)]
        table = {}
        for m in SINGLE_METHODS:
            records = [groups[c,m] for c in SINGLES]
            table[m] = {k:sum(r[k] for r in records) for k in ('planned_n','passed_n','measured_n')}
            table[m]['cases_all_passed'] = [r['case_id'] for r in records if r['planned_n']==r['passed_n']]
        table.update(common_success=paired, common_all_repeats_passed=stable)
        measures = (('actual_s','actual_length_m','actual_switches','actual_stop_events','actual_gear_reversals')
                    if study=='S-EXE' else ('planning_wall_s','first_certified_s','planned_s','length_m',
                        'physical_mode_switches','gear_reversals','stop_events','prepare_s','reverse_ackermann_m'))
        entries = []
        for case in SINGLES:
            a,b = (groups[case,m] for m in SINGLE_METHODS)
            item = dict(study=study, case_id=case, common_success=case in paired,
                        hybrid_passed_n=a['passed_n'], aos_passed_n=b['passed_n'])
            for metric in measures:
                x,y = a.get(metric), b.get(metric)
                item['hybrid_'+metric],item['aos_'+metric] = x,y
                if case in paired and x is not None and y is not None:
                    item['delta_'+metric] = y-x
                    item['gain_pct_'+metric] = gain(x,y)
            entries.append(item)
        comparisons.extend(entries)
        for metric in measures:
            shared = [r for r in entries if 'delta_'+metric in r]
            a,b = [sum(r[key+metric] for r in shared) if shared else None for key in ('hybrid_', 'aos_')]
            table[metric] = dict(cases=[r['case_id'] for r in shared], hybrid_sum=a, aos_sum=b,
                                 gain_pct=gain(a,b), improved=sum(r['delta_'+metric]<-1e-8 for r in shared),
                                 regressed=sum(r['delta_'+metric]>1e-8 for r in shared),
                                 tied=sum(abs(r['delta_'+metric])<=1e-8 for r in shared))
        if study != 'S-EXE':
            for m in SINGLE_METHODS:
                measured = [r['planning_wall_s'] for r in report.runs if r['study']==study and r['method_id']==m
                            and r['status'] not in ('infrastructure_failed','not_run') and r['planning_wall_s'] is not None]
                table[m]['wall_all_measured_median_s'] = median(measured) if measured else None
                table[m]['wall_all_measured_n'] = len(measured)
        studies[study] = table
    export_csv(report.out/'paired_comparison.csv',comparisons)
    write(report.out/'summary.json',dict(studies=studies,attempts=len(report.attempts),
        pending=[r['run_id'] for r in report.runs+report.execution if r['attempt'] is None],
        aggregation='Per-case median among passed runs (planning wall includes all measured runs), '
                    'sum paired case medians, report partial and all-three success sets separately. '
                    'Delta=AOS-Hybrid. Gain=100*(Hybrid-AOS)/Hybrid, null when denominator zero.'))


def regression(report):
    old = read(report.batch/'diagnosis/runs.json')
    results = []
    for study, source, rows, keys in (
            ('S-OFF','D0',report.groups,('planned_s','physical_mode_switches','gear_reversals',
             'stop_events','prepare_s','length_m','reverse_ackermann_m','planning_wall_s','min_clearance_m')),
            ('S-EXE','D0-EXE',report.execution,('actual_s','actual_stop_events','actual_switches',
                                               'tracking_RMSE','min_clearance_m'))):
        for r in rows:
            if r['study']!=study or r['method_id']!=MULTI:
                continue
            group = [item for item in old if item['study']==source and item['case_id']==r['case_id']
                     and item['method_id']==MULTI and item['status']=='passed']
            if not group:
                continue
            prior = group[0]
            check((prior['request_sha256'],prior['map_sha256'])==report.frozen[r['case_id']]
                  and prior['budget_s']==8., 'AOS regression input mismatch')
            all_old = aggregate(group) if study=='S-OFF' else prior
            for k in keys:
                a,b = all_old.get(k), r.get(k)
                results.append(dict(study=study,case_id=r['case_id'],metric=k,old=a,new=b,
                    delta=b-a if b is not None and a is not None else None,
                    old_build=prior['build_hash'],new_build=report.source(report.batch)[0]['build']))
    export_csv(report.out/'development_regression.csv',results)


def diagnosis(report):
    """D0 archival observations and the independently repeated, limited D0 check."""
    rows, phases = [], []
    for r in report.groups:
        case, method = r['case_id'],r['method_id']
        one = report.success['D0',case,method]
        run = next(row for row in report.execution if row['method_id']==method and row['case_id']==case)
        loc = report.batch/'development/D0'/case/method
        replay = {}
        if (loc/'output.json.gz').exists():
            d0 = read(loc/'output.json.gz')
            inp = read(loc/'input.json.gz')
            check(inp['budget_s']==8. and content_sha(inp['request'])==one['request_sha256'], loc)
            replay = dict(d0_output_sha256=digest(loc/'output.json.gz'), d0_status=d0.get('status'),
                          d0_limit_s=8., d0_planned_s=d0.get('duration_s'), d0_wall_s=d0.get('wall_s'),
                          d0_first_s=d0.get('first_certified_s'), d0_matches_archive=bool(d0.get('plan'))
                          and phase_hash(d0['plan'],1)==one['phase_sha256'])
        rows.append(dict(case_id=case,method_id=method,archive_budget_s=r['budget_s'],archive=one['artifact'],
            status=one['status'],reason=one['reason'],passed_repeats=r['passed_n'],
            **{k:r[k] for k in MEASURES}, mode_sequence=one['mode_sequence'], seed_s=one['seed_s'],
            actual_s=run['actual_s'],actual_stops=run['actual_stop_events'],actual_switches=run['actual_switches'],
            request_sha256=one['request_sha256'],map_sha256=one['map_sha256'],**replay))
        raw = read(Path(one['artifact']))
        begin=0.
        for i,p in enumerate(raw['result']['plan']):
            if p['kind']=='motion' and p['mode'] in ('A','O'):
                q = profile(p, raw['request']['limits'])
                speed, cap = q['speed_mps'], q['speed_cap_mps']
                j = np.argmin(cap)
                phases.append(dict(case_id=case,method_id=method,phase=i,kind=p['kind'],mode=p['mode'],
                    pieces=len(p['pieces']),cruise_ramp_fraction=p['cruise_ramp_fraction'],
                    start_s=begin,duration_s=p['duration'],min_point_cap_mps=cap[j],
                    min_point_cap_time_s=begin+q['t_s'][j],limiter=q['limiter'][j],speed_at_min_mps=speed[j],
                    peak_speed_mps=max(speed),peak_above_min=bool(max(speed)>cap[j]+1e-4),
                    max_steer_rate_radps=max(q['steer_rate_peak_radps']),peak_accel_mps2=max(abs(q['path_accel_mps2'])),
                    peak_jerk_mps3=max(abs(q['jerk_mps3']))))
            begin+=p['duration']
    export_csv(report.out/'diagnosis.csv',rows)
    export_csv(report.out/'clock_bottlenecks.csv',phases)
    body=['# 单车旧实现诊断','',
          '本目录仅作开发回归。旧 AOS 取 thesis_20261212_v21 的 8 s 离线归档，闭环取同名 _control 批次。'
          '旧双向实现取 thesis_20261212_single_exhaustive 的 enhanced 和 execution，原求解未设时限。'
          '两者各自取三次离线中位数，闭环均跟踪同方法首条认证结果。原始输入及轨迹摘要已逐次核验。'
          '下表按 AOS 减去旧双向实现分解时间损失。它只描述既有路线差异，不能作为限时算法比较。','',
          '|地图|路程差/m|平移时间差/s|原地转向时间/s|准备时间差/s|计划差/s|实测差/s|AOS 换模|双向换向|',
          '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for case in SINGLES:
        a,b = [next(r for r in rows if r['method_id']==m and r['case_id']==case) for m in SINGLE_METHODS]
        values = [b['length_m']-a['length_m'], b['A_time_s']+b['O_time_s']-a['A_time_s'], b['S_time_s'],
                  b['prepare_s']-a['prepare_s'], b['planned_s']-a['planned_s'],b['actual_s']-a['actual_s']]
        body.append('|'+case+'|'+'|'.join(f'{v:+.2f}' for v in values)+f"|{b['physical_mode_switches']}|{a['gear_reversals']}|")
    body += ['', '## 调用链和瓶颈','',
          '旧 AOS 六图首条结果均标记 CERTIFIED_FORWARD_PASSAGE。search.cpp 的 solve 先给 solve_route '
          '约 160 ms，再调用 single_vehicle_aisle_guide 和 refine_passage_junctions。原始 seed_s 只计前段工作。'
          '已有轨迹时 prefer_single_passage 先比较是否倒行，再比较辅助运动成本和时间。'
          '另有 PolicyScore::better_than 优先纯 A、solve_route 早退和跳过混合种子的路径。'
          '旧 trace 未列出全部被淘汰候选，不能以静态代码断定某次早退导致六图的时间损失。','',
          '04、07 中频繁原地转向和调轮占旧 AOS 计划的约一半。05 的主要差别是双向解反向行程长且反复换向。'
          '08 中双向解既有换向又有同向停车。09 和 15 中旧 AOS 虽少走路，调轮和原地转向开销却超过平移节省。'
          '旧双向搜索在 08 的中位耗时约 1.06 s，其他五图不足 0.1 s，几何处理占用更多计算时间。'
          '这些时间按旧实现的阶段名称记录。','']
    for m in SINGLE_METHODS:
        parts=[p for p in phases if p['method_id']==m and p['mode']=='A' and p['pieces']>1]
        label='旧双向' if m==PURE else '旧 AOS'
        body.append(f"{label} 的 {len(parts)} 个多曲线阿克曼运动段中，{sum(p['peak_above_min'] for p in parts)} 个"
                    '区段的车速峰值高于该段最低逐点速度上界。已有时间律能在部分位置加速。'
                    '局部速度上界不含全部高阶限制，差额不能直接解释为可节省时间。\n')
    body.extend(['## 限时复测','',
        'development/D0 中使用同一 8 s 输入的复测列在 diagnosis.csv 的 d0_ 字段。'
        '原双向实现内部仍含无期限调用，外层监视时间为 8.5 s，故只作开发记录。'
        '遇到与旧归档轨迹不同的复测时单独列出，沿用原闭环的参考不变。','',
        '|地图|方法|复测墙钟/s|复测计划/s|与历史首条相位相同|','|---|---|---:|---:|---|'])
    for r in rows:
        if r.get('d0_status'):
            number=lambda x:'未测' if x is None else f'{x:.3f}'
            body.append(f"|{r['case_id']}|{r['method_id']}|{number(r['d0_wall_s'])}|{number(r['d0_planned_s'])}|"
                        f"{'是' if r['d0_matches_archive'] else '否'}|")
    (report.out/'diagnosis.md').write_text('\n'.join(body)+'\n\n'+DEFINITIONS)


DEFINITIONS = """## 指标口径

- runs.csv 逐次列出离线槽位，execution.csv 为各自首条认证参考的闭环记录。attempts.csv 保留设施重试。CSV 空值与 JSON null 均表示原始记录缺失、未测或指标不适用，例如证书未提供连续净距下界、旧方法未分项计时、未启用随机扰动。时间字段不交叉相加。
- planning_wall_s 取求解器返回的内部总时间，含其内部认证。process_elapsed_s 含外层进程与序列化，二者之差不含独立复核。离线计算时间汇总包含超时，另列成功样本中位数。规划结果指标仅汇总通过样本。
- 计划路程用各五次曲线段的八点高斯求积，原地转向不累计平移。相邻 Motion 间均停稳，内部多项式段边界不计停车。相邻有效运动 A/O/S 不同计换模，相邻 A 的 gear 相反计换向。首段准备另列，合计只计算一次。
- profiles 在各相位的等分时间点采样，间隔不超过 0.05 s。车速幅值上界取车速、轮速、向心加速度、轮角速率、高转角降速及 A 的横摆角速度限制的交集。reachable_mps 在该离散上界和真实停车边界之间按车体加速度前后传播，仅作诊断。未包含全部二阶、三阶和连续约束。峰值基于运动阶段多项式解析求导后的采样，不表示严格全程极值。Prepare 的轮角没有独立实测，未反推轨迹。
- 计划最小采样净距使用原始物理车体和物理障碍/场地边界，在各相位不超过 0.10 s 的等分点计算。闭环最小采样净距取对齐至 0.04 s 仿真时钟网格的物理场景观测，原始观测周期另列。两者均不是连续认证下界。
- 闭环实际时间按归档 plan_start_ns 与 end_ns 之差计，仅通过者报告。运动轨迹以 0.04 s 对齐里程计估算，超过 0.061 s 的相邻样本不连接。有反馈的运动样本按 mode_observed 统计模式变化，相邻 A 中纵向速度绝对值不低于 0.02 m/s 后取符号变化。平移速度低于 0.01 m/s 且角速度绝对值低于 0.02 rad/s 持续至少 0.16 s 计停稳，排除初末停稳。轮端实测角度和轮速未写入原始里程计，无法列出实测峰值。控制命令、状态及观测见 archive 路径，跟踪误差为同一时刻参考与里程计位置之差的均方根。
"""



def candidates(native, method, ref=''):
    all_entries = native.get('candidate_trace') or []
    feasible = [r for r in all_entries if r.get('reason')=='CERTIFIED' and r.get('duration_s')]
    if not feasible:
        return {}
    selected = [r for r in feasible if r.get('selected')]
    first = feasible[0]
    fastest = min(feasible,key=lambda r:r['duration_s'])
    if not native.get('plan'):
        return dict(first_duration_s=first['duration_s'],minimum_duration_s=fastest['duration_s'])
    check(len(selected)==1, f'{ref} invalid selected candidate count')
    choice = selected[0]
    check(isclose(choice['duration_s'],native['duration_s']),f'{ref} chosen duration mismatch')
    check(isclose(native['minimum_duration_s'],fastest['duration_s']),f'{ref} minimum mismatch')
    limit = fastest['duration_s']+max(.1,.01*fastest['duration_s'])
    check(choice['duration_s']<=limit+1e-8, f'{ref} outside global time window')
    check(isclose(first['elapsed_s'],native['first_certified_s'],abs_tol=1e-7),f'{ref} first certification')
    check(all(r['elapsed_s']<=native['wall_s']+1e-6 for r in feasible),f'{ref} candidate elapsed times')
    # D1 and D2 do not yet include pure_a labels. Only the known A-only
    # prefix of their pools can establish a pure candidate in these archives.
    pure = []
    initial = True
    for r in feasible:
        if r['source'] not in ('bidirectional','rolling_fit'):
            initial = False
        if r.get('pure_a',method==PURE or initial and r['switches']==0):
            pure.append(r)
    a = min(pure,key=lambda r:r['duration_s']) if pure else {}
    result = dict(first_duration_s=first['duration_s'],first_source=first['source'],
        minimum_duration_s=fastest['duration_s'],minimum_source=fastest['source'],
        selected_source=choice['source'],selected_duration_s=choice['duration_s'],
        excess_over_min_s=choice['duration_s']-fastest['duration_s'],
        selected_minus_min_switches=choice['switches']-fastest['switches'],
        selected_minus_min_length_m=choice['length_m']-fastest['length_m'],
        window_s=limit-fastest['duration_s'],pure_priority_s=a.get('duration_s'),
        pure_priority_minus_selected_s=a['duration_s']-choice['duration_s'] if a else None,
        pure_priority_minus_selected_stops=a['stops']-choice['stops'] if a else None,
        first_minus_selected_stops=first['stops']-choice['stops'],
        first_minus_selected_s=first['duration_s']-choice['duration_s'],
        first_minus_selected_reversals=first['reversals']-choice['reversals'],
        first_minus_selected_switches=first['switches']-choice['switches'])
    return result


def audit_development(folder, request, plan):
    """Run the independently frozen D0 certifier, cache by exact input and binary."""
    from fwis_bringup.assembly_plan import native_call
    old = folder/'D0/build'
    spec = dict(request_sha256=content_sha(request),phase_sha256=phase_hash(plan,1),
                driver_sha256=digest(old/'old_driver'),library_sha256=digest(old/'libfwis_hybrid_joint.so'))
    path = folder/'audits'/(content_sha(spec)+'.json')
    if not path.exists():
        previous = os.environ.get('LD_LIBRARY_PATH','')
        os.environ['LD_LIBRARY_PATH'] = str(old)+os.pathsep+previous
        try:
            proof = native_call(old/'old_driver','certify',request,8.,plan=plan)
        finally:
            os.environ['LD_LIBRARY_PATH'] = previous
        write(path, dict(**spec,operation='certify',budget_s=8.,certificate=proof))
    saved = read(path)
    check(all(saved[k]==v for k,v in spec.items()),f'{path} changed audit record')
    return dict(independent_audit=saved['certificate'].get('reason'), independent_audit_path=str(path),
                independent_certified=saved['certificate'].get('executable') is True)


def clock_pair(before, after, req, out):
    """Only attribute a speed benefit to time scaling with identical spatial coefficients."""
    def signature(plan):
        return content_sha([{k:p[k] for k in ('kind','mode','gear','heading0','heading1','pieces')} for p in plan])
    first, final = signature(before), signature(after)
    old, _ = motion_summary(before, req, out/'parent.csv')
    new, _ = motion_summary(after, req, out/'selected.csv')
    fields = ('planned_s','A_time_s','O_time_s','S_time_s','prepare_s','hold_s','jerk_peak_mps3',
              'steer_rate_peak_radps','steer_accel_peak_radps2','wheel_speed_peak_mps','stop_events',
              'physical_mode_switches','gear_reversals')
    return dict(same_geometry=first==final, parent_geometry_sha256=first, selected_geometry_sha256=final,
        parent_phase_sha256=phase_hash(before,1),selected_phase_sha256=phase_hash(after,1),
        clock_saving_s=old['planned_s']-new['planned_s'] if first==final else None, profile_folder=str(out),
        **{prefix+k:data.get(k) for prefix,data in (('parent_',old),('selected_',new)) for k in fields})


def development(batch, audit_frozen):
    """Audit each development binary separately and retain rejects and timeouts."""
    dev = batch/'development'
    data, mechanisms, traces, clocks = [], [], [], []
    frozen = {}
    for path in sorted(dev.glob('D[0-9]*/single_map*/*/output.json.gz')):
        stage, case, method = path.relative_to(dev).parts[:3]
        raw = read(path)
        command = read(path.with_name('input.json.gz'))
        req = command['request']
        request_hash = content_sha(req)
        check(frozen.setdefault(case,request_hash)==request_hash, f'{path} fixture mismatch')
        key = dict(stage=stage,case_id=case,method_id=method)
        exe = dev/stage/'build'/('old_driver' if stage=='D0' and method==MULTI else 'hybrid_joint_case')
        facts = dict(**key,output_path=str(path), output_sha256=digest(path),request_sha256=request_hash,
                     binary_sha256=digest(exe) if exe.is_file() else None,
                     status=raw.get('status'),reason=raw.get('reason'),budget_s=command['budget_s'],
                     planning_wall_s=raw.get('wall_s'),first_certified_s=raw.get('first_certified_s'),
                     audit=raw.get('audit',{}).get('reason'),
                     **{k:raw.get(k) for k in ('feasible_candidates','rejected_candidates','expanded_nodes',
                                                'accepted_shortcuts','analytic_attempts','collision_queries')})
        facts.update({k:v for k,v in raw.get('stage_times',{}).items() if k.endswith('_s')})
        if raw.get('plan'):
            from paper_diagnostics import plan_metrics
            plan = raw['plan']
            check(method!=PURE or all(p['mode']=='A' for p in plan if p['kind']=='motion'), str(path))
            if audit_frozen:
                facts.update(audit_development(dev,req,plan))
            movement,_ = motion_summary(plan,req)
            metrics = plan_metrics(plan)
            facts.update(movement,phase_sha256=phase_hash(plan,1),length_m=metrics['path_length_m'],
                         reverse_ackermann_m=metrics['a_reverse_m'])
        if raw.get('clock_parent_plan') and raw.get('plan'):
            parent = raw['clock_parent_plan']
            pair = clock_pair(parent,raw['plan'],req,dev/'clock_profiles'/stage/case/method)
            if audit_frozen:
                parent_proof = audit_development(dev,req,parent)
                pair.update(parent_certified=parent_proof['independent_certified'],
                            parent_audit_path=parent_proof['independent_audit_path'],
                            selected_certified=facts['independent_certified'],
                            selected_audit_path=facts['independent_audit_path'])
            clocks.append(key|pair)
        audit = candidates(raw,method,path)
        if audit:
            mechanisms.append(key|audit)
        traces.extend(key|dict(candidate=i)|row for i,row in enumerate(raw.get('candidate_trace',[])))
        data.append(facts)
    for name, rows in (('iterations',data),('mechanism_checks',mechanisms),('candidate_records',traces),
                       ('clock_pairs',clocks)):
        if rows:
            export_csv(dev/(name+'.csv'),rows)
    (dev/'metrics.md').write_text("""# 开发阶段证据口径

iterations.csv 保留每个 D 阶段的原始请求、输出及可执行文件校验值。除正式批次外，开发版本只用于诊断。带 --audit-development 时，用 D0/build 中冻结的 old_driver 和 libfwis_hybrid_joint.so 独立调用 certify，按请求、相位、认证程序及库的哈希缓存至 audits。复查时间不计入求解。

candidate_records.csv 按原顺序保留候选与失败原因。mechanism_checks.csv 对比同一认证集合的首条、严格最短、最终选择和将纯 A 置顶时的最短结果。它只改变排序，不代表完整复跑旧策略。早期未保存 pure_a 标志的记录仅将双向候选和其已知的纯 A 精修项记入纯 A 对照，不据此判断其他来源的模式。

若存在 clock_parent_plan，clock_pairs.csv 对比父轨迹及最终轨迹。只有每个相位的类别、模式、挡位、起末航向及全部空间曲线系数相同，才把差值计为同几何配时收益。clock_profiles 下分别保存两条时间律的沿程采样，单位和限制见 diagnosis/diagnosis.md。
""")
    print('Development',len(data),'outputs,',len(traces),'candidate records,',len(clocks),'clock pairs')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('batch', type=Path)
    ap.add_argument('--audit-development', action='store_true', help='verify with the frozen D0 certifier')
    ap.add_argument('--development', action='store_true', help='scan D0–D4 internal candidate outputs only')
    ap.add_argument('--diagnosis', action='store_true', help='only audit old archived results')
    ap.add_argument('--main-only', action='store_true', help='omit separate 30 s batch')
    ap.add_argument('--execution', type=Path, help='optional sibling execution batch')
    ap.add_argument('--sensitivity', type=Path, help='optional alternative 30 s batch')
    args = ap.parse_args()
    root = args.batch.resolve()
    if args.development or args.audit_development:
        development(root, args.audit_development or (root/'development/audits').is_dir())
        return
    study = Study(root, args.diagnosis)
    if args.diagnosis:
        base = root.parent/'thesis_20261212_single_exhaustive'
        study.collect('D0', PURE, base/'enhanced', None, base/'execution')
        study.collect('D0', MULTI, root.parent/'thesis_20261212_v21', 8., root.parent/'thesis_20261212_v21_control')
    else:
        for method in SINGLE_METHODS:
            study.collect('S-OFF', method, root, 8., args.execution or root)
        if not args.main_only:
            for method in SINGLE_METHODS:
                study.collect('S-30', method, args.sensitivity or root/'sensitivity', 30.)
    study.report()


if __name__=='__main__':
    main()
