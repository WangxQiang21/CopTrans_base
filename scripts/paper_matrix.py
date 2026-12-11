#!/usr/bin/env python3
"""Run or resume the four thesis experiments on the current Release."""
import argparse
from contextlib import contextmanager
from datetime import datetime
import gzip
from hashlib import sha256
import json
from math import degrees, radians
import os
import re
from pathlib import Path
import subprocess
from time import perf_counter

import yaml

from fwis_bringup.assembly_plan import native_executable, plan_assembly
from fwis_bringup.cts_cases import load_cases
from fwis_bringup.cts_offline import run_case, save
from ranger_mini_gz.scene_generator import load_experiment_scene, read_map, write_map
from ranger_mini_gz.scene_geometry import local_pose

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'ros2_ws/src/fwis_bringup/config'
RUNS = Path(os.environ.get('COPTRANS_RUN_ROOT', ROOT/'reports/runs')).resolve()
CASES = load_cases(CONFIG)
STAGING = yaml.safe_load((CONFIG/'cts_paper_assembly.yaml').read_text())
SINGLES = sorted(path.stem for path in (ROOT/'ros2_ws/src/ranger_mini_gz/scenarios/single_history').glob('*.yaml'))
VERSIONS = ('v3','v4','v5')
CONTROLS = ('baseline','sec','sccc')


def matrix():
    return {'single': [(name,'v5') for name in SINGLES],
            'assembly': [(name,method) for name in STAGING for method in ('lazy','spatial_st')],
            'planning': [(name,version) for name in CASES for version in VERSIONS],
            'control': [(name,control) for name in CASES for control in CONTROLS]}


def command(args, **options):
    return subprocess.check_output(args, cwd=ROOT, text=True, **options).strip()


def config_for(case):
    return yaml.safe_load(command(['bash','test','--version','v5','--case',case,'--dry-run']))


@contextmanager
def backend(version):
    keys = ('COPTRANS_TEST_VERSION','COPTRANS_BASELINE_PREFIX','COPTRANS_BASELINE_SOLVER',
            'COPTRANS_FOUR_PREFIX', 'COPTRANS_FOUR_SOLVER')
    previous = {k: os.environ.get(k) for k in keys}
    os.environ['COPTRANS_TEST_VERSION'] = version
    if version!='v5':
        cache = ROOT/'ros2_ws/build/coptrans-test-versions'
        receipt = cache/(version+'.path')
        worktree = Path(receipt.read_text().strip()) if receipt.exists() else cache/version
        os.environ['COPTRANS_BASELINE_PREFIX'] = str(worktree/'ros2_ws/install')
        os.environ['COPTRANS_BASELINE_SOLVER'] = str(ROOT/'scripts/coptrans_baseline_solver')
        patch = sha256((ROOT/'scripts/baseline_four_mounts.patch').read_bytes()).hexdigest()[:16]
        commit = command(['git','-C',str(worktree),'rev-parse','HEAD'])
        os.environ['COPTRANS_FOUR_PREFIX'] = str(cache/f'four-{commit}-{patch}'/'install')
        os.environ['COPTRANS_FOUR_SOLVER'] = str(ROOT/'scripts/coptrans_four_solver')
    try:
        yield
    finally:
        for k,v in previous.items():
            if v is None: os.environ.pop(k,None)
            else: os.environ[k]=v


class Experiments:
    def __init__(self, folder, retry):
        self.folder, self.retry = folder, retry
        self.maps, self.configs = {}, {}
        self.folder.mkdir(parents=True,exist_ok=True)
        self.build = command(['python3','scripts/source_fingerprint.py',str(ROOT)])
        protocol = dict(build=self.build, commit=command(['git','rev-parse','HEAD']), cases=matrix(),
                        started_at=datetime.now().astimezone().isoformat(), controllers=CONTROLS,
                        four_mount_patch_sha256=sha256((ROOT/'scripts/baseline_four_mounts.patch').read_bytes()).hexdigest(),
                        baselines={version: command(['git','rev-parse',ref]) for version,ref in
                                   [('v3','3bb5823c8'),('v4','c79a0518d')]})
        protocol['field_cases'] = {}
        for name,case in CASES.items():
            if not case.get('source_run'):
                continue
            cfg=self.configs[name]=config_for(name)
            keys=('start','goal','assembly_starts','speed_profile','transport_task','assembly_planner_overrides','dock_assignment')
            protocol['field_cases'][name]=dict(source_run=case['source_run'],map_sha256=case['map_sha256'],
                                               inputs={key:cfg.get(key) for key in keys})
        manifest = folder/'protocol.json'
        if manifest.exists():
            old=json.loads(manifest.read_text())
            if old['build']!=self.build or old['cases']!=json.loads(json.dumps(protocol['cases'])):
                raise SystemExit('此目录中的构建或用例已不同，请为新一轮指定新的 --output。')
            if old.get('baselines') != protocol['baselines'] or (
                'four_mount_patch_sha256' in old and old['four_mount_patch_sha256'] != protocol['four_mount_patch_sha256']
            ):
                raise SystemExit('对照版本或四挂点适配已改变，请使用新的 --output。')
            if 'field_cases' not in old:
                save(manifest,dict(old,field_cases=protocol['field_cases']))
        else:
            save(manifest,protocol)

    def inputs(self, case):
        if case not in self.configs:
            self.configs[case]=config_for(case)
        cfg=self.configs[case]
        scene=load_experiment_scene(cfg)
        if scene.name not in self.maps:
            path=self.folder/'maps'/scene.name
            path.mkdir(parents=True,exist_ok=True)
            if not (path/'map.yaml').exists(): write_map(scene,path,'map',scene.resolution)
            if sha256((path/'map.pgm').read_bytes()).hexdigest()!=CASES[case]['map_sha256']:
                raise ValueError(f'{scene.name} 地图校验失败')
            self.maps[scene.name]=read_map(path/'map.yaml')
        return cfg,scene,self.maps[scene.name]

    def assembly(self, case, method, folder):
        fixture=STAGING[case]
        cfg,scene,grid=self.inputs(fixture['route'])
        def rad(p): return (*p[:2],radians(p[2]))
        starts=([rad(p) for p in fixture['vehicle_starts']] if 'vehicle_starts' in fixture else
                cfg.get('assembly_starts',scene.assembly_starts))
        ref=rad(fixture['reference']) if 'reference' in fixture else cfg['start']
        result=plan_assembly(scene,grid,local_pose(ref,scene.cargo.offset),
                             starts=dict(zip(scene.vehicle_ids,starts,strict=True)),strategy=method,
                             profile=cfg['speed_profile'],overrides=cfg['assembly_planner_overrides'])
        save(folder/'assembly.json.gz',result,compress=True)
        tracks=result.get('tracks',{})
        return dict(status=result.get('status','failed'),reason=result.get('reason'),planning_s=result['wall_s'],
                    planned_s=result.get('duration_s'),delays=result.get('delays'),assignment=result.get('assignment'),
                    spatial_conflict_pairs=result.get('spatial_conflict_pairs'),pair_checks=result.get('pair_checks'),
                    extensions=result.get('motion_extensions_s'), length_m=sum(p['length_m'] for p in tracks.values()) if tracks else None,
                    map=scene.name,map_sha256=CASES[fixture['route']]['map_sha256'],vehicle_starts=starts,reference=ref,
                    cargo_geometry=dict(size_m=scene.cargo.size,offset_m=scene.cargo.offset,outline_xy_m=scene.cargo.outline))

    def planning(self, case, version, folder):
        cfg,scene,grid=self.inputs(case)
        with backend(version):
            # Each invocation stores its model and full-resolution certificate beside the result.
            trial=folder/'plan'
            if trial.exists():
                trial=folder/('plan-'+datetime.now().strftime('%H%M%S%f'))
            row=run_case(cfg,scene,grid,native_executable(),trial,transport_only=True)
        cruise=row.get('transport_cruise',{})
        return dict(status=row['status'],reason=row.get('reason'),certificate=row.get('certificate'),planning_s=row.get('transport_s'),
                    planned_s=row.get('transport_duration_s'),switches=cruise.get('switches'),
                    reverse_ackermann_s=cruise.get('reverse_ackermann_s'),map=scene.name,
                    map_sha256=CASES[case]['map_sha256'],artifact=str(trial.relative_to(self.folder)),
                    four_mount_port=version!='v5' and len(scene.vehicle_ids)==4,
                    vehicle_count=len(scene.vehicle_ids),
                    start=cfg['start'],goal=cfg['goal'],budget_s=cfg['planner_overrides']['solve_budget_s'])

    def selected(self):
        rows={}
        for case,version in matrix()['planning']:
            path=self.folder/'planning'/case/version/'result.json'
            if not path.is_file(): raise SystemExit('控制对照需要本轮全部规划结果。')
            rows[case,version]=json.loads(path.read_text())
        # Maximize coverage, then compare duration and solve time on paired successes.
        counts={v:sum(rows[c,v]['status']=='passed' for c in CASES) for v in VERSIONS}
        tied=[v for v in VERSIONS if counts[v]==max(counts.values())]
        shared=[c for c in CASES if all(rows[c,v]['status']=='passed' for v in tied)]
        if max(counts.values())==0:raise SystemExit('所有规划器都未产出认证轨迹。')
        selected=min(tied,key=lambda v:(sum(rows[c,v]['planned_s'] for c in shared),
                                        sum(rows[c,v]['planning_s'] for c in shared),v))
        save(self.folder/'selection.json',dict(selected=selected,passed=counts,tiebreak_cases=shared))
        return selected

    def simulator(self, section, case, variant, folder, version):
        args=(['single',case,'--experiment','full_route'] if section=='single' else
              ['--case',case,'--stage','transport','--transport-control',variant])
        # Preserve the launcher's shared simulator lock across all sections and versions.
        env=dict(os.environ,COPTRANS_BATCH_ID=self.folder.name+'-'+section+'-'+variant,
                 COPTRANS_OPTIMIZATION_TITLE='论文验收 · '+section,
                 COPTRANS_OPTIMIZATION_SUMMARY='固定论文用例、同一速度配置与连续认证')
        expected_hash = None
        if section == 'control':
            selected_folder = self.folder/'planning'/case/version
            planned = json.loads((selected_folder/'result.json').read_text())
            if planned['status'] != 'passed':
                return dict(status='not_run', reason='所选规划器未得到认证轨迹', planner=version)
            with gzip.open(self.folder/planned['artifact']/'transport.json.gz','rt') as stream:
                source=json.load(stream)
            phases=source['result']['plan']
            count=len(source['request']['vehicles'])
            expected_hash=phase_hash(phases,count)
            reference=selected_folder/'control-reference.json'
            if not reference.exists():
                save(reference,dict(plan=phases,status='CERTIFIED_POLICY_COMPLIANT',reason='PAIRED_CONTROLLER_REFERENCE'))
            env['COPTRANS_CONTROL_REFERENCE']=str(reference)
        log=folder/'launch.log'
        with log.open('w') as stream:
            # All three controllers live in the v5 integration stack. For the control
            # experiment, the selected planner supplies only the immutable reference.
            proc=subprocess.run(['bash','test','--version','v5',*args,'--no-build','--timeout','1200'],
                                cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT,env=env)
        contents=log.read_text(errors='replace')
        archives=[line.removeprefix('Run directory ') for line in contents.splitlines() if line.startswith('Run directory ')]
        if not archives or not (Path(archives[-1])/'result.yaml').is_file():
            return dict(status='failed',reason=contents[-500:],exit_code=proc.returncode)
        archive=Path(archives[-1]);raw=yaml.safe_load((archive/'result.yaml').read_text())
        from test_history.archive import loop_metrics
        measured=loop_metrics(raw)
        trace = archive/'timing_trace.jsonl'
        events = []
        if trace.is_file():
            events = [json.loads(line) for line in trace.read_text().splitlines() if line.strip()]
            plan_id = raw.get('plan_id')
            events = [e for e in events if plan_id is None or e.get('plan_id') == plan_id]
        observed_controller=next((e['transport_control'] for e in reversed(events)
                                  if e.get('event')=='native_group_admission' and e.get('transport_control')),None)
        if raw.get('status')=='passed' and measured['execution_s'] is None:
            complete=next((e for e in reversed(events) if e.get('phase')=='COMPLETE' and e.get('start_ns')),None)
            if complete:
                measured['execution_s']=(complete['ros_time_ns']-complete['start_ns'])*1e-9
            else:
                start=next((e for e in reversed(events) if e.get('event')=='permit_enabled' and e.get('start_ns')),None)
                finish=next((e for e in reversed(events) if e.get('event')=='finish' and e.get('result')=='passed'),None)
                if start and finish and finish['ros_time_ns'] >= start['start_ns']:
                    measured['execution_s']=(finish['ros_time_ns']-start['start_ns'])*1e-9
        launch = contents
        recorded_launch = archive/'launch.log.gz'
        if recorded_launch.is_file():
            with gzip.open(recorded_launch,'rt',errors='replace') as stream:
                launch=stream.read()
        both=bool(re.search(r'\[rviz2-\d+\]: process started',launch) and
                  len(re.findall(r'\[gz-\d+\]: process started',launch))>=2)
        actual_hash=None
        model=archive/'trajectories/model.json.gz'
        if model.exists():
            with gzip.open(model,'rt') as stream:
                retained=json.load(stream)
            actual_hash=phase_hash(retained['phases'],len(retained['request']['vehicles']))
        state={'stopped':'failed','rejected':'failed','timeout':'timed_out'}.get(raw['status'],raw['status'])
        reason=raw.get('reason')
        if state=='passed' and not both: state,reason='failed','联合界面缺少启动记录'
        if state=='passed' and expected_hash and actual_hash!=expected_hash:
            state,reason='failed','执行轨迹与本轮规划轨迹不一致'
        if state=='passed' and section=='control' and observed_controller!=variant:
            state,reason='failed','执行控制器与当前试验不一致'
        return dict(status=state, reason=reason, archive=archive.name, archived_status=raw['status'],
                    map=raw.get('scenario'), planner=version, control_stack='v5', observed_controller=observed_controller,
                    planning_s=planned['planning_s'] if section=='control' else raw.get('planner_wall_s'),
                    planned_s=planned['planned_s'] if section=='control' else raw.get('plan_duration_s'),
                    actual_s=measured.get('execution_s') if state=='passed' else None,
                    metrics=measured, phase_sha256=actual_hash,expected_phase_sha256=expected_hash,gui=both,
                    max_mount_error_m=measured['mount_m'], max_pairwise_spacing_error_m=measured['spacing_m'])

    def run(self, section, cells):
        version=self.selected() if section=='control' else 'v5'
        for case,variant in cells:
            folder=self.folder/section/case/variant
            folder.mkdir(parents=True,exist_ok=True)
            result=folder/'result.json'
            if result.exists() and (not self.retry or json.loads(result.read_text())['status'] in ('passed','unsupported')):
                continue
            print(section,case,variant,flush=True)
            if section=='assembly': row=self.assembly(case,variant,folder)
            elif section=='planning': row=self.planning(case,variant,folder)
            else: row=self.simulator(section,case,variant,folder,version)
            save(result,dict(row,case=case,variant=variant,section=section,build=self.build))
            print(row['status'],row.get('reason'),flush=True)


def phase_hash(phases, count):
    """Compare the phase clocks and geometry independently of the ROS publication epoch."""
    normalized=[]
    for p in phases:
        mode=p['mode'] if isinstance(p['mode'],str) else 'AOS'[p['mode']]
        kind=p['kind'] if isinstance(p['kind'],str) else ('motion','prepare','hold')[p['kind']]
        def numbers(values):
            return [float(v) if v else 0. for v in values]
        pieces=[list(map(numbers, [s[k] for k in ('x','y','yaw')] if isinstance(s,dict) else s))
                for s in p['pieces']]
        normalized.append([kind,mode,float(p['duration']),float(p.get('cruise_ramp_fraction',0.)),
                           p['gear'][:count],numbers(p['heading0'][:count]),numbers(p['heading1'][:count]),pieces])
    return sha256(json.dumps(normalized,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('section',choices=('all','list',*matrix()))
    cli.add_argument('--output',type=Path)
    cli.add_argument('--case',action='append')
    cli.add_argument('--retry-failed',action='store_true')
    args=cli.parse_args()
    if args.section=='list':
        for k,items in matrix().items(): print(k,len(items),' '.join(dict.fromkeys(c for c,_ in items)))
        return
    folder=args.output or RUNS/('thesis_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    suite=Experiments(folder.resolve(),args.retry_failed)
    print('Paper results',suite.folder,flush=True)
    for section,items in matrix().items():
        if args.section not in ('all',section):continue
        selected=[i for i in items if not args.case or i[0] in args.case]
        if args.case and not selected and args.section!='all':cli.error('该章节没有所选用例')
        suite.run(section,selected)


if __name__=='__main__':main()
