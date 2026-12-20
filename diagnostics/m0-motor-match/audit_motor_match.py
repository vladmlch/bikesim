#!/usr/bin/env python3
"""Independent read-only reduction of a terminal two-arm BikeSim workpair."""
import argparse
import csv
from decimal import Decimal as D, localcontext
import hashlib
import io
import json
from pathlib import Path
import re
import stat
import struct
import sys

PREFIX = ('arm interval_id start_s end_s theta_start_rad theta_end_rad omega_start_rad_s '
          'omega_end_rad_s front_tau_nm rear_tau_nm pedal_tau_nm weld_tau_nm motor_tau_nm').split()
SPINDLE = [f'{pedal}_{kin}_{phase}_{unit}' for pedal in ('front','rear') for phase in ('start','end')
           for kin,unit in (('x','m'),('z','m'),('vx','mps'),('vz','mps'))]
HEADER = PREFIX + SPINDLE + ['model_valid','numerically_valid','reasons']
SIDES = ('A','B')
KNOWN16 = {'A':D('3.8712990224484081'),'B':D('4.6471236932783455')}
HEX = re.compile(r'[a-f0-9]{64}\Z')
DT = D('.00125')
EPS_ANGLE = D('1e-13')
EPS_REACTION = D('1e-7')
EPS_TIME = D('1e-14')


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def member(p):
    s=p.lstat()
    require(stat.S_ISREG(s.st_mode) and stat.S_IMODE(s.st_mode)==0o600 and s.st_nlink==1 and 0<s.st_size<=8*1024**2,'not a sealed evidence member')
    a=p.read_bytes()
    s2=p.stat()
    require(len(a)==s.st_size and (s.st_dev,s.st_ino,s.st_size,s.st_ctime_ns,s.st_mtime_ns)==
            (s2.st_dev,s2.st_ino,s2.st_size,s2.st_ctime_ns,s2.st_mtime_ns),'evidence member drift')
    return a


def digest(b):
    return hashlib.sha256(b).hexdigest()


def analyze(b):
    table=csv.DictReader(io.StringIO(b.decode('utf-8'),newline=''),delimiter='\t',strict=True)
    require(table.fieldnames==HEADER,'work header mismatch')
    by={arm:{} for arm in SIDES}
    for t in table:
        require(list(t)==HEADER and all(isinstance(x,str) for x in t.values()),'malformed raw work row')
        arm=t['arm']
        require(arm in SIDES,'arm identity')
        require(re.fullmatch(r'1[6-9]|2[0-3]',t['interval_id']) is not None,'interval tag')
        i=int(t['interval_id'])
        require(i==16+len(by[arm]),'duplicate, unsorted or missing work interval')
        require(t['model_valid'] in ('0','1') and t['numerically_valid'] in ('0','1'),'invalid validity literal')
        valid=t['model_valid']==t['numerically_valid']=='1'
        reasons=t['reasons'].split('|') if t['reasons'] else []
        require(len(reasons)<=48 and all(re.fullmatch(r'[A-Za-z0-9_.:-]{1,128}',x) for x in reasons),'invalid reason tokens')
        require(valid or reasons or (i>16 and not by[arm][i-1]['valid']),'missing first invalid reason')
        f={k:D(t[k]) for k in HEADER[2:-3]}
        require(all(x.is_finite() and abs(x)<=D('10000000') for x in f.values()),'non-finite or out-of-domain work value')
        start,end=f['start_s'],f['end_s']
        require(abs(start-D(i)*DT)<=EPS_TIME and abs(end-D(i+1)*DT)<=EPS_TIME and start<end,'physical interval time')
        torque=f['pedal_tau_nm']
        require(abs(f['front_tau_nm']+f['rear_tau_nm']-torque)<=EPS_REACTION and
                abs(f['weld_tau_nm']-torque)<=EPS_REACTION,'foot equality torque witness does not match native weld')
        if i==16:
            require(abs(torque-KNOWN16[arm])<=EPS_REACTION,'actual #16 differs from authenticated arm')
        if i>16:
            prev=by[arm][i-1]['raw']
            require(prev['end_s']==start and prev['theta_end_rad']==f['theta_start_rad'] and
                    prev['omega_end_rad_s']==f['omega_start_rad_s'],'crank phase continuity')
            for k in SPINDLE[::8]:
                side=k.split('_')[0]
                for kin,unit in (('x','m'),('z','m'),('vx','mps'),('vz','mps')):
                    require(abs(f[f'{side}_{kin}_start_{unit}']-prev[f'{side}_{kin}_end_{unit}'])<=EPS_ANGLE,
                            'spindle phase discontinuity')
        work=torque*(f['theta_end_rad']-f['theta_start_rad'])
        by[arm][i]={'raw':f,'valid':valid,'reasons':reasons,'work':work}
    require(len(by['A'])==len(by['B'])==4,'exactly the one frozen native period required')
    end=16+len(by['A'])
    for k in ('start_s','theta_start_rad','omega_start_rad_s',*[x for x in SPINDLE if '_start_' in x]):
        require(by['A'][16]['raw'][k]==by['B'][16]['raw'][k],'initial cut phase mismatch')
    for i in range(16,end):
        for k in ('start_s','end_s'):
            require(by['A'][i]['raw'][k]==by['B'][i]['raw'][k],'paired clock mismatch')
    first={arm:next((i for i in range(16,end) if not by[arm][i]['valid']),None) for arm in SIDES}
    require(all(x is None for x in first.values()),'never compare work from an invalid motor-match period')
    cutoff=min((end,*(x for x in first.values() if x is not None)))
    common=list(range(16,cutoff))
    totals=({arm:sum((by[arm][i]['work'] for i in common),D(0)) for arm in SIDES} if common else None)
    def facts(arm):
        f=first[arm]
        v0=by[arm][16]['raw']; v1=by[arm][common[-1]]['raw'] if common else None
        def projection(x,stage):
            return {k:str(x[k]) for k in [f'theta_{stage}_rad',f'omega_{stage}_rad_s',*[s for s in SPINDLE if f'_{stage}_' in s]]}
        out={'first_invalid':f,'reasons':by[arm][f]['reasons'] if f is not None else [],
             'native_end_exclusive':end,'theta_spindles_start':projection(v0,'start'),
             'theta_spindles_valid_end':projection(v1,'end') if v1 else None}
        if common:
            motors=[by[arm][i]['raw']['motor_tau_nm'] for i in common]
            out['motor_tau_range_nm']=[str(min(motors)),str(max(motors))]
        return out
    return {'interval':{'first_included':common[0] if common else None,'last_included':common[-1] if common else None,
                        'count':len(common),'elapsed_s':str(D(len(common))*DT)},
            'signed_work_j':{arm:str(totals[arm]) for arm in SIDES} if totals else None,
            'signed_B_minus_A_j':str(totals['B']-totals['A']) if totals else None,
            'signed_B_over_A':str(totals['B']/totals['A']) if totals and totals['A']>0 else None,
            'arms':{arm:facts(arm) for arm in SIDES}}


PREFIX_HASH = {'accepted':'b3383db15a9981450282b2bc3dded99f2d1a917250acf38debf8ec9743d618d6',
               'pose':'48e890ddf494c0d9cd95afd2be0e75259395a47d17940a6967d6e42d1d1be2ce'}
ROW_FILES = {'work.tsv','commands.tsv','phase.evidence','due-plans.tsv','terminal.tsv','pose.tsv','contacts.tsv','effort.tsv','motor-match.tsv',
             *(f'prefix-{a}.{k}.tsv' for a in SIDES for k in PREFIX_HASH)}
PHASE = ('arm interval_id start_s next16_state_sha256 next16_model_sha256 pre_compute_state_sha256 '
         'effective_model_sha256 command_sha256 incoming_m0_sha256 outgoing_m0_sha256 '
         'held_sha256 fresh_sha256 chosen_sha256 coast_in_nm coast_out_nm native_path '
         'except_ctrl_sha256 integration_model_sha256').split()
PLAN = 'arm interval_id joint held_nm fresh_nm chosen_nm'.split()
CTRL = 'arm interval_id joint selected_prewrite_nm written_ctrl solved_active_nm'.split()
TERM = 'dispatched_next common_valid_end_exclusive first_invalid_A first_invalid_B stop changed_leg_delivery_count'.split()
LEGS = {f'rider_{j}_{side}' for j in ('hip','knee') for side in ('front','rear')}
UPPER = {'rider_torso_hinge', *(f'rider_{j}_{side}' for j in ('shoulder','elbow') for side in ('left','right'))}


def data_rows(b,header):
    t=csv.DictReader(io.StringIO(b.decode('utf-8'),newline=''),delimiter='\t',strict=True)
    require(t.fieldnames==header,'evidence header mismatch: '+header[-1])
    r=list(t)
    require(all(list(x)==header and all(isinstance(z,str) for z in x.values()) for x in r),'malformed evidence records')
    return r


def binary(n):
    d=D(n)
    require(d.is_finite() and abs(d)<=D('10000000'),'nonfinite or unphysical evidence scalar')
    return struct.pack('d',float(d))


def finite_fields(rows, fields):
    for r in rows:
        for k in fields:
            binary(r[k])


def by_key(rows, expected, fields):
    got={tuple(r[k] for k in fields):r for r in rows}
    require(len(got)==len(rows) and set(got)==expected,'missing or duplicate keyed evidence')
    return got


def verify_integrity(data, result):
    require(set(data)==ROW_FILES,'exact native evidence roster')
    for arm in SIDES:
        for k,h in PREFIX_HASH.items():
            b=data[f'prefix-{arm}.{k}.tsv']
            require(len(b.splitlines())==17 and digest(b)==h,'accepted shared prefix differs from prior sealed #0–15')
    end=result['arms']['A']['native_end_exclusive']
    first={a:result['arms'][a]['first_invalid'] for a in SIDES}
    cutoff=min((end,*(i for i in first.values() if i is not None)))
    expected_stop='native_invalid' if any(i is not None for i in first.values()) else 'horizon'
    terminal=data_rows(data['terminal.tsv'],TERM)
    require(len(terminal)==1,'native terminal count')
    t=terminal[0]
    require(t['dispatched_next']==str(end) and t['common_valid_end_exclusive']==str(cutoff) and
            all(t['first_invalid_'+a]==('' if i is None else str(i)) for a,i in first.items()) and
            t['stop']==expected_stop and t['changed_leg_delivery_count'] in ('1','2','3','4'),'native terminal/raw validity join')
    ticks=[8,12,16]+([20] if end==24 else [])
    keys={(a,str(i)) for a in SIDES for i in ticks}
    phases=by_key(data_rows(data['phase.evidence'],PHASE),keys,('arm','interval_id'))
    phase_fields=[k for k in PHASE if k.endswith('_sha256') and k not in ('except_ctrl_sha256','integration_model_sha256')]
    for key,p in phases.items():
        i=int(key[1]); hash_keys=list(phase_fields)
        if i==16: hash_keys+=['except_ctrl_sha256','integration_model_sha256']
        else: require(not p['except_ctrl_sha256'] and not p['integration_model_sha256'],'shared-cut hashes present outside intervention')
        require(all(HEX.fullmatch(p[k]) for k in hash_keys),'phase hash not present')
        require(binary(p['start_s'])==struct.pack('d',float(D(i)*DT)) or
                abs(D(p['start_s'])-D(i)*DT)<=EPS_TIME,'native due clock')
        for f in ('coast_in_nm','coast_out_nm'): binary(p[f])
        require((p['native_path']=='cached_acc' if i==16 else p['native_path'] in ('cached_acc','skip_vel') if i==20
                 else not (p['native_path'] or p['except_ctrl_sha256'] or p['integration_model_sha256'])),'native due path identity')
    for i in (8,12,16):
        a,b=(phases[(arm,str(i))] for arm in SIDES)
        require(all(a[k]==b[k] for k in PHASE if k not in ('arm','chosen_sha256')),'shared due phase differs')
        require((a['chosen_sha256']!=b['chosen_sha256'])==(i==16),'unproved variation in #16 selected plan')
    require(all(p['next16_state_sha256']==phases[('A','16')]['next16_state_sha256'] and
                p['next16_model_sha256']==phases[('A','16')]['next16_model_sha256'] for p in phases.values()),'mixed cut provenance')
    plan_rows=data_rows(data['due-plans.tsv'],PLAN)
    cmd_rows=data_rows(data['commands.tsv'],CTRL)
    joints=LEGS|UPPER
    names={(a,i,j) for a,i in keys for j in joints}
    plans=by_key(plan_rows,names,('arm','interval_id','joint'))
    interval_names={(a,str(i),j) for a in SIDES for i in range(16,end) for j in joints}
    controls=by_key(cmd_rows,interval_names,('arm','interval_id','joint'))
    finite_fields(plan_rows,PLAN[3:]); finite_fields(cmd_rows,CTRL[3:])
    def p(a,i,j): return plans[(a,str(i),j)]
    def c(a,i,j): return controls[(a,str(i),j)]
    delivered_changes=0
    for j in joints:
        for a in SIDES:
            require(all(binary(p(a,i,j)['chosen_nm'])==binary(p(a,i,j)['fresh_nm']) for i in ticks if i!=16),
                    'ordinary cadence substituted')
            require(all(binary(p(a,i,j)['held_nm'])==binary(p(a,i-4,j)['chosen_nm']) for i in ticks[1:]),'donor not prior actual decision')
            require(all(binary(c(a,i,j)['selected_prewrite_nm'])==binary(p(a,16 if i<20 else 20,j)['chosen_nm']) for i in range(16,end)),
                    'actual hold vector differs')
        for i in (8,12,16):
            require(all(binary(p('A',i,j)[k])==binary(p('B',i,j)[k]) for k in ('held_nm','fresh_nm')),'unequal common plans')
        z=p('B',16,j)
        expected_B=(float(z['held_nm'])+.625*(float(z['fresh_nm'])-float(z['held_nm']))) if j in LEGS else float(z['fresh_nm'])
        require(binary(p('A',16,j)['chosen_nm'])==binary(z['held_nm' if j in LEGS else 'fresh_nm']) and
                binary(z['chosen_nm'])==struct.pack('d',expected_B),'wrong scope #16 partial-leg update')
        require((j in LEGS) or binary(c('A',16,j)['written_ctrl'])==binary(c('B',16,j)['written_ctrl']),'non-leg ctrl changed')
        if binary(c('A',16,j)['solved_active_nm'])!=binary(c('B',16,j)['solved_active_nm']):
            require(j in LEGS,'non-leg delivered moment changed')
            delivered_changes+=1
    require(delivered_changes==int(t['changed_leg_delivery_count']),'actual delivered leg contrast missing')
    result['native_contact_and_effort']=check_contact_pose_effort(data,result,cutoff,end)
    return {'native_dispatched_next':end,'valid_end_exclusive':cutoff,'stop':expected_stop,
            'changed_leg_delivery_count':delivered_changes,'native_integrations':2*end,
            'shared_prefix_exact':True,'native_cut_phase_exact':True}



def check_contact_pose_effort(data,result,cutoff,end):
    fields=('qpos_start','qvel_start','qpos_end','qvel_end'); ps=[f'{h}_{k}' for h in fields for k in range(26)]
    ph=['arm','interval_id','start_s','end_s',*ps]
    cs='arm interval_id role kind normal_n tangent_n gap_m moment_nm pull_n half_patch_m'.split()
    eh='arm interval_id positive_power_w shared_budget_exceeded reasons'.split()
    roles={'saddle','foot_front','foot_rear','grip_left','grip_right'}
    keys={(a,str(i)) for a in SIDES for i in range(16,end)}
    pose=by_key(data_rows(data['pose.tsv'],ph),keys,('arm','interval_id'))
    effort=by_key(data_rows(data['effort.tsv'],eh),keys,('arm','interval_id'))
    work=by_key(data_rows(data['work.tsv'],HEADER),keys,('arm','interval_id'))
    ct=by_key(data_rows(data['contacts.tsv'],cs),{(a,i,r) for a,i in keys for r in roles},('arm','interval_id','role'))
    finite_fields(list(pose.values()),ph[2:]); finite_fields(list(effort.values()),['positive_power_w'])
    report={}
    for a in SIDES:
        margin={r:[] for r in roles}; power=[]
        for i in range(16,end):
            k=(a,str(i)); row=work[k]; pos=pose[k]; e=effort[k]
            require(all(binary(row[t])==binary(pos[t]) for t in ('start_s','end_s')) and all(
                binary(row[w])==binary(pos[q]) for w,q in
                (('theta_start_rad','qpos_start_3'),('theta_end_rad','qpos_end_3'),
                 ('omega_start_rad_s','qvel_start_3'),('omega_end_rad_s','qvel_end_3'))),'work/pose join')
            require(e['reasons']==row['reasons'] and e['shared_budget_exceeded'] in ('0','1'),'timed effort/validity join')
            if i>16:
                prev=pose[(a,str(i-1))]
                require(all(binary(prev[f'{x}_end_{j}'])==binary(pos[f'{x}_start_{j}']) for x in ('qpos','qvel') for j in range(26)),
                        'complete state endpoint discontinuity')
            if i>=cutoff:
                continue
            power.append(D(e['positive_power_w'])); require(e['shared_budget_exceeded']=='0','valid row exceeds effort budget')
            for r in roles:
                x=ct[(a,str(i),r)]
                require(x['kind']==r.split('_')[0],'valid row attachment kind/absence')
                finite_fields([x],cs[4:]); n,t,g,m,p,h=(D(x[z]) for z in cs[4:])
                require(0<=g<=D('.005') and p>=0 and h>=0,'valid row attachment gap or geometry')
                if r.startswith('grip'):
                    reserve=D(300)-p
                else:
                    require(n>0 if r=='saddle' else n>=20,'valid row attachment normal')
                    compress=max(D(0),n)
                    require(abs(m)<=h*compress+D('1e-10'),'valid row attachment CoP')
                    reserve=(D('.6') if r=='saddle' else D('.9'))*compress-abs(t)
                require(reserve>=-D('1e-10'),'valid row attachment force outside physical envelope')
                margin[r].append((reserve,i))
        report[a]={'worst_contact_reserve_n':{k:{'reserve_n':str(min(v)[0]),'interval_id':min(v)[1]} for k,v in sorted(margin.items()) if v},
                   'max_total_rider_positive_power_w':str(max(power)) if power else None}
        p0=pose[(a,'16')]
        b0=pose[('B' if a=='A' else 'A','16')]
        require(all(binary(p0[f'{q}_start_{j}'])==binary(b0[f'{q}_start_{j}']) for q in ('qpos','qvel') for j in range(26)),
                'common cut 26+26 equality')
    return report



R2_INDEX='ace663e3a5ccbd666b93c9b72dd641095eec692a82597b6b171c62782ca451b2'
MOTOR=('interval_id start_s end_s donor_sha256 donor_origin target_nm a_ctrl_nm a_solved_nm a_wire_nm '
       'a_motor_request_nm b_ctrl_nm b_solved_nm b_wire_nm b_motor_request_nm b_motor_limited_request_nm '
       'b_cap_nm b_motor_braking match').split()


def frozen_r2(run):
    require(run.is_dir() and run.resolve()==run,'original R2 archive path')
    index=member(run/'output.sha256')
    require(digest(index)==R2_INDEX,'original R2 authoritative index')
    data={}
    for line in index.decode('ascii').splitlines():
        expected,n=line.split('  ')
        require(n not in data and re.fullmatch(r'[A-Za-z0-9._-]+',n),'archive entry name/duplication')
        raw=member(run/'evidence'/n)
        require(digest(raw)==expected,'R2 archived output modified')
        data[n]=raw
    require(set(data)==ROW_FILES-{'motor-match.tsv'},'original R2 exact evidence roster')
    return data


def raw_project(b,a,ids):
    lines=b.splitlines(keepends=True)
    require(lines and b'arm\tinterval_id\t' in lines[0],'wrong archived projection layout')
    return b''.join([lines[0],*(line for line in lines[1:] if line.split(b'\t',2)[0].decode()==a and
                      int(line.split(b'\t',2)[1]) in ids)])


def compare_raw_outputs(data, baseline):
    intervals=set(range(16,20)); due={8,12,16}
    for a in SIDES:
        for k in ('accepted','pose'):
            name=f'prefix-{a}.{k}.tsv'; require(data[name]==baseline[name],'R2 prefix bytes changed')
    for name in ('work.tsv','commands.tsv','pose.tsv','contacts.tsv','effort.tsv','phase.evidence','due-plans.tsv'):
        ids=due if name in ('phase.evidence','due-plans.tsv') else intervals
        require(raw_project(data[name],'A',ids)==raw_project(baseline[name],'A',ids),'A original same-window physical projection differs: '+name)
        require(raw_project(data[name],'B',{16})==raw_project(baseline[name],'B',{16}),'B common first delivery differs from R2 at equal motor: '+name)


def compare_motor(data,baseline,result):
    raw=by_key(data_rows(data['work.tsv'],HEADER),{(a,str(i)) for a in SIDES for i in range(16,20)},('arm','interval_id'))
    old=by_key(data_rows(baseline['work.tsv'],HEADER),{(a,str(i)) for a in SIDES for i in range(16,24)},('arm','interval_id'))
    match=by_key(data_rows(data['motor-match.tsv'],MOTOR),{(str(i),) for i in range(16,20)},('interval_id',))
    terms=['target_nm','a_ctrl_nm','a_solved_nm','a_wire_nm','b_ctrl_nm','b_solved_nm','b_wire_nm','b_motor_limited_request_nm','b_cap_nm']
    for i in range(16,20):
        step=str(i); t=match[(step,)]; a=raw[('A',step)]; b=raw[('B',step)]
        donor=digest(struct.pack('<qddd',i,float(t['start_s']),float(t['end_s']),float(t['target_nm'])))
        require(t['donor_origin']=='live_A_closed_period' and t['donor_sha256']==donor and t['match']=='bit_exact', 'motor donor authority')
        require(all(binary(t[k])==binary(a[k])==binary(b[k]) for k in ('start_s','end_s')),'motor common timeline')
        target=binary(t['target_nm'])
        require(D(t['target_nm'])>0 and all(binary(t[k])==target for k in terms) and
                all(binary(x['motor_tau_nm'])==target for x in (a,b,old[('A',step)])), 'motor actuator/telemetry differs from donor')
        require(binary(t['a_motor_request_nm']) and binary(t['b_motor_request_nm']) and
                D(t['a_motor_request_nm'])>=D(t['target_nm']) and D(t['b_motor_request_nm'])>=D(t['target_nm']) and
                t['b_motor_braking']=='0','nonphysical replay or motor gate')
    def work(rows,a,component):
        vals=(rows[(a,str(i))] for i in range(16,20))
        return sum((D(x[component])*(D(x['theta_end_rad'])-D(x['theta_start_rad'])) for x in vals),D(0))
    new_pedal={a:work(raw,a,'pedal_tau_nm') for a in SIDES}
    old_pedal={a:work(old,a,'pedal_tau_nm') for a in SIDES}
    new_motor={a:work(raw,a,'motor_tau_nm') for a in SIDES}
    old_motor={a:work(old,a,'motor_tau_nm') for a in SIDES}
    require(new_pedal['A']==old_pedal['A'] and new_motor['A']==old_motor['A'],'work on A is not archived-identical')
    old_ct=by_key(data_rows(baseline['contacts.tsv'],'arm interval_id role kind normal_n tangent_n gap_m moment_nm pull_n half_patch_m'.split()),
                  {(a,str(i),r) for a in SIDES for i in range(16,24) for r in ('saddle','foot_front','foot_rear','grip_left','grip_right')},('arm','interval_id','role'))
    def saddle(a):
        vals=[]
        for i in range(16,20):
            c=old_ct[(a,str(i),'saddle')]; vals.append((D('.6')*max(D(0),D(c['normal_n']))-abs(D(c['tangent_n'])),i))
        r,i=min(vals);return {'reserve_n':str(r),'interval_id':i}
    return {'matched_ticks':4,'motor_targets_nm':[match[(str(i),)]['target_nm'] for i in range(16,20)],
            'native_b_proposal_nm':[match[(str(i),)]['b_motor_request_nm'] for i in range(16,20)],
            'R2_original_pedal_j':{a:str(old_pedal[a]) for a in SIDES},'R2_original_motor_j':{a:str(old_motor[a]) for a in SIDES},
            'R2_original_saddle_min':{a:saddle(a) for a in SIDES},'matched_motor_work_j':{a:str(new_motor[a]) for a in SIDES},
            'matched_pedal_work_j':{a:str(new_pedal[a]) for a in SIDES},'matched_pedal_B_minus_A_j':str(new_pedal['B']-new_pedal['A']),
            'original_pedal_B_minus_A_j':str(old_pedal['B']-old_pedal['A']),
            'B_matched_minus_B_original_pedal_j':str(new_pedal['B']-old_pedal['B']),
            'archive_A_exact':True,'B_first_frame_exact':True}

def inspect_run(d, r2):
    require(d.is_dir() and d.resolve()==d,'non-canonical run directory')
    raw=member(d/'native.rc').decode('ascii')
    require(re.fullmatch(r'rc=0 seconds=[0-9]+\.[0-9]{4}\n',raw) is not None,'missing successful native terminal')
    sha_map={}
    for line in member(d/'output.sha256').decode('ascii').splitlines():
        h,name=line.split('  ')
        require(HEX.fullmatch(h) and re.fullmatch(r'[A-Za-z0-9._-]+',name) and name not in ('.','..') and name not in sha_map,'malformed output index')
        sha_map[name]=h
    require('work.tsv' in sha_map,'missing work evidence')
    data={name:member(d/'evidence'/name) for name in sha_map}
    require({p.name for p in (d/'evidence').iterdir()}==set(data),'unindexed output')
    require(all(digest(b)==sha_map[name] for name,b in data.items()),'output index mismatch')
    with localcontext() as ctx:
        ctx.prec=48
        result=analyze(data['work.tsv'])
        result['receipt']=verify_integrity(data,result)
        baseline=frozen_r2(r2)
        compare_raw_outputs(data,baseline)
        result['motor_match']=compare_motor(data,baseline,result)
    e=result['receipt']
    expected=(f"MOTOR_MATCH_OBSERVED cutoff={e['valid_end_exclusive']} dispatched_next={e['native_dispatched_next']} native_advances={e['native_integrations']} motor_matches=4 physics_valid=1\n")
    require(member(d/'native.log').decode('utf-8')==expected,'wrong once-only native terminal')
    result['work_sha256']=sha_map['work.tsv']
    result['motor_match_sha256']=sha_map['motor-match.tsv']
    result['native_rc']=0
    return result


def main():
    p=argparse.ArgumentParser()
    p.add_argument('run',type=Path)
    p.add_argument('r2_archived_run',type=Path)
    a=p.parse_args()
    print(json.dumps(inspect_run(a.run,a.r2_archived_run),sort_keys=True,separators=(',',':')))


if __name__=='__main__':
    try:
        main()
    except (OSError,ValueError,TypeError,KeyError,ArithmeticError,csv.Error) as err:
        print('AUDIT STOP '+str(err),file=sys.stderr)
        raise SystemExit(1)
