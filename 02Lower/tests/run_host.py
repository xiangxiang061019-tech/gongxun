#!/usr/bin/env python3
"""Offline-only, non-interactive acceptance runner. GCC, Python 3.10+ stdlib."""
import argparse, concurrent.futures, json, os, platform, re, shutil, subprocess, sys, tempfile, time, uuid
from pathlib import Path
sys.dont_write_bytecode=True
import field
if not __debug__: raise RuntimeError("Assertions required: remove -O")
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
def local(p):
    # GNU ld on Windows can mangle absolute multibyte paths. Pass paths
    # relative to 02Lower when shorter or representable in ASCII.
    try:
        rel=Path(os.path.relpath(p,ROOT)).as_posix()
        return rel if rel.isascii() or not str(p).isascii() else str(p)
    except ValueError:
        return str(p)
SUFFIX='.exe' if os.name=='nt' else ''
LIB='.dll' if os.name=='nt' else '.dylib' if sys.platform=='darwin' else '.so'
def files(*globs):
    return [p.relative_to(ROOT).as_posix() for g in globs for p in sorted(ROOT.glob(g))]
PROTO=files('APP/rk/rk_protocol.c')
MOTION=PROTO+files('APP/nav/*.c','APP/chassis/drive.c','APP/chassis/chassis_ladrc.c','APP/chassis/wheel_rls.c')
FULL_PEER=files('tests/peer/*.c')
PEER=[p for p in FULL_PEER if Path(p).name not in ('calibration.c','imu.c','encoder.c')]
MOCK=['-Itests/mock','-DTEST_BUS_DMA']
LINK=MOTION+PEER+files('APP/arm/*.c','APP/ops/*.c','APP/rk/rk_tx.c','APP/safety/*.c','APP/servo/*.c','APP/system/*.c')
def targets():
    yield 'golden',[],PROTO+files('tests/peer/protocol.c','tests/peer/ops_decode.c','tests/golden_test.c')
    yield 'math',[],MOTION+['tests/math_test.c']
    yield 'control',[],MOTION+['tests/control_test.c']
    yield 'link',MOCK+['-DSAFETY_IWDG_ENABLE=0','-DTEST_CHECK_LOCKS'],LINK+['tests/link_test.c']
    for label,flags in [('loop',[]),('stagger',['-DTEST_STAGGER_RPM'])]:
        yield label,MOCK+['-DSAFETY_IWDG_ENABLE=0','-DTEST_CHECK_LOCKS','-DOPS_HOST']+flags,LINK+[p for p in FULL_PEER if p not in PEER]+['tests/loop_test.c']
    for suffix in ('','9'):
        options=['-DMOTOR_BUS_UART_BAUDRATE=921600U'] if suffix else []
        yield 'group'+suffix,MOCK+['-DSAFETY_IWDG_ENABLE=0','-DTEST_CHECK_LOCKS','-DTEST_GROUP_TRAVEL']+options,LINK+['tests/ride_test.c']
        yield 'ride'+suffix,MOCK+['-DSAFETY_IWDG_ENABLE=0','-DTEST_CHECK_LOCKS']+options,LINK+['tests/ride_test.c']
    yield 'panic',['-Itests/mock'],['tests/panic_test.c']
    yield 'dma',['-Itests/mock'],['tests/dma_test.c']
    for name in ('hardware','seek','bus','arch'):
        for baud in (512000,921600) if name in ('bus','arch') else (512000,):
            suffix='9' if baud==921600 else ''
            extra=['-DMOTOR_BUS_UART_BAUDRATE=921600U'] if suffix else []
            yield name+suffix,MOCK+extra,['tests/'+name+'_test.c','APP/arm/arm_scurve.c']
    yield 'field',[],MOTION+['tests/field_test.c']
    for target,options in [('peer',[]),('race',['-DRACE_TEST'])]:
        yield target,['-shared','-fPIC']+options,MOTION+['tests/rk/closed_loop.c','tests/rk/field_kernel.c']

def check(name,text,quick):
    expected={
      'golden':['vectors=7 corrupted=2608','peer_cmd_ack=5'],
      'link':['1000/1000','zero pulse','1995/2000/2005 ms PASS','HX FF FF FF','SPSC 16','actual command path','HOST chassis=wall','actual Ops9_tick/Control/Link','SERVICE_RESET blocked','watchdog owner before dispatch','UART4 5/5 immediate readbacks','periodic=250/750ms','mirrored/failed BEGIN ignored','DIAG 6/6 immediate readbacks','tray id2 torque/moving/pending/ACK/claim/timeout/restart age=50/51 ticks=12/13'],
      'loop':['V3.1 real Control_tick','POSE_VALID=0','16/16 unsafe recoveries BUSY','IMUCAL_BUSY','SAVE epoch','mount=-5','mount=+5','false_slip=0','PASS full closed loop'],
      'math':['CWNA/rotation=120','dense covariance 2000 x 36','Schmidt=1','RLS runs=32','rollback dt=160/170ms','velocity=0 x/P/metadata unchanged'],
      'control':['dense_reference=500','known_KKT=6000','gradients=1600','NUDGE body/yaw/map','6 fresh corroborated samples','Smith circular history 2000','fraction cases=2000','reversals=0','map byte-identical PURE_TURN peak=60deg/s','SE2 C2 rolling','SE2 envelope n=524800','strict=6 fast=3 quiet=6/4 stale=0','near-edge wheel witness 40/40','slip_check=21/3','polled RLS 4x10ms'],
      'dma':['EN=0 TCIE=1 FEIE=1 probes=1 READY TxCplt=0','EN=1 TCIE=1 FEIE=1 probes=1 READY TxCplt=0','stuck EN no reuse'],
      'ride':['SYNC=280/280','disable_z=0 timeout=0 misses=0','451 counts FE x4, watchdog clean'],
      'panic':['Z-first FE x8','heartbeat x3'],
      'hardware':['X first wire 3B +20 ms','HOL quiet','X STOP revoked queued 9A/FD','Z disable API rejected','Z_MAX refusal','cold 450ms','0x81=0','late X 3B','min_gap_us=2000','CONFIG 3/4 BUSY 12/12'],
      'seek':['68 named','300 timing sweeps'],
      'bus':['3x100 F6','1132 simultaneous beats','MIXED 500','RUN100 baud=','SYNC=1000 period_max_us=10000 jitter_us=0','miss=0 timeout=0 disable_z=0 guard_us=4000','bounded quarantine'],
      'arch':['sweep=144 guarded=144 joined=144','PASS short_faults=16/16','disable_z=0 faults=16','PASS ZV 2/3 taps','sag=-0.15mm','guard=OK poll4_reads=', 'peak=1050mA frames=3 FE=0','peak=1750mA frames=2 FE=1 code=eb','peak=2250mA frames=1 FE=1 code=eb','WAIT_TRAY 8 transfer cases','backlash increments +/-18 +/-11','travel mailbox ARCH/SINGLE 12/12 lattice=301 blocked='],
      'field':['runs=1440' if quick else 'runs=264960','failed=0 collisions=0 stops=0'],
      'race':['RACE514 circuits=72 legs=576' if quick else 'RACE514 circuits=8832 legs=70656','failed=0','slew_relax=0'],
      'peer':['previous circuits=288 legs=2304' if quick else 'previous circuits=11520 legs=92160',
              'current circuits=320 legs=2560' if quick else 'current circuits=58880 legs=471040','failed=0','false_stops=0']
    }
    key=name.rstrip('9')
    if key=='group':
        key='ride'
        assert 'coordinated ARM_ARCH Z150 X0 R90 and one tray motion' in text
    if name=='stagger':
        key='loop'
        assert 'RPM staggered 1/10 ms, full refresh 40 ms' in text
    for pattern in expected[key]:
        if pattern not in text: raise RuntimeError(f'{name} missing {pattern}')
    if key=='link':
        assert 'rejected DIAG start retried, full ACK queue leaves config unchanged PASS' in text
    if key=='control':
        assert 'actual peak +/-60deg/s 2002 samples PASS' in text
    if key=='loop':
        import itertools
        seen=set()
        for line in text.splitlines():
            if not line.startswith('V3.1 real Control_tick mount='): continue
            row=dict(re.findall(r'(\w+)=(\S+)',line))
            key4=tuple(float(row[k]) for k in ('mount','lag','turn','accel'))
            assert key4 not in seen and row['headings']=='0/90/180/270'
            seen.add(key4)
            assert [int(row[k]) for k in ('state','err','legs','false_slip','hard','invalid')]==[4,0,8,0,0,0]
            assert int(row['pulses'])>0 and int(row['RLS'])>150 and 0<=float(row['peak_dev'])<.08
            assert all(0<=float(row[k])<3 for k in ('ops_mm','ekf_mm','xy_mm','end_mm'))
            assert 0<=float(row['heading_deg'])<.25 and float(row['end_mm'])<1.25
        assert seen==set(itertools.product((-8,-7,-5,-2.5,0,2.5,5,7,8),(10,25,40,55,65),(-1,1),(.6,.72)))
    if key in ('bus','arch'):
        gate=6700 if name.endswith('9') else 7600
        peaks=[int(v) for v in re.findall(r'(?:max_slot_us|peak_slot_us|peak_us)=(\d+)',text)]
        assert peaks and max(peaks)<=gate,(name,peaks)
    if key=='arch':
        assert len(re.findall(r'^short_fault=\d+ FE=[1-9]',text,re.M))==16
        rest,ready=map(int,re.search(r'rest_ms=(\d+) ready_ms=(\d+)',text).groups())
        assert 0<rest<=ready<=215
        assert int(re.search(r'PASS short_faults=16/16 .*worst_ms=(\d+)',text)[1])<=45
    if key in ('field','peer'):
        def field_value(k): return float(re.search(r'\b'+k+r'=(\S+)',text.splitlines()[-1])[1])
        assert field_value('gap_mm')>0 and field_value('xy_mm')<=3 and field_value('yaw_deg')<=.25
        assert field_value('cbf')>0 and field_value('slip')>0
        if name=='peer':
            assert field_value('estimated_mm')>0 and field_value('false_stops')==0
        assert field_value('slew_relax')==0, name+' required emergency slew relaxation'

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,help='A new or empty directory outside the release')
    parser.add_argument('--quick',action='store_true',help='Smoke matrix only, not full acceptance')
    parser.add_argument('--sanitize',action='store_true',help='Enable GCC undefined-behavior traps without a runtime DLL')
    parser.add_argument('--cc',default='gcc')
    parser.add_argument('--jobs',type=int,default=min(6,os.cpu_count() or 1))
    args=parser.parse_args()
    out=args.out.resolve() if args.out else Path(tempfile.gettempdir()).resolve()/('F429V62-gcc-'+uuid.uuid4().hex)
    if out.is_relative_to(ROOT.parent) or (out.exists() and any(out.iterdir())):
        raise RuntimeError('Choose a new output directory outside F429-V6.2')
    out.mkdir(parents=True,exist_ok=True)
    obj=out/'bin';obj.mkdir()
    jobs=max(1,min(12,args.jobs))
    cc=shutil.which(args.cc)
    if not cc: raise RuntimeError('GCC not found on PATH')
    version=subprocess.check_output([cc,'--version']).decode(errors='replace').splitlines()[0]
    print(f'{version} | {platform.platform()} | {out}',flush=True)
    field.generate(obj)
    flags=['-std=c11','-O3','-Wall','-Wextra','-Werror','-IAPP/include','-I'+local(obj)]
    if args.sanitize:
        flags+=['-fsanitize=undefined','-fsanitize-undefined-trap-on-error','-fno-sanitize-recover=all']
    result=dict(compiler=version,platform=platform.platform(),python=sys.version.split()[0],
                quick=args.quick,undefined_traps=args.sanitize,tests={})
    def run(name,extra,sources):
        started=time.monotonic()
        product=obj/(name+(LIB if name in ('peer','race') else SUFFIX))
        log=out/(name+'.log')
        cmd=[cc,*flags,*extra,*sources,'-lm','-o',local(product)]
        if name in ('peer','race'):
            invoke=[sys.executable,'-B','tests/'+name+'_test.py',str(product),str(out/(name+'.csv')),'--jobs',str(jobs)]
            if args.quick: invoke+=['--quick']
        elif name=='field' and not args.quick:
            invoke=[sys.executable,'-B','tests/sweep.py',str(product),str(out/'sweep'),str(max(1,jobs-1))]
        elif name.startswith('arch'):
            invoke=[str(product),local(out/(name+'.csv')),local(out/(name+'_trace.csv'))]
        else: invoke=[str(product)]
        with log.open('wb') as dst:
            for step in [cmd,invoke]:
                rc=subprocess.run(step,cwd=ROOT,stdout=dst,stderr=subprocess.STDOUT,timeout=2400).returncode
                if rc: break
        text=log.read_text(encoding='utf8',errors='replace')
        if rc:
            raise RuntimeError(f'{name} failed with return code {rc}\n{text[-1800:]}')
        check(name,text,args.quick)
        elapsed=round(time.monotonic()-started,3)
        print(f'PASS {name} {elapsed:g}s  {text.splitlines()[-1][:235]}',flush=True)
        result['tests'][name]=dict(seconds=elapsed,sources=sources,flags=flags[:6]+extra+flags[7:],
                                   summary=text.splitlines()[-1])
    errors=[]
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        runs=list(targets())
        for f in concurrent.futures.as_completed([pool.submit(run,*q) for q in runs]):
            try: f.result()
            except Exception as exc:
                errors.append(str(exc)); print('FAIL',ascii(exc),flush=True)
    result['passed']=not errors and len(result['tests'])==len(runs)
    result['errors']=errors
    (out/'summary.json').write_text(json.dumps(result,indent=2,sort_keys=True)+'\n',encoding='utf8')
    if not result['passed']: raise SystemExit(1)
    print('PASS',len(runs),'GCC targets',('smoke' if args.quick else 'full sweep'),flush=True)
if __name__=='__main__': main()
