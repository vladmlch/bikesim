from pathlib import Path
import os,subprocess as sp,sys

mode=sys.argv[1]
w=Path(__file__).resolve().parent
old=Path(os.environ['OLD_M0'])
sdk=Path(os.environ['MUJOCO_ROOT'])
provider=Path(os.environ['NUMPY_PROVIDER'])/'numpy313/numpy.libs'
lib=provider/'libscipy_openblas64_-61654e39.so'
engine=sdk/'libmujoco.so.3.12.0'
roster=[]
for x in (old/'link-object-roster-v3.txt').read_text().splitlines():
    p=old/x
    if not p.name.startswith('production_m0'): roster.append(p)
roster.extend(p for p in (w/'objects').glob('*.o') if not p.name.startswith('diag-moving') or p.name=='diag-moving-pose.cpp.o')
assert len(roster)==len({p.name for p in roster})
with (w/('link-roster-'+mode+'.txt')).open('x') as out:
    print(*sorted(p.name for p in roster),sep='\n',file=out)
sp.run(['c++','-Wl,--gc-sections','-Wl,-z,relro,-z,now',*sorted(roster),engine,lib,
        f'-Wl,-rpath,{sdk}:{provider}',f'-Wl,-rpath-link,{provider}','-ldl','-pthread',
        '-o',w/('moving-'+mode)],check=True)
