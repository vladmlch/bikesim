from pathlib import Path
import concurrent.futures as cf
import os, re, subprocess as sp, sys

w=Path(__file__).resolve().parent
repo=w/'stock'
src=repo/'native/src'
old=Path(os.environ['OLD_M0'])
provider=Path(os.environ['NUMPY_PROVIDER'])
sdk=Path(os.environ['MUJOCO_ROOT'])
compiled={}
for line in (old/'link-object-roster-v3.txt').read_text().splitlines():
    p=old/line
    if not p.name.startswith('production_m0'):
        compiled[p.name]=p
warnings=(repo/'native/cmake/BikeCompilerPolicy.cmake').read_text()
warnings='\n'.join(x.split('#',1)[0] for x in warnings.splitlines())
def flags(name):
    return re.search(r'^set\('+name+r'\s*\n(.*?)[)]',warnings,re.M|re.S)[1].split()
opts=['-std=c++23','-O0','-D_GLIBCXX_ASSERTIONS','-ffp-contract=off','-fno-fast-math',
      '-ffunction-sections','-fdata-sections','-DBIKE_NUMPY_INTERP_CONTRACTED=0',
      '-DBIKE_NUMPY_MUL_BROADCAST_ELEMENT_NAN=0','-DBIKE_NUMPY_DISTRIBUTIONS_CONTRACTED=0']
opts+=['-DBIKE_MOVING_M0_WITNESS=1']
opts+=flags('_bike_gcc_warning_candidates')+flags('_bike_required_flags')
incs=['-I',str(src),'-I',str(w)]
for inc in (sdk/'include',provider/'rapidjson-git/include',provider/'tomlplusplus-git/include',old/'generated'):
    incs+=['-isystem',str(inc)]
def prep(path):
    name=path.replace('/','+')+'.o'
    if name in compiled:
        print('REUSE',path,flush=True)
        return
    ob=w/'objects'/name
    if ob.exists():
        print('PRESERVE',path,flush=True)
        return
    in_file=src/path
    if path.startswith('diag-'):
        in_file=w/path
    with (w/'logs'/(name+'.log')).open('x') as log:
        proc=sp.run(['c++',*opts,*incs,'-c',in_file,'-o',ob],stdout=log,stderr=sp.STDOUT)
    print(('OK ' if proc.returncode==0 else 'FAIL ')+path,flush=True)
    return proc.returncode
cmake=(repo/'CMakeLists.txt').read_text().split('add_library(bike_core OBJECT',1)[1].split('set_target_properties(bike_core',1)[0]
skip={'runtime/step.cpp','runtime/sensors.cpp','runtime/programs.cpp','runtime/research_metrics.cpp',
      'runtime/recording.cpp','runtime/research.cpp','runtime/research_io.cpp','runtime/encode.cpp',
      'runtime/provenance.cpp','runtime/provider_images.cpp'}
core=[x for x in re.findall(r'["].._bike_native_dir./src/([^"]+.cpp)["]',cmake) if x not in skip]
needed=core+['runtime/async_close.cpp','rider/launch_plan.cpp']
need=sys.argv[1:] if len(sys.argv)>1 else needed
if not need: raise SystemExit('empty build roster')
with cf.ThreadPoolExecutor(max_workers=3) as pool:
    results=list(pool.map(prep,need))
raise SystemExit(1 if any(results) else 0)
