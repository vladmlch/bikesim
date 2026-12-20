#!/usr/bin/env python3
"""Build a native Linux x86_64 diagnostic, not BikeSim's product build."""
import argparse
import hashlib
import os
from pathlib import Path
import platform
import re
import subprocess as sp
import sys

BASE = '25ec20483aa885640cfd6edacaf7359a3cdcd805'
FIXTURE = 'tests/fixtures/bootstrap/welded_pinned'
M0 = 'd3fafc1b50287362274725448614d4a355c7ab939547415ba0ccd1e61c729771'
MUJOCO = 'libmujoco.so.3.12.0'
OPENBLAS = 'libscipy_openblas64_-61654e39.so'
LIB_PINS = {
    OPENBLAS: '6cad8d2ad994ddc43d2ccdb0fb5d9458373ff1b87ef7ff420f2f94406eb8f082',
    'libgfortran-83c28eba-468e71e5.so.5.0.0':
        'a6a368328d02a5d8a149746f13f6268f8cc9192df5c18777b25c3c9b5ef52160',
    'libquadmath-2284e583-a9307bba.so.0.0.0':
        '6bc3069003caec1f075be3c51ae8355332f081fa9465910c4b5724e7fe7d8ad4',
}
HEADER = 'c7378e471cb951f4ff4bd4801139be41495a3df82c5ae643c4134ded850fb7ef'
ENGINE = 'bd3f702ace8a31e1046f746880387858a981d11b01772a55ebef48ffd55ea5b8'
SYMBOLS = {
    'ddot': 'scipy_cblas_ddot64_', 'ddot_ilp64': 'scipy_cblas_ddot64_',
    'dgemv': 'scipy_cblas_dgemv64_', 'dgemm': 'scipy_cblas_dgemm64_',
    'zdotu_sub': 'scipy_cblas_zdotu_sub64_', 'dgelsd': 'scipy_dgelsd_64_',
    'dgesv': 'scipy_dgesv_64_', 'dsyevd': 'scipy_dsyevd_64_',
}
FIXTURE_PINS = {
    'model.mjb': '9357dd440f78cc6b0d1aa30123296a79289758017c52b63c3f5410f69faeef22',
    'config.json': '0561c92a4223081bb5ba95fa05961ed30ce016fcb7771fdb1e7507b779afe0e6',
    'state.json': 'abb82582436ce8c3e1e7ddb5abbd9ce42d1d75db57f1bb23701d960df982aac4',
    'state.arrays/a000.f64': 'e90057d97bc37630b6a7a033dc54abe695fb0f2c1fbc640c8654b18ae1d85d22',
}
O2 = (
    'engine_call.cpp', 'rider/equality_reactions.cpp', 'rider/legacy_controller.cpp',
    'rider/spindle_controller.cpp', 'rider/spindle_math.cpp',
)
DEBUG = (
    'configuration/load.cpp', 'configuration/paths.cpp', 'configuration/schema.cpp',
    'configuration/validate.cpp', 'drivetrain/motor.cpp', 'drivetrain/pedaling.cpp',
    'drivetrain/state_codec.cpp', 'io/hash.cpp', 'io/json.cpp', 'numerics/least_squares.cpp',
    'numerics/linear_feasibility.cpp', 'numerics/nnls.cpp', 'numerics/slsqp.cpp',
    'platform/blas_numpy_openblas.cpp', 'platform/lapack_numpy_openblas.cpp',
    'rider/allocation.cpp', 'rider/constraint_dynamics.cpp', 'rider/contact_math.cpp',
    'rider/flat_contacts.cpp', 'rider/front_lift_reaction.cpp', 'rider/launch_config.cpp',
    'rider/least_squares.cpp', 'rider/legacy_allocation.cpp', 'rider/mode_search.cpp',
    'rider/response_allocation.cpp', 'rider/response_codec.cpp', 'rider/senses_codec.cpp',
    'rider/state_codec.cpp', 'rider/support_geometry.cpp', 'runtime/bootstrap.cpp',
    'runtime/bootstrap_io.cpp', 'writer_config.cpp',
)

def check(q, field):
    if not q:
        raise SystemExit('mismatch: ' + field)

def pin(path, expected):
    with path.open('rb') as f:
        check(hashlib.file_digest(f, 'sha256').hexdigest() == expected, path.name)

def git(repo, *cmd):
    return sp.check_output(['git', '-C', str(repo), *cmd], text=True).strip()

def header_repo(repo, head, subtree, tree, pins):
    check(git(repo, 'rev-parse', 'HEAD') == head, repo.name + ' commit')
    check(git(repo, 'rev-parse', 'HEAD:' + subtree) == tree, repo.name + ' header tree')
    check(not git(repo, 'status', '--porcelain', '--untracked-files=all', '--ignored',
                  '--', 'include'), repo.name + ' header cleanliness')
    for f, sha in pins.items():
        pin(repo / 'include' / f, sha)
    return repo / 'include'

def check_exports(openblas):
    nm = sp.check_output(['nm', '-D', '--defined-only', str(openblas)], text=True)
    symbols = {line.split()[-1] for line in nm.splitlines() if line.strip()}
    check(set(SYMBOLS.values()) <= symbols, 'provider export names')

def generate(template, path):
    values = dict(_numerics_backend='NUMPY_OPENBLAS',
                  _native_numerics_blas_bits='64', _native_numerics_lapack_bits='64')
    values.update({'_numerics_asm_' + k: v for k, v in SYMBOLS.items()})
    text = re.sub(r'@([^@]+)@', lambda m: values[m[1]], template.read_text())
    with path.open('x') as f:
        f.write('// Direct diagnostic projection from measured x86 provider; not a qualified CMake record.\n')
        f.write(text)
    pin(path, 'b8ee180c5bff1ab3881539542735bb51bf69876f69a8b79741656af024291a0b')

def main():
    a = argparse.ArgumentParser(description=__doc__)
    for key in ('repo', 'out', 'mujoco-root', 'mujoco-lib', 'numpy-libs', 'rapidjson', 'tomlplusplus'):
        a.add_argument('--' + key, required=True, type=Path)
    mode = a.add_mutually_exclusive_group()
    mode.add_argument('--run', action='store_true', help='run the two-arm witness once after a successful link')
    mode.add_argument('--preflight', action='store_true', help='read and verify inputs without writing outputs')
    args = a.parse_args()
    check(sys.platform == 'linux' and platform.machine() == 'x86_64', 'native Linux x86_64')
    check(sp.check_output(['c++', '-dumpfullversion'], text=True).strip() == '14.2.0', 'GCC 14.2.0')
    source = Path(__file__).with_name('production_m0.cpp').resolve(strict=True)
    pin(source, M0)
    repo = args.repo.resolve(strict=True)
    check(git(repo, 'rev-parse', BASE + '^{commit}') == BASE, 'stock source commit')
    mujosdk = args.mujoco_root.resolve(strict=True)
    mujolib = args.mujoco_lib.resolve(strict=True)
    check(mujolib.name == MUJOCO and mujosdk in mujolib.parents, 'MuJoCo library selected')
    pin(mujosdk / 'include/mujoco/mujoco.h', HEADER)
    pin(mujolib, ENGINE)
    numpy = args.numpy_libs.resolve(strict=True)
    for f, h in LIB_PINS.items():
        pin(numpy / f, h)
    rapid = header_repo(args.rapidjson.resolve(strict=True),
        '24b5e7a8b27f42fa16b96fc70aade9106cf7102f', 'include/rapidjson',
        '393f932908005843455a4b470d776970c6101b6b',
        {'rapidjson/document.h': 'a91f6362f11813709bf7a9810ec4886c75b7e3415c732052f79a8e656606dc52',
         'rapidjson/reader.h': '43cd0f9afc832c7011518f4d779022e6c3609df7918e854006252b3b24b30f87'})
    toml = header_repo(args.tomlplusplus.resolve(strict=True),
        '30172438cee64926dc41fdd9c11fb3ba5b2ba9de', 'include/toml++',
        '5d038937a71bd208a9c971cfbd35f1f7ebb68c39',
        {'toml++/toml.hpp': '2ea2d34d13c358112176fbcd465936e159fa2dcd1c4f06f06939b6cd484e0f78'})
    check_exports(numpy / OPENBLAS)
    out = args.out.absolute()
    check(not out.exists() and not out.is_symlink(), 'fresh output name')
    if args.preflight:
        for file, sha in FIXTURE_PINS.items():
            value = sp.check_output(['git', '-C', str(repo), 'cat-file', 'blob',
                                     BASE + ':' + FIXTURE + '/' + file])
            check(hashlib.sha256(value).hexdigest() == sha, file)
        print('PREFLIGHT PASS: exact source, fixture, headers, SDK, ILP64 exports')
        return
    out.mkdir(mode=0o700)
    out = out.resolve(strict=True)
    os.umask(0o077)
    stock = out / 'stock'
    stock.mkdir()
    with sp.Popen(['git', '-C', str(repo), 'archive', BASE, 'native/src',
                   'native/cmake/BikeCompilerPolicy.cmake', FIXTURE], stdout=sp.PIPE) as archive:
        sp.run(['tar', '-xf', '-', '-C', str(stock)], stdin=archive.stdout, check=True)
        check(archive.wait() == 0, 'archive receipt')
    fixture = stock / FIXTURE
    for file, h in FIXTURE_PINS.items():
        pin(fixture / file, h)
    src = stock / 'native/src'
    gen = out / 'generated'
    gen.mkdir()
    generate(src / 'platform/numerics_symbols.hpp.in', gen / 'numerics_symbols.hpp')
    policy = (stock / 'native/cmake/BikeCompilerPolicy.cmake').read_text()
    no_comments = '\n'.join(l.split('#', 1)[0] for l in policy.splitlines())
    def flags(name):
        return re.search(r'^set\(' + name + r'\s*\n(.*?)[)]',
                         no_comments, re.M | re.S)[1].split()
    fixed = ['-DBIKE_NUMPY_INTERP_CONTRACTED=0', '-DBIKE_NUMPY_MUL_BROADCAST_ELEMENT_NAN=0',
             '-fno-fast-math', '-ffunction-sections', '-fdata-sections']
    fixed += flags('_bike_gcc_warning_candidates') + flags('_bike_required_flags')
    inc = ['-I', str(src)]
    for directory in (mujosdk / 'include', rapid, gen, toml):
        inc += ['-isystem', str(directory)]
    def compile_one(file, name, is_debug):
        directory = out / ('debug-objects' if is_debug else 'objects')
        directory.mkdir(exist_ok=True)
        obj = directory / (name.replace('/', '+') + '.o')
        opt = ['-O0', '-g'] if is_debug else ['-O2', '-D_FORTIFY_SOURCE=3']
        print('COMPILE', file.name, flush=True)
        sp.run(['c++', '-std=c++23', *opt, '-D_GLIBCXX_ASSERTIONS',
                *fixed, *inc, '-c', file, '-o', obj], check=True)
        return obj
    objs = [compile_one(src / x, x, False) for x in O2]
    objs.extend(compile_one(src / x, x, True) for x in DEBUG)
    objs.append(compile_one(source, 'production_m0_v3.cpp', True))
    elf = out / 'production_m0_witness'
    sp.run(['c++', '-Wl,--gc-sections', '-Wl,-z,relro,-z,now', *sorted(objs),
            mujolib, numpy / OPENBLAS, f'-Wl,-rpath,{mujolib.parent}:{numpy}',
            f'-Wl,-rpath-link,{numpy}', '-ldl', '-pthread', '-o', elf], check=True)
    links = sp.check_output(['ldd', elf], text=True)
    want = {MUJOCO: mujolib, **{name: numpy / name for name in LIB_PINS}}
    for name, path in want.items():
        check(any(line.split()[0:3] == [name, '=>', str(path)] for line in links.splitlines()),
              'loaded ' + name)
    symbols = sp.check_output(['nm', '-D', '--undefined-only', elf], text=True)
    check(not re.search(r'\bmj_(step|Euler|RungeKutta|implicit)[0-9_]*(?:@.*)?$', symbols,
                        re.M), 'unexpected integrator import')
    print('LINK PASS (build only)' if not args.run else 'LINK PASS', flush=True)
    if args.run:
        env = dict(os.environ, OPENBLAS_NUM_THREADS='1')
        sp.run([elf, fixture], env=env, timeout=20, check=True)

if __name__ == '__main__':
    main()
