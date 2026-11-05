#!/usr/bin/env python3
"""Exercise downloader failure/reuse paths without network or system writes."""
import hashlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile

SOURCE=Path(__file__).resolve().parents[3]/'scripts/download_sim_deps.sh'

def archive(path, name, library, header, version):
    with tarfile.open(path,'w:gz') as tar:
        files={library:b'fake-elf',header:b'header','VERSION_NUMBER':version.encode()}
        if name=='mujoco':
            files['simulate/simulate.cc']=b'ui'
            files[header]=b'#define mjVERSION_HEADER 337\n'
        for file,data in files.items():
            info=tarfile.TarInfo(f'package/{file}');info.size=len(data);tar.addfile(info,io.BytesIO(data))
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    with tempfile.TemporaryDirectory(prefix='d2-downloader-') as temporary:
        root=Path(temporary);(root/'scripts').mkdir();bins=root/'bin';bins.mkdir();fixtures=root/'fixtures';fixtures.mkdir()
        mj='mujoco-3.3.7-linux-x86_64.tar.gz';ort='onnxruntime-linux-x64-1.22.0.tgz'
        mjsha=archive(fixtures/mj,'mujoco','lib/libmujoco.so.3.3.7','include/mujoco/mujoco.h','3.3.7')
        ortsha=archive(fixtures/ort,'onnxruntime','lib/libonnxruntime.so.1.22.0','include/onnxruntime_cxx_api.h','1.22.0')
        source=SOURCE.read_text();import re
        source=re.sub(r'mj_sha=[0-9a-f]{64}',f'mj_sha={mjsha}',source,count=1)
        source=re.sub(r'ort_sha=[0-9a-f]{64}',f'ort_sha={ortsha}',source,count=1)
        (root/'scripts/download_sim_deps.sh').write_text(source)
        stubs={
            'uname':'#!/bin/sh\nif [ "$1" = -s ]; then echo Linux; else echo "${TEST_ARCH:-x86_64}"; fi\n',
            'readelf':'#!/bin/sh\necho "Machine: ${TEST_ELF:-Advanced Micro Devices X86-64}"\n',
            'curl':'''#!/bin/bash
echo download >> "$TEST_ROOT/requests"
[[ ${TEST_OFFLINE:-0} == 0 ]] || exit 22
for ((i=1;i<=$#;i++)); do
 value=${!i}; [[ $value != https:* ]] || url=$value
 if [[ $value == -o ]]; then ((i+=1)); output=${!i}; fi
done
if [[ ${TEST_CORRUPT:-0} == 1 ]]; then printf broken > "$output"; else cp "$TEST_ROOT/fixtures/${url##*/}" "$output"; fi
'''}
        for name,content in stubs.items():p=bins/name;p.write_text(content);p.chmod(0o755)
        env=dict(os.environ,PATH=str(bins)+':'+os.environ['PATH'],TEST_ROOT=str(root))
        script=['bash',str(root/'scripts/download_sim_deps.sh')]
        def run(ok=True,**extra):
            result=subprocess.run(script,env=dict(env,**extra),capture_output=True,text=True)
            assert (result.returncode==0)==ok,result.stdout+result.stderr
        run();assert (root/'requests').read_text().count('download')==2
        run(TEST_OFFLINE='1');assert (root/'requests').read_text().count('download')==2
        # Damaged install repairs from verified cache without network.
        base=root/'library/sim_deps/linux-x86_64';header=base/'mujoco-3.3.7/include/mujoco/mujoco.h'
        header.write_text('damage');run(TEST_OFFLINE='1');assert header.read_bytes()==b'#define mjVERSION_HEADER 337\n'
        # Bad architecture is rejected before any download.
        run(ok=False,TEST_ARCH='riscv64')
        # Failure must preserve the previously installed files.
        marker=base/'mujoco-3.3.7/.archive.sha256';marker.unlink();(base/'cache'/mj).unlink()
        previous=header.read_bytes()
        run(ok=False,TEST_OFFLINE='1');assert header.read_bytes()==previous
        run(ok=False,TEST_CORRUPT='1');assert header.read_bytes()==previous
        run(ok=False,TEST_ELF='AArch64');assert header.read_bytes()==previous
        run();assert header.read_bytes()==previous
    print('DOWNLOAD_TEST_PASS: download, reuse, offline repair, bad architecture, network/checksum/ELF failure')

if __name__=='__main__':main()
