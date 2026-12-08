"""固定版本的私有依赖与物理后端构建，不修改系统安装。"""
from __future__ import annotations
import argparse
import configparser
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import urllib.request

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def download(url, path, expected):
    if not path.is_file() or digest(path) != expected:
        temporary = path.with_suffix(path.suffix+'.partial')
        print('获取私有依赖：'+url, flush=True)
        request = urllib.request.Request(url, headers={'User-Agent':'CJ-kinematic-build'})
        with urllib.request.urlopen(request, timeout=120) as response, temporary.open('wb') as target:
            while block := response.read(1024*1024):
                target.write(block)
        if digest(temporary) != expected:
            raise RuntimeError('依赖 SHA256 不匹配：'+str(temporary))
        temporary.replace(path)
    return path


def verify_upstream(archive, upstream):
    """第三方缓存不可在分支外悄悄修改；实际编译的源和头逐项对照交付包。"""
    hashes={}
    with tarfile.open(archive) as tar:
        for member in tar:
            relative=Path(*Path(member.name).parts[1:])
            if not member.isfile() or not str(relative).startswith('dartsim/src/'):
                continue
            expected=hashlib.sha256(tar.extractfile(member).read()).hexdigest()
            path=upstream/relative
            if not path.is_file() or digest(path)!=expected:
                raise RuntimeError('固定版本上游缓存有修改，请恢复原交付包：'+str(path))
            hashes[str(relative)]=expected
    return hashes


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepare-only',action='store_true')
    parser.add_argument('--jobs',type=int,default=2)
    args=parser.parse_args()
    workspace=assert_workspace()
    cache=workspace['px4']['root'].parent/'cj-sim-deps'
    downloads=cache/'downloads'; downloads.mkdir(parents=True,exist_ok=True)
    prefix=cache/'prefix'; prefix.mkdir(exist_ok=True)
    config=configparser.ConfigParser(interpolation=None);config.read(ROOT/'dependencies.ini')
    source=config['source']
    archive=download(source['url'],downloads/'gz-physics-7.8.0.tar.gz',source['sha256'])
    upstream=cache/'gz-physics-7.8.0'
    if not upstream.is_dir():
        with tarfile.open(archive) as tar:
            folder=tar.getmembers()[0].name.split('/')[0]
            tar.extractall(cache,filter='data')
        if cache/folder != upstream:
            (cache/folder).rename(upstream)
    source_files=verify_upstream(archive,upstream)
    packages=[]
    for name in config.sections():
        if not name.startswith('deb:'):continue
        item=config[name]
        package=download(item['url'],downloads/item['filename'],item['sha256'])
        subprocess.run(['dpkg-deb','-x',str(package),str(prefix)],check=True)
        packages.append({'package':name[4:],'version':item['version'],'sha256':item['sha256']})
    local=ROOT/'_local';local.mkdir(exist_ok=True)
    manifest={'source_version':source['version'],'source_sha256':source['sha256'],
              'upstream':str(upstream),'private_prefix':str(prefix),'packages':packages,
              'upstream_source_sha256':source_files,
              'workspace':{k:{**v,'root':str(v['root'])} for k,v in workspace.items()}}
    (local/'dependencies.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    if args.prepare_only:
        print('私有依赖已就绪：'+str(cache));return
    subprocess.run(['cmake','-S',str(ROOT),'-B',str(local/'build'),
                    '-DCMAKE_BUILD_TYPE=RelWithDebInfo','-DCJ_GZ_PHYSICS_SOURCE='+str(upstream),
                    '-DCJ_PRIVATE_PREFIX='+str(prefix)],check=True)
    subprocess.run(['cmake','--build',str(local/'build'),'-j'+str(args.jobs)],check=True)


if __name__=='__main__':main()
