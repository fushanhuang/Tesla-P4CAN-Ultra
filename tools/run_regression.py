"""Run each top-level test independently. Save output even for a failing suite."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json,os,shutil,subprocess,sys,tempfile
from pathlib import Path

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--logs',type=Path,required=True)
parser.add_argument('files',nargs='*')
args=parser.parse_args()
logs=args.logs.resolve()
logs.mkdir(parents=True,exist_ok=True)
tests=args.files or sorted(p.name for p in (root/'tests').glob('test_*.*') if p.suffix in ('.py','.cpp','.js'))
env=dict(os.environ)
if sys.platform=='darwin':
    env.setdefault('P4_SANITIZERS','undefined')
env['PYTHONDONTWRITEBYTECODE']='1'

def run(name):
    # Historical English DOM/layout suites use their own correctly paired image.
    folder=english if name in ('test_can_gpio_dashboard.js','test_dashboard.py','test_dashboard_layout.js') else project
    file=folder/'tests'/name
    exe=work/(name+'.out')
    commands={'.py':[[sys.executable,str(file)]], '.js':[['node',str(file)]],
              '.cpp':[[env.get('CXX','c++'),'-std=c++17','-I.','-Itests','-fsanitize='+env.get('P4_SANITIZERS','address,undefined'),'-fno-sanitize-recover=all',str(file),'-o',str(exe)],[str(exe)]]}
    with (logs/(name+'.log')).open('w') as stream:
        for command in commands[file.suffix]:
            try:
                rc=subprocess.run(command,cwd=folder,env=env,stdout=stream,stderr=subprocess.STDOUT,timeout=180).returncode
            except (OSError,subprocess.TimeoutExpired) as e:
                print(e,file=stream)
                rc=125
            if rc:break
    print('PASS' if not rc else 'FAIL',name,flush=True)
    return name,rc

with tempfile.TemporaryDirectory(prefix='p4-regression-') as tmp:
    work=Path(tmp)
    project=work/next(root.glob('*.ino')).stem
    english=work/'en'/project.name
    shutil.copytree(root,project,ignore=shutil.ignore_patterns('.git','build','build_variants','__pycache__','Final-Build'))
    shutil.copytree(project,english)
    subprocess.run([sys.executable,str(english/'tools/build_dashboard.py'),'--language','en'],check=True)
    with ThreadPoolExecutor(max_workers=3) as pool:
        results=dict(pool.map(run,tests))
(logs/'results.json').write_text(json.dumps(results,indent=2)+'\n')
print(sum(not rc for rc in results.values()),'/',len(tests))
sys.exit(int(any(results.values())))
