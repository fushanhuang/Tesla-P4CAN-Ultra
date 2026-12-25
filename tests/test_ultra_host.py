import os,subprocess,tempfile
from pathlib import Path
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
 for source in sorted((root/'tests/ultra').glob('*.cpp')):
  exe=Path(tmp)/source.stem
  subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-fsanitize=undefined','-fno-sanitize-recover=all','-Itests/ultra','-I.',str(source),'-o',str(exe)],cwd=root,check=True)
  subprocess.run([str(exe)],check=True)
