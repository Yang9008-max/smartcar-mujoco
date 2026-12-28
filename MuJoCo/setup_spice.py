"""Optional per-project ngspice 41 for Windows. No global PATH changes."""
import hashlib,os,shutil,subprocess,sys,tempfile,urllib.request,zipfile
from pathlib import Path
PACKAGE='ngspice-exe-41-h295a5eb_0'
URL='https://conda.anaconda.org/conda-forge/win-64/'+PACKAGE+'.conda'
DIGEST='ca2c615fe7a397d37fa7f54e02f80074e77a547e98d0b5421b6cb0aafbed135a'
ROOT=Path(__file__).resolve().parent/'build/ngspice'
def verify(dest):
    exe=dest/'Library/bin/ngspice_con.exe'
    result=subprocess.run([exe,'-v'],capture_output=True,timeout=10)
    check=(result.stdout+result.stderr).lower()
    if b'ngspice-41' not in check:raise RuntimeError(check[:250])
    print('ngspice 41',exe)
def install(dest=ROOT,package=None):
    if os.name!='nt':raise SystemExit('Install ngspice in your own system PATH.')
    if dest.exists():
        verify(dest);return
    dest.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        d=Path(tmp)
        if not package:
            package=d/'solver.conda'
            urllib.request.urlretrieve(URL,package)
        if hashlib.sha256(package.read_bytes()).hexdigest()!=DIGEST:raise ValueError('package checksum mismatch')
        with zipfile.ZipFile(package) as f:f.extract('pkg-'+PACKAGE+'.tar.zst',d)
        stage=d/'stage';stage.mkdir()
        subprocess.run(['tar.exe','-xf',d/('pkg-'+PACKAGE+'.tar.zst'),'-C',stage],check=True)
        verify(stage)
        stage.rename(dest)
    verify(dest)
if __name__=='__main__':install(package=Path(sys.argv[1]) if len(sys.argv)>1 else None)

