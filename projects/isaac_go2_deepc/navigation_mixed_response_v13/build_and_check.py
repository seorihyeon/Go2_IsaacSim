from pathlib import Path
import json,shutil,subprocess,sys
R=Path(__file__).resolve().parent;D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
def run(c,**kw):return subprocess.run(c,cwd=R,check=True,creationflags=subprocess.CREATE_NO_WINDOW,**kw)
run([sys.executable,'export_model.py']);run([sys.executable,'generate_score_contract.py'])
for f in R.glob('*.hpp'):shutil.copy2(f,R/'instrumented'/f.name)
with (R/'work/build_v13.log').open('w',encoding='utf-8') as log:run([D,'build','--progress','plain','-t','isaac-go2-mixed:v13','.'],stdout=log,stderr=subprocess.STDOUT)
image=run([D,'image','inspect','isaac-go2-mixed:v13','--format','{{.Id}}'],capture_output=True,text=True).stdout.strip()
(R/'evidence/built_image.json').write_text(json.dumps(dict(image=image),indent=2),encoding='utf-8');print('IMAGE_BUILT',image,flush=True)
