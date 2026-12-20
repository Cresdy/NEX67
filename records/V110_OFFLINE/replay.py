from pathlib import Path
import json,sys,subprocess,tempfile
p=Path(__file__).resolve().parent
root=p.parents[1]
sys.path.insert(0,str(root/'NEX67_FULL_v110'))
from decode_depth import decode
frames=list(decode(map(json.loads,(p/'left224.jsonl').read_text().splitlines())))
assert [f['seq'] for f in frames]==list(range(350,574))
for v in ['076','110']:
    folder=root/'firmware_core'/('desktop_unified_v'+v)
    s=next(folder.glob('*.ino')).read_text()
    code=s[s.index('constexpr uint8_t PAN='):s.index('bool readExact(')]+s[s.index('void stopDrive('):s.index('void beginRead(')]+s[s.index('void updateFollow('):s.index('// v015:')]
    body=['int main(){ reading=following=true;pan.attached=tilt.attached=true;']
    for f in frames:
        values=','.join(str(a) for row in f['mm'] for a in row)
        body.append(f'while(now<{f["device_ms"]}){{++now;serviceMotion();}}frame={{{values}}};lastPoll=now-100;')
        body.append('{unsigned count=axes.size();followTick();if(axes.size()>count){auto& a=pan.moving?pan:tilt;cout<<'+str(f['seq'])+'<<" "<<a.name<<" "<<(a.pin==PAN?(a.lastDirection>0?"LEFT":"RIGHT"):(a.lastDirection>0?"DOWN":"UP"))<<endl;}}')
    body.append('stopFollow("STOP");assert(!following&&!pan.moving&&!tilt.moving);')
    if v=='110':
        body.append('''for(auto axis:{PAN,TILT}){
          pan=Axis{PAN,"PAN"};tilt=Axis{TILT,"TILT"};pan.attached=tilt.attached=true;following=true;
          auto tick=[&](){for(int i=0;i<100;i++){++now;serviceMotion();}followTick();};
          auto patch=[&](int r,int c){frame.fill(4000);for(int i=r;i<r+3;i++)for(int j=c;j<c+3;j++)frame[i*8+j]=200;};
          patch(2,2);tick();tick();assert(pan.locked&&tilt.locked);
          frame.fill(4000);tick();assert(following&&!pan.moving&&!tilt.moving);
          patch(axis==TILT?5:2,axis==PAN?5:2);tick();tick();auto& a=axis==PAN?pan:tilt;assert(a.moving);
          frame.fill(4000);tick();assert(!a.moving&&following);
          patch(axis==TILT?5:2,axis==PAN?5:2);tick();tick();assert(a.moving&&a.starts==2);
          stopFollow("STOP");assert(!pan.moving&&!tilt.moving&&!following);
        }cout<<"PASS stationary reacquisition on both axes and STOP"<<endl;''')
    with tempfile.TemporaryDirectory() as t:
        w=Path(t)
        (w/'actual.inc').write_text(code)
        (w/'test.cpp').write_text((p/'harness.inc').read_text()+'\n'.join(body)+'}')
        subprocess.run(['c++','-std=c++17','-I',str(folder),str(w/'test.cpp'),'-o',str(w/'test')],check=True)
        print('v'+v+' 224 frames',flush=True)
        subprocess.run([str(w/'test')],check=True)
