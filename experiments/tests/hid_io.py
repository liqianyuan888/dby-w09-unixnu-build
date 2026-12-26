"""Compile the exact R163 observer with mock client identity and caller. No device access."""
import hashlib,sys,tempfile,subprocess
from pathlib import Path
if not __debug__:raise SystemExit('Assertions required')
d=Path(sys.argv[1])/'163/patches/xnu'
p=(d/'r163-hid-io.patch').read_bytes()
assert hashlib.sha256(p).hexdigest()=='fe5eb380d3dc8b2853109a419713ae0add270885b6da53459d42dafb041ef2ae'
fragment='\n'.join(row[1:] for row in p.decode().splitlines() if row.startswith('+') and not row.startswith(('+++','+#')))
src=r'''
#include <thread>
#include <cassert>
#include <cstring>
#include <cstdio>
#include <vector>
#include <cstdint>
static thread_local const char *sender;
static void proc_selfname(char *name,int len){snprintf(name,len,"%s",sender);}
#define kprintf printf
constexpr int kIOReturnSuccess=0;
struct Mock {
 const char *cls;
 Mock *getMetaClass(){return this;}
 const char *getClassName(){return cls;}
 int run(unsigned selector,int ret){
'''+fragment+r'''
 return ret;
 }
};
int main(){
 Mock good{"IOHIDResourceDeviceUserClient"},other{"IOHIDResourceDeviceUserClient2"};
 for(auto name:{"bluetoothd","bluetoothd2","Bluetoothd","kbd",""}){
  sender=name;
  for(unsigned sel=0;sel<128;sel++){
   assert(other.run(sel,3)==3);
   if(strcmp(sender,"bluetoothd") || (sel!=0 && sel!=2))assert(good.run(sel,7)==7);
  }
 }
 std::vector<std::thread> threads;
 for(unsigned n=0;n<8;n++)threads.emplace_back([&good]{
  sender="bluetoothd";
  for(unsigned i=0;i<8192;i++)for(unsigned sel:{0u,2u})for(int rc:{0,-1})assert(good.run(sel,rc)==rc);
 });
 for(auto &t:threads)t.join();
}
'''
with tempfile.TemporaryDirectory() as temp:
    (Path(temp)/'test.cc').write_text(src)
    subprocess.run(['g++','-std=c++17','-O2','-pthread','-Wall','-Werror','-Wformat=2','-fsanitize=undefined','-fno-sanitize-recover=all','test.cc','-o','test'],cwd=temp,check=True,timeout=30)
    lines=subprocess.check_output(['./test'],cwd=temp,text=True,timeout=10).splitlines()
import re
tag='[R163 hidio]'
pat=re.compile(r'\[R163 hidio\] sel=([02]) ok=([01]) n=([1-9]\d{0,9}) rc=([0-9a-f]{8})')
def audit(lines):
    seen={}; replay=boot=False
    for i,s in enumerate(lines,1):
        s=s.strip()
        if '[prev] boot_id=' in s:replay=True
        if '[prev] --- end ---' in s:replay=False;continue
        if replay or '[prev]' in s:continue
        if 'Darwin Kernel Version' in s:
            if seen or boot:raise ValueError(f'line {i}: split boots')
            boot=True
        if tag not in s:continue
        m=pat.fullmatch(s)
        if not m:raise ValueError(f'line {i}: damaged status')
        sel,ok,n=map(int,m.group(1,2,3))
        rc=int(m[4],16)
        if ok!=int(not rc) or n>0xffffffff or (n>4 and n&(n-1)):
            raise ValueError(f'line {i}: inconsistent result')
        key=('start' if sel==0 else 'report')+('_ok' if ok else '_error')
        values=seen.setdefault(key,{})
        if n in values:raise ValueError(f'line {i}: duplicate or reset')
        values[n]=rc
    if replay:raise ValueError('incomplete replay')
    out={}
    for key,values in sorted(seen.items()):
        last=max(values)
        scheduled={1,2,3}|{1<<j for j in range(2,32)}
        out[key]=dict(at_least=last,missing_samples=len({k for k in scheduled if k<=last}-values.keys()),
                      unordered=list(values)!=sorted(values),sampled_codes=sorted({f'{v:08x}' for v in values.values()}))
    return out

expected={f'[R163 hidio] sel={s} ok={ok} n={n} rc='+('00000000' if ok else 'ffffffff')
          for s in (0,2) for ok in (0,1) for n in [1,2,3]+[2**j for j in range(2,17)]}
assert len(lines)==len(expected)==72 and set(lines)==expected
results=audit(lines)
assert len(results)==4 and all(d['at_least']==65536 and d['missing_samples']==0 for d in results.values())
assert audit(['[prev] boot_id=1',*lines,'[prev] --- end ---'])=={}
assert audit(['Darwin Kernel Version 23', 'unrelated line'])=={}
key='[R163 hidio] sel=2 ok=1 n=1 rc=00000000'
for rows in [[key,key],[key,'Darwin Kernel Version 23'],['[prev] boot_id=2',key],[key[:-1]]]+[[key.replace(a,b)] for a,b in [('n=1','n=0'),('n=1','n=5'),('n=1','n=4294967296'),('sel=2','sel=3'),('ok=1','ok=0')]]:
    try:audit(rows)
    except ValueError:continue
    raise AssertionError(rows)
gap=audit([key.replace('n=1','n=8'),key])['report_ok']
assert gap['at_least']==8 and gap['missing_samples']==3 and gap['unordered']
print('PASS 8 threads, 262144 accepted mock calls, 4 distinct counters, 72 exact milestones. Return values unchanged. UBSan clean.')
print('PASS wrong owner/class/selector, replay, damaged, out-of-order, missing and duplicate samples, restart and unrelated synthetic input.')
print('No actual user client, task, IPC lock, kernel logging latency or mouse delivery tested.')
