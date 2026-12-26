"""Fault-inject the R144, R166 and R167 touchSend methods on a host, using synthetic contacts only."""
from pathlib import Path
import hashlib,tempfile,subprocess,sys
if not __debug__:raise SystemExit('Assertions required')
import re
root=Path(sys.argv[1])
old=root/'144'
def extract(d):
    s=(d/'drivers/ShengHidInput/NativeHidInput.cpp').read_text()
    if d==old:assert hashlib.sha256(s.encode()).hexdigest()=='930ee6292c3f9fd2d1c25b9d9726836d2c1ba3a2193cb63eb0afa33f0df2b9ef'
    assert '#define TOUCH_FINGERS 10\n' in s
    a=s[s.index('    uint32_t lastSeq='):s.index('    // One finger set')]
    b=s[s.index('    void touchSend()'):s.index('    // The button driver')]
    assert b.count('__asm__ volatile("dmb ish":::"memory");')==2
    return a+b.replace('__asm__ volatile("dmb ish":::"memory");','hostFence();')
common=r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <array>
#include <vector>
using IOReturn=int;
constexpr int kIODirectionNone=0,kIOReturnSuccess=0,kIOReturnNoMemory=-1;
constexpr unsigned TOUCH_FINGERS=10;
using Report=std::array<unsigned char,62>;
struct IOBufferMemoryDescriptor {
    Report data;
    static IOBufferMemoryDescriptor *withBytes(const void*,unsigned,int);
};
bool failAlloc=false,tear=false;
int submitResult=0,observed=0,rc=0,allocs=0,logs=0;
uint32_t native_touch_seq,native_touch_count,native_touch_hid_reports;
int native_touch_ids[10],native_touch_xs[10],native_touch_ys[10];
namespace edge {uint32_t native_touch_hid_multi[3];}
void hostFence(){if(tear){native_touch_seq+=2;tear=false;}}
std::vector<Report> sent;
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::withBytes(const void *bytes,unsigned n,int dir){
 assert(n==62 && !dir);allocs++;if(failAlloc)return nullptr;
 auto *b=new IOBufferMemoryDescriptor;memcpy(b->data.data(),bytes,n);return b;
}
#define OSSafeReleaseNULL(p) do{delete p;p=nullptr;}while(0)
#define IOLog(...) do{++logs;}while(0)
void native_hid_input_observed(unsigned event,int result){assert(event==6);observed++;rc=result;}
struct NativeHidInput {
 bool hasEventDriverCached(){return true;}
 int submitReport(IOBufferMemoryDescriptor *d){assert(d);sent.push_back(d->data);return submitResult;}
'''
test=r'''
};
void publish(NativeHidInput& d,unsigned mask,bool fault=false){
 native_touch_seq+=2;native_touch_count=0;failAlloc=fault;
 for(unsigned i=0;i<10;i++)if(mask&(1u<<i)){
  unsigned j=native_touch_count++;
  native_touch_ids[j]=int(i+1);
  native_touch_xs[j]=int(i*2200+300);native_touch_ys[j]=int(i*1400+300);
 }
 d.touchSend();
}
void verify(const Report& r,unsigned down,unsigned up){
 assert(r[0]==3 && r[61]==__builtin_popcount(down|up) && !(down&up));
 unsigned seen=0;
 for(int j=0;j<r[61];j++){
  const unsigned char *p=&r[1+6*j];
  assert(p[1]>=1 && p[1]<=10);
  unsigned i=p[1]-1,bit=1u<<i;assert(!(seen&bit));seen|=bit;
  assert(p[0]==((bit&down)?3:2));
  assert((p[2]+(p[3]<<8))==int((i*2200+300)*32767u/30479u));
  assert((p[4]+(p[5]<<8))==int((i*1400+300)*32767u/20319u));
 }
 assert(seen==(down|up));
}
int main(){
 unsigned runs=0,missed=0,wrong=0;
 for(unsigned old=1;old<1024;old++)for(unsigned mask=0;mask<1024;mask++){
  NativeHidInput d;sent.clear();publish(d,old);verify(sent.back(),old,0);
  publish(d,mask,true);assert(rc==kIOReturnNoMemory && sent.size()==1);
  publish(d,0);
  unsigned owed=FIXED?old:mask;
  if(!mask && sent.size()==1)missed++;
  unsigned delivered=0;
  if(sent.size()==2)for(int k=0;k<sent.back()[61];k++)delivered|=1u<<(sent.back()[2+k*6]-1);
  if(delivered!=old)wrong++;
  assert(sent.size()==(owed?2u:1u));
  if(owed)verify(sent.back(),0,owed);
  publish(d,0);assert(sent.size()==(owed?2u:1u));runs++;
 }
 assert(missed==(FIXED?0u:1023u) && wrong==(FIXED?0u:1046529u));
 printf("%s %u synthetic old/new sets with failed allocation then quiet, missed final releases=%u incorrect release sets=%u\n",FIXED?"R166":"R144",runs,missed,wrong);
 NativeHidInput d;sent.clear();publish(d,3);publish(d,1,true);publish(d,1,true);publish(d,1);
 verify(sent.back(),1,FIXED?2:0);
 publish(d,0);verify(sent.back(),0,1);
 sent.clear();publish(d,0);publish(d,2,true);publish(d,0);
 assert(sent.size()==(FIXED?0u:1u));
 if(!FIXED)verify(sent.back(),0,2);
 sent.clear();submitResult=-3;publish(d,4);assert(rc==-3);submitResult=0;publish(d,0);verify(sent.back(),0,4);
 int calls=allocs;d.touchSend();assert(allocs==calls);
 tear=true;publish(d,2);assert(allocs==calls);publish(d,2);verify(sent.back(),2,0);
 for(unsigned mask=0;mask<1024;mask++){NativeHidInput q;sent.clear();publish(q,mask);publish(q,0);
  if(mask){assert(sent.size()==2);verify(sent[0],mask,0);verify(sent[1],0,mask);}else assert(sent.empty());}
 assert(logs==int(FIXED?(runs+1):0u));
 printf("PASS repeated loss, phantom up, ambiguous submit, seqlock checks, 1024 clean sets and warning count across %u instances\n",runs+1);
}
'''
dev=Path(__file__).resolve().parents[2]/'package/DbyTouch'
s=(dev/'DbyTouch.cpp').read_text()
def block(a,b):
    start=s.index(a)
    return s[start:s.index(b,start)]
headers=(dev/'DbyTouchBoard.h').read_text()+(dev/'DbyTouchProtocol.h').read_text()+s
constants=''
for token in ('HID_LONG_AXIS','HID_SHORT_AXIS','PANEL_W','PANEL_H','MAX_CONTACTS'):
    constants+=re.search('^#define DBY_TOUCH_'+token+r'\s+\d+U?',headers,re.M).group(0)+'\n'
pub=block('dbyTouchPublishContact(void)','static bool\ndbyTouchHidWanted').replace('__asm__ volatile("dmb ish" ::: "memory");','hostFence();')
src='};\n'+constants+r'''
struct Contact {unsigned age,rx,ry,id,live;} gTouchContacts[10];
unsigned gTouchLiveCount,gTouchCountMax,gTouchPublishes;
void *gTouchSinkContext;
void sink(void *p){static_cast<NativeHidInput*>(p)->touchSend();}
void (*gTouchSink)(void*)=sink;
int '''+block('dbyTouchClamp(int v, int limit)','static bool     gStage2Done')+'uint32_t '+block('dbyTouchNextFreeId(void)','/* Every frame: deltas')+'void '+pub+r'''
int main(){
 int missing=0;
 for(int bits=0;bits<4;bits++)for(unsigned pos=0;pos<1600;pos++){
  NativeHidInput d;gTouchSinkContext=&d;sent.clear();gTouchLiveCount=0;
  unsigned id=dbyTouchNextFreeId();assert(id==1);
  gTouchContacts[0]={2,pos,2400,id,1};gTouchLiveCount=1;
  failAlloc=false;dbyTouchPublishContact();assert(sent.size()==1 && sent.back()[1]==3);
  gTouchLiveCount=0;failAlloc=bits&1;dbyTouchPublishContact();
  id=dbyTouchNextFreeId();assert(id==1);
  gTouchContacts[0]={1,1599-pos,2500,id,1};gTouchLiveCount=1;
  failAlloc=bits&2;dbyTouchPublishContact();
  gTouchContacts[0].age=2;failAlloc=false;dbyTouchPublishContact();
  assert(sent.back()[1]==3 && sent.back()[2]==1);
  if(sent.size()==2){missing++;assert((bits&1)&&(!FIXED||bits==3));}
  else {assert(sent.size()==3 && sent[1][1]==2 && sent[1][2]==1);
        assert(!memcmp(&sent[0][2],&sent[1][2],5));}
 }
 assert(missing==(FIXED?MISSES:3200));
 printf("%s 6400 quick re-taps, missing intervening lift=%d. %s\n",FIXED?"R166":"R144",missing,
 FIXED?"Checked release and age-1 allocation failures.":"Initial release allocation failed in every miss.");
}
'''

def compile_and_run(source, fixed, misses):
    with tempfile.TemporaryDirectory() as tmp:
        exe=Path(tmp)/'touch'
        subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Werror', '-fsanitize=undefined',
                        '-fno-sanitize-recover=all', '-DFIXED='+str(int(fixed)),
                        '-DMISSES='+str(misses), '-x', 'c++', '-', '-o', exe],
                       input=source, text=True, check=True)
        subprocess.run([exe],check=True,timeout=35)

for n, misses in [(144,3200),(166,1600),(167,0)]:
    for case in [test, src]:
        program=common+extract(root/str(n))+case.replace('R166',f'R{n}')
        compile_and_run(program,n!=144,misses)

# R167 also needs to retain releases under a second failure and re-entrancy.
common=common.replace('bool failAlloc=false','int failNth=0;bool failAlloc=false').replace('if(failAlloc)return nullptr;','if(failAlloc || (failNth && --failNth==0))return nullptr;')
common=common.replace('int submitReport(IOBufferMemoryDescriptor *d){','bool reenter=false;int submitReport(IOBufferMemoryDescriptor *d){').replace('return submitResult;', '''if(reenter){reenter=false;native_touch_seq+=2;native_touch_count=0;touchSend();}return submitResult;''')
test=test[:test.index('int main(){')]+r'''
int main(){
 unsigned cases=0;
 for(unsigned prev=1;prev<1024;prev++)for(unsigned missed=prev;missed;missed=(missed-1)&prev){
   unsigned keep=prev&~missed;
   NativeHidInput d;sent.clear();publish(d,prev);publish(d,keep,true);publish(d,prev,true);
   assert(sent.size()==1);
   publish(d,prev);assert(sent.size()==3);verify(sent[1],keep,missed);verify(sent[2],prev,0);
   publish(d,0);assert(sent.size()==4);verify(sent[3],0,prev);cases++;
 }
 assert(cases==58025);
 NativeHidInput d;sent.clear();publish(d,7);publish(d,6,true);failNth=2;publish(d,7);
 assert(sent.size()==2);verify(sent[1],6,1);publish(d,7);assert(sent.size()==3);verify(sent[2],7,0);
 publish(d,6,true);d.reenter=true;publish(d,7);
 assert(sent.size()==5);verify(sent[3],6,1);verify(sent[4],0,6);
 assert(!d.pendingLifts);publish(d,0);assert(sent.size()==5);
 printf("PASS %u nonempty lift subsets with a second failure, continuous fingers, failure after boundary, recursive newer snapshot.\n",cases);
}
'''
compile_and_run(common+extract(root/'167')+test,True,0)
