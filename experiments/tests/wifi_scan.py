"""Offline queue replay. Real wire codec, endpoint, request guard and DBY scan path.
Synthetic scheduler, generation changes, BSS lookup and radio. No credentials."""
from pathlib import Path
import tempfile, subprocess, sys, hashlib
if not __debug__: raise SystemExit('assertions required')
root=Path(sys.argv[1])
u=Path(sys.argv[2])
cfg=(u/'src/nw_cfg80211_control.c').read_text()
guard=cfg[cfg.index('  nw_control_reply_state(reply, generation, 0);',cfg.index('static int native_request(')):]
guard=guard[:guard.index('  if (!radio_enabled')]
assert 'request->header.generation != generation' in guard
assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=u,text=True).strip()=='28de7b91d7a880682b777e0e3564245a99dbc3f5'
subprocess.run(['git','diff','--exit-code','HEAD','--','src/nw_control.c','src/nw_control_wire.c','src/nw_cfg80211_control.c','src/nw_mainline.c','userspace/nw_control_client.c','include'],cwd=u,check=True)
shim=r'''
#include <stdint.h>
#include <assert.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
typedef int spinlock_t;
struct work_struct { int unused; };
#define INIT_WORK(a,b) ((void)0)
#define queue_work(a,b) ((void)0)
#define cancel_work_sync(a) ((void)0)
#define BUG_ON(e) assert(!(e))
#define lx_alloc(n,f) calloc(1,n)
#define lx_free(p) free(p)
#define lx_now_ns() 1000000ULL
#define lx_now_ms() 1ULL
#define lx_shared_spin_lock(p) assert(!(*(p))++)
#define lx_shared_spin_unlock(p) assert(--(*(p))==0)
static void lx_log(int level,const char *fmt,...){}
'''
ml=(u/'src/nw_mainline.c').read_text()
def part(src,a,b):
    i=src.index(a)
    return src[i:src.index(b,i)]
frontend=r'''
#include <errno.h>
typedef uint8_t u8;
typedef uint64_t u64;
#define ETH_ALEN 6
#define ether_addr_equal(a,b) (!memcmp(a,b,ETH_ALEN))
#define memzero_explicit(p,n) memset(p,0,n)
#define found bss_count
static unsigned ack_count, fail_count, epoch;
static void scan_ack(void){++ack_count;}
static void connect_ack(int result){assert(result==NW_RES_FAILED || result==NW_RES_NOT_FOUND);++fail_count;}
static struct nw_wifi_events nw_events={.scan_done=scan_ack,.connect_done=connect_ack};
static struct nw_bss_info sample={.ssid_len=1,.ssid={'x'},.freq_mhz=2412};
static uint64_t generation, owner;
static struct { bool registered; } dev={true}, *primary=&dev;
static bool radio_enabled=true;
#define rtnl_lock() ((void)0)
#define rtnl_unlock() ((void)0)
#define dev_open(p,q) 0
#define dev_close(p) ((void)0)
#define snapshot_free() ((void)0)
#define nw_mainline_poll() ((void)0)
static struct {void (*event)(unsigned,int,const struct nw_control_view*);}observer;
'''
frontend+=part(ml,'static spinlock_t boundary_lock;', 'struct tx_packet {').replace('bss_count, rx_drops','bss_count')
frontend+=part(ml,'static bool stopping;', 'static struct work_struct transmit_work;')
frontend+=part(ml,'static int status_result(', 'static void scan_snapshot(')
frontend+=part(ml,'static void clear_connection(', 'static void event(')
frontend+=part(ml,'int nw_wifi_scan(', 'void nw_wifi_disconnect(')
frontend+=part(ml,'int nw_wifi_bss_count(', 'void nw_mainline_rate_update(')
frontend+=part(cfg,'int nw_cfg80211_event_begin(', 'static void snapshot_free(')
frontend+=part(cfg,'int nw_cfg80211_begin_attempt(', 'int nw_cfg80211_set_power(')
frontend+='static void run_ui(void){\n'+part(ml,'  struct ui_request pending;', 'void nw_mainline_poll(')
frontend+='static void observe_result(unsigned operation,int result,const struct nw_control_view *view){uint32_t value;\n'
frontend+=part(ml[ml.index('static void event('):],'  lx_shared_spin_lock(&boundary_lock);\n  if (radio.pending','  case NW_CONTROL_AUTHENTICATE:')
frontend+=part(ml,'  case NW_CONTROL_REPORT_RESULT:', 'int nw_mainline_init(')
fixture=r'''
static unsigned auth, reports, ui_reports, stale, scans, last, joins;
static int radio_status;
static void start_authenticate(struct nw_bss_info *unused){++auth; S.state=SUP_AUTH;}
static void wake(void *unused){}
static int request_cb(void *unused,uint64_t session,const struct nw_control_view *request,struct nw_control_builder *reply){
GUARD
  if(request->header.operation==NW_CONTROL_SCAN){++scans;return radio_status;}
  assert(request->header.operation==NW_CONTROL_REPORT_RESULT);
  uint32_t reason=0;
  assert(!nw_control_get_u32(request,NW_CONTROL_ATTR_STATUS_CODE,&last));
  nw_control_get_u32(request,NW_CONTROL_ATTR_REASON,&reason);
  if(reason==NW_CONTROL_SCAN_REQUEST)++ui_reports;
  else {assert(!reason);++reports;}
  observe_result(NW_CONTROL_REPORT_RESULT,last,request);
  return NW_CONTROL_OK;
}
'''
cases=r'''
static int deliver(void *unused,uint64_t session,const void *bytes,size_t len){
  struct nw_control_view v;
  assert(!nw_control_decode(bytes,len,&v));
  if(v.header.operation==NW_CONTROL_JOIN_REQUEST)++joins;
  if(v.header.operation==NW_CONTROL_SCAN && v.header.status==NW_CONTROL_STALE){
    assert(joins && S.gen==v.header.generation && generation==S.gen);
    assert(S.state==SUP_WAIT_SCAN_FOR_JOIN && v.header.sequence!=S.seq);
    ++stale;
  }
  return dby_supplicant_on_rx(session,bytes,len);
}
static void setup(uint32_t seq){
  bsses=&sample;ack_count=fail_count=0;
  scan_ack_pending=scan_waiting=join_waiting=false;radio.enabled=true;
  memset(&ui,0,sizeof ui);clear_connection(NW_STA_IDLE);
  memset(&S,0,sizeof S); auth=reports=ui_reports=stale=scans=last=joins=0;
  generation=S.gen=7; S.seq=seq; S.started=S.radio_on=true; found=false; radio_status=0;
  struct nw_control_transport t={.send=deliver,.wake=wake};
  struct nw_control_dispatch d={.request=request_cb};
  assert(!nw_wifi_control_transport_set(&t));assert(!nw_wifi_control_bind(&d));
  assert(!nw_wifi_control_attach(&S.session));owner=S.session;
}
static void event(unsigned op, unsigned freq){
  uint8_t buf[256];struct nw_control_builder b;
  if(op==NW_CONTROL_JOIN_REQUEST)++generation;
  assert(!nw_control_begin(&b,buf,sizeof buf,NW_CONTROL_EVENT,op,0,owner,generation,0));
  if(op==NW_CONTROL_JOIN_REQUEST){
    assert(!nw_control_put(&b,NW_CONTROL_ATTR_SSID,"x",1));
    if(freq)assert(!nw_control_put_u32(&b,NW_CONTROL_ATTR_FREQUENCY,freq));
  }
  assert(!nw_wifi_control_publish(owner,buf,b.length));
}
static void step(void){control_run(&control_work);}
static void drain(void){
  for(int i=0;i<10 && nw_wifi_control_pending();++i)step();
  assert(!nw_wifi_control_pending());
}
static void done(void){
  nw_wifi_control_shutdown();
  assert(!stats.rx_items && !stats.tx_items && !stats.rx_bytes && !stats.tx_bytes);
}
int main(void){
  unsigned canceled=0, raced=0, controls=0;
  unsigned early=0;
  uint32_t seqs[]={0,9,UINT32_MAX-2,UINT32_MAX-1,UINT32_MAX};
  for(unsigned q=0;q<sizeof seqs/sizeof *seqs;q++){
    uint32_t seq=seqs[q];
    setup(seq);
    assert(!nw_wifi_scan(NULL,0));run_ui();step();
    assert(scan_waiting && stats.rx_items && !scans && !ack_count);
    assert(!nw_wifi_connect(sample.ssid,1,NULL,NULL,0));run_ui();
    assert(join_waiting && !scan_waiting && ack_count==1 && status.state==NW_STA_AUTH);
    drain();assert(ack_count==1 && stale==1 && scans==1);
    if(fail_count){
      ++early;assert(fail_count==1 && !join_waiting && status.state==NW_STA_IDLE && status.result==NW_RES_FAILED && last==NW_CONTROL_STALE);
    }else{
      assert(join_waiting && S.state==SUP_WAIT_SCAN_FOR_JOIN && !reports);
      found=true;event(NW_CONTROL_SCAN_DONE,0);drain();
      assert(S.state==SUP_AUTH && auth==1 && !fail_count);
    }
    done();
    for(int prev=0;prev<2;prev++)for(int freq=0;freq<2;freq++)for(int fail=0;fail<2;fail++){
      setup(seq);
      event(prev?NW_CONTROL_JOIN_REQUEST:NW_CONTROL_SCAN_REQUEST,0);step();
      assert(stats.rx_items && !stats.tx_items && !scans);
      event(NW_CONTROL_JOIN_REQUEST,freq?2412:0);
      radio_status=fail?NW_CONTROL_BUSY:0;
      step();assert(stale==1);++raced;
      bool lost=S.state==SUP_IDLE;
      drain();assert(scans==1);
      if(lost){
        assert(reports==1 && !auth);++canceled;
      }else if(fail){
        assert(S.state==SUP_IDLE && reports==1 && last==NW_CONTROL_BUSY && !ui_reports);
      }else{
        assert(S.state==SUP_WAIT_SCAN_FOR_JOIN && !reports && !ui_reports);
        found=true;event(NW_CONTROL_SCAN_DONE,0);drain();
        assert(S.state==SUP_AUTH && auth==1 && !reports && !ui_reports);
      }
      done();
    }
    for(int i=0;i<7;i++){
      setup(seq);
      if(i==0){radio_status=NW_CONTROL_BUSY;event(NW_CONTROL_SCAN_REQUEST,0);drain();
        assert(ui_reports==1 && !reports && S.state==SUP_IDLE);}
      if(i==1){found=true;event(NW_CONTROL_JOIN_REQUEST,0);drain();
        assert(auth==1 && !scans && !reports && !ui_reports);}
      if(i>=2){
        event(NW_CONTROL_JOIN_REQUEST,i>=5?2412:0);if(i==2)radio_status=NW_CONTROL_BUSY;
        drain();assert(scans==1 && !ui_reports);
        if(i==2){assert(reports==1 && last==NW_CONTROL_BUSY && S.state==SUP_IDLE);}
        else {
          found=i==3;if(i==6)radio_status=NW_CONTROL_DRIVER_FAILED;
          event(NW_CONTROL_SCAN_DONE,0);drain();
          if(i==3)assert(auth==1 && !reports);
          if(i==4)assert(!auth && reports==1 && last==NW_CONTROL_NOT_FOUND && S.state==SUP_IDLE && status.result==NW_RES_NOT_FOUND);
          if(i==5){assert(scans==2 && !S.req_freq && S.state==SUP_WAIT_SCAN_FOR_JOIN);
            found=true;event(NW_CONTROL_SCAN_DONE,0);drain();assert(auth==1 && !reports);}
          if(i==6)assert(scans==2 && reports==1 && last==NW_CONTROL_DRIVER_FAILED && S.state==SUP_IDLE);
        }
      }
      ++controls;done();
    }
  }
  printf("races=%u premature_resets=%u controls=%u\n",raced,canceled,controls);
  printf("upstream_ui=5 premature_connect_done=%u\n",early);
  assert(early==EXPECTED/8);
  assert(canceled==EXPECTED && raced==40 && controls==35);
}
'''
def run(tag,path,expected, *, startup=False):
    s=path.read_text()
    def cut(a,b):
        i=s.index(a)
        return s[i:s.index(b,i)]
    c='#include "nw_control.c"\n#include "nw_abi.h"\n'
    c+=cut('enum sup_state {','static uint64_t read_be64')
    c+=cut('static int slice_reader','static void send_deauth')
    c+=cut('static void send_scan','static int hex_nibble')
    c+=frontend+cut('static bool find_matching_bss(', 'static void start_authenticate(')
    c+=fixture.replace('GUARD',guard)
    c+=cut('static void handle_reply','  if (op == NW_CONTROL_AUTHENTICATE')+'}\n'
    c+=cut('static void handle_event','  case NW_CONTROL_AUTH_FRAME:')+'default:return;}}\n'
    c+=cut('void dby_supplicant_start' if startup else 'int dby_supplicant_on_rx','void dby_supplicant_poll')
    c+=cases.replace('EXPECTED',str(expected))
    print(tag,hashlib.sha256(path.read_bytes()).hexdigest(),flush=True)
    with tempfile.TemporaryDirectory() as temp:
        d=Path(temp)
        (d/'lx_plat.h').write_text(shim)
        (d/'test.c').write_text(c)
        subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-misleading-indentation','-O2','-fsanitize=undefined','-fno-sanitize-recover=all','-I.', '-I'+str(u/'include'),'-I'+str(u/'src'),'test.c',str(u/'src/nw_control_wire.c'),'-o','test'],cwd=d,check=True)
        subprocess.run(['./test'],cwd=d,check=True)

def check_variant(n, expected, startup=False):
    run(f'R{n}',root/str(n)/'package/DbyWifiSupplicant.c',expected,startup=startup)


for n, expected in [(144,40), (168,0), (169,0)]:
    check_variant(n, expected)

# Force an OPEN/INFO scheduling split using the upstream 2 ms time limit.
shim=shim.replace('#define lx_now_ns() 1000000ULL','static uint64_t tick; static uint64_t gap;\n#define lx_now_ns() (tick+=gap)')
fixture=fixture.replace('  if(request->header.operation==NW_CONTROL_SCAN){++scans;return radio_status;}',r'''
  if(request->header.operation==NW_CONTROL_INFO)return NW_CONTROL_OK;
  if(request->header.operation==NW_CONTROL_SCAN){
    size_t n=0;
    const uint8_t *data=nw_control_get(request,NW_CONTROL_ATTR_SCAN_SSIDS,&n);
    assert(data && n>=33);
    ++scans;
    if(data[0]){assert(scans==1);return radio_status;}
    return scans>1 && !radio_status ? NW_CONTROL_BUSY:NW_CONTROL_OK;
  }''')
fixture+=part(cfg,'static void opened(', 'static void closed(')
cases=cases.replace('struct nw_control_dispatch d={.request=request_cb};','struct nw_control_dispatch d={.request=request_cb,.opened=opened};')
cases=cases.replace('assert(!nw_wifi_control_attach(&S.session));owner=S.session;', 'owner=0; S.started=false; dby_supplicant_start();assert(S.started);')
cases=cases[:cases.index('int main(void)')]+r'''
int main(void){
  unsigned duplicate=0, premature=0;
  for(int split=0;split<=1;++split)for(int reject=0;reject<=1;++reject){
    setup(0);
    gap=split?2000000:0;
    step();gap=0;
    assert(owner==S.session && S.info_ready==!split);
    if(!split) {drain();assert(scans==1);scans=0;}
    assert(!nw_wifi_connect(sample.ssid,1,NULL,NULL,0));run_ui();
    radio_status=reject?NW_CONTROL_DRIVER_FAILED:NW_CONTROL_OK;
    drain();assert(S.info_ready && joins==1);
    if(scans==2)++duplicate;else assert(scans==1);
    if(!reject && fail_count)++premature;
    if(!reject && !fail_count){
      assert(S.state==SUP_WAIT_SCAN_FOR_JOIN);
      found=true;event(NW_CONTROL_SCAN_DONE,0);drain();assert(auth==1);
    }
    if(reject && split && EXPECTED==1 && S.state==SUP_WAIT_SCAN_FOR_JOIN){
      assert(!fail_count && !reports);
    }else if(reject)assert(fail_count==1 && S.state==SUP_IDLE && last==NW_CONTROL_DRIVER_FAILED);
    printf("split=%d reject=%d scans=%u connect_failed=%u last=%u waiting=%d\n",split,reject,scans,fail_count,last,S.state==SUP_WAIT_SCAN_FOR_JOIN);
    done();
  }
  assert(duplicate==(EXPECTED?2:0) && premature==(EXPECTED?1:0));
}
'''

for n, expected in [(144,2), (168,1), (169,0)]:
    check_variant(n, expected, startup=True)
