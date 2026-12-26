"""Run the two real selectors plus the scan completion case against synthetic snapshots."""
from pathlib import Path
import subprocess,tempfile,hashlib,sys
if not __debug__:raise SystemExit('Assertions required')
root=Path(sys.argv[1])
u=Path(sys.argv[2])
base=(root/'144/package/DbyWifiSupplicant.c').read_text()
test=(root/'164/package/DbyWifiSupplicant.c').read_text()
assert hashlib.sha256(base.encode()).hexdigest()=='d66fa0af75686ef2f6cd4be3d54002d5e5ff6f3b6b5b3c4acd109eaad331b450'
def between(s,a,b):
    start=s.index(a)
    return s[start:s.index(b,start)]
def sel(s):return between(s,'static bool find_matching_bss','static void start_authenticate')
assert test.replace(sel(test),sel(base))==base
abi=(u/'include/nw_abi.h').read_text()
program=r'''
#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
''' + between(abi,'struct nw_bss_info {','enum { NW_STA_OFF')+r'''
static struct nw_bss_info pool[4];
static int count, skipped, scans, failures, auth, last_freq, notices;
static struct {bool req_has_bssid, scan_retried; uint8_t req_bssid[6],req_ssid[32],req_ssid_len;int state,req_freq,state_since_ms;} S;
static int nw_wifi_bss_count(void){return count;}
static int nw_wifi_bss_get(int i,struct nw_bss_info *b){if(i==skipped)return -1; *b=pool[i];return 0;}
#define lx_log(v,fmt,...) do{if(strstr(fmt,"R164 pinned"))notices++;}while(0)
''' + sel(base).replace('find_matching_bss','original')+sel(test)+r'''
enum { NW_CONTROL_SCAN_DONE=1, SUP_WAIT_SCAN_FOR_JOIN=2, NW_CONTROL_NOT_FOUND=3 };
static int lx_now_ms(void){return 42;}
static void reset_connection(void){S.state=0;}
static void send_report_result(int r,int op){assert(r==NW_CONTROL_NOT_FOUND && !op);failures++;}
static void send_scan(const uint8_t *s,int n,int f){assert(s==S.req_ssid && n==S.req_ssid_len);scans++;last_freq=f;}
static void start_authenticate(const struct nw_bss_info *b){assert(!memcmp(b->bssid,S.req_bssid,6));auth++;S.state=4;}
static void scan_done(void){switch(NW_CONTROL_SCAN_DONE){
''' + between(test,'  case NW_CONTROL_SCAN_DONE:','  case NW_CONTROL_JOIN_REQUEST:')+r'''
}}
int main(void){
 int trials=0,changes=0;
 for(int len=1;len<=32;len++)for(int mode=0;mode<3;mode++)
 for(int mask=0;mask<256;mask++)for(skipped=-1;skipped<4;skipped++){
   memset(&S,0,sizeof(S));memset(pool,0,sizeof(pool));count=4;
   S.req_ssid_len=len; S.req_ssid[0]='X'; S.req_ssid[len-1]='Y';
   S.req_has_bssid=mode!=0; S.req_bssid[0]=mode==2?255:2; S.req_bssid[5]=2;
   int best=-1,exact=-1;
   for(int i=0;i<count;i++){
     struct nw_bss_info *b=&pool[i];b->bssid[0]=2;b->bssid[5]=i;
     b->signal_dbm=(mask&(16<<i))?-48:-88;b->ssid_len=len;
     memcpy(b->ssid,S.req_ssid,len);if(mask&(1<<i))b->ssid[len-1]^=1;
     if(i==skipped || (mask&(1<<i)))continue;
     if(best<0 || b->signal_dbm>pool[best].signal_dbm)best=i;
     if(mode==1 && i==2)exact=i;
   }
   struct nw_bss_info old={0},now={0};notices=0;
   int x=original(&old)?old.bssid[5]:-1,y=find_matching_bss(&now)?now.bssid[5]:-1;
   assert(x==(exact>=0?exact:best));assert(y==(mode==1?exact:best));
   assert(notices==(mode==1 && exact<0));
   if(x!=y){assert(mode==1 && x>=0 && y<0);changes++;}
   trials++;
 }
 assert(changes>0);
 printf("PASS %d comparisons, reproduced %d R144 unicast misses with same-name substitution, no substitutions in R164\n",trials,changes);
 S.req_has_bssid=true; S.req_bssid[0]=2;S.req_freq=5220;S.state=SUP_WAIT_SCAN_FOR_JOIN;skipped=-1;
 count=1;memcpy(pool[0].ssid,S.req_ssid,32);
 scan_done();assert(scans==1 && last_freq==0 && !auth && !failures && S.state_since_ms==42);
 scan_done();assert(scans==1 && !auth && failures==1 && !S.state);
 S.state=SUP_WAIT_SCAN_FOR_JOIN;memcpy(pool[0].bssid,S.req_bssid,6);
 scan_done();assert(auth==1 && failures==1 && scans==1);
 puts("PASS directed miss -> full-band retry -> not found, exact target reappears -> selected. Mock I/O only.");
}
'''
with tempfile.TemporaryDirectory() as tmp:
    p=Path(tmp)/'test'
    subprocess.run(['gcc','-std=c11','-O2','-Wall','-Werror','-fsanitize=undefined','-fno-sanitize-recover=all','-x','c','-','-o',str(p)],input=program,text=True,check=True)
    subprocess.run([str(p)],check=True,timeout=12)
