#include <assert.h>
#include <stdio.h>
#include "soc/QcomUsbDmaDomain.h"
unsigned long gPhysBase=0x80000000UL,gPhysSize=0x180000000UL;
unsigned long long first_avail_phys=0x93563000ULL;
static QUSB_U64 pt[3584] __attribute__((aligned(4096)));
int main(void){
 unsigned long long pa=0xa01ff000ULL;
 assert(!QcomUsbDomainBuildTables(pt,pa,sizeof pt,0x90000000,32768,40));
 for(unsigned i=0;i<512;i++){
 if(i<2||i>=8){assert(!pt[i]);continue;}
 assert(pt[i]==((pa+4096*(i-1))|3));
 for(unsigned j=0;j<512;j++){
 unsigned long long addr=((unsigned long long)i<<30)+((unsigned long long)j<<21);
 unsigned long long p=pt[512*(i-1)+j];
 if(addr<first_avail_phys||(addr<pa+sizeof pt&&addr+2097152>pa))assert(!p);
 else assert(p==(addr|0x0060000000000f41ULL));
 }}
 assert(QcomUsbDomainBuildTables(pt,pa,sizeof pt,0x90000000,32768,32));
 first_avail_phys=0;
 assert(QcomUsbDomainBuildTables(pt,pa,sizeof pt,0x90000000,32768,40));
 puts("PASS 3072 blocks, kernel/table exclusions, width and bounds");
}
