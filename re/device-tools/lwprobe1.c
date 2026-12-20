#include <stdio.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>

int main(void) {
    struct { int bid; unsigned long long off; const char *nm; } reqs[] = {
        {10,0x1c00,"p1c_00"},
        {10,0x1c04,"p1c_04"},
        {10,0x1c08,"p1c_08"},
        {10,0x1c0c,"p1c_0c"},
        {10,0x1c10,"p1c_10"},
        {10,0x1c14,"p1c_14"},
        {10,0x1c18,"p1c_18"},
        {10,0x1c1c,"p1c_1c"},
        {10,0x1c20,"p1c_20"},
        {10,0x1c24,"p1c_24"},
        {10,0x1c28,"p1c_28"},
        {10,0x1c2c,"p1c_2c"},
        {10,0x1c30,"p1c_30"},
        {10,0x1c34,"p1c_34"},
        {10,0x1c38,"p1c_38"},
        {10,0x1c3c,"p1c_3c"},
        {10,0x1c40,"p1c_40"},
        {10,0x1c44,"p1c_44"},
        {10,0x1c48,"p1c_48"},
        {10,0x1c4c,"p1c_4c"},
        {10,0x1c50,"p1c_50"},
        {10,0x1c54,"p1c_54"},
        {10,0x1c58,"p1c_58"},
        {10,0x1d00,"p1d_00"},
        {10,0x1d04,"p1d_04"},
        {10,0x1d08,"p1d_08"},
        {10,0x1d0c,"p1d_0c"},
        {10,0x1d10,"p1d_10"},
        {10,0x1d14,"p1d_14"},
        {10,0x1d18,"p1d_18"},
        {10,0x1d1c,"p1d_1c"},
        {10,0x1d20,"p1d_20"},
        {10,0x1d24,"p1d_24"},
        {10,0x1d28,"p1d_28"},
        {10,0x1d2c,"p1d_2c"},
        {10,0x1d30,"p1d_30"},
        {10,0x1d34,"p1d_34"},
        {10,0x1d38,"p1d_38"},
        {10,0x1d3c,"p1d_3c"},
        {10,0x1d40,"p1d_40"},
        {10,0x1d44,"p1d_44"},
        {10,0x1d48,"p1d_48"},
        {10,0x1d4c,"p1d_4c"},
        {10,0x1d50,"p1d_50"},
        {10,0x1d54,"p1d_54"},
        {10,0x1d58,"p1d_58"},
        {10,0x1e00,"p1e_00"},
        {10,0x1e04,"p1e_04"},
        {10,0x1e08,"p1e_08"},
        {10,0x1e0c,"p1e_0c"},
        {10,0x1e10,"p1e_10"},
        {10,0x1e14,"p1e_14"},
        {10,0x1e18,"p1e_18"},
        {10,0x1e1c,"p1e_1c"},
        {10,0x1e20,"p1e_20"},
        {10,0x1e24,"p1e_24"},
        {10,0x1e28,"p1e_28"},
        {10,0x1e2c,"p1e_2c"},
        {10,0x1e30,"p1e_30"},
        {10,0x1e34,"p1e_34"},
        {10,0x1e38,"p1e_38"},
        {10,0x1e3c,"p1e_3c"},
        {10,0x1e40,"p1e_40"},
        {10,0x1e44,"p1e_44"},
        {10,0x1e48,"p1e_48"},
        {10,0x1e4c,"p1e_4c"},
        {10,0x1e50,"p1e_50"},
        {10,0x1e54,"p1e_54"},
        {10,0x1e58,"p1e_58"},
        {10,0x1000,"bias00"},
        {10,0x1004,"bias04"},
        {10,0x1008,"bias08"},
        {10,0x100c,"bias0c"},
        {10,0x1010,"bias10"},
        {11,0x408,"sys408"},
        {11,0x40c,"sys40c"},
        {11,0x410,"sys410"},
        {11,0x414,"sys414"},
        {11,0x430,"sys430"},
        {11,0x488,"sys488"},
        {11,0x500,"sys500"},
        {1,0x4,"lnk04"},
        {1,0x40,"lnk40"},
        {1,0x44,"lnk44"},
        {1,0x600,"lnk600"},
        {1,0x704,"lnk704"},
        {1,0x500,"lnk500"},
        {1,0x504,"lnk504"},
        {1,0x508,"lnk508"},
        {1,0x50c,"lnk50c"},
        {1,0x6a0,"lnk6a0"},
        {1,0x690,"lnk690"},
        {1,0xc,"lnk0c"},
        {1,0x18,"lnk18"},
        {8,0x14,"ebf14"},
        {8,0x18,"ebf18"},
        {8,0x1c,"ebf1c"},
        {8,0x20,"ebf20"},
        {8,0x24,"ebf24"},
        {8,0x28,"ebf28"},
        {9,0x2000,"w2000"},
        {9,0x2004,"w2004"},
        {9,0x20a4,"w20a4"},
        {9,0x20a8,"w20a8"},
        {9,0x2010,"w2010"},
    };
    int total = sizeof(reqs)/sizeof(reqs[0]);
    int base = getenv("I") ? atoi(getenv("I")) : 0;
    int n = getenv("N") ? atoi(getenv("N")) : total;
    if (base+n > total) n = total-base;
    static unsigned char entries[40*128] __attribute__((aligned(8)));
    memset(entries,0,sizeof(entries));
    for (int i=0;i<n;i++) {
        *(int*)(entries+i*40)=0;
        *(int*)(entries+i*40+4)=reqs[base+i].bid;
        *(unsigned long long*)(entries+i*40+8)=reqs[base+i].off;
    }
    static unsigned char node[0x80] __attribute__((aligned(8)));
    memset(node,0,sizeof(node));
    *(unsigned int*)(node+0)=0x10100;
    *(unsigned long long*)(node+8)=(unsigned long long)(node+0x40);
    *(unsigned int*)(node+0x40)=0x30000;
    *(unsigned int*)(node+0x50)=n;
    *(unsigned long long*)(node+0x54)=(unsigned long long)entries;
    int fd=open("/dev/lwis-csi",O_RDWR);
    if(fd<0){perror("open");return 1;}
    int r=ioctl(fd,0xC0104C64,node);
    printf("ioctl ret %d\n",r);
    for (int i=0;i<n;i++)
        printf("%s 0x%llx\n",reqs[base+i].nm,*(unsigned long long*)(entries+i*40+16));
    close(fd);
    return 0;
}
