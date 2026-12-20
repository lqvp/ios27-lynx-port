#include <stdio.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>

int main(void) {
    struct { int bid; unsigned long long off; const char *nm; } reqs[] = {
        {10,0x2b00,"p2b00_00"},
        {10,0x2b04,"p2b00_04"},
        {10,0x2b08,"p2b00_08"},
        {10,0x2b0c,"p2b00_0c"},
        {10,0x2b10,"p2b00_10"},
        {10,0x2b14,"p2b00_14"},
        {10,0x2b18,"p2b00_18"},
        {10,0x2b1c,"p2b00_1c"},
        {10,0x2b20,"p2b00_20"},
        {10,0x2b24,"p2b00_24"},
        {10,0x2b28,"p2b00_28"},
        {10,0x2b2c,"p2b00_2c"},
        {10,0x2b30,"p2b00_30"},
        {10,0x2b34,"p2b00_34"},
        {10,0x2b38,"p2b00_38"},
        {10,0x2b3c,"p2b00_3c"},
        {10,0x2b40,"p2b00_40"},
        {10,0x2b44,"p2b00_44"},
        {10,0x2b48,"p2b00_48"},
        {10,0x2b4c,"p2b00_4c"},
        {10,0x2b50,"p2b00_50"},
        {10,0x2b54,"p2b00_54"},
        {10,0x2b58,"p2b00_58"},
        {10,0x2b5c,"p2b00_5c"},
        {10,0x2c00,"p2c00_00"},
        {10,0x2c04,"p2c00_04"},
        {10,0x2c08,"p2c00_08"},
        {10,0x2c0c,"p2c00_0c"},
        {10,0x2c10,"p2c00_10"},
        {10,0x2c14,"p2c00_14"},
        {10,0x2c18,"p2c00_18"},
        {10,0x2c1c,"p2c00_1c"},
        {10,0x2c20,"p2c00_20"},
        {10,0x2c24,"p2c00_24"},
        {10,0x2c28,"p2c00_28"},
        {10,0x2c2c,"p2c00_2c"},
        {10,0x2c30,"p2c00_30"},
        {10,0x2c34,"p2c00_34"},
        {10,0x2c38,"p2c00_38"},
        {10,0x2c3c,"p2c00_3c"},
        {10,0x2c40,"p2c00_40"},
        {10,0x2c44,"p2c00_44"},
        {10,0x2c48,"p2c00_48"},
        {10,0x2c4c,"p2c00_4c"},
        {10,0x2c50,"p2c00_50"},
        {10,0x2c54,"p2c00_54"},
        {10,0x2c58,"p2c00_58"},
        {10,0x2c5c,"p2c00_5c"},
        {10,0x2d00,"p2d00_00"},
        {10,0x2d04,"p2d00_04"},
        {10,0x2d08,"p2d00_08"},
        {10,0x2d0c,"p2d00_0c"},
        {10,0x2d10,"p2d00_10"},
        {10,0x2d14,"p2d00_14"},
        {10,0x2d18,"p2d00_18"},
        {10,0x2d1c,"p2d00_1c"},
        {10,0x2d20,"p2d00_20"},
        {10,0x2d24,"p2d00_24"},
        {10,0x2d28,"p2d00_28"},
        {10,0x2d2c,"p2d00_2c"},
        {10,0x2d30,"p2d00_30"},
        {10,0x2d34,"p2d00_34"},
        {10,0x2d38,"p2d00_38"},
        {10,0x2d3c,"p2d00_3c"},
        {10,0x2d40,"p2d00_40"},
        {10,0x2d44,"p2d00_44"},
        {10,0x2d48,"p2d00_48"},
        {10,0x2d4c,"p2d00_4c"},
        {10,0x2d50,"p2d00_50"},
        {10,0x2d54,"p2d00_54"},
        {10,0x2d58,"p2d00_58"},
        {10,0x2d5c,"p2d00_5c"},
        {10,0x2e00,"p2e00_00"},
        {10,0x2e04,"p2e00_04"},
        {10,0x2e08,"p2e00_08"},
        {10,0x2e0c,"p2e00_0c"},
        {10,0x2e10,"p2e00_10"},
        {10,0x2e14,"p2e00_14"},
        {10,0x2e18,"p2e00_18"},
        {10,0x2e1c,"p2e00_1c"},
        {10,0x2e20,"p2e00_20"},
        {10,0x2e24,"p2e00_24"},
        {10,0x2e28,"p2e00_28"},
        {10,0x2e2c,"p2e00_2c"},
        {10,0x2e30,"p2e00_30"},
        {10,0x2e34,"p2e00_34"},
        {10,0x2e38,"p2e00_38"},
        {10,0x2e3c,"p2e00_3c"},
        {10,0x2e40,"p2e00_40"},
        {10,0x2e44,"p2e00_44"},
        {10,0x2e48,"p2e00_48"},
        {10,0x2e4c,"p2e00_4c"},
        {10,0x2e50,"p2e00_50"},
        {10,0x2e54,"p2e00_54"},
        {10,0x2e58,"p2e00_58"},
        {10,0x2e5c,"p2e00_5c"},
        {10,0x2f00,"p2f00_00"},
        {10,0x2f04,"p2f00_04"},
        {10,0x2f08,"p2f00_08"},
        {10,0x2f0c,"p2f00_0c"},
        {10,0x2f10,"p2f00_10"},
        {10,0x2f14,"p2f00_14"},
        {10,0x2f18,"p2f00_18"},
        {10,0x2f1c,"p2f00_1c"},
        {10,0x2f20,"p2f00_20"},
        {10,0x2f24,"p2f00_24"},
        {10,0x2f28,"p2f00_28"},
        {10,0x2f2c,"p2f00_2c"},
        {10,0x2f30,"p2f00_30"},
        {10,0x2f34,"p2f00_34"},
        {10,0x2f38,"p2f00_38"},
        {10,0x2f3c,"p2f00_3c"},
        {10,0x2f40,"p2f00_40"},
        {10,0x2f44,"p2f00_44"},
        {10,0x2f48,"p2f00_48"},
        {10,0x2f4c,"p2f00_4c"},
        {10,0x2f50,"p2f00_50"},
        {10,0x2f54,"p2f00_54"},
        {10,0x2f58,"p2f00_58"},
        {10,0x2f5c,"p2f00_5c"},
        {11,0x408,"sys+408"},
    };
    int total = sizeof(reqs)/sizeof(reqs[0]);
    int base = getenv("I") ? atoi(getenv("I")) : 0;
    int n = getenv("N") ? atoi(getenv("N")) : total;
    if (base+n > total) n = total-base;
    static unsigned char entries[32*64] __attribute__((aligned(8)));
    memset(entries,0,sizeof(entries));
    for (int i=0;i<n;i++) {
        *(int*)(entries+i*32)=0;
        *(int*)(entries+i*32+4)=reqs[base+i].bid;
        *(unsigned long long*)(entries+i*32+8)=reqs[base+i].off;
    }
    static unsigned char node[0x80] __attribute__((aligned(8)));
    memset(node,0,sizeof(node));
    *(unsigned int*)(node+0)=0x10100;
    *(unsigned long long*)(node+8)=(unsigned long long)(node+0x40);
    *(unsigned int*)(node+0x40)=0x30000;
    *(unsigned int*)(node+0x50)=n;
    *(unsigned long long*)(node+0x54)=(unsigned long long)entries;
    int fd=open("/dev/lwis-csi",O_RDWR);
    if (fd<0) { printf("open fail\n"); return 1; }
    int r=ioctl(fd,0xC0104C64,node);
    printf("ioctl ret %d cmdret %d/%d\n",r,*(int*)(node+4),*(int*)(node+0x44));
    for (int i=0;i<n;i++)
        printf("%s 0x%llx\n",reqs[base+i].nm,*(unsigned long long*)(entries+i*32+16));
    close(fd);
    return 0;
}
