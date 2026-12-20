#include <stdio.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>

int main(void) {
    unsigned base = getenv("B") ? strtoul(getenv("B"),0,16) : 0x0005;
    int n = getenv("N") ? atoi(getenv("N")) : 1;
    static unsigned char entries[32] __attribute__((aligned(8)));
    static unsigned char node[0x80] __attribute__((aligned(8)));
    int fd=open("/dev/lwis-sensor-imx712",O_RDWR);
    if(fd<0){printf("open fail\n");return 1;}
    for (int i=0;i<n;i++) {
        memset(entries,0,32); memset(node,0,sizeof(node));
        *(int*)(entries+0)=0;
        *(int*)(entries+4)=0;
        *(unsigned long long*)(entries+8)=base+i;
        *(unsigned int*)(node+0)=0x10100;
        *(unsigned long long*)(node+8)=(unsigned long long)(node+0x40);
        *(unsigned int*)(node+0x40)=0x30000;
        *(unsigned int*)(node+0x50)=1;
        *(unsigned long long*)(node+0x54)=(unsigned long long)entries;
        ioctl(fd,0xC0104C64,node);
        unsigned v=*(unsigned long long*)(entries+16)&0xff;
        int cr=*(int*)(node+0x44);
        if (v || cr) printf("%04x %02x%s\n",base+i,v,cr?" ERR":"");
    }
    close(fd);
    return 0;
}
