#include "common.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>
#include "comm.h"
 static int commshm(int sz,int flag)
 {
     key_t key = ftok(PATHNAME,PROJ_ID);
     if(key < 0){
          perror("ftok");
         return -1;
     }
     int shmid=0;
     if((shmid=shmget(key,sz,flag)) < 0){
         perror("shmget");
         return -2;
     }
     return shmid;
 }
 int destroyshm(int shmid)
 {
     if(shmctl(shmid,IPC_RMID,NULL)<0){
         perror("shmctl");
         return -1;
     }
     return 0;                                                                                                             
 }
 int createshm(int sz)
 {
     return commshm(sz,IPC_CREAT|IPC_EXCL|0666);
 }
 int getshm(int sz)
 {
     return commshm(sz,IPC_CREAT);
 }
 
namespace DriverSDK{

void print(unsigned char const* data, int const length){
    int i = 0;
    while(i < length){
        printf("%02X ", data[i]);
        if((i + 1) % 32 == 0){
            printf("\n");
        }else if((i + 1) % 8 == 0){
            printf(" ");
        }
        ++i;
    }
    printf("\n");
}

unsigned short single2half(float const f){
    unsigned int u = *(unsigned int*)&f;
    unsigned int sign = u & 0x80000000;
    int exp = u & 0x7f800000;
    unsigned int man = u & 0x007fffff;
    unsigned int halfSign = sign >> 16;
    if(exp == 0x7f800000){
        unsigned int nanBit = man == 0 ? 0 : 0x0200;
        return halfSign | 0x7c00 | nanBit | (man >> 13);
    }
    int halfExp = (exp >> 23) - 127 + 15;   // 2 ^ (8 - 1) - 1 == 127; 2 ^ (5 - 1) - 1 == 15
    if(halfExp >= 0x1f){
        return halfSign | 0x7c00;
    }
    if(halfExp <= 0){   // halfExp == 0: subnormal number
        if(14 - halfExp > 24){
            return halfSign;
        }
        man = man | 0x00800000; // bit 24: connotative 1.0
        unsigned int halfMan = man >> (14 - halfExp);
        unsigned int roundBit = 1 << (13 - halfExp);    // bit (14 - halfExp)
        if((man & roundBit) != 0 && (man & (3 * roundBit - 1)) != 0){
            ++halfMan;
        }
        return halfSign | halfMan;
    }
    halfExp = halfExp << 10;
    unsigned int halfMan = man >> 13;   // 23 - 10 == 13
    unsigned int roundBit = 0x00001000; // bit 13
    if((man & roundBit) != 0 && (man & (3 * roundBit - 1)) != 0){
        return (halfSign | halfExp | halfMan) + 1;
    }else{
        return halfSign | halfExp | halfMan;
    }
}

float half2single(unsigned short const u){
    if(u & 0x7fff == 0){
        unsigned int result = (unsigned int)u << 16;
        float f = *(float*)&result;
        return f;
    }
    unsigned int halfSign = u & 0x8000;
    int halfExp = u & 0x7c00;
    unsigned int halfMan = u & 0x03ff;
    unsigned int sign = halfSign << 16;
    if(halfExp == 0x7c00){
        unsigned int result = sign | 0x7f800000 | (halfMan << 13);
        float f = *(float*)&result;
        return f;
    }
    int exp = (halfExp >> 10) - 15 + 127;   // 2 ^ (5 - 1) - 1 == 15; 2 ^ (8 - 1) - 1 == 127
    if(halfExp == 0){   // halfExp == 0: subnormal number
        int e = 0;
        while((halfMan & 0x0400) == 0){
            halfMan <<= 1;
            ++e;
        }
        halfMan &= 0x03ff;
        exp = (127 - 15 - e) << 23;
        unsigned int result = sign | exp | (halfMan << 13);
        float f = *(float*)&result;
        return f;
    }
    exp = exp << 23;
    unsigned int result = sign | exp | (halfMan << 13);
    float f = *(float*)&result;
    return f;
}

int quadchar2int(unsigned char const* qc){
    int i = 0;
    unsigned char* c = (unsigned char*)&i;
    *(c + 0) = *(qc + 3);
    *(c + 1) = *(qc + 2);
    *(c + 2) = *(qc + 1);
    *(c + 3) = *(qc + 0);
    return i;
}

int quadchar2int_(unsigned char const* qc){
    return *(int*)qc;
}

float quadchar2float(unsigned char const* qc){
    float f = 0;
    unsigned char* c = (unsigned char*)&f;
    *(c + 0) = *(qc + 3);
    *(c + 1) = *(qc + 2);
    *(c + 2) = *(qc + 1);
    *(c + 3) = *(qc + 0);
    return f;
}

float quadchar2float_(unsigned char const* qc){
    return *(float*)qc;
}

void adjustCPU(int* const cpu, int const processor){
    if(*cpu <= 0 || *cpu >= sysconf(_SC_NPROCESSORS_ONLN)){
        *cpu = sysconf(_SC_NPROCESSORS_ONLN) - 1;
        if(*cpu > processor && processor > 0){
            *cpu = processor;
        }
    }
}

SwapNode::SwapNode(int const size){
    memPtr = (unsigned char*)calloc(size, 1);
    previous = nullptr;
    next = nullptr;
}

SwapNode::~SwapNode(){
    free(memPtr);
}

SwapList::SwapList(int const size){
    nodePtr.store(new SwapNode(size));
    SwapNode* current = nodePtr.load();
    int i = 1;
    while(i < 3){
        SwapNode* node = new SwapNode(size);
        node->previous = current;
        current->next = node;
        current = current->next;
        ++i;
    }
    nodePtr.load()->previous = current;
    current->next = nodePtr.load();
}

void SwapList::advanceNodePtr(){
    nodePtr.store(nodePtr.load()->next);
}

void SwapList::copyTo(unsigned char* const domainPtr, int const domainSize){
    memcpy(domainPtr, nodePtr.load()->previous->memPtr, domainSize);
}

void SwapList::copyFrom(unsigned char const* domainPtr, int const domainSize){
    SwapNode* node = nodePtr.load();
    memcpy(node->next->memPtr, domainPtr, domainSize);
    nodePtr.store(node->next);
}

SwapList::~SwapList(){
    SwapNode* current = nodePtr.load();
    while(current != nullptr){
        SwapNode* node = current;
        current = current->next;
        node->previous->next = nullptr;
        delete node;
    }
}
}