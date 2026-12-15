/* No hardware access. Plant follows the last target unless explicitly stalled. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "arm_control.h"
#include "serial_cmd.h"
#include "slave_link.h"
#include "uart.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s (%s at %u ms)\n", \
    __LINE__,#x,Arm_Status()->reason,(unsigned)now); exit(1); } } while (0)

static uint32_t now=100, errors, enable_count, zero_count;
static uint8_t rx[512], enabled[8], index_rx, offline;
static unsigned bytes;
static int stall=-1, no_ack=-1, fast=-1;
static bool wrong_feedback_id;
static float pos[8]={0,0.3f,0,-1.2f,0.1f,0,0,0};

uint32_t HAL_GetTick(void) { return now; }
void HAL_Delay(uint32_t t) { now+=t; }
void LED_init(void) {}
void LED_set_color(uint8_t r,uint8_t g,uint8_t b) {(void)r;(void)g;(void)b;}
void Telemetry_Print(const char *s) {(void)s;}
void uart_rx_start(void) {}
uint32_t uart_rx_errors(void) { return errors; }
uint16_t uart_rx_read(uint8_t *dst,uint16_t max) {
    unsigned n=bytes>max?max:bytes;
    memcpy(dst,rx,n); bytes-=n; memmove(rx,rx+n,bytes);
    return (uint16_t)n;
}
bool uart_send_dma(const uint8_t *data,uint16_t len) {
    CHECK(len<128 && len && data[len-1]=='\n'); return true;
}
void can_init(can_bus_t bus) { (void)bus; }
uint8_t can_tx_error_count(can_bus_t bus) { (void)bus; return 0; }
bool can_send(can_bus_t bus,uint32_t id,const uint8_t *d,uint8_t len) {
    int j=bus==CAN_BUS_1?0:(int)id;
    CHECK(j<8 && len==8);
    if (!memcmp(d,"\xff\xff\xff\xff\xff\xff\xff",7)) {
        if (d[7]==0xfc) { enable_count++; if (j!=no_ack) enabled[j]=1; }
        if (d[7]==0xfd) enabled[j]=0;
        if (d[7]==0xfe) { zero_count++; pos[j]=0; }
    }
    return true;
}
bool can_receive(can_bus_t bus,can_frame_t *f) {
    while (index_rx<8) {
        int j=index_rx;
        const motor_t *m=Motor_Get((uint8_t)j);
        if (m->bus!=bus) return false;
        index_rx++;
        if (offline & (1u<<j)) continue;
        unsigned q=(unsigned)roundf((pos[j]+m->pos_max)*65535/(2*m->pos_max));
        unsigned v=j==fast ? 3500 : 2048;
        f->id=m->rsp_id; f->len=8;
        if (j==0 && wrong_feedback_id) f->id=0x11;
        f->data[0]=(uint8_t)(m->can_id|(enabled[j]<<4));
        f->data[1]=(uint8_t)(q>>8); f->data[2]=(uint8_t)q;
        f->data[3]=(uint8_t)(v>>4); f->data[4]=(uint8_t)((v<<4)|8);
        f->data[5]=f->data[6]=f->data[7]=0;
        return true;
    }
    return false;
}
static void push(const void *src,unsigned n) {
    CHECK(bytes+n<=sizeof rx); memcpy(rx+bytes,src,n); bytes+=n;
}
static void cmd(const char *s) {
    char buf[110];
    int n=snprintf(buf,sizeof buf,"!%s*%04X\n",s,(unsigned)SlaveLink_Crc16((const uint8_t*)s,(uint16_t)strlen(s)));
    CHECK(n>0 && n<(int)sizeof buf); push(buf,(unsigned)n);
}
static void master(uint8_t seq,bool aligned) {
    uint8_t b[21]={0xa5,0x5a,1,7,0};
    b[4]=seq;
    if (aligned) {
        const float sign[7]={-1,-1,1,-1,5,1,1};
        for(int i=0;i<7;i++) {
            int v=(int)roundf(pos[i]*sign[i]*1000);
            b[5+2*i]=(uint8_t)v; b[6+2*i]=(uint8_t)(v>>8);
        }
    }
    uint16_t crc=SlaveLink_Crc16(b+2,17);
    b[19]=(uint8_t)crc; b[20]=(uint8_t)(crc>>8);
    push(b,21);
}
static void step(void) {
    now++; index_rx=0;
    Joint_Poll(); SerialCmd_Poll(now); Arm_Tick(now); Joint_Send(now);
    for (int j=0;j<8;j++) if (enabled[j] && j!=stall && Joint_Get(j)->kp>0)
        pos[j]=Joint_GetPosRef((uint8_t)j);
}
static void run(int n) { while(n-->0) step(); }
static void start(void) {
    cmd("E"); step(); CHECK(Arm_Status()->state==ARM_STARTING);
    CHECK(Joint_Get(0)->kp==0);
    step(); CHECK(Arm_Status()->state==ARM_ACTIVE);
}
int main(void) {
    Motor_Init(); Joint_Init(); SlaveLink_Init(); SerialCmd_Init(); Arm_Init(now);
    wrong_feedback_id=true;
    step(); CHECK(Motor_Get(0)->rx_count==0);
    wrong_feedback_id=false;
    step(); CHECK(Motor_Get(0)->rx_count==1 && Motor_Get(0)->rsp_id==0);
    CHECK(SlaveLink_Crc16((const uint8_t*)"123456789",9)==0x29b1);
    for (int i=0;i<256;i++) { master((uint8_t)i,false); step(); }
    CHECK(SlaveLink_GetFrameCount()==256 && zero_count==0 && !enable_count);
    push("Z\nE\n!E*0000\n",12); step();
    CHECK(!zero_count && !enable_count);
    master(0,false); rx[20]^=1; step(); CHECK(SlaveLink_GetFrameCount()==256);
    cmd("Z"); step(); CHECK(!zero_count);
    start(); cmd("W 1"); cmd("Z CONFIRM"); cmd("G 80 1.2"); cmd("M"); step();
    CHECK(!zero_count && Arm_Status()->kp==80 && fabsf(Joint_GetPosRef(3)+1.2f)<0.001f);
    uint32_t count=enable_count;
    cmd("E"); cmd("G nan 3"); cmd("J 1 nan"); cmd("A 0.1 0.2"); step();
    CHECK(count==enable_count && Arm_Status()->kp==80 && fabsf(Joint_GetPosRef(0))<0.001f);
    cmd("J 4 1.25"); step();
    CHECK(Joint_GetPosRef(3)<-1.199f);
    for(int i=0;i<6;i++) { cmd("H"); run(100); }
    CHECK(Joint_Get(0)->kp==80 && fabsf(Joint_GetPosRef(3)+1.25f)<0.002f);
    float last=Joint_GetPosRef(0), v=0, peak=0;
    for(int n=0;n<3500;n++) {
        if (!(n%20)) {
            char b[50];
            snprintf(b,sizeof b,"J 1 %.6f",last+(n<1400?0.14:-0.14));
            cmd(b);
        }
        step(); CHECK(Arm_Status()->state==ARM_ACTIVE);
        float q=Joint_GetPosRef(0), next=(q-last)*1000;
        CHECK(fabsf(next)<=ARM_VMAX+0.0002f);
        CHECK(fabsf(next-v)<=ARM_AMAX*0.001f+0.0002f);
        peak=fmaxf(peak,fabsf(next)); v=next; last=q;
    }
    CHECK(peak>0.44f);
    printf("peak reference speed %.5f rad/s; acceleration and reversal checks passed\n",peak);
    cmd("A 0 0 0 1 2 0 0 0"); step();
    CHECK(Arm_Status()->state==ARM_HOLD && Joint_GetPosRef(0)==last);
    cmd("H"); cmd("J 1 0"); run(50); CHECK(Joint_GetPosRef(0)==last);
    cmd("M"); step(); run(301); CHECK(Arm_Status()->state==ARM_HOLD);
    cmd("F"); step(); master(1,true); step();
    CHECK(Arm_Status()->state==ARM_ACTIVE);
    for (int n=0;n<105;n++) { master(1,true); step(); }
    CHECK(Arm_Status()->state==ARM_HOLD);
    master(2,true); step(); CHECK(Arm_Status()->state==ARM_HOLD);
    cmd("O"); run(120);
    CHECK(fabsf(Joint_Get(4)->tor)>0.01f);
    cmd("F"); step(); run(180);
    CHECK(fabsf(Joint_Get(4)->tor)<0.0001f);
    cmd("M"); step(); errors++; step(); CHECK(Arm_Status()->state==ARM_HOLD);
    cmd("M"); step(); offline=4; run(45);
    CHECK(Arm_Status()->state==ARM_FAULT && !Joint_IsOnline(2));
    offline=0; run(1100); CHECK(enable_count==count && !enabled[2]);
    cmd("D"); run(10); no_ack=3; cmd("E"); run(170);
    CHECK(Arm_Status()->state==ARM_FAULT); no_ack=-1;
    cmd("D"); run(10); start(); fast=5; step();
    CHECK(Arm_Status()->state==ARM_FAULT && !enabled[5]); fast=-1;
    cmd("D"); run(10); start(); pos[5]+=0.15f; step();
    CHECK(Arm_Status()->state==ARM_FAULT && !enabled[5]);
    cmd("D"); run(10); cmd("Z CONFIRM"); step(); CHECK(zero_count==8);
    cmd("E"); run(310); CHECK(Arm_Status()->state==ARM_OFF);
    start(); cmd("J 2 -0.04"); step(); CHECK(Arm_Status()->state==ARM_HOLD);
    cmd("M"); step(); stall=0; cmd("J 1 0.18"); run(200); cmd("H"); run(200); cmd("H"); run(200);
    CHECK(Arm_Status()->state==ARM_HOLD && fabsf(Joint_GetPosRef(0))<0.121f);
    cmd("D"); run(10); stall=-1; start();
    cmd("M"); step(); cmd("W 0"); cmd("O"); step();
    CHECK(Arm_Status()->mode=='M' && !Arm_Status()->ff);
    cmd("W 1"); cmd("P 1"); run(200);
    CHECK(fabsf(Joint_Get(3)->tor)>0.5f);
    cmd("W 0"); run(80); cmd("H"); run(180);
    CHECK(fabsf(Joint_Get(3)->tor)<0.0001f);
    cmd("W 1"); cmd("F"); step();
    for (int i=3; i<25; ++i) { master((uint8_t)i,true); run(5); }
    CHECK(Arm_Status()->state==ARM_ACTIVE);
    pos[6]=0.3f; master(25,true); pos[6]=0; step();
    CHECK(Arm_Status()->state==ARM_HOLD && strcmp(Arm_Status()->reason,"JUMP")==0);
    cmd("M"); step(); now+=20; step();
    CHECK(Arm_Status()->state==ARM_HOLD && strcmp(Arm_Status()->reason,"TIMING")==0);
    cmd("D"); run(10);
    cmd("E"); cmd("S"); step(); CHECK(Arm_Status()->state==ARM_OFF);
    run(10); start(); enabled[1]=0; step();
    CHECK(Arm_Status()->state==ARM_FAULT && (Arm_BadMask() & 2));
    count=enable_count; run(1100); CHECK(enable_count==count && !enabled[1]);
    cmd("D"); run(10);
    pos[1]=-0.27f; pos[2]=0.3f; pos[6]=3.16f;
    run(10);
    count=zero_count;
    offline=1; run(50);
    cmd("Z 0 CONFIRM"); cmd("Z 256 CONFIRM"); step(); CHECK(zero_count==count);
    cmd("Z 66 CONFIRM"); step();
    CHECK(zero_count==count+2 && pos[1]==0 && pos[6]==0 && pos[2]==0.3f);
    CHECK(!Arm_Status()->ff);
    cmd("E"); run(310); CHECK(Arm_Status()->state==ARM_OFF);
    CHECK(strcmp(Arm_Status()->reason,"ZERO_OK")==0);
    cmd("E"); step(); CHECK(Arm_Status()->state==ARM_OFF);
    offline=0; run(10);
    pos[3]=0.006f; run(10);
    start(); CHECK(Arm_Status()->state==ARM_ACTIVE);
    puts("PASS: serial isolation, CRC, multi-line, enable, limits, J4/J5, timeouts, fault latch, calibration and stall");
    return 0;
}
