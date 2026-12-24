// Einsy simulation: firmware ELF + G-code -> step trace, time per interrupt, stack
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sim_avr.h>
#include <sim_elf.h>
#include <avr_ioport.h>
#include <avr_uart.h>
#include <avr_adc.h>
#include <avr_spi.h>
#include <avr_eeprom.h>
#include <sim_core.h>
static avr_t *avr; static FILE *trace; static char *lines[100000]; static int nl, li; static int ready; 
static char out[512]; static int on; static const char *cur; static int verbose; static uint64_t next_tx; static int pend_ok; static int done; static uint64_t t_end;
static uint8_t dirs; static avr_irq_t *rx, *miso, *adc; static uint8_t spi_prev, spi_idx; static uint64_t quiet_since; static int xoff;
static void pin(char p,int b,int v){ avr_raise_irq(avr_io_getirq(avr,AVR_IOCTL_IOPORT_GETIRQ(p),b),v); }
static uint8_t last[4];
static void step_cb(struct avr_irq_t*q,uint32_t v,void*p){ long a=(long)p; if(last[a]==v)return; last[a]=v; quiet_since=avr->cycle;
  struct{uint64_t c;}r={avr->cycle<<3|a<<1|((dirs>>a)&1)}; if(trace)fwrite(&r,8,1,trace);} 
static void dir_cb(struct avr_irq_t*q,uint32_t v,void*p){ long a=(long)p; dirs=(dirs&~(1<<a))|((v&1)<<a);} 
static void tx_cb(struct avr_irq_t*q,uint32_t v,void*p){ if(v=='\n'||on>500){out[on]=0; if(verbose||(strncmp(out,"ok",2)&&strncmp(out,"echo:busy",9)))printf("%9.4f < %s\n",avr->cycle/16e6,out); if(!strncmp(out,"ok",2))pend_ok=1; if(strstr(out,"start")==out)ready=1; on=0;} else if(v!='\r')out[on++]=v; }
static void flow_cb(struct avr_irq_t*q,uint32_t v,void*p){xoff=(long)p;}
static void adc_cb(struct avr_irq_t*q,uint32_t v,void*p){ union{avr_adc_mux_t m;uint32_t v;}u={.v=v}; int mv=4775; switch(u.m.src){case 0: mv=getenv("HOT")?atoi(getenv("HOT")):4775;break; case 4:case 9: mv=2100;break; case 8: mv=300;break;} avr_raise_irq(adc+u.m.src,mv);} 
static void spi_cb(struct avr_irq_t*q,uint32_t v,void*p){ static int k=-1; uint8_t r=0; if(k>=0){k++; if(k==4)r=0xEF; if(k==5){r=0x11;k=-1;}} else if(v==0x90)k=0; avr_raise_irq(miso,r);}
static void nosleep(avr_t*a,avr_cycle_count_t n){}
// display (HD44780, 4 bit) and knob: KEYS="r"=turn right "l"=left "c"=click "p"=print the display, "."=wait 0.3 s
static uint8_t ddram[128],nib,rs,hi,have,four,addr; 
static void lcdpin(struct avr_irq_t*q,uint32_t v,void*p){ long b=(long)p; if(b<4){nib=(nib&~(1<<b))|((v&1)<<b);return;} if(b==4){rs=v&1;return;} if(v&1)return;
 if(!four){ if(!rs&&nib==2){four=1;have=0;} return;} if(!have){hi=nib;have=1;return;} have=0; uint8_t c=hi<<4|nib;
 if(rs){ddram[addr&127]=c;addr++;} else if(c&0x80)addr=c&127; else if(c==1){memset(ddram,32,128);addr=0;} else if((c&0xf0)==0x30)four=0; }
static void show(void){ static const int o[4]={0,0x40,0x14,0x54}; printf("%9.4f +--------------------+\n",avr->cycle/16e6); for(int r=0;r<4;r++){printf("          |");for(int i=0;i<20;i++){uint8_t c=ddram[(o[r]+i)&127];putchar(c>=32&&c<127?c:'~');}printf("|\n");} }
static int haskeys;
static void keys(void){ static const char*k; static int ph=0; static uint64_t nx; if(!k){k=getenv("KEYS");if(!k)k="";nx=6*16000000ull;} if(!*k||avr->cycle<nx)return; static const uint8_t g[5]={3,1,0,2,3};
 if(*k=='.'){nx=avr->cycle+4800000;k++;return;} if(*k=='p'){show();k++;return;}
 if(*k=='c'){ if(!ph){pin('H',6,0);ph=1;nx=avr->cycle+1600000;}else{pin('H',6,1);ph=0;k++;nx=avr->cycle+6400000;} return;}
 ph++; int j=*k=='r'?ph:4-ph; pin('J',2,g[j]&1);pin('J',1,g[j]>>1); nx=avr->cycle+80000; if(ph==4){ph=0;k++;nx=avr->cycle+2400000;} }
int main(int c,char**v){ elf_firmware_t f={{0}}; if(elf_read_firmware(v[1],&f))return 1; 
 FILE*g=fopen(v[2],"r"); char b[512]; while(fgets(b,512,g)){char*s=strchr(b,';'); if(s)*s=0; b[strcspn(b,"\r\n")]=0; int n=strlen(b); while(n&&b[n-1]==' ')b[--n]=0; if(!n)continue; strcat(b,"\n"); lines[nl++]=strdup(b);} 
 haskeys=getenv("KEYS")!=0; setvbuf(stdout,0,_IOLBF,0);
 trace=fopen(v[3],"wb"); double lim=atof(v[4]); verbose=getenv("V")!=0; uint32_t crash_at=getenv("CRASH")?1:0; double crash_t=crash_at?atof(getenv("CRASH")):0;
 avr=avr_make_mcu_by_name("atmega2560"); avr_init(avr); avr->frequency=16000000; avr->vcc=avr->avcc=avr->aref=5000; f.frequency=16000000; f.vcc=f.avcc=f.aref=5000; avr_load_firmware(avr,&f); avr->log=1; avr->sleep=nosleep;
 static uint64_t hist[131072]; int prof=getenv("PROF")?atoi(getenv("PROF")):0; uint32_t va=0,vb=0,ua=0; for(int i=0;i<f.symbolcount;i++)if(strstr(f.symbol[i]->symbol,"shaper_underruns"))ua=f.symbol[i]->addr&0xffff; for(int i=0;i<f.symbolcount;i++){if(!strcmp(f.symbol[i]->symbol,"__vector_19"))va=f.symbol[i]->addr; if(!strcmp(f.symbol[i]->symbol,"__vector_20"))vb=f.symbol[i]->addr;} static uint8_t ee[4096]; memset(ee,0xff,4096); ee[4095]=0; ee[4094]=0; ee[3935]=0; ee[3238]=0x7f; ee[4036]=0;
 if(getenv("EE")){FILE*e=fopen(getenv("EE"),"rb"); if(e){fread(ee,1,4096,e);fclose(e);}}
 avr_eeprom_desc_t d={ee,0,4096}; avr_ioctl(avr,AVR_IOCTL_EEPROM_SET,&d);
 for(long i=0;i<4;i++){avr_irq_register_notify(avr_io_getirq(avr,AVR_IOCTL_IOPORT_GETIRQ('C'),i),step_cb,(void*)i); avr_irq_register_notify(avr_io_getirq(avr,AVR_IOCTL_IOPORT_GETIRQ('L'),i==3?6:i),dir_cb,(void*)i);} 
{ struct{char p;int b;}L[6]={{'F',5},{'G',4},{'H',7},{'G',3},{'D',5},{'F',7}}; for(long i=0;i<6;i++)avr_irq_register_notify(avr_io_getirq(avr,AVR_IOCTL_IOPORT_GETIRQ(L[i].p),L[i].b),lcdpin,(void*)i); }
 uint32_t fl=0; avr_ioctl(avr,AVR_IOCTL_UART_GET_FLAGS('0'),&fl); fl=0; avr_ioctl(avr,AVR_IOCTL_UART_SET_FLAGS('0'),&fl);
 avr_irq_register_notify(avr_io_getirq(avr,AVR_IOCTL_UART_GETIRQ('0'),UART_IRQ_OUTPUT),tx_cb,0); rx=avr_io_getirq(avr,AVR_IOCTL_UART_GETIRQ('0'),UART_IRQ_INPUT);
 avr_irq_register_notify(avr_io_getirq(avr,AVR_IOCTL_UART_GETIRQ('0'),UART_IRQ_OUT_XOFF),flow_cb,(void*)1); avr_irq_register_notify(avr_io_getirq(avr,AVR_IOCTL_UART_GETIRQ('0'),UART_IRQ_OUT_XON),flow_cb,(void*)0);
 adc=avr_io_getirq(avr,AVR_IOCTL_ADC_GETIRQ,0); avr_irq_register_notify(adc+ADC_IRQ_OUT_TRIGGER,adc_cb,0);
 miso=avr_io_getirq(avr,AVR_IOCTL_SPI_GETIRQ(0),SPI_IRQ_INPUT); avr_irq_register_notify(avr_io_getirq(avr,AVR_IOCTL_SPI_GETIRQ(0),SPI_IRQ_OUTPUT),spi_cb,0);
 pin('E',4,1); pin('H',6,1); pin('J',2,1); pin('J',1,1); pin('K',2,1); pin('K',7,1); pin('K',6,1); pin('K',3,1); pin('B',4,1); pin('J',0,1);
 uint64_t excl[64]={0},maxd[64]={0},cnt[64]={0},maxe[64]={0}; int st[32]; uint64_t ent[32],own[32]; int sp=0; uint64_t t0=0; uint16_t spmin=0xffff; uint64_t lastc=0; int inflight=0; uint64_t main_c=0; uint64_t wstart=0; double peak=0; uint64_t wmain=0;
 while(avr->cycle<lim*16e6){ uint32_t pc=avr->pc; avr->data[0xC0]|=0x20;
  if(pc && pc<57*4 && pc%4==0){st[sp]=pc/4; ent[sp]=avr->cycle; own[sp]=0; cnt[pc/4]++; sp++;}
  int reti=avr->flash[pc]==0x18&&avr->flash[pc+1]==0x95; uint64_t c0=avr->cycle;
  int s=avr_run(avr); if(s==cpu_Done||s==cpu_Crashed){printf("cpu stop %d\n",s);break;}
  static uint8_t un; if(ua&&avr->data[ua]!=un){un=avr->data[ua];printf("%9.4f underrun %d nest:",avr->cycle/16e6,un);for(int i=0;i<sp;i++)printf(" %d(%lu us)",st[i],(avr->cycle-ent[i])/16);printf("\n");} uint64_t dc=avr->cycle-c0; if(prof&&t0&&sp&&st[sp-1]==prof)hist[pc/2]+=dc; if(sp&&(st[sp-1]==17)&&(pc==va||pc==vb)){st[sp-1]=pc==va?19:20;cnt[st[sp-1]]++;} if(sp){own[sp-1]+=dc; if(t0)excl[st[sp-1]]+=dc;} else if(t0){main_c+=dc; wmain+=dc;}
  if(t0){uint16_t S=avr->data[0x5d]|avr->data[0x5e]<<8; if(S<spmin&&S>0x200)spmin=S; if(avr->cycle-wstart>1600000){double l=1-(double)wmain/(avr->cycle-wstart); if(l>peak)peak=l; wmain=0; wstart=avr->cycle;}}
  if(reti&&sp){sp--; uint64_t dur=avr->cycle-ent[sp]; if(t0){if(dur>maxd[st[sp]])maxd[st[sp]]=dur; if(own[sp]>maxe[st[sp]])maxe[st[sp]]=own[sp];}}
  keys();
  if(ready==1&&avr->cycle>4*16000000ull){ready=2;pend_ok=1;t0=wstart=avr->cycle; char*p=getenv("POKE"); if(p)avr->data[strtol(p,0,16)&0xffff]=0;}
  {static int pd=0; static char*q; static int qi; if(!qi){qi=1;q=getenv("PANIC");}; if(q&&!pd&&avr->cycle>atof(q)*16e6){pd=1;pin('E',4,0);printf("%9.4f POWER FAIL\n",avr->cycle/16e6);}}
  if(crash_at&&avr->cycle>crash_t*16e6){pin('K',2,0); if(avr->cycle>(crash_t+.001)*16e6){pin('K',2,1);crash_at=0;}}
  if(ready==2&&avr->cycle>=next_tx){ if(!cur&&pend_ok&&li<nl){cur=lines[li++];pend_ok=0; if(verbose)printf("%9.4f > %s",avr->cycle/16e6,cur);} if(cur&&*cur){ if(!xoff){avr_raise_irq(rx,*cur++); next_tx=avr->cycle+1390;}} if(cur&&!*cur)cur=0;
   if(!haskeys&&!cur&&pend_ok&&li>=nl&&avr->cycle-quiet_since>16000000/2&&!done){done=1;break;} }
 }
 for(int i=0;i<400;i++){avr_run(avr); if(i%40==0)fprintf(stderr,"%x ",avr->pc);} {uint16_t S=avr->data[0x5d]|avr->data[0x5e]<<8; for(int i=1;i<40;i++)fprintf(stderr,"%02x",avr->data[S+i]);}
 for(int i=0;i<f.symbolcount;i++)if(!strcmp(f.symbol[i]->symbol,"count_position")){int32_t p[4];memcpy(p,avr->data+(f.symbol[i]->addr&0xffff),16);printf("count_position %d %d %d %d\n",p[0],p[1],p[2],p[3]);} if(getenv("EEOUT")){avr_eeprom_desc_t d={0,0,4096}; avr_ioctl(avr,AVR_IOCTL_EEPROM_GET,&d); FILE*e=fopen(getenv("EEOUT"),"wb"); fwrite(d.ee,1,4096,e); fclose(e);} fclose(trace); printf("end %.3f s, line %d/%d, done %d\n",avr->cycle/16e6,li,nl,done); double tot=avr->cycle-t0; printf("main %.1f%%  peak interrupt load in 100 ms %.1f%%  min SP 0x%x\n",100*main_c/tot,100*peak,spmin);
 for(int i=0;i<57;i++)if(cnt[i])printf("vec %2d n %8lu load %5.1f%% max total %6.1f us own %6.1f us\n",i,cnt[i],100*excl[i]/tot,maxd[i]/16.,maxe[i]/16.);
 if(prof){FILE*h=fopen("prof.txt","w"); for(int i=0;i<131072;i++)if(hist[i])fprintf(h,"%x %lu\n",i*2,hist[i]); fclose(h);} return 0;}
