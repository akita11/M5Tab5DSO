// 画面をPC上で描いてPNGに保存する
#include "../src/app.h"
#include "../src/sim.h"
#include <stdio.h>
#include <stdlib.h>
static uint16_t ring[RING_WORDS];
struct Fake:HwIf{ int e=0; bool d20[2]={false,true}; Settings sv; bool has=false; AcqCfg c;
  void setAnalog(int,int,uint8_t)override{} bool div20(int c)override{return d20[c];} int encoder()override{int r=e;e=0;return r;} void setCal(bool)override{} void setEdge(bool)override{} void setBright(int)override{}
  bool load(void*,size_t)override{return false;} void save(const void*,size_t)override{has=true;} bool demo()override{return true;} M5Canvas*lcd=nullptr;
  bool blitSprite(int x,int y,int w,int h,const uint16_t*s)override{ uint16_t*d=(uint16_t*)lcd->getBuffer(); for(int j=0;j<h;j++)for(int i=0;i<w;i++) d[(y+j)*1280+x+i]=s[j*w+i]; return true; }
  void acqChanged(const AcqCfg&k)override{c=k; simFill(ring,k);} };
int main(int ac,char**av){ const char*dir=ac>1?av[1]:".";
  static Acq acq; acq.begin(ring,malloc); static Fake hw; static M5Canvas lcd; lcd.setColorDepth(16); lcd.createSprite(1280,720); lcd.fillScreen(0x1083);
  hw.lcd=&lcd; static App app; app.begin(&lcd,&acq,&hw,malloc); uint32_t ms=1000; uint64_t wp=0; Touch t;
  auto run=[&](int n){ while(n--){ app.tick(ms,t); for(int i=0;i<200;i++){wp+=BLOCK_WORDS; acq.process(wp);} ms+=20; } };
  auto tap=[&](int x,int y){ t.n=1;t.x[0]=x;t.y[0]=y; run(1); t.n=0; run(2); };
  auto drag=[&](int x,int y,int X,int Y){ t.n=1; for(int i=0;i<=10;i++){t.x[0]=x+(X-x)*i/10;t.y[0]=y+(Y-y)*i/10;run(1);} t.n=0; run(2); };
  int bad=0; auto same=[&](const char*n){ app.tick(ms,t); static M5Canvas o; if(!o.getBuffer()){o.setColorDepth(16);o.createSprite(1280,720);} memcpy(o.getBuffer(),lcd.getBuffer(),1280*720*2); if(app.s.dmm) return; app.redrawAll(); app.tick(ms,t); int d=0; for(int y=60;y<572;y++) for(int x=36;x<1036;x++) d+=o.readPixel(x,y)!=lcd.readPixel(x,y); if(d){bad++;printf("NG 差分描画 %s: %d画素\n",n,d);} };
  int k=0; auto shot=[&](const char*n){ same(n); size_t l=0; void*p=lcd.createPng(&l,0,0,1280,720); char f[256]; snprintf(f,256,"%s/%02d_%s.png",dir,k++,n); FILE*o=fopen(f,"wb"); fwrite(p,1,l,o); fclose(o); free(p); printf("%s f=%.4g ti=%d vi=%d,%d pos=%.2f,%.2f lev=%.3f hpos=%.2f\n",f,0.,app.s.ti,app.s.vi[0],app.s.vi[1],app.s.pos[0],app.s.pos[1],app.s.level,app.s.hpos); };
  run(60); shot("start");
  tap(1120,95); run(120); shot("autoset");
  hw.e=-3; run(20); shot("knob_tdiv");
  drag(500,300,600,305); run(10); shot("drag_h"); app.press(I_HZERO);
  tap(3*133+60,670); hw.e=4; run(3); shot("trigger");
  tap(4*133+60,670); app.s.mch=2; app.s.mpage=1; run(20); shot("measure");
  tap(5*133+60,670); app.press(I_CMODE); run(20); shot("cursor"); app.press(I_CMODE); app.press(I_CMODE);
  tap(6*133+60,670); app.press(I_ACQ); app.adjust(I_AVG,3); run(40); shot("average"); app.adjust(I_AVG,-3); app.press(I_ACQ); app.press(I_ACQ);
  app.tab=T_TIME; app.press(I_VIEW); run(20); shot("xy"); app.press(I_VIEW); app.s.ti=9; app.press(I_ROLL); run(20); shot("fft"); app.press(I_VIEW); app.press(I_ROLL);
  app.s.ti=0; app.press(I_HZERO); run(20); shot("500ns"); app.s.ti=18; app.press(I_HZERO); run(150); shot("roll");
  app.s.ti=8; app.press(I_HZERO); app.tab=T_UTIL; run(5); app.press(I_ZERO); run(30); shot("zerocal_abort");
  app.press(I_HWCHK); run(80); shot("hwcheck"); run(300);
  app.s.trigMode=1; app.press(I_SINGLE); run(20); shot("single");
  app.press(I_DSODMM); run(200); shot("dmm"); printf("saved=%d 差分描画のNG=%d\n",hw.has,bad);
}
