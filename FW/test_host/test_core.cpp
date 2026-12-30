// 取り込みエンジンと測定の自動テスト(PCで実行)
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <vector>
#include <functional>
#include <chrono>
#include "../src/scope_math.h"
static uint16_t ring[RING_WORDS];
typedef std::function<double(double)> Sig;
static int fails=0;
#define CK(c,...) do{ bool ok_=(c); if(!ok_)fails++; printf("%s ",ok_?"ok  ":"NG  "); printf(__VA_ARGS__); puts(""); }while(0)
struct Bench{ Acq a; AcqCfg c; uint64_t wp=0; Sig s[2]; bool inv=false;
  Bench(){ a.begin(ring,malloc); for(auto&s:c.sc){s.lsb=2*FS_VOLT[1][0]/1024;s.zero=511.5f;} c.hyst=0.3f;}
  void block(){ for(uint32_t i=0;i<BLOCK_WORDS;i++,wp++){ int ch=c.chMask==3?(int)(wp&1):(c.chMask==2); double t=wp/(double)FS_HZ;
      double v=s[ch](t)/c.sc[ch].lsb+c.sc[ch].zero+(rand()%100-50)/200.; int k=(int)floor(v+.5); k=k<0?0:k>1023?1023:k;
      ring[wp%RING_WORDS]=(1023-k)<<DATA_SHIFT|(((ch^(inv?1:0)))?BIT_CHID:0);} a.process(wp);}
  const Frame* run(double sec){ uint64_t e=wp+(uint64_t)(sec*FS_HZ); while(wp<e){block(); if(auto f=a.takeFrame()) return f;} return nullptr;}
};
static float at0(const Frame&f,int ch){ float x=(0-f.t0[ch])/f.dt; int i=(int)floorf(x); float r=x-i; return ptVolt(f,ch,i)*(1-r)+ptVolt(f,ch,i+1)*r; }
int main(){
  auto sine=[](double A,double f,double o=0){return Sig([=](double t){return o+A*sin(2*M_PI*f*t);});};
  auto sq=[](double A,double f,double d){return Sig([=](double t){double p=t*f; p-=floor(p); return p<d?A:-A;});};
  // 各時間レンジ x 取り込みモードで、トリガ位置と周波数を確かめる
  float tds[]={500e-9,1e-6,5e-6,20e-6,50e-6,100e-6,1e-3,5e-3,20e-3};
  for(float td:tds) for(int md=0;md<3;md++) for(int mask:{3,1,2}){
    Bench b; b.c.tdiv=td; b.c.mode=(AcqMode)md; b.c.chMask=mask; b.c.trigCh=mask==2; b.c.level=2; b.c.trigMode=TRIG_NORMAL; double fr=0.31/td; if(fr>400e3)fr=400e3;
    b.s[0]=sine(8,fr,1); b.s[1]=sine(6,fr,-1); if(mask==3)b.inv=true,b.c.swapCh=true; if(td>=5e-3&&(md||mask!=3))continue;
    b.a.setCfg(b.c); b.run(20*td+0.005); const Frame*f=b.run(40*td+0.005);
    if(!f){CK(false,"td %g mode %d mask %d 波形なし",td,md,mask);continue;}
    int ch=b.c.trigCh; float e=at0(*f,ch); Meas m=measure(*f,ch,-5*td,5*td);
    float slope=8*2*M_PI*fr*f->dt; bool cover=f->t0[ch]<=-5*td && f->t0[ch]+(f->n-1)*f->dt>=5*td;
    bool fq=td*10*fr<2.2||fabs(m.freq/fr-1)<0.01;
    float amp=ch?12:16; bool ok=f->triggered&&fabsf(e-2)<slope*(md==1?1.2f:.6f)+.15f&&cover&&fq&&(td*10*fr<1.1||fabsf(m.vpp-amp)<0.5f);
    if(!ok||(md==0&&mask==3)) CK(ok,"td %g mode %d mask %d n=%d dt=%g V(0)=%.2f vpp=%.2f f=%g/%g",td,md,mask,f->n,f->dt,e,m.vpp,m.freq,fr);
    if(mask==3){ Meas m2=measure(*f,1,-5*td,5*td); if(td*10*fr>1.1&&fabsf(m2.vpp-12)>0.5) CK(false,"CH2 vpp %f",m2.vpp);
      // 2CHの時間ずれ: 同位相の正弦波なので 正規化した差が小さいこと
      float d=(at0(*f,0)-1)/8-(at0(*f,1)+1)/6; if(fabsf(d)>0.05+slope/8*(md==1?1:0.1)) CK(false,"td %g mode %d CH間のずれ %f",td,md,d);} }
  { Bench b; b.s[0]=sq(5,1e3,.25); b.s[1]=sine(1,1e3); b.c.tdiv=500e-6; b.c.slope=SLOPE_FALL; b.c.trigMode=TRIG_NORMAL; b.a.setCfg(b.c); auto f=b.run(.05); Meas m=measure(*f,0,-2.5e-3,2.5e-3);
    CK(fabsf(m.duty-25)<.5&&fabsf(m.freq-1000)<3&&fabsf(m.pwidth-250e-6)<3e-6&&fabsf(m.top-5)<.3&&fabsf(m.base+5)<.3,"矩形波 duty %.2f f %.1f +W %g top %.2f base %.2f rise %g",m.duty,m.freq,m.pwidth,m.top,m.base,m.rise);
    CK(ptVolt(*f,0,(int)((-20e-6-f->t0[0])/f->dt))>4&&ptVolt(*f,0,(int)((20e-6-f->t0[0])/f->dt))<-4,"立下りトリガ"); }
  { Bench b; b.s[0]=[](double t){double p=t*100;p-=floor(p);return 2*(p<.3?p/.3:p<.5?1:p<.8?1-(p-.5)/.3:0);}; b.s[1]=sine(1,1e3); b.c.tdiv=2e-3; b.c.trigMode=TRIG_NORMAL; b.c.level=1; b.a.setCfg(b.c); auto f=b.run(.2); Meas m=measure(*f,0,-10e-3,10e-3); CK(fabsf(m.rise-2.4e-3)<2e-4&&fabsf(m.fall-2.4e-3)<2e-4,"立上り %g 立下り %g",m.rise,m.fall);}
  { Bench b; b.s[0]=sine(1,1e3); b.s[1]=sine(1,1e3); b.c.level=5; b.c.trigMode=TRIG_NORMAL; b.a.setCfg(b.c); CK(!b.run(.2),"NORMAL: 条件に合わなければ更新しない"); b.c.trigMode=TRIG_AUTO; b.a.setCfg(b.c); auto f=b.run(.2); CK(f&&!f->triggered,"AUTO: 自動で更新する(間引き)"); b.c.tdiv=5e-6; b.a.setCfg(b.c); f=b.run(.2); CK(f&&!f->triggered,"AUTO: 自動で更新する(高速)"); }
  { Bench b; b.s[0]=sine(5,1e3); b.s[1]=sine(1,1e3); b.c.single=true; for(float td:{5e-6f,1e-3f}){ b.c.tdiv=td; b.a.setCfg(b.c); auto f=b.run(.1); bool one=f&&f->triggered; CK(one&&!b.run(.1),"SINGLE は1回で止まる td=%g",td);} }
  { Bench b; double T=0.0123457; b.s[0]=[&](double t){return (t>T&&t<T+300e-9)?5.:0.;}; b.s[1]=sine(1,1e3); b.c.tdiv=1e-3; b.c.mode=ACQ_PEAK; b.c.trigMode=TRIG_NORMAL; b.c.level=2; b.a.setCfg(b.c); auto f=b.run(.05); CK(f&&f->triggered&&measure(*f,0,-5e-3,5e-3).vmax>4,"PEAK: 300nsのパルスを1ms/divでとらえる"); }
  { Bench b; b.s[0]=sine(5,1e3); b.s[1]=sine(1,1e3); for(float h:{-4.f,4.f}) for(float td:{5e-6f,1e-3f}){ b.c.tdiv=td; b.c.hpos=h*td; b.c.trigMode=TRIG_NORMAL; b.a.setCfg(b.c); auto f=b.run(.1); CK(f&&f->t0[0]<=(h-5)*td&&f->t0[0]+(f->n-1)*f->dt>=(h+5)*td&&fabsf(at0(*f,0))<.3,"水平位置 %g div td=%g",h,td);} }
  { Bench b; b.s[0]=sine(5,3); b.s[1]=sine(1,1); b.c.roll=true; b.c.tdiv=.1; b.a.setCfg(b.c); const Frame*f=nullptr; for(int i=0;i<30;i++) if(auto g=b.run(.06)) f=g; float t=b.wp/(double)FS_HZ; CK(f&&f->roll&&fabsf(f->t0[0]+f->n*f->dt-.5f)<1e-3&&fabsf(ptVolt(*f,0,f->n-1)-5*sinf(2*M_PI*3*t))<.6,"ロール n=%d 右端 %.2fV 期待 %.2fV",f?f->n:0,f?ptVolt(*f,0,f->n-1):0,5*sinf(2*M_PI*3*t)); }
  { Bench b; b.s[0]=sine(3,12345,1.5); b.s[1]=sine(.0,50,-7); b.c.dmm=true; b.a.setCfg(b.c); DmmOut o; for(int i=0;i<400;i++){b.block(); b.a.takeDmm(o);} for(int i=0;i<1100;i++) b.block(); while(!b.a.takeDmm(o)) b.block(); while(!b.a.takeDmm(o)) b.block();
    CK(fabsf(o.ch[0].dc-1.5)<.02&&fabsf(o.ch[0].acrms-3/sqrtf(2))<.02&&fabsf(o.ch[0].freq-12345)<2&&fabsf(o.ch[1].dc+7)<.03&&o.ch[1].freq==0,"DMM dc %.3f ac %.4f f %.2f / %.3f ac %.4f",o.ch[0].dc,o.ch[0].acrms,o.ch[0].freq,o.ch[1].dc,o.ch[1].acrms); }
  { Bench b; b.s[0]=sine(5,2e3); b.s[1]=sine(1,1e3); b.c.tdiv=1e-3; b.c.mode=ACQ_HIRES; b.a.setCfg(b.c); auto f=b.run(.1); static float db[4096],w[16384]; int n=spectrum(*f,0,db,4096,w); int k=1; for(int i=1;i<n/2;i++) if(db[i]>db[k])k=i; float hz=k/(n*f->dt); CK(fabsf(hz-2000)<150&&fabsf(db[k]-20*log10f(5/sqrtf(2)))<1.6,"FFT n=%d ピーク %.0fHz %.2fdBV",n,hz,db[k]); }
  { Bench b; b.s[0]=sine(5,2e6); b.s[1]=sine(1,1e3); b.c.tdiv=500e-9; b.c.trigMode=TRIG_NORMAL; b.a.setCfg(b.c); auto f=b.run(.1); static float lo[PLOT_W],hi[PLOT_W]; curveColumns(*f,0,-2.5e-6,5e-9,true,lo,hi); float e=0; for(int x=0;x<PLOT_W;x++) e=fmaxf(e,fabsf((lo[x]+hi[x])/2-5*sinf(2*M_PI*2e6*(-2.5e-6+(x+.5)*5e-9)))); CK(e<.6,"sinc補間 2MHz 最大誤差 %.2fV/5V",e); }
  for(float td:{5e-6f,20e-6f,100e-6f,1e-3f}) for(int md:{0,1,2}) for(int sl:{0,1,2}){ Bench b; b.s[0]=sine(5,4*FS_HZ/(double)RING_WORDS); b.s[1]=sine(1,4*FS_HZ/(double)RING_WORDS); b.c.tdiv=td; b.c.mode=(AcqMode)md; b.c.slope=(TrigSlope)sl; for(uint32_t i=0;i<RING_BLOCKS;i++) b.block(); b.wp=0; b.a.setCfg(b.c); int n=0,tr=0; for(int i=0;i<1000;i++){ b.wp+=20000+rand()%20001; b.wp&=~1ull; b.a.process(b.wp); if(auto f=b.a.takeFrame()){n++;tr+=f->triggered;} } if(tr<n*9/10||n<50) CK(false,"大きな塊: td %g mode %d slope %d 波形%d トリガ%d",td,md,sl,n,tr); if(md==1&&sl==0) printf("     塊 td %g: 波形%d トリガ%d overrun %u\n",td,n,tr,b.a.stat.overrun); }
  { Bench b; b.c.mode=ACQ_HIRES; const double v0=(581-511.5)*b.c.sc[0].lsb,v1=(349-511.5)*b.c.sc[1].lsb; b.s[0]=[=](double){return v0;}; b.s[1]=[=](double){return v1;}; b.a.setCfg(b.c); auto f=b.run(.2); Meas m=measure(*f,0,-5e-3,5e-3),m2=measure(*f,1,-5e-3,5e-3); CK(fabs(m.mean-v0)<.003&&fabs(m2.mean-v1)<.003,"HI-RES 直流 %.4f %.4f",m.mean,m2.mean); }
  { Bench b; for(auto&s:b.s)s=sine(5,1e3); for(int m=0;m<4;m++){ b.c.tdiv=1e-3; b.c.dmm=m==3; b.c.mode=(AcqMode)(m%3); b.a.setCfg(b.c); b.block(); uint64_t w0=b.wp; auto t=std::chrono::steady_clock::now(); for(int i=0;i<20000;i++){w0+=BLOCK_WORDS; b.a.process(w0); b.a.takeFrame();} double s=std::chrono::duration<double>(std::chrono::steady_clock::now()-t).count(); printf("     PCでの速度 mode%d: %.0f Msps\n",m,20000.*BLOCK_WORDS/s/1e6);} }
  printf("NG=%d\n",fails); return fails;
}
