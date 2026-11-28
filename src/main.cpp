#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#ifdef CYD_LGFX
#include "cyd_lgfx.h"
#else
#include <TFT_eSPI.h>
#endif
#include "net_radio.h"
#include <XPT2046_Touchscreen.h>
#include <EEPROM.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <driver/i2s.h>
#include <driver/adc.h>
#include <esp_heap_caps.h>
#include <esp32-hal-spi.h>
// Dynamic TFT_eSPI write clock, also visible to the library via the forced include.
extern "C" { uint32_t cydLcdSpiHz=10000000u; }
static constexpr uint32_t lcdSpiSteps[]={10000000u,13333333u,16000000u,20000000u,26666666u,40000000u};
static constexpr int LCD_SPI_COUNT=sizeof(lcdSpiSteps)/sizeof(lcdSpiSteps[0]);
static int lcdSpiIndex=0;
static uint32_t lcdSpiActualHz=10000000u;
static bool spiSliderHeld=false;
// Restore the native-landscape LCD geometry used by V7.
#ifdef CYD_LGFX
CydDisplay lcd;
#else
TFT_eSPI lcd(320,240);
#endif
static bool netScreen=false,netExit=false,netRedraw=false;
SPIClass touchBus(VSPI); XPT2046_Touchscreen touch(33); 
uint16_t r[16]={}; int freq=958,vol=12; bool muted=false,online=false,dirty=true; char ps[9]="        "; uint8_t mask=0;
constexpr int MAX_STATIONS=24, VISIBLE=5;
struct Station { uint16_t frequency; char name[9]; };
Station stations[MAX_STATIONS]{}; uint8_t stationCount=0; int selected=-1, listTop=0;
char rt[65]; uint16_t rtMask=0; int rtAB=-1,rtMode=-1; uint16_t rdsPI=0;
uint32_t rdsReadyPolls=0,rdsAccepted=0,rdsRejected=0,lastRdsAt=0;
static bool rdsVerbose=true;
// Si4703 SYSCONFIG1 BLNDADJ[7:6]: 2 = stereo blend 19..37 dBuV.
static uint8_t stereoBlend=2;
static const uint8_t stereoThresholds[4]={31,37,19,25};
static bool rdsResetPending=false,rdsResetTried=false;
static uint32_t rdsResetAt=0,rdsSince=0;
static uint32_t rdsPollCount=0,rdsPollLast=0,rdsPollMaxGap=0,rdsSyncCount=0,rdsFullAt=0;
static uint16_t rdsRaw[4]={};
static uint8_t rdsLastErrors=0;
static bool rdsPollSeen=false;
static uint8_t rdsPTY=0;static bool rdsTP=false,rdsTA=false;
static uint32_t rdsGroups0=0,rdsGroups2=0,rdsTextComplete=0,rdsGapOver40=0;
String radioText=""; uint32_t tick=0,deadline=0; int phase=0; bool held=false;
constexpr int SDA_PIN=19,SCL_PIN=18,RST_PIN=23;
bool rd(){uint16_t tmp[16];if(Wire.requestFrom(0x10,32)!=32)return false;for(int i=0;i<16;i++){uint8_t h=Wire.read(),l=Wire.read();tmp[(i+10)&15]=(h<<8)|l;}if(tmp[0]!=0x1242)return false;memcpy(r,tmp,sizeof r);return true;}
// The Si4703 sequential read starts at 0Ah; 12 bytes capture one complete RDS group.
bool rdStatus(){
  uint16_t t[6];if(Wire.requestFrom(0x10,12)!=12)return false;
  for(int i=0;i<6;i++){uint8_t h=Wire.read(),l=Wire.read();t[i]=(uint16_t(h)<<8)|l;}
  memcpy(r+10,t,sizeof t);return true;
}
void setRdsRegisters(){
  r[4]=(r[4]&~0x84C0u)|0x1800u|(uint16_t(stereoBlend)<<6); // RDS, 50us, AGC, blend
  r[2]=(r[2]&~0x2800u)|(rdsVerbose?0x0800u:0u); // MONO=0 (automatic stereo), RDSM
}
bool wr(){Wire.beginTransmission(0x10);for(int i=2;i<=7;i++){Wire.write(r[i]>>8);Wire.write(r[i]&255);}return Wire.endTransmission()==0;}
void saveConfig();
void queueConfigSave();
void clearRdsText(){memset(ps,' ',8);ps[8]=0;mask=0;memset(rt,' ',64);rt[64]=0;rtMask=0;rtAB=-1;rtMode=-1;rdsPI=0;radioText="";}
void clearRds(){rdsSince=millis();rdsResetTried=false;clearRdsText();rdsReadyPolls=rdsAccepted=rdsRejected=lastRdsAt=0;
  rdsPollCount=rdsPollLast=rdsPollMaxGap=rdsSyncCount=0;rdsPollSeen=false;rdsLastErrors=0;memset(rdsRaw,0,sizeof rdsRaw);rdsPTY=0;rdsTP=rdsTA=false;rdsGroups0=rdsGroups2=rdsTextComplete=rdsGapOver40=0;
}
void rdsDiagnostics(){
  Serial.printf("RDS mode=%s enabled=%u polls=%lu maxGap=%lu ms syncPolls=%lu ready=%lu accepted=%lu rejected=%lu PI=%04X BLER=%u/%u/%u/%u RAW=%04X %04X %04X %04X PS='%s' RT='%s'\n",
    rdsVerbose?"VERBOSE":"STANDARD",(r[4]>>12)&1,(unsigned long)rdsPollCount,(unsigned long)rdsPollMaxGap,(unsigned long)rdsSyncCount,(unsigned long)rdsReadyPolls,(unsigned long)rdsAccepted,(unsigned long)rdsRejected,rdsPI,(rdsLastErrors>>6)&3,(rdsLastErrors>>4)&3,(rdsLastErrors>>2)&3,rdsLastErrors&3,rdsRaw[0],rdsRaw[1],rdsRaw[2],rdsRaw[3],ps,radioText.c_str());
  Serial.printf("RDS registers: DEVICE=%04X CHIP=%04X POWER=%04X SYSCONFIG1=%04X STATUS=%04X READCHAN=%04X stereo=%u RSSI=%u reset=%u\n",r[0],r[1],r[2],r[4],r[10],r[11],(r[10]>>8)&1,r[10]&255,rdsResetPending);
  Serial.printf("FM STEREO: ST=%u MONO_FORCE=%u BLNDADJ=%u threshold=%u dBuV RSSI=%u AGC=%u\n",(r[10]>>8)&1,(r[2]>>13)&1,(r[4]>>6)&3,stereoThresholds[(r[4]>>6)&3],r[10]&255,(r[4]&0x0400)?0:1);
  Serial.printf("RDS IEC groups0=%lu groups2=%lu textChanges=%lu gapsOver40ms=%lu PTY=%u TP=%u TA=%u PSmask=%X RTmask=%04X\n",(unsigned long)rdsGroups0,(unsigned long)rdsGroups2,(unsigned long)rdsTextComplete,(unsigned long)rdsGapOver40,rdsPTY,rdsTP,rdsTA,mask,rtMask);
}
char safeRds(uint8_t c){return c==13?'\r':(c>=32&&c<=126?char(c):' ');}
void processRds(){
  uint32_t now=millis();if(rdsPollSeen){uint32_t gap=now-rdsPollLast;if(gap>rdsPollMaxGap)rdsPollMaxGap=gap;if(gap>40)++rdsGapOver40;}
  rdsPollSeen=true;rdsPollLast=now;++rdsPollCount;if(r[10]&0x0800)++rdsSyncCount;
  if(!(r[10]&0x8000))return;
  ++rdsReadyPolls;memcpy(rdsRaw,r+12,sizeof rdsRaw);
  uint8_t a=rdsVerbose?((r[10]>>9)&3):0,b=rdsVerbose?((r[11]>>14)&3):0,c=rdsVerbose?((r[11]>>12)&3):0,d=rdsVerbose?((r[11]>>10)&3):0;
  rdsLastErrors=(a<<6)|(b<<4)|(c<<2)|d;
  // Standard mode has no RDSS/BLER indication. RDSR is the data-ready test in both modes.
  if(a==3||b>=2||r[12]==0){++rdsRejected;return;}
  ++rdsAccepted;lastRdsAt=now;
  if(rdsPI && rdsPI!=r[12])clearRdsText();rdsPI=r[12];
  int type=(r[13]>>12)&15, ver=(r[13]>>11)&1;
  rdsTP=(r[13]&0x0400)!=0;rdsPTY=(r[13]>>5)&31;
  if(type==0){++rdsGroups0;rdsTA=(r[13]&0x0010)!=0;}if(type==2)++rdsGroups2;
  bool goodC=c<3,goodD=d<3;
  if(type==0&&goodD){int i=(r[13]&3)*2;ps[i]=safeRds(r[15]>>8);ps[i+1]=safeRds(r[15]);if(ps[i]=='\r')ps[i]=' ';if(ps[i+1]=='\r')ps[i+1]=' ';mask|=1<<(i/2);
    if(mask==15){for(int j=0;j<stationCount;j++)if(stations[j].frequency==freq&&!stations[j].name[0]){memcpy(stations[j].name,ps,9);queueConfigSave();break;}}
  }
  if(type!=2||!goodD||(!ver&&!goodC))return;
  int ab=(r[13]>>4)&1,seg=r[13]&15,n=ver?2:4;
  if(ab!=rtAB||ver!=rtMode){memset(rt,' ',64);rt[64]=0;rtMask=0;rtAB=ab;rtMode=ver;radioText="";}
  int i=seg*n;if(!ver){rt[i++]=safeRds(r[14]>>8);rt[i++]=safeRds(r[14]);}rt[i++]=safeRds(r[15]>>8);rt[i]=safeRds(r[15]);rtMask|=1u<<seg;
  char line[65];int len=0;bool done=false;for(int j=0;j<16&&!done&&(rtMask&(1u<<j));j++){for(int k=0;k<n;k++){char c=rt[j*n+k];if(c=='\r'){done=true;break;}line[len++]=c;}}line[len]=0;
  // Publish a complete RadioText only: contiguous segments through CR or all 16 segments.
  // Prevent partial messages and stale fragments after a RadioText A/B change.
  if(done||rtMask==0xffffu){String v=line;v.trim();if(v!=radioText){radioText=v;++rdsTextComplete;}}
}
// Nonblocking tune/seek. Avoid frequent SDIO activity during oscillator settling.
uint8_t SEEK_RSSI=12, SEEK_SNR=2;
bool weakSeek=false, rfQuiet=false;
// Analyzer modes: 0 radio, 1 audio FFT, 2 RF sweep.
int analyzerMode=0; bool sweepActive=false,sweepRestore=false; int sweepOriginal=958; bool sweepPicked=false;
// Lightweight profiling: microseconds, reset each reporting interval.
struct Timing {
  uint32_t n=0, hi=0; uint64_t sum=0;
  void add(uint32_t us){++n;sum+=us;if(us>hi)hi=us;}
  float avg() const {return n?float(sum)/n/1000.0f:0.0f;}
  float maxMs() const {return hi/1000.0f;}
};
struct Perf {
  Timing loop,adc,fft,bars,wf,rfTune,rfClear,rfChannel,rfRead,rfBars,rfWf,frameGap,wfFrame,wfGap;
  uint32_t frames=0,blocks=0,replaced=0,rejectedWindows=0,pausedDrop=0,adcSamples=0,low=0,high=0,wfRows=0,wfDone=0,wfScrollPx=0,rfGood=0,rfBad=0,rfZero=0,late=0;
};
static Perf perf;
static bool perfEnabled=true;
static uint32_t perfAt=0,perfLoopAt=0,perfFrameAt=0,perfTuneAt=0,perfStcAt=0;
static bool perfLoopSeen=false,perfFrameSeen=false,wfFrameSeen=false;
static uint32_t wfFrameAt=0;
void resetPerf(){perf=Perf{};perfAt=millis();perfLoopSeen=false;perfFrameSeen=false;wfFrameSeen=false;}
uint32_t nextRead=0,noticeUntil=0; int requestedFreq=958,originFreq=958;
int seekStopFreq=0; // pending destination after cancellation, retained through recovery
bool seeking=false,seekCancelled=false,opFailed=false,restorePending=false,volumePending=false;
String radioNotice="";
void notice(const char *s){radioNotice=s;noticeUntil=millis()+5000;dirty=true;Serial.println(s);}
void startTune(int f){
  if(!online||phase)return; requestedFreq=constrain(f,875,1080);if(rdsResetPending){rdsResetPending=false;setRdsRegisters();}if(!sweepActive)clearRds();
  seeking=false;seekCancelled=false;opFailed=false;r[2]&=~0x0100;r[3]=0x8000|(requestedFreq-875);
  if(wr()){phase=1;nextRead=millis()+(sweepActive?10:160);deadline=millis()+3000;if(sweepActive)perfTuneAt=micros();}
  else {online=false;notice("I2C write error");}dirty=true;
}
void cancelSeek(int destination=0){
  if(!online||!seeking||!phase)return;
  if(destination)seekStopFreq=constrain(destination,875,1080);
  else if(!seekCancelled)seekStopFreq=originFreq;
  if(seekCancelled)return; // latest playlist selection wins while waiting for STC
  seekCancelled=true;opFailed=true;restorePending=false;
  // Clear SEEK in hardware, then wait for STC to clear before restoring.
  r[2]&=~0x0100;r[3]&=~0x8000;
  if(!wr()){online=false;phase=0;notice("SEEK stop I2C error");return;}
  phase=2;nextRead=millis()+10;deadline=millis()+2000;
  notice("STOPPING SEEK");
}
void seek(bool up){
  if(seeking&&phase){cancelSeek();return;}
  if(!online||phase){Serial.println("SEEK ignored: radio busy or offline");return;}
  if(rdsResetPending){rdsResetPending=false;setRdsRegisters();}
  clearRds();radioNotice="";originFreq=freq;seeking=true;seekCancelled=false;opFailed=false;restorePending=false;
  r[3]&=~0x8000;r[5]=(r[5]&0x00ff)|(uint16_t(SEEK_RSSI)<<8);
  r[6]=(r[6]&0xfe00)|(uint16_t(SEEK_SNR)<<4);
  r[2]=(r[2]&~0x0700)|0x0100|(up?0x0200:0);
  if(wr()){phase=1;nextRead=millis()+1200;deadline=millis()+25000;
    Serial.printf("SEEK %s from %d.%d MHz, RSSI threshold=%u, SNR=%u\n",up?"UP":"DOWN",freq/10,freq%10,SEEK_RSSI,SEEK_SNR);}
  else {online=false;seeking=false;notice("I2C write error");}dirty=true;
}
void volume(){
  if(!online)return;if(phase){volumePending=true;dirty=true;return;}
  r[5]=(r[5]&0xfff0)|vol;if(muted||sweepActive||sweepRestore||netScreen)r[2]&=~0x4000;else r[2]|=0x4000;
  if(!wr())online=false;volumePending=false;dirty=true;
}
// Explicit decoder restart, without changing frequency or audio volume.
void restartRds(){
  if(!online||phase||sweepActive||sweepRestore||rdsResetPending)return;
  rdsResetTried=true;r[4]&=~0x1000u;
  if(!wr()){online=false;return;}
  rdsResetPending=true;rdsResetAt=millis()+150;
  Serial.println("RDS: decoder restart (RDS enable OFF, then ON)");
}
void radioPoll(){
  if(!online)return;if(sweepActive&&!phase)return;uint32_t now=millis();if(int32_t(now-nextRead)<0)return;
  nextRead=now+(phase==1?(seeking?200:(sweepActive?4:80)):(phase==2?(sweepActive?4:25):20));
  if(rdsResetPending&&!phase&&!sweepActive&&!sweepRestore&&int32_t(now-rdsResetAt)>=0){
    setRdsRegisters();if(!wr()){online=false;return;}rdsResetPending=false;rdsSince=now;rdsResetTried=true;
  }
  // Full 32-byte sequential read, as in the SparkFun Si4703 example.
  bool ok=rd();
  if(!ok||!(r[2]&1)||((r[1]>>6)&15)!=9){online=false;phase=0;notice("Radio lost power/I2C - recovering");return;}
  if(phase==1){
    bool complete=r[10]&0x4000,expired=int32_t(now-deadline)>=0;
    if(seeking){freq=constrain(875+(r[11]&1023),875,1080);}
    if(complete||expired){
      opFailed=!complete||(seeking&&(r[10]&0x2000));
      if(sweepActive){perfStcAt=micros();if(complete)perf.rfTune.add(perfStcAt-perfTuneAt);}
      if(!sweepActive)Serial.printf("%s result: STC=%d SFBL=%d RSSI=%u CH=%u\n",seeking?"SEEK":"TUNE",complete,(r[10]&0x2000)!=0,r[10]&255,r[11]&1023);
      r[2]&=~0x0100;r[3]&=~0x8000;
      if(!wr()){online=false;phase=0;notice("I2C write error");return;}
      phase=2;nextRead=now+(sweepActive?4:50);deadline=now+2000;
    }
  }else if(phase==2){
    if(!(r[10]&0x4000)){
      if(sweepActive)perf.rfClear.add(micros()-perfStcAt);
      bool wasSeek=seeking;phase=0;seeking=false;
      if(wasSeek&&seekCancelled){
        seekCancelled=false;restorePending=false;notice("SEEK STOPPED");startTune(seekStopFreq?seekStopFreq:originFreq);return;
      }
      if(!opFailed)freq=constrain(875+(r[11]&1023),875,1080);
      if(wasSeek&&opFailed){
        restorePending=true;notice("NO STATION FOUND");startTune(originFreq);return;
      }
      if(opFailed){notice("TUNE TIMEOUT");if(!sweepActive&&!sweepRestore)online=false;}
      else if(wasSeek)notice("STATION FOUND");
      else if(restorePending){restorePending=false;notice("NO STATION FOUND");}
      if(!opFailed&&!wasSeek&&freq==seekStopFreq)seekStopFreq=0;
      if(volumePending)volume();if(!opFailed&&!sweepActive&&!sweepRestore)queueConfigSave();
    }else if(int32_t(now-deadline)>=0){online=false;phase=0;notice("STC timeout - restart radio");}
  }else if(!sweepActive&&!sweepRestore&&!rdsResetPending){
    processRds();
    if(!rdsReadyPolls&&!rdsResetTried&&uint32_t(now-rdsSince)>12000)restartRds();
  }
  dirty=true;
}

// Service RDS before/after long synchronous LCD or FFT work. Early poll is allowed
// only when a pending 20 ms poll would otherwise fall inside the work interval.
void serviceRdsBeforeWork(uint32_t durationMs){
  if(!online||phase||sweepActive||sweepRestore)return;
  uint32_t now=millis();if(int32_t(nextRead-now)<=int32_t(durationMs)){nextRead=now;radioPoll();}
}
// Static UI with individually refreshed fields; no whole-screen repaint in normal operation.
constexpr uint16_t BG=TFT_BLACK, PANEL=0x2148;
constexpr int BOOT_ROTATION=0; // 180 degrees relative to V12/V13; UART r toggles 0/2
int rotation=BOOT_ROTATION;
static bool lcdScanValid=false,lcdSyncEnabled=false;
static uint32_t lcdSyncWaitAt=0,lcdScanLastAt=0,lcdSyncHits=0,lcdSyncMiss=0;
static int lcdScanPrevious=-1;
static uint16_t lcdScanMin=0,lcdScanMax=0;
static uint8_t lcdMadctl=0,lcdId[3]={},lcdId4[3]={};
// Call only outside all TFT_eSPI write transactions. The existing HSPI instance is reused.
void lcdRawRead(uint8_t cmd,uint8_t *out,size_t n){
#ifdef CYD_LGFX
  // Avoid mixing Arduino SPI transactions with the LovyanGFX-owned bus.
  memset(out,0,n);
#else
  SPIClass &bus=TFT_eSPI::getSPIinstance();
  bus.beginTransaction(SPISettings(1000000,MSBFIRST,SPI_MODE0));
  digitalWrite(TFT_CS,LOW);digitalWrite(TFT_DC,LOW);bus.transfer(cmd);
  digitalWrite(TFT_DC,HIGH);delayMicroseconds(4);bus.transfer(0); // datasheet dummy byte
  for(size_t i=0;i<n;i++)out[i]=bus.transfer(0);
  digitalWrite(TFT_CS,HIGH);bus.endTransaction();
#endif
}
int lcdScanline(){
#ifdef CYD_LGFX
  return lcd.getScanLine();
#else
  uint8_t v[2];lcdRawRead(0x45,v,2);if(v[0]&0xFC)return -1;int line=(v[0]<<8)|v[1];return line<=420?line:-1;
#endif
}
void resetLcdSyncWait(){lcdSyncWaitAt=0;lcdScanLastAt=0;lcdScanPrevious=-1;}
void lcdSyncReport(){Serial.printf("LCD SYNC scanRead=%s enabled=%u range=%u..%u MADCTL=%02X ID=%02X%02X%02X ID4=%02X%02X%02X hits=%lu misses=%lu\n",lcdScanValid?"PASS":"FAIL",lcdSyncEnabled,lcdScanMin,lcdScanMax,lcdMadctl,lcdId[0],lcdId[1],lcdId[2],lcdId4[0],lcdId4[1],lcdId4[2],(unsigned long)lcdSyncHits,(unsigned long)lcdSyncMiss);}
void probeLcdScan(){
#ifndef CYD_LGFX
  lcdRawRead(0x0B,&lcdMadctl,1);lcdRawRead(0x04,lcdId,3);lcdRawRead(0xD3,lcdId4,3);
#else
  Serial.println("LGFX: V59 MADCTL target 0x48 (rot 0) / 0x88 (rot 2); scanline via panel API");
#endif
  int lo=1024,hi=-1,prev=-1,changes=0,wraps=0,bad=0;
  for(int i=0;i<40;i++){int line=lcdScanline();if(line<0){++bad;prev=-1;}else{lo=min(lo,line);hi=max(hi,line);if(prev>=0&&line!=prev){++changes;if(prev-line>100)++wraps;}prev=line;}delay(1);}
  lcdScanValid=bad==0&&changes>=12&&wraps>=1&&hi-lo>=140;
  lcdScanMin=hi>=0?lo:0;lcdScanMax=hi>=0?hi:0;resetLcdSyncWait();
  lcdSyncEnabled=lcdScanValid;lcdSyncHits=lcdSyncMiss=0;lcdSyncReport();
}
// Synchronize to observed frame start. A bounded nonblocking wait prevents deadlock.
// Without valid scanline readback the original single-window transfer is retained.
bool lcdSyncGate(){
  if(!lcdSyncEnabled)return true;
  uint32_t now=micros();if(!lcdSyncWaitAt)lcdSyncWaitAt=now?now:1;
  if(uint32_t(now-lcdSyncWaitAt)>=22000u){++lcdSyncMiss;resetLcdSyncWait();return true;}
  if(lcdScanLastAt&&uint32_t(now-lcdScanLastAt)<250u)return false;lcdScanLastAt=now;
  int line=lcdScanline();
  if(line<0){++lcdSyncMiss;lcdSyncEnabled=false;resetLcdSyncWait();return true;}
  bool edge=line<=8||(lcdScanPrevious>=0&&lcdScanPrevious-line>100);
  lcdScanPrevious=line;if(!edge)return false;++lcdSyncHits;resetLcdSyncWait();return true;
}
void applyDisplay(){
  lcd.init();
#ifdef CYD_LGFX
  lcd.setColorDepth(16);lcd.initDMA();
#endif
  lcd.setRotation(rotation);lcd.setTextPadding(0);probeLcdScan();
  Serial.printf("LCD mode=%d width=%d height=%d\n",rotation,lcd.width(),lcd.height());
}
struct Cal { float ax,bx,cx,ay,by,cy; } cal{};
struct Config {
  uint32_t magic;
  int32_t freq, vol, rotation;
  uint8_t stationCount;
  Station stations[MAX_STATIONS];
  uint8_t muted, calibrated;
  uint8_t reserved[2];
  Cal cal;
  uint32_t checksum;
};
constexpr uint32_t CONFIG_MAGIC=0x464D3C01;
constexpr size_t EEPROM_SIZE=1024;
static_assert(sizeof(Config)<=EEPROM_SIZE,"EEPROM config too large");
bool eepromOK=false,calValid=false,settings=false,returnToSettings=false;
Config saved{};
constexpr uint32_t CONFIG_SAVE_DELAY=2000;
static bool configSavePending=false;
static uint32_t configChangedAt=0;
void queueConfigSave(){if(eepromOK&&!sweepActive&&!sweepRestore){configSavePending=true;configChangedAt=millis();}}
constexpr int BAT_PIN=34, USB_PIN=22;
// Battery-equipped CYD: onboard 1:1 divider on GPIO34. Standard CYD: LDR instead.
static bool powerSense=true,usbSense=false; // USB input requires separate verified wiring
static int batteryMv=-1;static bool usbPresent=false;
static uint32_t powerAt=0;static int powerDrawMv=-999;static int powerDrawUSB=-1;
static bool powerDrawEnabled=false;
// Approximate five-segment state indicator for a single Li-ion cell.
int batterySegments(int mv){return mv<0?0:constrain(((mv-3000)*5+1199)/1200,0,5);}
void drawPower(bool force=false){
  if(!force&&powerDrawMv==batteryMv&&powerDrawUSB==(usbSense?int(usbPresent):-1)&&powerDrawEnabled==powerSense)return;
  powerDrawMv=batteryMv;powerDrawUSB=usbSense?int(usbPresent):-1;powerDrawEnabled=powerSense;
  lcd.fillRect(237,0,83,26,BG);
  lcd.drawRect(240,1,74,17,TFT_WHITE);lcd.fillRect(314,6,4,7,TFT_WHITE);
  bool valid=powerSense&&batteryMv>=0;int n=valid?batterySegments(batteryMv):0;
  uint16_t color=batteryMv<3400?TFT_RED:batteryMv<3650?TFT_YELLOW:TFT_GREEN;
  // Voltage is inside the battery outline, above its five separate segments.
  for(int i=0;i<5;i++)lcd.fillRect(243+i*14,12,12,4,i<n?color:PANEL);
  char b[16];if(valid)snprintf(b,sizeof b,"%.2fV",batteryMv/1000.0f);else snprintf(b,sizeof b,"--.--V");
  lcd.setTextPadding(0);lcd.setTextColor(TFT_WHITE,BG);lcd.drawCentreString(b,277,3,1);
  lcd.setTextColor(usbSense&&usbPresent?TFT_GREEN:TFT_LIGHTGREY,BG);
  lcd.drawString("V64",240,18,1);
  lcd.drawRightString(!usbSense?"USB N/A":usbPresent?"USB ON":"USB OFF",318,18,1);
}

uint32_t checksum(const Config &c){
  const uint8_t *p=reinterpret_cast<const uint8_t*>(&c);
  uint32_t h=2166136261u;
  for(size_t i=0;i<offsetof(Config,checksum);++i)h=(h^p[i])*16777619u;
  return h;
}
bool validCal(const Cal &c){
  return isfinite(c.ax)&&isfinite(c.bx)&&isfinite(c.cx)&&isfinite(c.ay)&&isfinite(c.by)&&isfinite(c.cy)
    && fabsf(c.ax*c.by-c.bx*c.ay)>0.00001f;
}
void loadConfig(){
  eepromOK=EEPROM.begin(EEPROM_SIZE);
  if(!eepromOK){Serial.println("EEPROM INIT ERROR");return;}
  EEPROM.get(0,saved);
  if(saved.magic!=CONFIG_MAGIC||saved.checksum!=checksum(saved)){
    // Discard ALL prior radio settings, including the previous orientation.
    rotation=BOOT_ROTATION;
    for(size_t i=0;i<EEPROM_SIZE;i++)EEPROM.write(i,0xff);
    EEPROM.commit();memset(&saved,0,sizeof saved);
    Serial.println("EEPROM: V64 reset, old settings discarded");saveConfig();return;
  }
  powerSense=(saved.reserved[1]&0xF0)==0xA0 ? saved.reserved[0]==1 : true;
  usbSense=(saved.reserved[1]&0xF0)==0xA0 && (saved.reserved[1]&1);
  freq=constrain(int(saved.freq),875,1080);vol=constrain(int(saved.vol),0,15);
  stationCount=min(int(saved.stationCount),MAX_STATIONS);
  for(int i=0;i<stationCount;i++){stations[i]=saved.stations[i];stations[i].frequency=constrain(int(stations[i].frequency),875,1080);stations[i].name[8]=0;}
  rotation=BOOT_ROTATION;muted=saved.muted!=0;
  calValid=saved.calibrated==1&&validCal(saved.cal);
#ifdef CYD_LGFX
  // V61 calibration could have been taken against a mirrored LCD.
  // Keep station list and radio settings; recalibrate touch once in V62.
  if((saved.reserved[1]&0x06)!=0x04){
    calValid=false;Serial.println("TOUCH: V62 orientation changed, calibrate 5 points");
  }
#else
  if((saved.reserved[1]&0x06)==0x04)calValid=false;
#endif
  if(calValid){
    cal=saved.cal;
    if(saved.rotation== (BOOT_ROTATION^2)){
      cal.ax=-cal.ax;cal.bx=-cal.bx;cal.cx=319-cal.cx;
      cal.ay=-cal.ay;cal.by=-cal.by;cal.cy=239-cal.cy;
    }else if(saved.rotation!=BOOT_ROTATION){calValid=false;}
  }
  if(saved.rotation!=BOOT_ROTATION)saveConfig();
  Serial.println("EEPROM: settings loaded");
}
void saveConfig(){
  if(!eepromOK||sweepActive||sweepRestore)return;
  Config c{};c.magic=CONFIG_MAGIC;c.freq=freq;c.vol=vol;c.rotation=BOOT_ROTATION;
  c.stationCount=stationCount;memcpy(c.stations,stations,sizeof stations);
  c.reserved[0]=powerSense?1:0;
#ifdef CYD_LGFX
  c.reserved[1]=0xA4|(usbSense?1:0);
#else
  c.reserved[1]=0xA0|(usbSense?1:0);
#endif
  c.muted=muted;c.calibrated=calValid;if(calValid){
    c.cal=cal;
    // Persist touch calibration in the fixed USB-left boot coordinates.
    if(rotation!=BOOT_ROTATION){c.cal.ax=-c.cal.ax;c.cal.bx=-c.cal.bx;c.cal.cx=319-c.cal.cx;c.cal.ay=-c.cal.ay;c.cal.by=-c.cal.by;c.cal.cy=239-c.cal.cy;}
  }
  c.checksum=checksum(c);
  if(memcmp(&c,&saved,sizeof c)==0){configSavePending=false;return;}
  EEPROM.put(0,c);
  if(EEPROM.commit()){saved=c;configSavePending=false;Serial.println("EEPROM: saved");}
  else {queueConfigSave();Serial.println("EEPROM WRITE ERROR");}
}
const int tx[5]={24,295,295,24,160}, ty[5]={24,24,215,215,120};
float rx[5],ry[5]; int cp=0; bool calibrating=false,calDown=false,waitRelease=true;
uint32_t calStart=0,calPollAt=0,releaseAt=0,pointAt=0; int samples=0; float sumX=0,sumY=0;
void textField(int y,int h,const String &v,uint16_t color,int font){
  lcd.fillRect(0,y,320,h,BG); lcd.setTextColor(color,BG);lcd.setTextPadding(0);
  lcd.drawCentreString(v,160,y+(h-lcd.fontHeight(font))/2,font);
}
void button(int x,int y,int w,int h,const char* label){
  lcd.fillRoundRect(x,y,w,h,5,PANEL); lcd.setTextColor(TFT_WHITE,PANEL);lcd.setTextPadding(0);
  lcd.drawCentreString(label,x+w/2,y+(h-lcd.fontHeight(2))/2,2);
}
constexpr uint16_t GREEN=0x87E0, DARK=0x1082, BORDER=0x4A69;
TFT_eSprite rdsSprite(&lcd); bool rdsReady=false;
String oldF,oldStatus,oldInfo,oldMute,oldList,oldRds,scrollText;
int oldSeekButtons=-1;
constexpr int RADIO_TUNE_Y=165, RADIO_VOL_Y=204, RADIO_BUTTON_H=34;
uint32_t scrollAt=0;int scrollPos=0;
void field(int x,int y,int w,int h,const String &v,uint16_t color,int font){
  lcd.fillRect(x,y,w,h,BG);lcd.setTextColor(color,BG);lcd.setTextPadding(0);lcd.drawCentreString(v,x+w/2,y+(h-lcd.fontHeight(font))/2,font);
}
void updateRds(){
  String head=mask==15?String(ps):String("RDS: waiting");head.trim();
  if(!online)head="RADIO OFFLINE";else if(phase)head=seeking?(seekCancelled?"STOPPING...":"SEEKING..."):"TUNING...";
  String msg=radioText.length()?radioText:String((!rdsVerbose)?"RDS standard - waiting for data":((r[10]&0x0800)?"RDS synchronized - waiting for text":((r[10]&255)<=stereoThresholds[(r[4]>>6)&3]?"Weak RF - check antenna / pilot":"No RDS sync - check station / antenna")));
  uint32_t now=millis();if(msg!=scrollText){scrollText=msg;scrollPos=0;scrollAt=now;}
  if(msg.length()>44&&now-scrollAt>=330){scrollAt=now;scrollPos=(scrollPos+1)%(msg.length()+5);}
  String shown=msg;if(msg.length()>44){String wrap=msg+"     "+msg;shown=wrap.substring(scrollPos,scrollPos+44);}
  String key=head+"|"+shown;if(key==oldRds)return;oldRds=key;
  if(rdsReady){
    rdsSprite.fillSprite(DARK);rdsSprite.setTextColor(GREEN,DARK);rdsSprite.drawString(head,4,1,2);rdsSprite.setTextColor(TFT_WHITE,DARK);rdsSprite.drawString(shown,4,18,1);rdsSprite.pushSprite(6,28);
  }else{lcd.fillRect(6,28,308,34,DARK);lcd.setTextColor(GREEN,DARK);lcd.drawString(head,10,29,2);lcd.setTextColor(TFT_WHITE,DARK);lcd.drawString(shown,10,46,1);}
}
void updateList(){
  String key=String(stationCount)+":"+String(listTop)+":"+String(selected)+":"+String(freq);
  for(int i=listTop;i<stationCount&&i<listTop+VISIBLE;i++){key+=String(stations[i].frequency)+stations[i].name;}
  if(key==oldList)return;oldList=key;
  lcd.fillRect(191,86,125,101,DARK);
  for(int row=0;row<VISIBLE;row++){int i=listTop+row,y=87+20*row;if(i>=stationCount)break;
    uint16_t bg=i==selected?0x2945:DARK,fg=stations[i].frequency==freq?GREEN:TFT_WHITE;
    lcd.fillRect(192,y,123,19,bg);lcd.setTextColor(fg,bg);lcd.setTextPadding(0);
    char f[8];snprintf(f,sizeof f,"%d.%d",stations[i].frequency/10,stations[i].frequency%10);
    lcd.drawString(stations[i].name[0]?stations[i].name:"FM",195,y+5,1);lcd.drawRightString(f,312,y+3,2);
  }
  if(!stationCount){lcd.setTextColor(TFT_LIGHTGREY,DARK);lcd.drawCentreString("No stations",253,112,2);lcd.drawCentreString("Press ADD",253,132,2);}
  lcd.fillRect(191,69,125,16,BG);lcd.setTextColor(GREEN,BG);lcd.drawString("PLAYLIST",192,70,1);lcd.drawRightString(String(stationCount)+"/24",315,70,1);
}
// Select and tune a playlist entry, keeping it visible.
void selectStation(int i){
  if(i<0||i>=stationCount)return;
  if(!online||(phase&&!seeking)){notice("Radio busy/offline");return;}
  selected=i;
  if(i<listTop)listTop=i;
  if(i>=listTop+VISIBLE)listTop=i-VISIBLE+1;
  listTop=constrain(listTop,0,max(0,int(stationCount)-VISIBLE));
  Serial.printf("PLAYLIST selected %d/%u: %u.%u MHz\n",i+1,stationCount,stations[i].frequency/10,stations[i].frequency%10);
  if(seeking&&phase){cancelSeek(stations[i].frequency);notice("STOP SEEK - PLAYLIST");}
  else if(freq!=stations[i].frequency)startTune(stations[i].frequency);
  else notice("Station selected");
  dirty=true;
}
void stepStation(bool next){
  Serial.printf("PLAYLIST %s count=%u selected=%d\n",next?"DOWN":"UP",stationCount,selected);
  if(!stationCount){notice("Press ADD first");return;}
  if(!online||(phase&&!seeking)){notice("Radio busy/offline");return;}
  int current=-1;
  int reference=seeking?(seekStopFreq?seekStopFreq:originFreq):freq;
  for(int i=0;i<stationCount;i++)if(stations[i].frequency==reference){current=i;break;}
  int i=current<0?(next?0:stationCount-1):(current+(next?1:stationCount-1))%stationCount;
  selectStation(i);
}
void addStation(){
  if(!online||phase){notice("Radio busy/offline");return;}
  for(int i=0;i<stationCount;i++)if(stations[i].frequency==freq){selected=i;listTop=constrain(i,0,max(0,int(stationCount)-VISIBLE));if(mask==15){memcpy(stations[i].name,ps,9);saveConfig();}notice("Already saved");return;}
  if(stationCount>=MAX_STATIONS){notice("Playlist full");return;}
  Station &st=stations[stationCount];st=Station{};st.frequency=freq;if(mask==15)memcpy(st.name,ps,9);selected=stationCount++;listTop=max(0,int(stationCount)-VISIBLE);saveConfig();notice("Station saved");
}
void deleteStation(){
  if(selected<0||selected>=stationCount){notice("Select a station");return;}
  for(int i=selected;i+1<stationCount;i++)stations[i]=stations[i+1];stations[--stationCount]=Station{};
  selected=-1;listTop=constrain(listTop,0,max(0,int(stationCount)-VISIBLE));saveConfig();notice("Station deleted");
}
void draw(){
  if(calibrating||settings||analyzerMode)return;updateRds();updateList();
  char b[80];snprintf(b,sizeof b,"%d.%d MHz",freq/10,freq%10);String f=b;
  String st=!online?"Si4703 ERROR":phase?(seeking?(seekCancelled?"STOPPING...":"SEEKING..."):"TUNING..."):(int32_t(noticeUntil-millis())>0?radioNotice:String("FM RADIO"));
  const char *audioState=(!online||phase)?"--":((r[10]&0x100)?"ST":"MONO");
  snprintf(b,sizeof b,"RSSI %u %s %d%%",r[10]&255,audioState,(vol*100+7)/15);String info=b;
  if(f!=oldF){field(4,71,180,34,f,GREEN,4);oldF=f;}
  if(st!=oldStatus){field(4,106,180,19,st,TFT_WHITE,2);oldStatus=st;}
  if(info!=oldInfo){field(4,126,180,19,info,TFT_WHITE,2);oldInfo=info;}
  int seekButtons=seeking&&phase;
  if(oldSeekButtons!=seekButtons){button(4,RADIO_TUNE_Y,43,RADIO_BUTTON_H,seekButtons?"STOP":"<<");button(139,RADIO_TUNE_Y,45,RADIO_BUTTON_H,seekButtons?"STOP":">>");oldSeekButtons=seekButtons;}
  String m=muted?"UNMUTE":"MUTE";if(m!=oldMute){button(65,RADIO_VOL_Y,58,RADIO_BUTTON_H,m.c_str());oldMute=m;}
}
void layout(){
  settings=false;lcd.fillScreen(BG);lcd.setTextColor(TFT_WHITE,BG);lcd.setTextPadding(0);button(4,2,85,23,"WATERFALL");button(92,2,48,23,"NET");button(145,2,87,23,"SETTINGS");drawPower(true);
  lcd.drawRect(4,26,312,38,BORDER);lcd.drawFastVLine(187,68,168,BORDER);lcd.drawRect(190,85,127,103,BORDER);
  button(4,RADIO_TUNE_Y,43,RADIO_BUTTON_H,"<<");button(49,RADIO_TUNE_Y,43,RADIO_BUTTON_H,"-0.1");button(94,RADIO_TUNE_Y,43,RADIO_BUTTON_H,"+0.1");button(139,RADIO_TUNE_Y,45,RADIO_BUTTON_H,">>");
  button(4,RADIO_VOL_Y,58,RADIO_BUTTON_H,"VOL -");button(126,RADIO_VOL_Y,58,RADIO_BUTTON_H,"VOL +");
  button(191,190,61,22,"UP");button(254,190,62,22,"DOWN");button(191,214,61,24,"ADD");button(254,214,62,24,"DEL");
  oldSeekButtons=-1; // Version is now beside USB status under the battery.
  oldF=oldStatus=oldInfo=oldMute=oldList=oldRds="";draw();
}
// Spectrum and scrolling spectrogram. Native RGB565; new data on top.
constexpr int FFT_N=4096, AUDIO_PIN=35, WF_W=300, WF_H=104, RF_N=206;
constexpr int WF_Y=114, BAR_BOTTOM=101, BAR_H=66, BAR_COUNT=100, AUDIO_FS=48000;
static float *fftRe=nullptr,*fftIm=nullptr,sampleRate=AUDIO_FS;
static uint16_t *windowFn=nullptr;
static int16_t *audioDb=nullptr;
inline int16_t dbCode(float d){return int16_t(lroundf(constrain(d,-90.0f,20.0f)*100.0f));}
inline float dbValue(int16_t d){return d*0.01f;}
constexpr int WF_PACK=WF_W/2, WF_CHUNK=12;
static_assert(WF_W%2==0,"Waterfall width must be even");
static uint8_t *wfPixels=nullptr; // two 4-bit palette indices per byte
static uint16_t *wfTransfer=nullptr;
static uint16_t audioRaw[256],*audioRing=nullptr;
#ifdef CYD_LGFX
static uint16_t *wfTransfer2=nullptr;
#endif
static uint16_t wfPalette[16], audioWfPalette[16];
#ifdef CYD_LGFX
static bool wfReverseRB=false;
#else
static bool wfReverseRB=true;
#endif // Panel displays reversed red/blue; correct waterfall only.
void initWfPalette(){
  // Cool Edit Pro-inspired spectral palette; fixed intensity, no normalization.
  static const uint8_t rgb[16][3]={
    {0,0,0},
    {7,0,20},
    {14,0,41},
    {37,0,66},
    {66,0,94},
    {94,0,121},
    {125,0,116},
    {157,0,100},
    {189,0,84},
    {216,7,53},
    {242,17,18},
    {255,51,0},
    {255,109,0},
    {255,161,12},
    {255,199,62},
    {255,237,112}
  };
  for(int i=0;i<16;i++){
    uint16_t red=rgb[i][0]>>3,green=rgb[i][1]>>2,blue=rgb[i][2]>>3;
    wfPalette[i]=audioWfPalette[i]=uint16_t((green<<5)|(wfReverseRB?((blue<<11)|red):((red<<11)|blue)));
  }
}
inline void wfSet(int x,int y,uint8_t v){uint8_t &b=wfPixels[y*WF_PACK+x/2];if(x&1)b=(b&0xf0)|(v&15);else b=(b&15)|((v&15)<<4);}
inline uint8_t wfGet(int x,int y){uint8_t b=wfPixels[y*WF_PACK+x/2];return (x&1)?(b&15):(b>>4);}
void wfExpand(int y,int n,uint16_t *dest=wfTransfer){
  const uint16_t *palette=analyzerMode==1?audioWfPalette:wfPalette;
  const uint8_t *src=wfPixels+y*WF_PACK;uint16_t *out=dest;
  for(int i=0;i<n*WF_PACK;i++){uint8_t p=src[i];*out++=palette[p>>4];*out++=palette[p&15];}
}
void wfPush(int y,int n){
  wfExpand(y,n);lcd.pushImage(10,WF_Y+y,WF_W,n,wfTransfer);
}

static unsigned ringWrite=0,ringFill=0,ringNew=0;
static bool audioValid=false;static float peakHz=0;
static int16_t *twQuarter=nullptr;
inline float twSin(int k){k&=FFT_N-1;int q=k/(FFT_N/4),i=k%(FFT_N/4);int v=(q&1)?twQuarter[FFT_N/4-i]:twQuarter[i];return (q>=2?-v:v)*(1.0f/32767.0f);}
inline float hannAt(int i){return windowFn[min(i,FFT_N-1-i)]*(1.0f/65535.0f);}

constexpr float AUDIO_MAX_HZ=20000.0f;
// Preserve a 1-pixel step. Allow a slower clock sufficient time for FFT and RDS.
uint32_t wfPeriodUs(){
  const uint32_t clock=lcdSpiActualHz?lcdSpiActualHz:cydLcdSpiHz;
  const uint32_t estimated=(600000000000ULL+clock-1)/clock; // measured 15 ms at 40 MHz, scaled
  const uint32_t period=estimated+18000u;
  return period<33333u?33333u:period;
}
constexpr uint32_t AUDIO_FRAME_INTERVAL=25; // target 40 FPS; actual rate depends on SPI and FFT time
constexpr int AUDIO_WF_STEP=1, AUDIO_WF_CHUNK=WF_CHUNK;
static int audioWfPendingStep=0;
static bool audioPaused=false;
static uint32_t audioWfAt=0;
static int audioWfPaint=WF_H;
// Display-only temporal smoothing of new waterfall lines; Q8 preserves sub-level detail.
static uint16_t wfSmoothQ8[WF_W];
static bool wfSmoothReady=false, wfSmoothEnabled=true;
inline uint16_t wfSmoothHalf(uint16_t previous,uint16_t target){
  return uint16_t((uint32_t(previous)+target+1u)/2u);
}
static uint8_t sweepBins[RF_N],barOld[BAR_COUNT];
static bool sweepValid[RF_N];
static float *audioPower=nullptr;static int16_t *peakHoldDb=nullptr;
static uint8_t barPeakOld[BAR_COUNT];
static bool peakHoldEnabled=true;
// Analyzer buffers are owned by the UI task. Internet radio never needs them.
template<typename T> static bool allocBuffer(T *&p,size_t n,bool dma=false){
  p=static_cast<T*>(heap_caps_calloc(n,sizeof(T),MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT|(dma?MALLOC_CAP_DMA:0)));
  return p!=nullptr;
}
template<typename T> static void freeBuffer(T *&p){if(p){heap_caps_free(p);p=nullptr;}}
static void memoryReport(const char *where){
  Serial.printf("RAM %s: free=%u largest=%u DMA=%u min=%u\n",where,
    (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT),
    (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT),
    (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA), (unsigned)ESP.getMinFreeHeap());
}
static void releaseAnalyzerMemory(){
#ifdef CYD_LGFX
  if(wfTransfer||wfTransfer2)lcd.waitDMA();
  freeBuffer(wfTransfer2);
#endif
  freeBuffer(wfTransfer);freeBuffer(wfPixels);freeBuffer(fftRe);freeBuffer(fftIm);
  freeBuffer(windowFn);freeBuffer(audioDb);freeBuffer(audioRing);freeBuffer(twQuarter);
  freeBuffer(audioPower);freeBuffer(peakHoldDb);
}
static bool allocateAnalyzerMemory(int mode){
  bool ok=allocBuffer(wfPixels,WF_PACK*WF_H)&&allocBuffer(wfTransfer,WF_W*WF_CHUNK,true);
#ifdef CYD_LGFX
  if(ok&&mode==1)ok=allocBuffer(wfTransfer2,WF_W*WF_CHUNK,true);
#endif
  if(ok&&mode==1){
    ok=allocBuffer(fftRe,FFT_N)&&allocBuffer(fftIm,FFT_N)&&allocBuffer(windowFn,FFT_N/2)
       &&allocBuffer(audioDb,FFT_N/2)&&allocBuffer(audioRing,FFT_N)&&allocBuffer(twQuarter,FFT_N/4+1)
       &&allocBuffer(audioPower,FFT_N/2)&&allocBuffer(peakHoldDb,FFT_N/2);
    if(ok){for(int i=0;i<FFT_N/2;i++)windowFn[i]=lroundf(65535.0f*(0.5f-0.5f*cosf(6.28318530718f*i/(FFT_N-1))));for(int i=0;i<=FFT_N/4;i++)twQuarter[i]=lroundf(32767.0f*sinf(6.28318530718f*i/FFT_N));}
  }
  if(!ok){releaseAnalyzerMemory();memoryReport("ANALYZER allocation failed");return false;}
  memoryReport(mode==1?"FFT allocated":"RF allocated");return true;
}
void resetPeakHold(){for(int i=0;i<FFT_N/2;i++)peakHoldDb[i]=dbCode(-90.0f);}
void updatePeakHold(int i){if(peakHoldEnabled&&audioDb[i]>peakHoldDb[i])peakHoldDb[i]=audioDb[i];}
constexpr float AUDIO_ATTACK=0.85f, AUDIO_RELEASE=0.45f, AUDIO_GATE_DB=-90.0f;
static int audioGainDb=0; // display only; does not change measured dBFS
constexpr float BAR_FLOOR=-60.0f,BAR_CEIL=-10.0f,WF_FLOOR=-85.0f,WF_CEIL=-50.0f;
static uint16_t audioBinLo[WF_W],audioBinHi[WF_W];
static int16_t logMantissa[257];
static float audioRmsCounts=0;
void initAudioLog(){for(int i=0;i<=256;i++)logMantissa[i]=lroundf(1000.0f*log10f(1.0f+i/256.0f));}
// IEEE-754 positive normal float; clamp first to avoid zero/subnormals.
// LUT interpolation gives centi-dB precision without a log10f per FFT bin.
inline int16_t audioPowerDb(float p){
  p=max(p,1.0e-9f);uint32_t bits;memcpy(&bits,&p,sizeof bits);
  int e=int((bits>>23)&255)-127;unsigned m=bits&0x7fffff,idx=m>>15,frac=m&32767;
  int32_t mant=logMantissa[idx]+((int32_t(logMantissa[idx+1]-logMantissa[idx])*frac+16384)>>15);
  int32_t d=e*301+mant;return int16_t(constrain(d,-9000,2000));
}
void buildAudioMap();
static int sweepIndex=0,sweepStage=0,sweepRestoreStage=0;static uint32_t sweepAt=0,analyzerAt=0,sweepRows=0,sweepStart=0,rfPaintAt=0;
static int audioMin=0,audioMax=0,audioMean=0,rfScale=30;
static bool adcRunning=false,audioBlockReady=false;static size_t adcUsed=0;static uint32_t audioFrames=0,audioReportAt=0,audioSamples=0;
static float actualFps=0,actualFs=0;
void stopAudioADC(){if(adcRunning){i2s_adc_disable(I2S_NUM_0);i2s_driver_uninstall(I2S_NUM_0);adcRunning=false;}adcUsed=0;}
bool startAudioADC(){
  adcUsed=0;ringWrite=ringFill=ringNew=0;audioValid=false;peakHz=0;audioBlockReady=false;resetPeakHold();for(int i=0;i<FFT_N/2;i++){audioPower[i]=0;audioDb[i]=dbCode(-90);}audioFrames=0;audioSamples=0;audioReportAt=millis();actualFps=actualFs=0;
  i2s_config_t cfg={};cfg.mode=(i2s_mode_t)(I2S_MODE_MASTER|I2S_MODE_RX|I2S_MODE_ADC_BUILT_IN);cfg.sample_rate=AUDIO_FS;
  cfg.bits_per_sample=I2S_BITS_PER_SAMPLE_16BIT;cfg.channel_format=I2S_CHANNEL_FMT_ONLY_RIGHT;cfg.communication_format=I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags=0;cfg.dma_buf_count=12;cfg.dma_buf_len=256;cfg.use_apll=false;
  esp_err_t e=i2s_driver_install(I2S_NUM_0,&cfg,0,nullptr);if(e!=ESP_OK){Serial.printf("ADC DMA install error %d\n",int(e));return false;}
  e=i2s_set_adc_mode(ADC_UNIT_1,ADC1_CHANNEL_7);if(e==ESP_OK)e=adc1_config_channel_atten(ADC1_CHANNEL_7,ADC_ATTEN_DB_11);
  if(e==ESP_OK)e=i2s_adc_enable(I2S_NUM_0);if(e!=ESP_OK){i2s_driver_uninstall(I2S_NUM_0);Serial.printf("ADC DMA start error %d\n",int(e));return false;}
  adcRunning=true;sampleRate=i2s_get_clk(I2S_NUM_0);if(sampleRate<1000)sampleRate=AUDIO_FS;buildAudioMap();return true;
}
void fftTransform(float *re,float *im){
  for(unsigned i=1,j=0;i<FFT_N;i++){unsigned bit=FFT_N>>1;for(;j&bit;bit>>=1)j^=bit;j^=bit;if(i<j){float t=re[i];re[i]=re[j];re[j]=t;t=im[i];im[i]=im[j];im[j]=t;}}
  for(int len=2;len<=FFT_N;len*=2){int stride=FFT_N/len,half=len/2;
    // Reuse each twiddle across independent butterflies; no extra RAM.
    for(int j=0;j<half;j++){int k=j*stride;float wR=twSin(k+FFT_N/4),wI=-twSin(k);
      for(int a=j;a<FFT_N;a+=len){int b=a+half;float tr=wR*re[b]-wI*im[b],ti=wR*im[b]+wI*re[b];re[b]=re[a]-tr;im[b]=im[a]-ti;re[a]+=tr;im[a]+=ti;}}}
}
// Continuous ADC via I2S0 DMA. Never busy-wait on analogRead().
bool captureAudio(bool render){
  if(!adcRunning)return false;
  for(int drain=0;drain<16;drain++){
    size_t n=0;uint32_t t=micros();esp_err_t e=i2s_read(I2S_NUM_0,audioRaw,sizeof audioRaw,&n,0);perf.adc.add(micros()-t);if(!n)break; // retain any partial data returned on timeout
    unsigned count=n/2;audioSamples+=count;ringNew=min(ringNew+count,(unsigned)FFT_N);++perf.blocks;
    for(unsigned i=0;i<count;i++){unsigned a=audioRaw[i]&0x0fff;audioRing[ringWrite]=a;ringWrite=(ringWrite+1)&(FFT_N-1);if(ringFill<FFT_N)++ringFill;++perf.adcSamples;if(a<=5)++perf.low;if(a>=4090)++perf.high;}
  }
  if(!render||ringFill<FFT_N||ringNew<256)return false;
  ringNew=0;uint32_t fftAt=micros();uint32_t sum=0,partSum=0;int rail=0;audioMin=4095;audioMax=0;
  // Reject rail hits and large intra-window DC bias shifts before FFT or MAX HOLD.
  constexpr int BIAS_PART=1024, BIAS_SPAN_LIMIT=300;
  int minBias=4095,maxBias=0;
  for(int i=0;i<FFT_N;i++){
    int a=audioRing[(ringWrite+i)&(FFT_N-1)];fftRe[i]=a;sum+=a;partSum+=a;
    audioMin=min(audioMin,a);audioMax=max(audioMax,a);if(a<=5||a>=4090)++rail;
    if((i&(BIAS_PART-1))==BIAS_PART-1){int b=partSum/BIAS_PART;minBias=min(minBias,b);maxBias=max(maxBias,b);partSum=0;}
  }
  float mean=float(sum)/FFT_N;audioMean=int(mean);audioRmsCounts=0;
  audioValid=mean>500&&mean<3500&&rail==0&&(maxBias-minBias)<=BIAS_SPAN_LIMIT;
  if(!audioValid){++perf.rejectedWindows;for(int i=0;i<FFT_N/2;i++){audioPower[i]=0;audioDb[i]=dbCode(-90);}peakHz=0;perf.fft.add(micros()-fftAt);return true;}
  float sumSq=0;for(int i=0;i<FFT_N;i++){float a=fftRe[i]-mean;sumSq+=a*a;fftRe[i]=a*hannAt(i);fftIm[i]=0;}audioRmsCounts=sqrtf(sumSq/FFT_N);
  fftTransform(fftRe,fftIm);audioDb[0]=dbCode(-90);
  const float gain=4.0f/(FFT_N*2048.0f);int top=min(FFT_N/2-1,int(AUDIO_MAX_HZ*FFT_N/sampleRate));int k=1;float best=0;
  for(int i=1;i<=top;i++){
    float p=(fftRe[i]*fftRe[i]+fftIm[i]*fftIm[i])*gain*gain;
    if(p>best){best=p;k=i;}
    float a=p>audioPower[i]?AUDIO_ATTACK:AUDIO_RELEASE;audioPower[i]+=a*(p-audioPower[i]);
    audioDb[i]=audioPowerDb(audioPower[i]);if(!muted&&vol>0)updatePeakHold(i);
  }
  float delta=0;if(k>1&&k<top){float l=logf(max(fftRe[k-1]*fftRe[k-1]+fftIm[k-1]*fftIm[k-1],1e-12f));float m=logf(max(fftRe[k]*fftRe[k]+fftIm[k]*fftIm[k],1e-12f));float h=logf(max(fftRe[k+1]*fftRe[k+1]+fftIm[k+1]*fftIm[k+1],1e-12f));float den=l-2*m+h;if(fabsf(den)>1e-6f)delta=constrain(0.5f*(l-h)/den,-0.5f,0.5f);}
  peakHz=(k+delta)*sampleRate/FFT_N;perf.fft.add(micros()-fftAt);return true;
}
uint16_t heatColor(float v){v=constrain(v,0.0f,1.0f);float red=constrain(4*v-2,0.0f,1.0f),green=constrain(4*v-1,0.0f,1.0f),blue=constrain(4*v,0.0f,1.0f);if(v>0.65f)blue=constrain(1-(v-0.65f)*2.8f,0.0f,1.0f);return (uint16_t(red*31)<<11)|(uint16_t(green*63)<<5)|uint16_t(blue*31);}
// Expand bass frequencies without losing the 20 kHz upper range.
float audioHzAtX(float x){x=constrain(x,0.0f,float(WF_W-1));return x<=90?x*1000.0f/90.0f:1000.0f+(x-90)*19000.0f/(WF_W-1-90);}
// Slider uses the existing bottom label row, not any waterfall pixels.
constexpr int SPI_SLIDER_LEFT=76,SPI_SLIDER_RIGHT=226,SPI_SLIDER_Y=235;
int spiSliderIndexAt(int x){
  x=constrain(x,SPI_SLIDER_LEFT,SPI_SLIDER_RIGHT);
  return ((x-SPI_SLIDER_LEFT)*(LCD_SPI_COUNT-1)+(SPI_SLIDER_RIGHT-SPI_SLIDER_LEFT)/2)/(SPI_SLIDER_RIGHT-SPI_SLIDER_LEFT);
}
void drawSpiSlider(){
  lcd.fillRect(0,232,320,8,BG);lcd.setTextPadding(0);lcd.setTextColor(TFT_LIGHTGREY,BG);
  lcd.drawString(analyzerMode==2?"MHz SPI":"kHz SPI",5,232,1);
  lcd.drawFastHLine(SPI_SLIDER_LEFT,SPI_SLIDER_Y,SPI_SLIDER_RIGHT-SPI_SLIDER_LEFT+1,TFT_DARKGREY);
  int knob=SPI_SLIDER_LEFT+lcdSpiIndex*(SPI_SLIDER_RIGHT-SPI_SLIDER_LEFT)/(LCD_SPI_COUNT-1);
  lcd.drawFastHLine(SPI_SLIDER_LEFT,SPI_SLIDER_Y,knob-SPI_SLIDER_LEFT+1,GREEN);
  for(int i=0;i<LCD_SPI_COUNT;i++)lcd.drawFastVLine(SPI_SLIDER_LEFT+i*(SPI_SLIDER_RIGHT-SPI_SLIDER_LEFT)/(LCD_SPI_COUNT-1),233,5,TFT_LIGHTGREY);
  lcd.fillRect(knob-3,232,7,8,GREEN);
  // Read the hardware divider after a completed TFT write, not after a scanline read.
  #ifdef CYD_LGFX
  lcdSpiActualHz=cydLcdSpiHz; // configured target, not measured clock
#else
  lcdSpiActualHz=spiClockDivToFrequency(TFT_eSPI::getSPIinstance().getClockDivider());
#endif
  if(!lcdSpiActualHz)lcdSpiActualHz=cydLcdSpiHz;
  char b[20];snprintf(b,sizeof b,"%.1f MHz",lcdSpiActualHz/1000000.0f);
  lcd.drawRightString(b,315,232,1);
}
void setLcdSpiIndex(int index){
  index=constrain(index,0,LCD_SPI_COUNT-1);if(index==lcdSpiIndex)return;
  // UI and waterfall share this clock; no changes inside an active transaction.
  lcdSpiIndex=index;cydLcdSpiHz=lcdSpiSteps[index];lcdSpiActualHz=cydLcdSpiHz;
#ifdef CYD_LGFX
  lcd.setWriteClock(cydLcdSpiHz);
#endif
  resetLcdSyncWait();audioWfAt=0;
  if(analyzerMode)drawSpiSlider();
  resetPerf();
  Serial.printf("LCD SPI requested=%lu Hz actual=%lu Hz WF target=%.2f Hz\n",(unsigned long)cydLcdSpiHz,(unsigned long)lcdSpiActualHz,1000000.0f/wfPeriodUs());
}
void analyzerScale(bool rf){
  lcd.setTextColor(TFT_LIGHTGREY,BG);lcd.setTextPadding(0);
  if(rf){for(int i=0;i<5;i++){int x=10+i*(WF_W-1)/4;char b[16];snprintf(b,sizeof b,"%.1f",87.5f+i*20.5f/4);lcd.drawFastVLine(x,219,4,TFT_LIGHTGREY);if(i==0)lcd.drawString(b,x,224,1);else if(i==4)lcd.drawRightString(b,x,224,1);else lcd.drawCentreString(b,x,224,1);}}
  else{
    const int ticksHz[]={0,250,500,750,1000,5000,10000,15000,20000};
    const char *const labels[]={"0","0.25","0.5","0.75","1","5","10","15","20"};
    for(int i=0;i<9;i++){
      const float hz=ticksHz[i];
      const int x=10+int(lroundf(hz<=1000.0f ? hz*90.0f/1000.0f : 90.0f+(hz-1000.0f)*(WF_W-1-90)/19000.0f));
      lcd.drawFastVLine(x,219,4,TFT_LIGHTGREY);
      if(i==0)lcd.drawString(labels[i],x,224,1);
      else if(i==8)lcd.drawRightString(labels[i],x,224,1);
      else lcd.drawCentreString(labels[i],x,224,1);
    }
  }
  drawSpiSlider();
}
void smallButton(int x,int w,const char *label){lcd.fillRoundRect(x,2,w,25,4,PANEL);lcd.setTextColor(TFT_WHITE,PANEL);lcd.setTextPadding(0);lcd.drawCentreString(label,x+w/2,2+(25-lcd.fontHeight(1))/2,1);}
void drawPauseButton(){smallButton(4,48,audioPaused?"RESUME":"PAUSE");}
void toggleAudioPause(){audioPaused=!audioPaused;resetPerf();audioFrames=audioSamples=0;audioReportAt=millis();analyzerAt=millis();audioWfAt=micros();resetLcdSyncWait();drawPauseButton();Serial.printf("FFT %s\n",audioPaused?"PAUSED":"RUNNING");}
void drawMaxButton(){smallButton(54,53,peakHoldEnabled?"MAX ON":"MAX OFF");}
void togglePeakHold(){peakHoldEnabled=!peakHoldEnabled;resetPeakHold();drawMaxButton();Serial.printf("FFT MAX %s\n",peakHoldEnabled?"ON":"OFF");}
void analyzerHeader(){
  lcd.fillScreen(BG);lcd.setTextPadding(0);lcd.setTextColor(GREEN,BG);if(analyzerMode!=1)lcd.drawString("RF SCAN",6,6,2);
  smallButton(109,45,"AUDIO");smallButton(156,32,"RF");smallButton(190,44,"BACK");drawPower(true);
  lcd.drawRect(9,34,302,69,BORDER);lcd.drawRect(9,WF_Y-1,302,WF_H+2,BORDER);
  if(analyzerMode==1){drawPauseButton();drawMaxButton();}memset(wfPixels,0,WF_PACK*WF_H);memset(barOld,0,sizeof barOld);memset(barPeakOld,0,sizeof barPeakOld);audioWfPaint=WF_H;audioWfPendingStep=0;audioWfAt=0;resetLcdSyncWait();analyzerAt=0;wfSmoothReady=false;analyzerScale(analyzerMode==2);
}
int audioLastBin(){return min(FFT_N/2-1,int(AUDIO_MAX_HZ*FFT_N/sampleRate));}
void buildAudioMap(){
  const int top=audioLastBin();const float scale=FFT_N/sampleRate;
  for(int x=0;x<WF_W;x++){
    int lo=max(1,int(ceilf(audioHzAtX(x-0.5f)*scale))),hi=min(top,int(floorf(audioHzAtX(x+0.5f)*scale)));
    if(hi<lo){lo=max(1,min(top,int(lroundf(audioHzAtX(x)*scale))));hi=lo;}
    audioBinLo[x]=lo;audioBinHi[x]=hi;
  }
}
uint8_t analyzerLevel(bool rf,int x,bool peak=false,bool waterfall=false){
  float v;if(rf){int k=x*(RF_N-1)/(WF_W-1);v=sweepValid[k]?float(sweepBins[k])/rfScale:0.0f;}
  else {if(muted||vol==0||(!peak&&!audioValid))return 0;
    int16_t code=-9000;const int16_t *src=peak?peakHoldDb:audioDb;
    for(int k=audioBinLo[x];k<=audioBinHi[x];k++)code=max(code,src[k]);
    if(code<=-9000)return 0;float db=dbValue(code);
    float low=waterfall?WF_FLOOR:BAR_FLOOR, high=waterfall?WF_CEIL:BAR_CEIL;
    v=(db+audioGainDb-low)/(high-low);}
  return uint8_t(constrain(v,0.0f,1.0f)*255);
}
// RF bars use 3 px groups; audio uses 6 px groups.
// Smaller LCD transaction count and no screen clearing during FFT.
int rfChannelAtX(int x){return constrain(x,0,WF_W-1)*(RF_N-1)/(WF_W-1);}
int rfBarChannel(int x){
  int group=constrain(x-10,0,WF_W-1)/3;
  int best=-1;
  for(int k=0;k<3;k++){int ch=rfChannelAtX(group*3+k);if(sweepValid[ch]&&(best<0||sweepBins[ch]>sweepBins[best]))best=ch;}
  return best;
}
void spectrumBars(bool rf){
  uint32_t paintAt=micros();
  int stride=rf?3:6,count=WF_W/stride;
  lcd.startWrite();for(int j=0;j<count;j++){
    uint8_t level=0,peakLevel=0;
    for(int k=0;k<stride;k++){
      uint8_t z=analyzerLevel(rf,stride*j+k);if(z>level)level=z;
      if(!rf&&peakHoldEnabled){z=analyzerLevel(false,stride*j+k,true);if(z>peakLevel)peakLevel=z;}
    }
    int h=level*BAR_H/255,old=barOld[j],x=10+stride*j;
    // No pixel deadband: small changes remain visible immediately.
    int ph=(!rf&&peakHoldEnabled)?max(h,int(peakLevel)*BAR_H/255):0;
    int prev=barPeakOld[j];
    if(h==old&&ph==prev)continue;
    if(prev>0&&prev!=ph)lcd.drawFastHLine(x,BAR_BOTTOM-prev,stride-1,prev<=old?GREEN:BG);
    if(h>old)lcd.fillRect(x,BAR_BOTTOM-h,stride-1,h-old,GREEN);
    else if(h<old)lcd.fillRect(x,BAR_BOTTOM-old,stride-1,old-h,BG);
    if(ph>0)lcd.drawFastHLine(x,BAR_BOTTOM-ph,stride-1,TFT_YELLOW);
    barOld[j]=h;barPeakOld[j]=ph;
  }lcd.endWrite();
  (rf?perf.rfBars:perf.bars).add(micros()-paintAt);
}
// Audio waterfall history advances DOWN; newest samples enter just below the bars.
// Paint one complete history snapshot without interleaving FFT or UI updates.
void advanceAudioWaterfall(){
  constexpr int step=AUDIO_WF_STEP; // never skip or duplicate extra rows to catch up
  memmove(wfPixels+WF_PACK*step,wfPixels,(WF_H-step)*WF_PACK);
  const bool valid=audioValid&&!muted&&vol>0;
  for(int x=0;x<WF_W;x++){
    const uint16_t target=uint16_t(analyzerLevel(false,x,false,true))<<8;
    wfSmoothQ8[x]=(valid&&wfSmoothReady&&wfSmoothEnabled)?wfSmoothHalf(wfSmoothQ8[x],target):target;
    const uint8_t c=uint8_t((uint32_t(wfSmoothQ8[x])+2176u)/4352u);
    for(int j=0;j<step;j++)wfSet(x,j,c);
  }
  wfSmoothReady=valid;
  audioWfPaint=0;audioWfPendingStep=step;++perf.wfRows;
}
void paintAudioWaterfall(){
  if(audioWfPaint>=WF_H)return;
  const uint32_t frameAt=micros();
  if(audioWfPendingStep){if(wfFrameSeen)perf.wfGap.add(frameAt-wfFrameAt);wfFrameAt=frameAt;wfFrameSeen=true;}
  bool swap=lcd.getSwapBytes();lcd.setSwapBytes(true);
  // One CASET/PASET/RAMWR window and one CS-low transaction for the whole frame.
  // The existing small RGB565 buffer is reused; no window restart between chunks.
  lcd.startWrite();
  lcd.setAddrWindow(10,WF_Y+audioWfPaint,WF_W,WF_H-audioWfPaint);
#ifdef CYD_LGFX
  unsigned dmaBuffer=0;
#endif
  while(audioWfPaint<WF_H){
    uint32_t paintAt=micros();int n=min(AUDIO_WF_CHUNK,WF_H-audioWfPaint);
#ifdef CYD_LGFX
    uint16_t *dst=(dmaBuffer++&1)?wfTransfer2:wfTransfer;
    wfExpand(audioWfPaint,n,dst);
    lcd.waitDMA(); // previous buffer no longer in use before submitting next
    lcd.writePixelsDMA(dst,uint32_t(WF_W)*n,true);
#else
    wfExpand(audioWfPaint,n);
    lcd.pushColors(wfTransfer,uint32_t(WF_W)*n,true);
#endif
    audioWfPaint+=n;perf.wf.add(micros()-paintAt);
    // Slow transfers exceed a 20 ms RDS interval; both buses are independent.
    // radioPoll and captureAudio(false) do not issue LCD drawing commands.
    if(cydLcdSpiHz<26666666u && audioWfPaint<WF_H){radioPoll();captureAudio(false);}
  }
#ifdef CYD_LGFX
  lcd.waitDMA();
#endif
  lcd.endWrite();lcd.setSwapBytes(swap);perf.wfFrame.add(micros()-frameAt);
  if(audioWfPendingStep){++perf.wfDone;perf.wfScrollPx+=audioWfPendingStep;audioWfPendingStep=0;}
}
void spectrumFrame(bool rf){
  spectrumBars(rf);if(!rf)return;
  uint32_t paintAt=micros();bool swap=lcd.getSwapBytes();lcd.setSwapBytes(true);
  constexpr int thickness=4;memmove(wfPixels+WF_PACK*thickness,wfPixels,(WF_H-thickness)*WF_PACK);
  for(int x=0;x<WF_W;x++){uint8_t c=(analyzerLevel(true,x)+8)/17;for(int j=0;j<thickness;j++)wfSet(x,j,c);}
  for(int y=0;y<WF_H;y+=WF_CHUNK)wfPush(y,min(WF_CHUNK,WF_H-y));lcd.setSwapBytes(swap);perf.rfWf.add(micros()-paintAt);
}
void analyzerFooter(const char *msg){lcd.fillRect(5,104,310,8,BG);lcd.setTextColor(TFT_WHITE,BG);lcd.drawCentreString(msg,160,104,1);}
void stopSweep(){if(!sweepActive)return;sweepActive=false;sweepRestore=true;sweepRestoreStage=0;Serial.println("RF scan stopped; restoring station");}
void openAnalyzer(int mode){
  if(mode&&rfQuiet){Serial.println("Turn RF quiet off (q) first");return;}
  if(mode==2&&(!online||phase||sweepRestore)){Serial.println("RF scan: radio busy/offline, retry");if(analyzerMode)analyzerFooter("Radio busy - retry RF");else notice("Radio busy - retry RF");return;}
  if(mode==analyzerMode)return;
  if(sweepActive)stopSweep();if(adcRunning)stopAudioADC();
  releaseAnalyzerMemory();analyzerMode=0;held=false;spiSliderHeld=false;resetPerf();
  if(!mode){memoryReport("FM analyzer freed");layout();return;}
  if(!allocateAnalyzerMemory(mode)){layout();notice("Not enough RAM for analyzer");return;}
  analyzerMode=mode;
  if(mode==1){audioPaused=false;if(!startAudioADC()){analyzerMode=0;releaseAnalyzerMemory();layout();notice("ADC DMA start failed");memoryReport("ADC failure");return;}}analyzerHeader();
  if(mode==2){sweepOriginal=freq;sweepPicked=false;sweepActive=true;sweepIndex=0;sweepStage=0;sweepRows=0;sweepStart=millis();rfPaintAt=0;rfScale=30;memset(sweepBins,0,sizeof sweepBins);memset(sweepValid,0,sizeof sweepValid);volume();Serial.println("RF RSSI scan 87.5-108.0 MHz; audio muted");}
  else {analyzerFooter(adcRunning?"ADC DMA GPIO35 | 40 FPS target":"ADC DMA error - see UART");}
}
void analyzerPoll(uint32_t now){
  now=millis();
  if(sweepRestore){
    if(!online){sweepRestore=false;freq=sweepOriginal;Serial.println("RF restore failed: I2C offline");}
    else if(!phase){if(sweepRestoreStage==0){startTune(sweepOriginal);sweepRestoreStage=1;}else{sweepRestore=false;volume();clearRds();
      if(sweepPicked&&!opFailed&&freq==sweepOriginal){saveConfig();notice("RF station selected");Serial.printf("RF SELECT OK: %d.%d MHz\n",freq/10,freq%10);}
      else if(sweepPicked)notice("RF tune failed");
      sweepPicked=false;Serial.println("RF restore complete");}}
  }
  if(sweepActive){
    if(!online){stopSweep();analyzerFooter("Radio offline");return;}
    if(phase)return;
    if(sweepStage==0){startTune(875+sweepIndex);sweepStage=1;return;}
    if(sweepStage==1){sweepAt=now;sweepStage=2;return;}
    if(now-sweepAt<8)return;
    // Refresh RSSI after STC has cleared and settling time has elapsed.
    uint32_t readAt=micros();bool readOK=rd();perf.rfRead.add(micros()-readAt);
    if(!readOK){online=false;stopSweep();analyzerFooter("I2C error");return;}
    perf.rfChannel.add(micros()-perfTuneAt);
    if(!opFailed&&freq==875+sweepIndex&&(r[11]&1023)==sweepIndex){sweepBins[sweepIndex]=r[10]&255;sweepValid[sweepIndex]=true;++perf.rfGood;if(!sweepBins[sweepIndex])++perf.rfZero;}
    else ++perf.rfBad;
    ++sweepIndex;sweepStage=0;
    if(sweepIndex>=RF_N){
      int peak=0;for(int i=0;i<RF_N;i++)peak=max(peak,int(sweepBins[i]));rfScale=30;
      uint32_t dt=millis()-sweepStart;sweepIndex=0;++sweepRows;spectrumFrame(true);sweepStart=millis();
      Serial.printf("RF sweep %lu | %lu ms | peak=%d dBuV | range=0..%d\n",(unsigned long)sweepRows,(unsigned long)dt,peak,rfScale);
    }
    if(now-rfPaintAt>=120){rfPaintAt=now;spectrumBars(true);char b[64];snprintf(b,sizeof b,"%d%% | 0-%d dBuV | Row %lu",sweepIndex*100/RF_N,rfScale,(unsigned long)sweepRows);analyzerFooter(b);}return;
  }
  if(analyzerMode!=1||rfQuiet||!adcRunning)return;
  // Drain ADC before the ~15 ms complete screen transfer; DMA continues running.
  captureAudio(false);
  // Give a due waterfall update priority over FFT and keep its phase.
  uint32_t wfNow=micros();
  const uint32_t period=wfPeriodUs();
  const int32_t lead=lcdSyncEnabled?8000:0;
  if(!audioPaused && ringFill==FFT_N && audioWfPaint>=WF_H && (!audioWfAt||int32_t(wfNow-audioWfAt)>=int32_t(period)-lead)){
    if(lcdSyncGate()){
    wfNow=micros();const int32_t late=int32_t(wfNow-(audioWfAt+period));
    audioWfAt=(audioWfAt&&late>=-8000&&late<=15000)?audioWfAt+period:wfNow;
    advanceAudioWaterfall();
    }
  }
  // Also finish a palette-only repaint while paused, without advancing history.
  if(audioWfPaint<WF_H){serviceRdsBeforeWork(17);paintAudioWaterfall();radioPoll();}
  now=millis();
  // Do not launch a ~10ms FFT immediately before the next waterfall deadline.
  // Preserve timing rather than catch up with multiple short-gap frames.
  const int32_t untilWf=int32_t(audioWfAt+period-micros());
  const bool fftDue=!audioPaused&&(uint32_t)(now-analyzerAt)>=AUDIO_FRAME_INTERVAL;
  const bool fftAllowed=!audioWfAt||ringFill<FFT_N||untilWf>11000;
  if(fftDue&&fftAllowed)serviceRdsBeforeWork(11);
  bool fresh=captureAudio(fftDue&&fftAllowed);
  if(fresh){uint32_t frameAt=micros();if(perfFrameSeen){uint32_t gap=frameAt-perfFrameAt;perf.frameGap.add(gap);if(gap>60000)++perf.late;}perfFrameAt=frameAt;perfFrameSeen=true;++perf.frames;
    // Maintain the 25 ms phase, but never run a burst to recover missed frames.
    const uint32_t late=now-analyzerAt;
    analyzerAt=(analyzerAt&&late<AUDIO_FRAME_INTERVAL*2)?analyzerAt+AUDIO_FRAME_INTERVAL:now;
    spectrumFrame(false);++audioFrames;radioPoll();
  }
  now=millis();
  if(now-audioReportAt>=1000){uint32_t elapsed=now-audioReportAt;actualFps=1000.0f*audioFrames/elapsed;actualFs=1000.0f*audioSamples/elapsed;audioReportAt=now;audioFrames=audioSamples=0;
    char b[64];snprintf(b,sizeof b,"%.1f FPS | Peak %.1f Hz | ADC %d-%d",actualFps,peakHz,audioMin,audioMax);analyzerFooter(audioPaused?"PAUSED - history held":(!audioValid?"ADC WINDOW REJECTED":b));
    if(audioPaused)return;
    int peak=1;for(int i=2;i<FFT_N/2;i++)if(i<=audioLastBin()&&audioDb[i]>audioDb[peak])peak=i;
    if(peakHoldEnabled){int k=1;for(int i=2;i<FFT_N/2;i++)if(i<=audioLastBin()&&peakHoldDb[i]>peakHoldDb[k])k=i;Serial.printf("FFT MAX HOLD %.0f Hz %.1f dBFS\n",k*sampleRate/FFT_N,dbValue(peakHoldDb[k]));}
    Serial.printf("FFT FPS=%.1f DMA Fs=%.0f nominal=%.0f peak=%.0f Hz %.1f dBFS ADC=%d..%d mean=%d RMS=%.2f counts rmsDBFS=%.1f gain=%+d dB mute=%d vol=%d hwVol=%u\n",actualFps,actualFs,sampleRate,peakHz,dbValue(audioDb[peak]),audioMin,audioMax,audioMean,audioRmsCounts,20.0f*log10f(max(audioRmsCounts,0.0001f)/2048.0f),audioGainDb,int(muted||vol==0),vol,unsigned(r[5]&15));
  }

}
// One compact summary per second; no per-channel serial flood.
void reportPerf(){
  if(!analyzerMode||!perfEnabled)return;
  uint32_t now=millis(),elapsed=now-perfAt;if(elapsed<1000)return;
  if(analyzerMode==1){
    Serial.printf("PERF AUDIO %s fps=%.1f late60ms=%lu gap avg/max=%.2f/%.2f ms loop max=%.2f ms\n",audioPaused?"PAUSE":"RUN",1000.0f*perf.frames/elapsed,(unsigned long)perf.late,perf.frameGap.avg(),perf.frameGap.maxMs(),perf.loop.maxMs());
    Serial.printf("PERF AUDIO fft avg/max=%.2f/%.2f ms bars=%.2f/%.2f wfChunk=%.2f/%.2f adcRead=%.2f/%.2f wfNew=%lu paint=%d/%d\n",perf.fft.avg(),perf.fft.maxMs(),perf.bars.avg(),perf.bars.maxMs(),perf.wf.avg(),perf.wf.maxMs(),perf.adc.avg(),perf.adc.maxMs(),(unsigned long)perf.wfRows,audioWfPaint,WF_H);
    Serial.printf("PERF WF redraw=%.1f Hz scroll=%.1f px/s target=%.1f px/s full avg/max=%.2f/%.2f ms gap avg/max=%.2f/%.2f ms\n",1000.0f*perf.wfDone/elapsed,1000.0f*perf.wfScrollPx/elapsed,1000000.0f*AUDIO_WF_STEP/wfPeriodUs(),perf.wfFrame.avg(),perf.wfFrame.maxMs(),perf.wfGap.avg(),perf.wfGap.maxMs());
    Serial.printf("PERF ADC blocks=%lu replaced=%lu rejectedFFT=%lu pauseDiscard=%lu lowRail=%.1f%% highRail=%.1f%% samples/s=%.0f\n",(unsigned long)perf.blocks,(unsigned long)perf.replaced,(unsigned long)perf.rejectedWindows,(unsigned long)perf.pausedDrop,perf.adcSamples?100.0f*perf.low/perf.adcSamples:0.0f,perf.adcSamples?100.0f*perf.high/perf.adcSamples:0.0f,1000.0f*perf.adcSamples/elapsed);
  }else if(analyzerMode==2){
    uint32_t n=perf.rfGood+perf.rfBad;
    Serial.printf("PERF RF ch=%d/%d phase=%d stage=%d rate=%.1f/s etaFull=%.2f s valid=%lu bad=%lu zeroRSSI=%lu loop max=%.2f ms\n",sweepIndex,RF_N,phase,sweepStage,1000.0f*n/elapsed,n?float(RF_N)*elapsed/(1000.0f*n):0.0f,(unsigned long)perf.rfGood,(unsigned long)perf.rfBad,(unsigned long)perf.rfZero,perf.loop.maxMs());
    Serial.printf("PERF RF STC avg/max=%.2f/%.2f ms clear=%.2f/%.2f channel=%.2f/%.2f read=%.2f/%.2f bars=%.2f/%.2f wf=%.2f/%.2f\n",perf.rfTune.avg(),perf.rfTune.maxMs(),perf.rfClear.avg(),perf.rfClear.maxMs(),perf.rfChannel.avg(),perf.rfChannel.maxMs(),perf.rfRead.avg(),perf.rfRead.maxMs(),perf.rfBars.avg(),perf.rfBars.maxMs(),perf.rfWf.avg(),perf.rfWf.maxMs());
  }
  perf=Perf{};perfAt=now; // keep frame and loop timestamps across intervals
}
void showSettings(){
  settings=true; lcd.fillScreen(BG);textField(0,36,"SETTINGS - V64.0",TFT_CYAN,2);
  button(12,48,296,38,"TOUCH CALIBRATION");
  button(12,96,296,38,"ROTATE DISPLAY 180");

  button(12,144,296,34,"INTERNET RADIO");
  textField(184,16,eepromOK?"EEPROM ready":"EEPROM ERROR",eepromOK?TFT_GREEN:TFT_RED,2);
  button(12,202,296,34,"BACK TO RADIO");
}
void target(){
  lcd.fillScreen(BG);lcd.setTextColor(TFT_WHITE,BG);lcd.setTextPadding(0);
  lcd.drawCentreString("V64.0 TOUCH CALIBRATION",160,65,2);
  lcd.drawCentreString("Hold target, then release",160,84,2);
  lcd.drawCentreString(String(cp+1)+" / 5",160,155,2);
  int x=tx[cp],y=ty[cp];lcd.drawCircle(x,y,12,TFT_YELLOW);lcd.drawFastHLine(x-16,y,33,TFT_YELLOW);lcd.drawFastVLine(x,y-16,33,TFT_YELLOW);
}
void beginCal(bool back=false){returnToSettings=back;calibrating=true;cp=0;calDown=false;waitRelease=true;releaseAt=0;samples=0;held=false;pointAt=millis();target();}
bool solveCal(){
  float mx=0,my=0,px=0,py=0;for(int i=0;i<5;i++){mx+=rx[i];my+=ry[i];px+=tx[i];py+=ty[i];}mx/=5;my/=5;px/=5;py/=5;
  float xx=0,xy=0,yy=0,xt=0,yt=0,xu=0,yu=0;
  for(int i=0;i<5;i++){float x=rx[i]-mx,y=ry[i]-my,t=tx[i]-px,u=ty[i]-py;xx+=x*x;xy+=x*y;yy+=y*y;xt+=x*t;yt+=y*t;xu+=x*u;yu+=y*u;}
  float det=xx*yy-xy*xy;if(det<1e8f)return false;
  Cal candidate{};
  candidate.ax=(xt*yy-yt*xy)/det;candidate.bx=(yt*xx-xt*xy)/det;candidate.cx=px-candidate.ax*mx-candidate.bx*my;
  candidate.ay=(xu*yy-yu*xy)/det;candidate.by=(yu*xx-xu*xy)/det;candidate.cy=py-candidate.ay*mx-candidate.by*my;
  float err=0;for(int i=0;i<5;i++){float dx=candidate.ax*rx[i]+candidate.bx*ry[i]+candidate.cx-tx[i],dy=candidate.ay*rx[i]+candidate.by*ry[i]+candidate.cy-ty[i];err+=dx*dx+dy*dy;}
  Serial.printf("CAL RMS %.1f px\n",sqrtf(err/5));
  if(!validCal(candidate)||err/5>900)return false;
  cal=candidate;
  return true;
}
void finishCal(bool ok){
  calibrating=false;held=false;
  if(ok){calValid=true;saveConfig();Serial.println("CAL OK - saved");}
  else Serial.println("CAL CANCELLED - use UART c to retry");
  if(returnToSettings)showSettings();else layout();
}
bool lcdTest=false, touchDebug=false, periodicDebug=true;
void drawLcdTest();
void changeDisplay(){
  if(calibrating){finishCal(false);}
  rotation^=2;lcd.setRotation(rotation);lcd.setTextPadding(0);probeLcdScan();
  if(calValid){cal.ax=-cal.ax;cal.bx=-cal.bx;cal.cx=319-cal.cx;cal.ay=-cal.ay;cal.by=-cal.by;cal.cy=239-cal.cy;}
  saveConfig();Serial.printf("ROTATE: %d LCD=%dx%d\n",rotation,lcd.width(),lcd.height());if(lcdTest)drawLcdTest();else if(settings)showSettings();else layout();
}
void calibrationPoll(uint32_t now){
  if(now-calPollAt<20)return;calPollAt=now;
  if(now-pointAt>30000){finishCal(false);return;}
  TS_Point p=touch.getPoint();
  bool pressed=p.z>=300 && p.x>20 && p.x<4075 && p.y>20 && p.y<4075;
  if(waitRelease){
    if(pressed)releaseAt=0;
    else {if(!releaseAt)releaseAt=now;if(now-releaseAt>=100){waitRelease=false;releaseAt=0;}}
    return;
  }
  if(pressed){
    releaseAt=0;
    if(!calDown){calDown=true;calStart=now;samples=0;sumX=sumY=0;}
    if(now-calStart>=60 && samples<12){
      sumX+=p.x;sumY+=p.y;samples++;
      if(samples==3){lcd.fillRect(0,104,320,22,BG);lcd.setTextColor(TFT_GREEN,BG);lcd.drawCentreString("Release now",160,105,2);}
    }
    return;
  }
  if(!calDown)return;
  if(!releaseAt){releaseAt=now;return;}
  if(now-releaseAt<100)return;
  calDown=false;releaseAt=0;
  if(samples<3){lcd.fillRect(0,104,320,22,BG);lcd.setTextColor(TFT_WHITE,BG);lcd.drawCentreString("Hold for 1 second",160,105,2);return;}
  rx[cp]=sumX/samples;ry[cp]=sumY/samples;
  Serial.printf("CAL %d/5 raw %.0f %.0f\n",cp+1,rx[cp],ry[cp]);
  if(++cp<5){pointAt=now;target();return;}
  if(solveCal()){finishCal(true);return;}
  // No endless auto-restart: preserve previous valid calibration, allow manual retry.
  Serial.println("CAL FAILED - press c to retry");finishCal(false);
}
void debugReport(){
  Serial.printf("\n=== CYD FM V64 DEBUG | %s %s ===\n",__DATE__,__TIME__);
  Serial.printf("LCD driver: ILI9341 | V7 native canvas=320x240 | rotation=%d | actual=%dx%d | expected=320x240\n",rotation,lcd.width(),lcd.height());
  lcdSyncReport();
  Serial.printf("LCD size check: %s | TFT SPI requested=%.2f MHz actual=%.2f MHz (last slider write) | touch SPI separate\n",lcd.width()==320&&lcd.height()==240?"PASS":"FAIL",cydLcdSpiHz/1000000.0f,lcdSpiActualHz/1000000.0f);
  Serial.printf("EEPROM=%d calValid=%d calibrating=%d point=%d/5 stations=%u\n",eepromOK,calValid,calibrating,cp+1,stationCount);
  Serial.printf("CAL x=%.5f*X+%.5f*Y+%.2f y=%.5f*X+%.5f*Y+%.2f\n",cal.ax,cal.bx,cal.cx,cal.ay,cal.by,cal.cy);
  Serial.printf("FM=%d.%d RSSI=%u DMUTE=%u VOL=%u RDSready=%u RDSsync=%u stereo=%u phase=%d I2C=%d\n",freq/10,freq%10,r[10]&255,(r[2]>>14)&1,r[5]&15,(r[10]>>15)&1,(r[10]>>11)&1,(r[10]>>8)&1,phase,online);
  Serial.printf("RDS polls ready=%lu accepted=%lu rejected=%lu last=%lu ms | AGC=%u VOLEXT=%u AFCrail=%u\n",(unsigned long)rdsReadyPolls,(unsigned long)rdsAccepted,(unsigned long)rdsRejected,(unsigned long)lastRdsAt,(r[4]&0x0400)?0:1,(r[6]>>8)&1,(r[10]>>12)&1);
  rdsDiagnostics();
  for(int i=0;i<16;i++)Serial.printf("REG[%02X]=%04X%s",i,r[i],i%4==3?"\n":"  ");
  Serial.println("=== END DEBUG ===");
}
void drawLcdTest(){
  int w=lcd.width(),h=lcd.height();
  lcd.fillScreen(TFT_BLACK);lcd.setTextPadding(0);lcd.setTextColor(TFT_WHITE,TFT_BLACK);
  lcd.drawRect(0,0,w,h,TFT_WHITE);lcd.drawRect(3,3,w-6,h-6,TFT_GREEN);
  lcd.fillRect(8,8,24,24,TFT_RED);lcd.fillRect(w-32,8,24,24,TFT_GREEN);
  lcd.fillRect(8,h-32,24,24,TFT_CYAN);lcd.fillRect(w-32,h-32,24,24,TFT_YELLOW);
  lcd.drawString("TL",36,10,2);lcd.drawRightString("TR",w-36,10,2);
  lcd.drawString("BL",36,h-29,2);lcd.drawRightString("BR",w-36,h-29,2);
  lcd.drawCentreString("TOP",w/2,8,2);lcd.drawCentreString("BOTTOM",w/2,h-23,2);
  lcd.drawFastHLine(10,h/2,w-20,TFT_WHITE);lcd.drawFastVLine(w/2,32,h-64,TFT_WHITE);
  lcd.fillRect(w/2-95,h/2-35,190,70,TFT_BLACK);
  lcd.drawCentreString("USB LEFT <--",w/2,h/2-30,2);
  lcd.drawCentreString(String(w)+" x "+String(h)+" ROT "+String(rotation),w/2,h/2-8,2);
  lcd.drawCentreString("UART: r=flip, b=back",w/2,h/2+14,2);
  Serial.printf("LCD TEST rotation=%d %dx%d; verify all 4 corners and USB LEFT arrow\n",rotation,w,h);
}
// Network setup and keyboard run in the UI task. No credentials are printed.
enum NetPage { NET_HOME, NET_SCAN, NET_KEYS };
enum NetEdit { NET_PASS, NET_URL, NET_SSID };
static NetPage netPage=NET_HOME;
static NetEdit netEditKind=NET_PASS;
struct NetAP { String name; int rssi; bool open; };
static NetAP netAP[24];
static int netCount=0,netTop=0;
static bool netScanning=false,netShift=false,netSymbols=false,netShow=false,netConnecting=false;
static bool netLoaded=false;
static uint32_t netConnectAt=0;
static String netDraft,netDraftSSID,netMessage;
static const char* netRows[3][4]={
  {"1234567890","qwertyuiop","asdfghjkl","zxcvbnm"},
  {"1234567890","QWERTYUIOP","ASDFGHJKL","ZXCVBNM"},
  {"1234567890","!@#$%^&*()","-_=+[]{}\\|","`:;\"'<>,.?/~"}
};
static void netLoad(){
  if(netLoaded)return;netLoaded=true;Preferences p;
  if(p.begin("cydnet",true)){
    if(!NetRadio::ssid.length()){NetRadio::ssid=p.getString("ssid","");NetRadio::password=p.getString("pass","");}
    if(!NetRadio::url.length())NetRadio::url=p.getString("url","");p.end();
  }
}
static void netSave(bool wifi){
  Preferences p;if(!p.begin("cydnet",false))return;
  if(wifi){p.putString("ssid",NetRadio::ssid);p.putString("pass",NetRadio::password);}
  else p.putString("url",NetRadio::url);p.end();
}
static void drawNet(){
  netPage=NET_HOME;netRedraw=true;lcd.fillScreen(BG);textField(2,25,"INTERNET RADIO",GREEN,2);
  textField(27,15,"WiFi: 2.4 GHz ONLY",TFT_YELLOW,1);
  button(5,110,151,28,"WiFi SETUP");button(164,110,151,28,"STATION URL");
  button(5,172,98,30,"PLAY");button(111,172,98,30,"STOP");button(217,172,98,30,"FM");
  button(5,208,151,30,"VOL -");button(164,208,151,30,"VOL +");
}
static void netCancelScan(){
  if(netScanning)esp_wifi_scan_stop();WiFi.scanDelete();netScanning=false;
}
static void drawScan(){
  lcd.fillScreen(BG);textField(0,24,"WiFi - 2.4 GHz ONLY",TFT_YELLOW,2);
  if(netScanning)textField(48,30,"Scanning networks...",TFT_WHITE,2);
  else if(!netCount)textField(48,30,"No networks found",TFT_WHITE,2);
  else {
    for(int i=0;i<5&&netTop+i<netCount;i++){
      NetAP &ap=netAP[netTop+i];int y=29+i*32;
      lcd.fillRoundRect(4,y,312,29,4,PANEL);lcd.setTextColor(TFT_WHITE,PANEL);lcd.setTextPadding(0);
      lcd.drawString(ap.name.substring(0,27),10,y+3,2);
      lcd.drawRightString(String(ap.rssi)+" dBm "+(ap.open?"OPEN":"LOCK"),310,y+18,1);
    }
  }
  button(4,193,72,22,"UP");button(80,193,72,22,"DOWN");button(156,193,76,22,"SCAN");button(236,193,80,22,"BACK");
  button(4,218,312,21,"MANUAL SSID");
}
static void startScan(){
  if(NetRadio::busy.load())return;
  netConnecting=false;netMessage="";netCancelScan();WiFi.persistent(false);WiFi.mode(WIFI_STA);WiFi.disconnect(false);
  netPage=NET_SCAN;netCount=netTop=0;netScanning=true;drawScan();
  int n=WiFi.scanNetworks(true,false);if(n==WIFI_SCAN_FAILED){netScanning=false;drawScan();}
}
static void scanPoll(){
  if(!netScanning)return;int n=WiFi.scanComplete();if(n==WIFI_SCAN_RUNNING)return;
  netScanning=false;netCount=0;
  for(int i=0;i<n&&netCount<24;i++){
    String name=WiFi.SSID(i);if(!name.length())continue;int j=0;
    for(;j<netCount;j++)if(netAP[j].name==name)break;
    int rssi=WiFi.RSSI(i);bool open=WiFi.encryptionType(i)==WIFI_AUTH_OPEN;
    if(j==netCount){netAP[netCount++]={name,rssi,open};}else if(rssi>netAP[j].rssi){netAP[j].rssi=rssi;netAP[j].open=open;}
  }
  WiFi.scanDelete();for(int i=0;i<netCount;i++)for(int j=i+1;j<netCount;j++)if(netAP[j].rssi>netAP[i].rssi){NetAP a=netAP[i];netAP[i]=netAP[j];netAP[j]=a;}
  netTop=0;drawScan();
}
static void drawNetDraft(){
  String view=netDraft;
  if(netEditKind==NET_PASS&&!netShow){view="";for(unsigned i=0;i<netDraft.length();i++)view+='*';}
  if(view.length()>40)view=view.substring(view.length()-40);
  lcd.fillRect(3,31,314,27,BG);lcd.drawRect(3,31,314,27,BORDER);lcd.setTextColor(TFT_WHITE,BG);lcd.setTextPadding(0);lcd.drawString(view+"_",7,39,1);
}
static int keyboardMode(){return netSymbols?2:(netShift?1:0);}
static void drawKeyboard(){
  lcd.fillScreen(BG);textField(0,14,netEditKind==NET_URL?"DIRECT HTTP MP3 URL":"WiFi - 2.4 GHz ONLY",TFT_YELLOW,1);
  textField(14,16,netEditKind==NET_PASS?String("Password: ")+netDraftSSID.substring(0,25):netEditKind==NET_SSID?String("Network name"):String("Station address"),TFT_WHITE,1);
  drawNetDraft();
  for(int r=0;r<4;r++){
    const char *keys=netRows[keyboardMode()][r];int n=strlen(keys),w=320/n;
    for(int k=0;k<n;k++){char key[2]={keys[k],0};button(k*w+1,63+r*29,w-2,26,key);}
  }
  button(2,180,70,27,netShift?"ABC":"SHIFT");button(76,180,61,27,netSymbols?"ABC":"SYM");button(141,180,105,27,"SPACE");button(250,180,68,27,"DEL");
  button(2,210,78,28,netEditKind==NET_PASS?(netShow?"HIDE":"SHOW"):"CLEAR");button(84,210,97,28,"CANCEL");
  button(185,210,133,28,netEditKind==NET_PASS?"SAVE+CONNECT":netEditKind==NET_URL?"SAVE URL":"NEXT");
}
static void openKeyboard(NetEdit type,const String &initial){
  netPage=NET_KEYS;netEditKind=type;netDraft=initial;netShift=netSymbols=netShow=false;drawKeyboard();
}
static void connectWiFi(){
  if(NetRadio::busy.load()||!NetRadio::ssid.length())return;
  netCancelScan();NetRadio::state.store(NetRadio::IDLE);WiFi.persistent(false);WiFi.mode(WIFI_STA);WiFi.begin(NetRadio::ssid.c_str(),NetRadio::password.c_str());netConnecting=true;netConnectAt=millis();netMessage="Connecting WiFi...";drawNet();
}
static void keyboardTap(int x,int y){
  if(y>=63&&y<179){int r=(y-63)/29;const char* keys=netRows[keyboardMode()][r];int n=strlen(keys),w=320/n,k=x/w;
    unsigned limit=netEditKind==NET_PASS?64:netEditKind==NET_SSID?32:250;
    if(k<n&&netDraft.length()<limit){netDraft+=keys[k];drawNetDraft();}return;
  }
  if(y>=180&&y<207){
    if(x<74){netShift=!netShift;netSymbols=false;drawKeyboard();}
    else if(x<139){netSymbols=!netSymbols;drawKeyboard();}
    else if(x<248){unsigned limit=netEditKind==NET_PASS?64:netEditKind==NET_SSID?32:250;if(netDraft.length()<limit)netDraft+=' ';drawNetDraft();}
    else if(netDraft.length()){netDraft.remove(netDraft.length()-1);drawNetDraft();}return;
  }
  if(y<210)return;
  if(x<82){if(netEditKind==NET_PASS)netShow=!netShow;else netDraft="";drawKeyboard();return;}
  if(x<183){netDraft="";drawNet();return;}
  if(netEditKind==NET_SSID){if(netDraft.length()){netDraftSSID=netDraft;openKeyboard(NET_PASS,"");}return;}
  if(netEditKind==NET_URL){
    if(!netDraft.startsWith("http://")||netDraft.length()<=7){textField(14,16,"Use direct http:// MP3 stream",TFT_RED,1);return;}
    NetRadio::url=netDraft;netSave(false);netDraft="";drawNet();return;
  }
  NetRadio::ssid=netDraftSSID;NetRadio::password=netDraft;netDraft="";netSave(true);connectWiFi();
}
static void startNetScreen(){
  if(netScreen)return;
  if(phase||sweepActive||sweepRestore||analyzerMode||calibrating||rfQuiet||lcdTest){Serial.println("NET: return to idle FM first");return;}
  if(usbSense){Serial.println("NET: GPIO22 USB sense conflict. Disconnect external sense wiring and disable U first.");return;}
  if(rdsReady){rdsSprite.deleteSprite();rdsReady=false;}
  memoryReport("NET before WiFi");netLoad();netScreen=true;netExit=false;netRedraw=true;settings=false;held=false;volume();netMessage="";drawNet();
}
static void startNetPlay(){
  if(!netScreen)startNetScreen();
  if(!netScreen||netExit||netPage!=NET_HOME||NetRadio::busy.load())return;
  if(!NetRadio::ssid.length()){startScan();return;}
  if(!NetRadio::url.length()){openKeyboard(NET_URL,"http://");return;}
  netConnecting=false;netMessage="";netRedraw=true;
  if(!NetRadio::start()){netMessage="Unable to start stream";netRedraw=true;}
}
static void netPoll(){
  if(netExit&&!NetRadio::busy.load()){
    netCancelScan();netConnecting=false;WiFi.disconnect(false);WiFi.mode(WIFI_OFF);netDraft="";
    for(auto &ap:netAP)ap.name="";netCount=0;netScreen=false;netExit=false;held=false;
    rdsSprite.setColorDepth(16);rdsReady=(rdsSprite.createSprite(308,34)!=nullptr);memoryReport("FM after NET");volume();layout();return;
  }
  uint32_t now=millis();if(netPage==NET_SCAN)scanPoll();
  if(netConnecting&&!NetRadio::busy.load()){
    if(WiFi.status()==WL_CONNECTED){netConnecting=false;netMessage=String("WiFi OK: ")+WiFi.localIP().toString();netRedraw=true;}
    else if(now-netConnectAt>20000){netConnecting=false;WiFi.disconnect(false);netMessage="WiFi failed - check password";netRedraw=true;}
  }
  static uint32_t at=0;static int previousState=-1,previousGain=-1;
  if(netPage==NET_HOME&&(netRedraw||now-at>=400)){
    at=now;int st=NetRadio::state.load(),g=NetRadio::gain.load();
    if(netRedraw||st!=previousState){textField(43,22,NetRadio::busy.load()||st==NetRadio::FAILED?String(NetRadio::status()):netMessage.length()?netMessage:String("Stopped"),TFT_WHITE,1);previousState=st;}
    if(netRedraw){textField(67,18,String("SSID: ")+NetRadio::ssid.substring(0,30),TFT_WHITE,1);textField(87,20,NetRadio::url.substring(0,50),TFT_WHITE,1);}
    if(netRedraw||g!=previousGain){textField(141,25,String("Volume ")+g+"%",GREEN,2);previousGain=g;}
    netRedraw=false;
  }
  if(!calValid||netExit)return;
  static int x=0,y=0;
  if(touch.touched()){if(!held){held=true;TS_Point p=touch.getPoint();x=constrain(int(lroundf(cal.ax*p.x+cal.bx*p.y+cal.cx)),0,319);y=constrain(int(lroundf(cal.ay*p.x+cal.by*p.y+cal.cy)),0,239);}return;}
  if(!held)return;held=false;
  if(netPage==NET_KEYS){keyboardTap(x,y);return;}
  if(netPage==NET_SCAN){
    if(y>=193&&y<215){if(x>=236){netCancelScan();drawNet();}else if(x>=156)startScan();else if(!netScanning){netTop=constrain(netTop+(x<76?-5:5),0,max(0,netCount-5));drawScan();}return;}
    if(y>=218){netCancelScan();openKeyboard(NET_SSID,"");return;}
    if(!netScanning&&y>=29&&y<189){int i=netTop+(y-29)/32;if(i<netCount){netDraftSSID=netAP[i].name;openKeyboard(NET_PASS,netDraftSSID==NetRadio::ssid?NetRadio::password:String(""));}}return;
  }
  if(y>=110&&y<138){if(NetRadio::busy.load()){Serial.println("NET: stop playback before changing settings");return;}if(x<160)startScan();else openKeyboard(NET_URL,NetRadio::url.length()?NetRadio::url:String("http://"));return;}
  if(y>=172&&y<202){if(x<105)startNetPlay();else if(x<214){NetRadio::requestStop();if(netConnecting){netConnecting=false;WiFi.disconnect(false);netMessage="Stopped";netRedraw=true;}}else{netExit=true;NetRadio::requestStop();}}
  else if(y>=208){int v=NetRadio::gain.load();NetRadio::gain.store(constrain(v+(x<160?-5:5),0,100));}
}
static void netCommand(const String &line){
  if(line=="!fm"){if(netScreen){netExit=true;NetRadio::requestStop();}return;}
  if(line=="!stop"){NetRadio::requestStop();return;}
  if(line=="!net"){startNetScreen();return;}
  if(line=="!play"){startNetPlay();return;}
  if(line=="!status"){Serial.printf("NET %s, heap %u, gain %d%%\n",NetRadio::status(),ESP.getFreeHeap(),NetRadio::gain.load());return;}
  if(NetRadio::busy.load()){Serial.println("NET: stop stream first");return;}
  if(line.startsWith("!wifi ")){int sep=line.indexOf('|',6);if(sep<0){Serial.println("NET syntax: !wifi SSID|PASSWORD");return;}NetRadio::ssid=line.substring(6,sep);NetRadio::password=line.substring(sep+1);Serial.println("NET WiFi configured in RAM");}
  else if(line.startsWith("!url ")){String u=line.substring(5);if(!u.startsWith("http://")||u.length()>250){Serial.println("NET: direct HTTP MP3 URL required (max 250 chars)");return;}NetRadio::url=u;Serial.println("NET URL configured in RAM");}
  else Serial.println("NET: !wifi SSID|PASSWORD, !url http://..., !net, !play, !stop, !fm, !status");
}
void uartHelp(){Serial.println("UART: d=debug report, l=LCD test, r=rotate 180, b=radio, u=raw touch toggle, v=periodic log toggle, c=calibrate, x=cancel calibration/seek, +=seek up/stop, -=seek down/stop, n=next saved, p=previous saved, t=95.8 MHz, w=weak/normal seek, q=RF quiet test, f=audio FFT, s=RF waterfall, m=MAX toggle, M=MAX reset, P=FFT pause/resume, g/G=FFT display gain -/+ 5dB, [/]=volume -/+, z=mute, C=waterfall red/blue correction, J=waterfall smoothing toggle, </>=LCD SPI down/up, H=LCD scan sync toggle, h=LCD scan probe, E=RDS standard/verbose, R=restart RDS decoder, e=RDS/stereo diagnostics, T=stereo blend cycle, D=performance debug toggle, B=GPIO34 battery toggle, U=external USB detect toggle, ?=help");}
void uartCommand(char c){
  if(netScreen){if(c=='b'){netExit=true;NetRadio::requestStop();}return;}
  if((c=='<'||c=='>')&&analyzerMode){setLcdSpiIndex(lcdSpiIndex+(c=='>'?1:-1));return;}
  if(c=='H'){lcdSyncEnabled=lcdScanValid&&!lcdSyncEnabled;resetLcdSyncWait();lcdSyncReport();return;}
  if(c=='h'){probeLcdScan();return;}
  if(c=='e'){rdsDiagnostics();return;} // do not consume a group outside radioPoll
  if(c=='T'){
    if(!online||phase||sweepActive||sweepRestore||rdsResetPending){Serial.println("STEREO: radio busy/offline");return;}
    stereoBlend=(stereoBlend+1)&3;setRdsRegisters();if(!wr()){online=false;return;}
    nextRead=millis();dirty=true;Serial.printf("STEREO AUTO blend=%u threshold=%u dBuV\n",stereoBlend,stereoThresholds[stereoBlend]);return;
  }
  if(c=='R'){restartRds();return;}
  if(c=='E'){
    if(!online||phase||sweepActive||sweepRestore){Serial.println("RDS: radio busy/offline");return;}
    rdsResetPending=false;rdsVerbose=!rdsVerbose;setRdsRegisters();if(!wr()){online=false;return;}
    clearRds();nextRead=millis();dirty=true;rdsDiagnostics();return;
  }
  if(c=='x'&&!calibrating&&seeking&&phase){cancelSeek();return;}
  if(c=='C'){wfReverseRB=!wfReverseRB;initWfPalette();Serial.printf("WF COLOR RGB/BGR correction %s\n",wfReverseRB?"ON":"OFF");if(analyzerMode==1)audioWfPaint=0;return;}
  if(c=='B'){if(sweepActive||sweepRestore||calibrating){Serial.println("Stop RF/calibration first");return;}powerSense=!powerSense;powerAt=0;saveConfig();Serial.printf("POWER SENSE %s\n",powerSense?"ON":"OFF");if(!rfQuiet&&!settings&&!lcdTest)drawPower(true);return;}
  if(c=='U'){if(sweepActive||sweepRestore||calibrating){Serial.println("Stop RF/calibration first");return;}usbSense=!usbSense;if(usbSense)pinMode(USB_PIN,INPUT);powerAt=0;saveConfig();Serial.printf("USB external GPIO22 sensing %s (requires verified wiring)\n",usbSense?"ON":"OFF");if(!rfQuiet&&!settings&&!lcdTest)drawPower(true);return;}
  if(c=='J'&&analyzerMode==1){wfSmoothEnabled=!wfSmoothEnabled;wfSmoothReady=false;Serial.printf("WF SMOOTH %s\n",wfSmoothEnabled?"ON":"OFF");return;}
  if(c=='D'){perfEnabled=!perfEnabled;resetPerf();Serial.printf("PERF DEBUG %s\n",perfEnabled?"ON":"OFF");return;}
  if(analyzerMode==1){
    if(c=='['||c==']'||c=='z'){if(c=='z')muted=!muted;else vol=constrain(vol+(c==']'?1:-1),0,15);volume();queueConfigSave();wfSmoothReady=false;spectrumBars(false);Serial.printf("AUDIO VOL=%d MUTE=%d\n",vol,int(muted));return;}
    if(c=='g'||c=='G'){audioGainDb=constrain(audioGainDb+(c=='G'?5:-5),-20,30);wfSmoothReady=false;Serial.printf("FFT DISPLAY GAIN %+d dB (fixed scale)\n",audioGainDb);spectrumBars(false);return;}if(c=='P'){toggleAudioPause();return;}if(c=='m'){togglePeakHold();return;}if(c=='M'){resetPeakHold();Serial.println("FFT MAX reset");return;}}
  if(analyzerMode||sweepRestore){if(c=='b'){openAnalyzer(0);return;}if(c=='f'){openAnalyzer(1);return;}if(c=='s'){openAnalyzer(2);return;}if(c!='d'&&c!='v'&&c!='?')return;}
  switch(c){
    case 'f': if(!calibrating&&!settings&&!lcdTest)openAnalyzer(1);break;
    case 's': if(!calibrating&&!settings&&!lcdTest)openAnalyzer(2);break;
    case 'd': debugReport();break;
    case 'w': weakSeek=!weakSeek;SEEK_RSSI=weakSeek?8:12;SEEK_SNR=weakSeek?1:2;Serial.printf("SEEK mode=%s threshold=%u SNR=%u (applies to next seek)\n",weakSeek?"WEAK":"NORMAL",SEEK_RSSI,SEEK_SNR);break;
    case 'q':
      if(calibrating){Serial.println("Finish calibration first");break;}
      rfQuiet=!rfQuiet;held=false;digitalWrite(21,rfQuiet?LOW:HIGH);
      Serial.printf("RF QUIET %s - compare RSSI and RDS sync\n",rfQuiet?"ON":"OFF");
      if(!rfQuiet){if(lcdTest)drawLcdTest();else if(settings)showSettings();else layout();}break;
    case 'l': if(calibrating)finishCal(false);lcdTest=true;held=false;drawLcdTest();break;
    case 'b': lcdTest=false;held=false;layout();break;
    case 'u': touchDebug=!touchDebug;Serial.printf("TOUCH DEBUG %s\n",touchDebug?"ON":"OFF");break;
    case 'v': periodicDebug=!periodicDebug;Serial.printf("PERIODIC DEBUG %s\n",periodicDebug?"ON":"OFF");break;
    case 'r':changeDisplay();break;
    case 'x':if(calibrating)finishCal(false);break;
    case 'c':lcdTest=false;beginCal(settings);break;
    case 'n':stepStation(true);break;
    case 'p':stepStation(false);break;
    case '+':seek(true);break;
    case '-':seek(false);break;
    case 't':startTune(958);break;
    case '?':uartHelp();break;
  }
}
void powerPoll(){
  uint32_t now=millis();if(now-powerAt<1000)return;powerAt=now;
  usbPresent=usbSense&&digitalRead(USB_PIN)==HIGH;
  if(powerSense){if(!adcRunning){uint32_t sum=0;for(int i=0;i<16;i++)sum+=analogReadMilliVolts(BAT_PIN);int adcMv=int(sum/16);int mv=adcMv*2;batteryMv=(mv>=2400&&mv<=4400)?((mv+5)/10)*10:-1;
      Serial.printf("POWER GPIO34=%d mV VBAT=%d mV (assumes onboard 1:1 divider) USB=%s\n",adcMv,batteryMv,usbSense?(usbPresent?"ON":"OFF"):"N/A");}
    else Serial.printf("POWER VBAT=%d mV cached during audio DMA USB=%s\n",batteryMv,usbSense?(usbPresent?"ON":"OFF"):"N/A");}
  else batteryMv=-1;
  if(!rfQuiet&&!calibrating&&!settings&&!lcdTest)drawPower();
}
// Bounded I2C transactions and asynchronous receiver reinitialization.
void recoverRadio(){
  static int step=0,target=958;static uint32_t due=0;uint32_t now=millis();
  if(online){step=0;return;}if(int32_t(now-due)<0)return;
  if(step==0){rdsResetPending=false;target=(sweepActive||sweepRestore)?sweepOriginal:(seekStopFreq?seekStopFreq:(seeking?originFreq:freq));phase=0;seeking=false;seekCancelled=false;restorePending=volumePending=false;
    sweepActive=sweepRestore=sweepPicked=false;if(analyzerMode==2)openAnalyzer(0);freq=target;
    Serial.println("RADIO RECOVERY: reset Si4703");Wire.end();pinMode(RST_PIN,OUTPUT);digitalWrite(RST_PIN,LOW);pinMode(SDA_PIN,OUTPUT);digitalWrite(SDA_PIN,LOW);step=1;due=now+3;return;}
  if(step==1){digitalWrite(RST_PIN,HIGH);step=2;due=now+3;return;}
  if(step==2){pinMode(SDA_PIN,INPUT_PULLUP);Wire.begin(SDA_PIN,SCL_PIN,100000);Wire.setTimeOut(30);if(rd()){r[7]=0x8100;if(wr()){step=3;due=now+500;return;}}}
  if(step==3&&rd()){r[2]=0xC801;if(wr()){step=4;due=now+110;return;}}
  if(step==4&&rd()&&(r[2]&1)&&((r[1]>>6)&15)==9){r[2]|=0xC000;setRdsRegisters();r[5]=(uint16_t(SEEK_RSSI)<<8)|0x0010|vol;if(muted)r[2]&=~0x4000;r[6]=(r[6]&~0x01ff)|(uint16_t(SEEK_SNR)<<4);if(wr()){online=true;step=0;notice("Radio recovered");startTune(target);return;}}
  step=0;due=now+2000;Serial.println("RADIO RECOVERY: retry in 2s");
}
void setup(){
  // Buffered UART prevents the once-per-second diagnostic burst blocking LCD updates.
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);Serial.println("CYD FM RADIO V64.0 - GPIO19/18/23");
  initAudioLog();analogReadResolution(12);analogSetPinAttenuation(AUDIO_PIN,ADC_11db);analogSetPinAttenuation(BAT_PIN,ADC_11db);initWfPalette();
  pinMode(5,OUTPUT);digitalWrite(5,HIGH);pinMode(21,OUTPUT);digitalWrite(21,HIGH);
  loadConfig();if(usbSense)pinMode(USB_PIN,INPUT);
  pinMode(15,OUTPUT);digitalWrite(15,HIGH);pinMode(33,OUTPUT);digitalWrite(33,HIGH);
  touchBus.begin(25,39,32,33);touch.begin(touchBus);touch.setRotation(0);
  applyDisplay();rdsSprite.setColorDepth(16);rdsReady=(rdsSprite.createSprite(308,34)!=nullptr);lcd.fillScreen(BG);textField(0,32,"CYD FM RADIO V64.0",TFT_WHITE,2);
  pinMode(RST_PIN,OUTPUT);digitalWrite(RST_PIN,LOW);pinMode(SDA_PIN,OUTPUT);digitalWrite(SDA_PIN,LOW);delay(2);digitalWrite(RST_PIN,HIGH);delay(2);pinMode(SDA_PIN,INPUT_PULLUP);
  Wire.begin(SDA_PIN,SCL_PIN,100000);Wire.setTimeOut(30);online=rd();Serial.printf("Si4703 I2C: %s\n",online?"OK":"ERROR");
  if(online){r[7]=0x8100;online=wr();delay(500);online=online&&rd();if(online){r[2]=0xC801;online=wr();delay(110);online=online&&rd();}if(online){r[2]|=0xC000;setRdsRegisters(); // RDS enable, selected mode, polling
    r[5]=(uint16_t(SEEK_RSSI)<<8)|0x0010|vol;if(muted)r[2]&=~0x4000;r[6]=(r[6]&~0x01ff)|(uint16_t(SEEK_SNR)<<4);online=wr();startTune(freq);}}
  if(calValid)layout();else beginCal();
  powerAt=millis()-1000u;powerPoll();
  memoryReport("BOOT");uartHelp();debugReport();
}
void loop(){
  uint32_t now=millis();if(analyzerMode){uint32_t t=micros();if(perfLoopSeen)perf.loop.add(t-perfLoopAt);perfLoopAt=t;perfLoopSeen=true;}static uint32_t diag=0,lastUi=0,down=0;static int x=0,y=0;
  if(periodicDebug&&!analyzerMode&&now-diag>=2000){diag=now;Serial.printf("V64 FM=%d.%d RSSI=%u VOL=%u DMUTE=%u POWER=%04X STATUS=%04X READCHAN=%u CHIP=%04X CFG2=%04X CFG3=%04X\n",freq/10,freq%10,r[10]&255,r[5]&15,(r[2]>>14)&1,r[2],r[10],r[11]&1023,r[1],r[5],r[6]);}
  if(!netScreen){recoverRadio();radioPoll();powerPoll();} // separate FM and internet resources
  static uint32_t rfDiag=0;
  if(now-rfDiag>=2000){rfDiag=now; if(periodicDebug&&!sweepActive&&!sweepRestore)rdsDiagnostics();if(periodicDebug&&analyzerMode==1)lcdSyncReport(); if(periodicDebug&&!analyzerMode)Serial.printf("RF RSSI=%u AFCrail=%u RDSsync=%u readyPolls=%lu accepted=%lu rejected=%lu PSmask=%X RTmask=%04X quiet=%d\n",r[10]&255,(r[10]>>12)&1,(r[10]>>11)&1,(unsigned long)rdsReadyPolls,(unsigned long)rdsAccepted,(unsigned long)rdsRejected,mask,rtMask,rfQuiet);}
  while(Serial.available()){
    static String line;static bool extended=false;
    char ch=Serial.read();
    if(extended){if(ch=='\r'||ch=='\n'){extended=false;netCommand(line);line="";}else if(line.length()<512)line+=ch;else{extended=false;line="";}}
    else if(ch=='!'){line="!";extended=true;}else if(ch!='\r'&&ch!='\n')uartCommand(ch);
  }
  if(netScreen){netPoll();return;}
  if(configSavePending&&!phase&&!sweepActive&&!sweepRestore&&!calibrating&&!held&&!rfQuiet&&uint32_t(millis()-configChangedAt)>=CONFIG_SAVE_DELAY)saveConfig();
  if(rfQuiet)return; // isolate receiver from display refresh and touch SPI activity
  static uint32_t rawAt=0;
  if(touchDebug&&now-rawAt>=200){rawAt=now;TS_Point p=touch.getPoint();if(p.z>=300)Serial.printf("TOUCH raw X=%d Y=%d Z=%d mapped X=%.1f Y=%.1f\n",p.x,p.y,p.z,cal.ax*p.x+cal.bx*p.y+cal.cx,cal.ay*p.x+cal.by*p.y+cal.cy);}
  if(lcdTest)return;
  if(!calibrating)analyzerPoll(now);reportPerf();
  if(calibrating){calibrationPoll(now);return;}
  if(!calValid){if(now-lastUi>=150){lastUi=now;dirty=false;draw();}return;} // UART c can retry
  if(touch.touched()){
    if(!held){held=true;down=now;TS_Point p=touch.getPoint();x=constrain(int(lroundf(cal.ax*p.x+cal.bx*p.y+cal.cx)),0,319);y=constrain(int(lroundf(cal.ay*p.x+cal.by*p.y+cal.cy)),0,239);
      spiSliderHeld=analyzerMode&&y>=226&&x>=SPI_SLIDER_LEFT-12&&x<=SPI_SLIDER_RIGHT+12;
      if(spiSliderHeld){setLcdSpiIndex(spiSliderIndexAt(x));return;}
    }else if(spiSliderHeld){TS_Point p=touch.getPoint();if(p.z>=300){int sx=constrain(int(lroundf(cal.ax*p.x+cal.bx*p.y+cal.cx)),0,319);setLcdSpiIndex(spiSliderIndexAt(sx));}return;}
  }else if(held){held=false;
    if(spiSliderHeld){spiSliderHeld=false;return;}
    if(analyzerMode){
      if(analyzerMode==1&&y<30&&x<52){toggleAudioPause();}
      else if(analyzerMode==1&&y<30&&x>=54&&x<107){if(now-down>=650){resetPeakHold();Serial.println("FFT MAX reset");}else togglePeakHold();}
      else if(y<30&&x>=109&&x<234){if(x>=190)openAnalyzer(0);else if(x>=156)openAnalyzer(2);else openAnalyzer(1);}
      else if(analyzerMode==2&&sweepActive&&x>=10&&x<310&&y>=35&&y<=101){
        int ch=rfBarChannel(x);
        if(ch<0){analyzerFooter("Not scanned yet - try again");return;}
        sweepOriginal=875+ch;sweepPicked=true;muted=false;
        Serial.printf("RF SELECT: %d.%d MHz RSSI=%u\n",sweepOriginal/10,sweepOriginal%10,sweepBins[ch]);
        openAnalyzer(0);notice("Tuning selected RF station");
      }return;}

    if(sweepRestore)return;
    if(settings){
      if(x>=12&&x<308&&y>=48&&y<86)beginCal(true);
      else if(x>=12&&x<308&&y>=96&&y<134)changeDisplay();
      else if(x>=12&&x<308&&y>=144&&y<178)startNetScreen();
      else if(x>=12&&x<308&&y>=202&&y<236)layout();
      return;
    }
    if(y>=2&&y<25&&x>=4&&x<89){openAnalyzer(1);return;}
    if(y>=2&&y<25&&x>=92&&x<140){startNetScreen();return;}
    if(y<28&&x>=145&&x<233){showSettings();return;}
    if(x<187){
      if(y>=RADIO_TUNE_Y&&y<RADIO_TUNE_Y+RADIO_BUTTON_H){if(seeking&&phase)cancelSeek();else if(x<49)seek(false);else if(x<94)startTune(freq<=875?1080:freq-1);else if(x<139)startTune(freq>=1080?875:freq+1);else seek(true);}
      else if(y>=RADIO_VOL_Y&&y<RADIO_VOL_Y+RADIO_BUTTON_H){if(x<65)vol=max(0,vol-1);else if(x<126)muted=!muted;else vol=min(15,vol+1);volume();queueConfigSave();}
    }else if(x>=190){
      if(y>=87&&y<187){int i=listTop+(y-87)/20;if(i<stationCount)selectStation(i);}
      else if(y>=190&&y<212){stepStation(x>=253);}
      else if(y>=214){if(x<253)addStation();else deleteStation();}
    }dirty=true;
  }
  if(now-lastUi>=150){lastUi=now;dirty=false;serviceRdsBeforeWork(20);draw();radioPoll();}
}
