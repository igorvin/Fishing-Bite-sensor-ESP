#include "HubCore.h"
#include "HubRender.h"
#include "DriverSession.h"
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
using namespace hub;
static int count=0;
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
#define TEST(name,...) do {__VA_ARGS__; ++count;std::printf("PASS: %s\n",name);}while(0)
Event event(uint8_t rod,uint8_t type,uint32_t at,const char* name="ПРУД"){Event e;e.mac={2,0,0,0,0,rod};std::strncpy(e.name,name,16);e.type=type;e.battery=64;e.delta=.12f;e.at=at;return e;}
WirePacket packet(){WirePacket p{};std::strcpy(p.rodName,"ПРУД");p.eventType=1;p.batteryPct=64;p.deltaG=.1f;return p;}
// Reproduces GrayOLED's resource behavior: begin allocates a bus object even
// when initialization subsequently fails; only the destructor releases it.
struct FakeBus {
 inline static int live=0,peak=0;
 FakeBus(){++live;peak=std::max(peak,live);}~FakeBus(){--live;}
};
struct FakeDisplay {
 inline static int live=0,peak=0;
 FakeBus* bus=nullptr;
 FakeDisplay(){++live;peak=std::max(peak,live);}
 ~FakeDisplay(){delete bus;--live;}
 bool begin(bool success){bus=new FakeBus;return success;}
};
int main(){
 TEST("oled-retry-releases-successful-and-partial-driver",{
  {
   DriverSession<FakeDisplay> session;
   for(int i=0;i<64;++i){bool success=i%3!=2;
    bool ready=session.begin([](){return new FakeDisplay;},[success](FakeDisplay& d){return d.begin(success);});
    CHECK(ready==success);CHECK(FakeDisplay::live==(success?1:0));CHECK(FakeBus::live==(success?1:0));
   }
  }
  CHECK(FakeDisplay::live==0&&FakeBus::live==0);CHECK(FakeDisplay::peak==1&&FakeBus::peak==1);
  DriverSession<FakeDisplay> failedAllocation;
  CHECK(!failedAllocation.begin([]()->FakeDisplay*{return nullptr;},[](FakeDisplay& d){return d.begin(true);}));
 });
 TEST("wire-size-and-valid-decode",{
  auto p=packet();Event e;uint8_t mac[]={2,0,0,0,0,1};CHECK(sizeof(p)==22);CHECK(decode((uint8_t*)&p,22,mac,123,e));CHECK(e.type==1&&e.battery==64&&e.at==123);CHECK(!std::strcmp(e.name,"ПРУД"));
 });
 TEST("reject-invalid-packets",{
  auto p=packet();Event e;uint8_t mac[]={2,0,0,0,0,1};CHECK(!decode((uint8_t*)&p,21,mac,0,e));CHECK(!decode(nullptr,22,mac,0,e));
  p.eventType=0;CHECK(!decode((uint8_t*)&p,22,mac,0,e));p.eventType=4;CHECK(!decode((uint8_t*)&p,22,mac,0,e));p.eventType=1;
  p.batteryPct=101;CHECK(!decode((uint8_t*)&p,22,mac,0,e));p.batteryPct=64;p.deltaG=-1;CHECK(!decode((uint8_t*)&p,22,mac,0,e));p.deltaG=std::numeric_limits<float>::quiet_NaN();CHECK(!decode((uint8_t*)&p,22,mac,0,e));p.deltaG=std::numeric_limits<float>::infinity();CHECK(!decode((uint8_t*)&p,22,mac,0,e));
 });
 TEST("bounded-nonterminated-name",{
  auto p=packet();std::memset(p.rodName,'A',16);Event e;uint8_t mac[]={2,0,0,0,0,1};CHECK(decode((uint8_t*)&p,22,mac,0,e));CHECK(std::strlen(e.name)==16);CHECK(e.name[16]==0);
 });
 TEST("utf8-name-safety-and-fallback",{
  char raw[16]{};char name[17];std::memcpy(raw,"  ЁЖ  ",8);cleanName(raw,name);CHECK(!std::strcmp(name,"ЁЖ"));
  std::memset(raw,0,16);cleanName(raw,name);CHECK(!std::strcmp(name,"ДАТЧИК"));
  std::memset(raw,'A',16);raw[15]=char(0xd0);cleanName(raw,name);CHECK(name[15]=='?'&&name[16]==0);
  uint32_t cp;CHECK(utf8("Ё",2,cp)==2&&cp==0x401);CHECK(utf8("\xc0\x80",2,cp)==0);CHECK(utf8("\xed\xa0\x80",3,cp)==0);CHECK(utf8("\xf4\x90\x80\x80",4,cp)==0);
 });
 TEST("rx-ring-fifo-and-overflow",{
  Ring<int,3> q;CHECK(q.push(1)&&q.push(2)&&q.push(3));CHECK(!q.push(4));int x;CHECK(q.pop(x)&&x==1);CHECK(q.push(5));CHECK(q.pop(x)&&x==2);CHECK(q.pop(x)&&x==3);CHECK(q.pop(x)&&x==5);CHECK(!q.pop(x));
 });
 TEST("mac-identity-not-name",{
  Model m;m.begin(0);m.ingest(event(1,1,10,"SAME"),10);m.ingest(event(2,1,20,"SAME"),20);CHECK(m.rodCount()==2);CHECK(m.rod(0).mac!=m.rod(1).mac);
 });
 TEST("rod-capacity-retains-stable-ids",{
  Model m;m.begin(0);for(uint8_t i=1;i<=8;++i)CHECK(m.ingest(event(i,1,i*10),i*10).accepted);CHECK(!m.ingest(event(9,1,100),100).accepted);CHECK(m.rodCount()==8&&m.registryDrops==1);CHECK(m.rod(0).mac[5]==1);
 });
 TEST("continuation-coalesces-without-extending-alert",{
  Model m;m.begin(0);CHECK(m.ingest(event(1,1,100),100).newEpisode);for(uint32_t t=300;t<=3900;t+=200){CHECK(!m.ingest(event(1,2,t),t).newEpisode);m.tick(t);}CHECK(m.historyCount()==1);CHECK(m.history(0).type==2);CHECK(!m.alert().valid);
 });
 TEST("maximum-sensor-repeat-includes-fresh-sample-jitter",{
  Model m;m.begin(0);m.ingest(event(1,1,100),100);
  for(uint32_t t:{2101u,4110u,6120u}){m.tick(t);auto result=m.ingest(event(1,2,t),t);CHECK(!result.newEpisode&&!result.motor);}
  CHECK(m.historyCount()==1);CHECK(!m.alert().valid);
  CHECK(m.ingest(event(1,1,6130),6130).newEpisode);CHECK(m.historyCount()==2);
 });
 TEST("continuation-after-gap-becomes-new-episode",{
  Model m;m.begin(0);m.ingest(event(1,1,100),100);CHECK(m.ingest(event(1,2,2701),2701).newEpisode);CHECK(m.historyCount()==2);
 });
 TEST("multiple-rods-display-fifo",{
  Model m;m.begin(0);m.ingest(event(1,1,100),100);m.ingest(event(2,1,200),200);m.ingest(event(3,1,300),300);CHECK(m.alert().rod==0);m.tick(3600);CHECK(m.alert().rod==1);m.tick(7100);CHECK(m.alert().rod==2);CHECK(m.historyCount()==3);
 });
 TEST("bite-preempts-low-battery-and-retains-warning",{
  Model m;m.begin(0);m.ingest(event(1,3,100),100);m.ingest(event(2,1,200),200);CHECK(m.alert().rod==1&&m.alert().type==1);m.tick(3700);CHECK(m.alert().rod==0&&m.alert().type==3);
 });
 TEST("newer-bite-replaces-stale-warning-for-same-rod",{
  Model m;m.begin(0);auto low=event(1,3,100);low.battery=10;m.ingest(low,100);m.ingest(event(1,1,200),200);CHECK(m.alert().type==1);m.tick(3700);CHECK(!m.alert().valid);CHECK(m.historyCount()==2);
 });
 TEST("low-battery-does-not-steal-motion-history",{
  Model m;m.begin(0);m.ingest(event(1,1,100),100);m.ingest(event(1,3,200),200);m.ingest(event(1,2,300),300);CHECK(m.historyCount()==2);CHECK(m.history(0).type==3);CHECK(m.history(1).type==2);CHECK(!m.ingest(event(1,3,400),400).newEpisode);
 });
 TEST("bounded-journal-overwrites-oldest",{
  Model m;m.begin(0);for(int i=0;i<15;++i)m.ingest(event(1,1,uint32_t(10+i*10)),uint32_t(10+i*10));CHECK(m.historyCount()==12&&m.historyOverwrites==3);CHECK(m.history(0).at==150&&m.history(11).at==40);
 });
 TEST("minimal-boot-screen-off-without-auto-wake",{ Model m;m.begin(0);CHECK(m.power(19999)==Power::On);CHECK(m.power(20000)==Power::Off); });
 TEST("power-off-not-reset-by-auto-pages",{
  Model m;m.begin(100);CHECK(m.power(20099)==Power::On);CHECK(m.power(20100)==Power::Off);for(uint32_t t=100;t<=120100;t+=1000){m.tick(t);m.view(t);}CHECK(m.power(120100)==Power::Off);m.ingest(event(1,1,120101),120101);CHECK(m.power(120101)==Power::On);
 });
 TEST("rollover-alert-and-power",{
  Model m;uint32_t start=0xfffffff0u;m.begin(start);m.ingest(event(1,1,start),start);m.tick(start+3500u);CHECK(!m.alert().valid);CHECK(m.power(start+120000u)==Power::Off);
 });
 TEST("manual-navigation-expires-and-alert-wins",{
  Model m;m.begin(0);m.select(Screen::Service,0,100);CHECK(m.view(101).screen==Screen::Service);m.ingest(event(1,1,200),200);CHECK(m.view(201).screen==Screen::Alert);m.tick(3700);CHECK(m.view(3700).screen==Screen::Service);m.tick(30100);CHECK(m.view(30100).screen==Screen::Summary);
 });
 TEST("buttonless-list-and-history-pagination",{
  Model m;m.begin(0);for(int i=1;i<=4;++i)m.ingest(event(uint8_t(i),1,uint32_t(i)),uint32_t(i));for(uint32_t t=4000;t<20000;t+=4000)m.tick(t);
  CHECK(m.view(24000).screen==Screen::Summary);CHECK(m.power(24000)==Power::Off);m.select(Screen::List,1,24001);CHECK(m.view(24002).screen==Screen::List&&m.view(24002).page==1);
 });
 TEST("motor-patterns-are-bounded-and-no-retrigger",{
  Motor m;CHECK(m.start(2,100));CHECK(!m.start(2,200));CHECK(m.tick(899));CHECK(!m.tick(900));CHECK(!m.start(1,901));CHECK(m.start(3,1100));CHECK(m.tick(1249));CHECK(!m.tick(1250));CHECK(m.busy());CHECK(m.tick(1370));CHECK(!m.tick(1520));CHECK(!m.busy());
 });
 TEST("bite-motor-preempts-low-battery-pattern",{
  Motor m;CHECK(m.start(3,100));CHECK(m.tick(200));CHECK(m.start(2,240));CHECK(!m.start(3,241));CHECK(m.tick(1039));CHECK(!m.tick(1040));
 });
 TEST("motor-rollover",{
  Motor m;uint32_t t=0xfffffff0u;CHECK(m.start(1,t));CHECK(m.tick(t+299));CHECK(!m.tick(t+300));
 });
 TEST("battery-invalid-is-not-zero-percent",{
  CHECK(batteryPercent(.62f)==-1);CHECK(batteryPercent(5.f)==-1);CHECK(batteryPercent(std::numeric_limits<float>::quiet_NaN())==-1);CHECK(batteryPercent(4.2f)==100);CHECK(batteryPercent(3.7f)==40);
 });
 TEST("renderer-empty-and-utf8-screens",{
  Model m;m.begin(0);Frame empty=render(m,0,-1);bool lit=false;for(uint8_t b:empty.bytes)lit|=b!=0;CHECK(lit);
  auto e=event(1,1,100,"ЁЖИК-ДЛИННЫЙ");m.ingest(e,100);Frame alert=render(m,100,78);CHECK(alert.bytes!=empty.bytes);m.tick(3600);m.select(Screen::History,0,3600);CHECK(render(m,3600,78).bytes!=alert.bytes);
  CHECK(glyph(0x401)!=glyph('?'));CHECK(glyph(0x451)==glyph(0x401));CHECK(glyph(0x1f600)==glyph('?'));
 });
 TEST("renderer-respects-text-region",{
  Frame f;f.text("ДЛИННОЕ ИМЯ С Ё",10,10,35,1);const Frame& cf=f;for(int y=0;y<64;++y)for(int x=0;x<128;++x)if(cf.pixel(x,y))CHECK(x>=10&&x<45&&y>=10&&y<17);
 });
 TEST("continuations-do-not-rewake-expired-alert",{ Model m;m.begin(0);m.ingest(event(1,1,100),100);for(uint32_t t=300;t<8000;t+=200){m.tick(t);auto r=m.ingest(event(1,2,t),t);CHECK(!r.newEpisode);if(t>=3700)CHECK(m.power(t)==Power::Off);} });
 TEST("registration-does-not-create-motion-or-wake",{
  Model m;m.begin(0);uint8_t mac[6]={2,0,0,0,0,1};char name[16]="Rod";
  CHECK(m.registerRod(mac,name,false,0,21000)==0);CHECK(m.rodCount()==1&&m.historyCount()==0&&!m.alert().valid);CHECK(m.power(21000)==Power::Off);CHECK(!m.rod(0).batteryKnown);
  CHECK(m.registerRod(mac,name,true,70,10000)==0);CHECK(m.rodCount()==1&&m.rod(0).battery==70);
 });
 TEST("startup-control-strict-wire-validation",{
  uint8_t mac[6]={2,0,0,0,0,1};startup::Packet p,out;p.hubSession=10;
  CHECK(startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));
  CHECK(!startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p)-1,mac,out));
  p.version=2;CHECK(!startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));p.version=1;
  p.flags=8;CHECK(!startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));p.flags=0;
  p.kind=startup::Kind::Announce;p.sensorSession=20;p.hubSession=0;startup::copyName(p.name,"Ёжик");CHECK(startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));
  p.name[0]=char(0xc0);CHECK(!startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));std::memset(p.name,0,16);
  p.flags=startup::BatteryValid;p.battery=101;CHECK(!startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));p.battery=40;CHECK(startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));
  p={};p.kind=startup::Kind::Ack;p.sensorSession=20;p.hubSession=10;p.node=9;CHECK(!startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));p.node=1;CHECK(startup::decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,out));
 });
 TEST("startup-retries-exhaust-without-background-traffic",{
  uint8_t mac[6]={2,0,0,0,0,1};startup::Sensor s;s.begin(mac,20);
  CHECK(s.due(0));s.announce(0,"Rod",false,0);CHECK(!s.due(699));CHECK(s.due(700));s.announce(700,"Rod",false,0);s.announce(1400,"Rod",false,0);
  CHECK(!s.due(2100)&&!s.due(3600000)&&s.attempts()==3);
  startup::Packet d;d.hubSession=10;CHECK(s.receive(mac,d));CHECK(s.due(2101));s.announce(2101,"Rod",true,64);CHECK(!s.receive(mac,d));CHECK(!s.due(2102));
 });
 TEST("startup-ack-peer-and-session-binding",{
  uint8_t mac[6]={2,0,0,0,0,1},other[6]={2,0,0,0,0,2};startup::Sensor s;s.begin(mac,20);startup::Packet d;d.hubSession=10;CHECK(s.receive(mac,d));s.announce(0,"Rod",true,64);
  startup::Packet ack;ack.kind=startup::Kind::Ack;ack.hubSession=10;ack.sensorSession=20;ack.node=1;
  CHECK(!s.receive(other,ack));ack.sensorSession=21;CHECK(!s.receive(mac,ack));ack.sensorSession=20;ack.hubSession=11;CHECK(!s.receive(mac,ack));ack.hubSession=10;
  CHECK(s.receive(mac,ack)&&s.confirmed()&&s.node()==1&&!s.due(999999));CHECK(!s.receive(mac,d));
  d.hubSession=11;CHECK(s.receive(mac,d)&&!s.confirmed());s.announce(1000,"Rod",true,64);CHECK(!s.receive(mac,ack));ack.hubSession=11;CHECK(s.receive(mac,ack));
 });
 TEST("startup-ack-first-and-old-discovery-do-not-restart",{ uint8_t mac[6]={2,0,0,0,0,1};startup::Sensor s;s.begin(mac,20);s.announce(0,"Rod",false,0);startup::Packet ack;ack.kind=startup::Kind::Ack;ack.hubSession=10;ack.sensorSession=20;ack.node=1;CHECK(s.receive(mac,ack));startup::Packet d;d.hubSession=10;CHECK(!s.receive(mac,d)&&s.confirmed());d.hubSession=11;CHECK(s.receive(mac,d));d.hubSession=10;CHECK(!s.receive(mac,d)); });
 TEST("startup-discovery-bounded-and-legacy-independent",{
  startup::Discovery d;d.begin(10,0);CHECK(d.due(0));CHECK(d.take().kind==startup::Kind::Discover);CHECK(!d.due(1199));CHECK(d.due(1200));d.take();CHECK(d.due(2400));d.take();CHECK(!d.due(8000)&&!d.due(999999));
  startup::Packet hello;hello.kind=startup::Kind::Announce;hello.sensorSession=20;CHECK(d.accepts(hello));hello.hubSession=11;CHECK(!d.accepts(hello));hello.hubSession=10;CHECK(d.accepts(hello));auto ack=d.ack(hello,1);CHECK(ack.hubSession==10&&ack.sensorSession==20&&ack.node==1);
 });
 TEST("legacy-transmitted-name-keeps-utf8-prefix",{ WirePacket p{};startup::copyName(p.rodName,"ЁЖИК-ДЛИННЫЙ");p.eventType=1;p.batteryPct=64;p.deltaG=.02f;uint8_t mac[6]={2,0,0,0,0,1};Event e;CHECK(startup::nameValid(p.rodName));CHECK(decode(reinterpret_cast<uint8_t*>(&p),sizeof(p),mac,10,e));CHECK(std::strchr(e.name,'?')==nullptr);CHECK(sizeof(p)==22); });
 TEST("startup-rollover-and-unknown-battery",{
  uint8_t mac[6]={2,0,0,0,0,1};startup::Sensor s;s.begin(mac,20);uint32_t t=0xffffff00u;s.announce(t,"Rod",false,0);CHECK(!s.due(t+699)&&s.due(t+700));
  CHECK(!startup::batteryKnown(.6f)&&!startup::batteryKnown(5.f)&&startup::batteryKnown(3.7f));char name[16];startup::copyName(name,"АБВГДЕЁЖЗ");CHECK(startup::nameValid(name));
 });
 TEST("startup-screen-shows-mac",{
  Model m;m.begin(0);Diagnostics a;a.radio=true;std::strcpy(a.mac,"AA:BB:CC:DD:EE:FF");Diagnostics b=a;std::strcpy(b.mac,"AA:BB:CC:DD:EE:00");
  CHECK(m.view(0).screen==Screen::Summary&&m.power(0)==Power::On);
  Frame fa=render(m,0,-1,a),fb=render(m,0,-1,b);bool bottomDiffers=false,topSame=true;
  for(int y=0;y<64;++y)for(int x=0;x<128;++x){bool diff=fa.pixel(x,y)!=fb.pixel(x,y);if(diff&&y>=57)bottomDiffers=true;if(diff&&y<57)topSame=false;}
  CHECK(bottomDiffers&&topSame);
  Diagnostics none;none.radio=true;CHECK(render(m,0,-1,none).bytes!=fa.bytes);
 });
 TEST("button-short-long-debounce",{
  Button b;b.begin(false,0);
  CHECK(b.update(true,10)==ButtonEvent::None&&b.update(false,30)==ButtonEvent::None&&b.update(false,200)==ButtonEvent::None);// 20 ms bounce ignored
  CHECK(b.update(true,1000)==ButtonEvent::None&&b.update(true,1050)==ButtonEvent::None);
  CHECK(b.update(false,1400)==ButtonEvent::None&&b.update(false,1450)==ButtonEvent::ShortPress);
  CHECK(b.update(true,2000)==ButtonEvent::None&&b.update(true,2050)==ButtonEvent::None&&b.update(true,3549)==ButtonEvent::None);
  CHECK(b.update(true,3550)==ButtonEvent::LongPress&&b.update(true,5000)==ButtonEvent::None);
  CHECK(b.update(false,5100)==ButtonEvent::None&&b.update(false,5150)==ButtonEvent::None);// release after long is silent
  Button held;held.begin(true,0);CHECK(held.update(true,5000)==ButtonEvent::None&&held.update(false,5100)==ButtonEvent::None&&held.update(false,5150)==ButtonEvent::None);
  Button wrap;uint32_t t=0xffffff00u;wrap.begin(false,t);wrap.update(true,t);wrap.update(true,t+50);CHECK(wrap.update(true,t+1549)==ButtonEvent::None&&wrap.update(true,t+1550)==ButtonEvent::LongPress);
 });
 TEST("low-battery-sleep-needs-three-valid-readings",{
  LowBatteryGuard g;CHECK(!g.update(true,3.29f)&&!g.update(true,3.2f)&&g.update(true,3.2f));
  LowBatteryGuard sag;CHECK(!sag.update(true,3.1f)&&!sag.update(true,3.1f)&&!sag.update(true,3.5f)&&!sag.update(true,3.1f));
  LowBatteryGuard absent;for(int i=0;i<10;++i)CHECK(!absent.update(batteryPercent(0.1f)>=0,0.1f));// no battery: never sleeps
  LowBatteryGuard edge;for(int i=0;i<10;++i)CHECK(!edge.update(true,3.30f));
 });
 TEST("button-sleep-after-release",{
  Button b;b.begin(false,0);b.update(true,1000);b.update(true,1050);
  CHECK(b.update(true,2550)==ButtonEvent::LongPress&&b.update(true,5049)==ButtonEvent::None);
  CHECK(b.update(true,5050)==ButtonEvent::SleepCue&&b.update(true,20000)==ButtonEvent::None);// never sleeps while held
  CHECK(b.update(false,20010)==ButtonEvent::None&&b.update(false,20060)==ButtonEvent::Sleep&&b.update(false,20200)==ButtonEvent::None);
  Button wake;wake.begin(true,0);// the wake press itself, however long, is not a sleep request
  CHECK(wake.update(true,9000)==ButtonEvent::None&&wake.update(false,9100)==ButtonEvent::None&&wake.update(false,9150)==ButtonEvent::None);
  wake.update(true,10000);wake.update(true,10050);CHECK(wake.update(false,10200)==ButtonEvent::None&&wake.update(false,10250)==ButtonEvent::ShortPress);
 });
 TEST("wake-needs-one-second-hold",{
  WakeConfirm w;w.begin(100);CHECK(w.update(true,1099)==WakeResult::Waiting&&w.update(true,1100)==WakeResult::Confirmed);
  w.begin(0);CHECK(w.update(true,300)==WakeResult::Waiting&&w.update(false,310)==WakeResult::Waiting&&w.update(false,360)==WakeResult::Rejected);
  w.begin(0);w.update(false,10);CHECK(w.update(true,40)==WakeResult::Waiting&&w.update(true,1000)==WakeResult::Confirmed);// contact bounce
  uint32_t t=0xffffff00u;w.begin(t);CHECK(w.update(true,t+999)==WakeResult::Waiting&&w.update(true,t+1000)==WakeResult::Confirmed);
 });
 TEST("mac-screen-30s-alert-priority-and-close",{
  Model m;m.begin(0);for(uint32_t t=0;t<=9000;t+=1000)m.tick(t);CHECK(m.power(9000)==Power::On);m.tick(21000);CHECK(m.power(21000)==Power::Off);
  m.select(Screen::Mac,0,10000);CHECK(m.view(10000).screen==Screen::Mac&&m.power(10000)==Power::On&&m.manual());
  m.ingest(event(1,1,12000),12000);CHECK(m.view(12000).screen==Screen::Alert);
  m.tick(15600);CHECK(m.view(15600).screen==Screen::Mac);
  m.tick(39999);CHECK(m.view(39999).screen==Screen::Mac);m.tick(40000);CHECK(!m.manual()&&m.power(48000)==Power::Off);
  m.select(Screen::Mac,0,50000);m.close(51000);CHECK(!m.manual()&&m.power(51000)==Power::Off);
  Diagnostics d;std::strcpy(d.mac,"AA:BB:CC:DD:EE:FF");m.select(Screen::Mac,0,52000);Frame f=render(m,52000,-1,d);
  int lit=0;for(int y=30;y<64;++y)for(int x=0;x<128;++x)lit+=f.pixel(x,y);CHECK(lit>300);
  Diagnostics none;Frame g=render(m,52000,-1,none);CHECK(g.bytes!=f.bytes);
 });
 std::printf("%d tests, 0 failed\n",count);
}
