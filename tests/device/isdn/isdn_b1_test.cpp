#include <set>
#include <map>
#include <functional>
// capi_test <hdlc|x75|x75e|x75l|speech|offer|two|busy|peer> <port>: plays drivers/isdn/hardware/avm/b1.c and a CAPI application
#include <86box/isdn.h>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>
#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>
#include <atomic>
#include <dlfcn.h>
#include <sys/socket.h>
#include <arpa/inet.h>
// one RTP packet in so many has an octet changed or is not sent
static std::atomic<int> harm{0},harmed{0};
extern "C" ssize_t sendto(int s,const void*d,size_t n,int f,const sockaddr*a,socklen_t l){static auto real=(ssize_t(*)(int,const void*,size_t,int,const sockaddr*,socklen_t))dlsym(RTLD_NEXT,"sendto");
 static thread_local unsigned r=12345;auto p=(const uint8_t*)d;if(int h=harm;h&&n==172&&p[0]==0x80){r=r*1103515245+12345;if((r>>16)%unsigned(h)==0){harmed++;if(r>>31)return ssize_t(n);std::vector<uint8_t>b(p,p+n);b[12+(r>>20)%160]^=0x24;return real(s,b.data(),n,f,a,l);}}
 return real(s,d,n,f,a,l);}
extern "C" void pclog(const char*f,...){va_list a;va_start(a,f);vfprintf(stdout,f,a);va_end(a);}
using C=std::chrono::steady_clock;using B=std::vector<uint8_t>;
static double since(C::time_point t){return std::chrono::duration<double>(C::now()-t).count();}
#define CHECK(x) do{if(!(x)){printf("FAIL line %d: %s\n",__LINE__,#x);fails++;}}while(0)
static int fails;
struct Card{isdn_b1_t*d;std::string n;bool pend=false;int up=0,irqs=0,spurious=0;
 void upd(){int e=0,i=isdn_b1_irq(d,&e);if(i&&(e||!up)){pend=true;CHECK(i==10);}up=i;}
 uint8_t in(int r){uint8_t v=isdn_b1_read(d,r);upd();return v;}void outp(int r,uint8_t v){isdn_b1_write(d,r,v);upd();}
 void pb(uint8_t v){auto t=C::now();while(!(in(3)&1))if(since(t)>2){CHECK(!"tx");return;}outp(1,v);}
 void pw(uint32_t v){for(int i=0;i<4;i++)pb(v>>(8*i));}
 uint8_t gb(){auto t=C::now();while(!(in(2)&1))if(since(t)>1){CHECK(!"rx not full");return 0;}return in(0);}
 uint32_t gw(){uint32_t v=0;for(int i=0;i<4;i++)v|=uint32_t(gb())<<(8*i);return v;}
 B gs(){B b(gw());for(auto&x:b)x=gb();return b;}void ps(const B&b){pw(b.size());for(auto x:b)pb(x);}
 void rst(){outp(16,0);outp(16,1);outp(16,0);}
 bool start(){ // b1_detect
  rst();if((in(2)&0xfc)||(in(3)&0xfc))return false;outp(2,2);if((in(2)&0xfe)!=2)return false;outp(2,0);outp(3,0);if((in(2)&0xfe)||(in(3)&0xfe))return false;
  for(int i=0;i<10;i++){pb(0);pw(0x80A00000);pw(i&1?0x20:0x21);pb(1);pw(0x80A00000);if((gw()&1)!=(i&1?0u:1u))return false;}
  pb(1);pw(0x80E00000);if((gw()&15)!=1)return false;
  // the serial EEPROM, as AVM's avmhard.dll reads it
  auto st=[&](uint32_t v){pb(0);pw(0x80A00000);pw(v);};auto ck=[&](int b){st(b|0x68);st(b|0x60);st(0x60);};auto op=[&](int c){for(int m=0x200;m;m>>=1){int b=!!(c&m);st(b|0x60);ck(b);}};
  auto cs=[&]{st(0x20);st(0x60);};uint8_t e[32],sum=0;cs();ck(0);
  for(int i=0;i<16;i++){op(0x180|i);int w=0;for(int m=0x8000;m;m>>=1){ck(0);pb(1);pw(0x80E00000);if(gw()&0x80)w|=m;}cs();e[2*i]=w>>8;e[2*i+1]=w;}
  op(0x100);cs();for(int i=1;i<32;i++)sum+=e[i];e[11]=0;
  if((e[1]&3)!=2||e[0]!=sum||std::string((char*)e+3)!="1000001"){puts("bad EEPROM");return false;}
  rst();pb(0xf0);for(int i=0;i<60000;i++)pb(rand());pb(0x72); // firmware that even ends like a poll
  outp(2,0);pb(0x21);pw(1);pb(0x21);pw(4);pb(0x21);pw(0x12345678); // config
  pb(0x72);if(gb()!=0x32)return false;
  outp(2,0);outp(16,80);outp(2,2);pb(0x11);pw(240);pw(8);pw(0);
  auto t=C::now();while(!pend)if(since(t)>1)return false;pend=false;irqs++;if(gb()!=0x27)return false;B v=gs();
  std::vector<std::string>s;for(size_t i=0;i<v.size();i+=v[i]+1)s.push_back(std::string(v.begin()+i+1,v.begin()+i+1+v[i]));
  printf("%s: driver %s card %s serial %s proto %s, %zu fields, profile %zu bytes channels %d\n",n.c_str(),s[0].c_str(),s[1].c_str(),s[3].c_str(),s[5].c_str(),s.size(),s[6].size(),s[6][2]);
  if(s.size()!=8||s[6].size()!=64||s[7][0]!=2)return false;
  for(t=C::now();!pend;upd())if(since(t)>1){puts("no RECEIVE_START");return false;}
  pend=false;irqs++;return gb()==0x23;}
 // application 1
 uint16_t mn=1;std::string log;B rx;std::vector<B>frames;uint32_t plci=0,ncci=0;int outstanding=0,conf=0,badinfo=0,window=0;bool active=false,down=false,gone=false;uint16_t reason=0xffff,cinfo=0xffff;std::string caller,called;uint16_t cip=0;B bproto;
 void reg(){pb(0x12);pw(1);pw(3072);pw(2);pw(7);pw(2048);}
 void msg(uint8_t c,uint8_t s,uint32_t id,B body,const B*data=nullptr){B m;uint16_t l=12+body.size();m={uint8_t(l),uint8_t(l>>8),1,0,c,s,uint8_t(mn),uint8_t(mn>>8)};mn++;for(int i=0;i<4;i++)m.push_back(id>>(8*i));m.insert(m.end(),body.begin(),body.end());pb(data?0x13:0x15);ps(m);if(data)ps(*data);}
 void data(const B&d){B b{0,0,0,0,uint8_t(d.size()),uint8_t(d.size()>>8),uint8_t(mn),uint8_t(mn>>8),0,0};outstanding++;msg(0x86,0x80,ncci,b,&d);}
 static uint32_t g(const B&m,size_t a,int n){uint32_t v=0;for(int i=0;i<n;i++)v|=uint32_t(m.at(a+i))<<(8*i);return v;}
 void poll(){upd();for(int k=0;k<64&&pend;k++){pend=false;irqs++;if(!(in(2)&1)){spurious++;continue;}one();}}
 void one(){uint8_t k=gb();if(k==0x25){CHECK(gw()==1);ncci=gw();window=gw();log+="NEW_NCCI ";return;}if(k==0x26){gw();uint32_t x=gw();log+=x==~0u?"RELEASED ":"FREE_NCCI ";if(x==~0u)gone=true;return;}
  if(k!=0x21&&k!=0x22){printf("odd byte %02x\n",k);fails++;return;}
  CHECK(gw()==1);B m=gs(),d;if(k==0x22)d=gs();CHECK(g(m,0,2)==m.size());if(hook){hook(m,d);return;}uint8_t c=m[4],s=m[5];uint32_t id=g(m,8,4);char t[40];
  if(c==0x86){if(s==0x81){outstanding--;conf++;if(g(m,14,2))badinfo++;}else{CHECK(d.size()==g(m,16,2));frames.push_back(d);rx.insert(rx.end(),d.begin(),d.end());
    // the handle is a free one of the 7 buffers registered; some are answered late
    unsigned h=g(m,18,2);CHECK(h<7&&!owed.count(h));owed.insert(h);most=std::max(most,h);if(owed.size()>3){h=*owed.begin();owed.erase(h);msg(0x86,0x83,id,{uint8_t(h),0});}}return;}
  snprintf(t,40,"%02x.%02x ",c,s);log+=t;
  if(s==0x81){if(c==2){cinfo=g(m,12,2);if(!cinfo)plci=id;}else if(g(m,12,2)){snprintf(t,40,"(info %04x) ",g(m,12,2));log+=t;}}
  else switch(c){case 2:{plci=id;cip=g(m,12,2);size_t a=14;called.assign(m.begin()+a+2,m.begin()+a+1+m[a]);a+=1+m[a];caller.assign(m.begin()+a+3,m.begin()+a+1+m[a]);B b{uint8_t(refuse?3:0),0};b.insert(b.end(),bproto.begin(),bproto.end());b.insert(b.end(),{0,0,0,0});msg(2,0x83,id,b);break;}
   case 3:msg(3,0x83,id,{});active=true;break;case 0x82:msg(0x82,0x83,id,{0,0,0});break;case 0x83:msg(0x83,0x83,id,{});down=false;b3=true;break;case 0x87:msg(0x87,0x83,id,{});break;
   case 0x84:b3=false;owed.clear();msg(0x84,0x83,id,{});break;case 4:reason=g(m,12,2);active=false;msg(4,0x83,id,{});down=true;break;}}
 std::function<void(const B&,const B&)>hook;bool b3=false,refuse=false;std::set<unsigned>owed;unsigned most=0;
 void call(const char*no,uint16_t cip){B b{uint8_t(cip),0};size_t l=strlen(no);b.push_back(l+1);b.push_back(0x80);for(size_t i=0;i<l;i++)b.push_back(no[i]);b.insert(b.end(),{0,0,0});b.insert(b.end(),bproto.begin(),bproto.end());b.insert(b.end(),{0,0,0,0});msg(2,0x80,1,b);}
};
static B proto(int b1,int b2=1){return {9,uint8_t(b1),0,uint8_t(b2),0,0,0,0,0,0};}
template<class F>static bool until(double s,std::vector<Card*>v,F f){auto t=C::now();while(since(t)<s){for(auto c:v)c->poll();if(f())return true;usleep(1000);}return false;}
static B rnd(size_t n){B b(n);for(auto&x:b)x=rand();return b;}
// a card with several calls, each known by its number: from here the one called, there that or the caller's
struct Many{Card&c;struct Ch{uint32_t plci=0;bool active=false,b3=false,down=false;int out=0,info=0;uint16_t reason=0;std::vector<B>frames,give;size_t at=0;};
 std::map<std::string,Ch>ch;std::map<uint16_t,std::string>asked;std::string x75="5562";
 explicit Many(Card&c):c(c){c.hook=[this](const B&m,const B&d){got(m,d);};}
 B proto_of(const std::string&n){return n==x75?B{0}:proto(0);}
 void call(const std::string&n){ch[n]={};asked[c.mn]=n;c.bproto=proto_of(n);c.call(n.c_str(),2);}
 Ch*of(uint32_t id){for(auto&[n,x]:ch)if(x.plci==(id&0xffff)&&!x.down)return&x;return nullptr;}
 void got(const B&m,const B&d){auto g=Card::g;uint8_t k=m[4],s=m[5];uint32_t id=g(m,8,4);
  if(s==0x81){if(k==2){Ch&x=ch[asked[g(m,6,2)]];x.info=g(m,12,2);if(!x.info)x.plci=id;}else if(Ch*x=of(id)){if(k==0x86)x->out--;x->info|=g(m,k==0x86?14:12,2);}return;}
  if(k==2){size_t a=14;std::string to(m.begin()+a+2,m.begin()+a+1+m[a]);a+=1+m[a];std::string from(m.begin()+a+3,m.begin()+a+1+m[a]);std::string n=from.size()==4&&from[0]=='5'?from:to;
   printf("rings: plci %x for %s from %s\n",id,to.c_str(),from.c_str());ch[n]={};ch[n].plci=id;B b{0,0},p=proto_of(n);b.insert(b.end(),p.begin(),p.end());b.insert(b.end(),4,0);c.msg(2,0x83,id,b);return;}
  Ch*x=of(id);if(!x){printf("%02x.%02x for no call %x\n",k,s,id);fails++;return;}
  switch(k){case 3:x->active=true;c.msg(3,0x83,id,{});break;case 0x82:c.msg(0x82,0x83,id,{0,0,0});break;case 0x83:x->b3=true;c.msg(0x83,0x83,id,{});break;case 0x84:x->b3=false;c.msg(0x84,0x83,id,{});break;
   case 4:x->reason=g(m,12,2);x->down=true;c.msg(4,0x83,id,{});break;case 0x86:x->frames.push_back(d);c.msg(0x86,0x83,id,{uint8_t(g(m,18,2)),0});break;}}
 void pump(){for(auto&[n,x]:ch)while(x.b3&&x.at<x.give.size()&&x.out<7){c.ncci=x.plci|0x10000;x.out++;c.data(x.give[x.at++]);}}
};
int main(int,char**v){setvbuf(stdout,0,_IOLBF,0);std::string mode=v[1];int P=atoi(v[2]);srand(P);auto T=C::now();
 std::string sa="127.0.0.1:"+std::to_string(P),sb="127.0.0.1:"+std::to_string(P+1);
 isdn_account_t aa{sb.c_str(),"","",P,1};Card a{isdn_b1_open(&aa),"A"};CHECK(a.start());a.reg();usleep(100000);
 if(mode=="offer"){ // a server such as Asterisk offers all it can do, with what the call is first
  int s=socket(AF_INET,SOCK_DGRAM,0);sockaddr_in me{},to{};me.sin_family=to.sin_family=AF_INET;me.sin_addr.s_addr=to.sin_addr.s_addr=htonl(INADDR_LOOPBACK);me.sin_port=htons(P+1);to.sin_port=htons(P);CHECK(!bind(s,(sockaddr*)&me,sizeof me));
  a.msg(5,0x80,1,{0,0,0,0,0x17,0,1,0,0,0,0,0,0,0});until(.2,{&a},[]{return false;});a.refuse=true;int n=0;
  for(auto[types,cip]:{std::pair<const char*,int>{"8 0 98 101",1},{"98 8 0 101",2},{"98",2},{"0",1}}){std::string id=std::to_string(++n),sdp="v=0\r\no=- 1 1 IN IP4 127.0.0.1\r\ns=x\r\nc=IN IP4 127.0.0.1\r\nt=0 0\r\nm=audio 9 RTP/AVP "+std::string(types)+"\r\na=rtpmap:8 PCMA/8000\r\na=rtpmap:0 PCMU/8000\r\na=rtpmap:98 CLEARMODE/8000\r\na=rtpmap:101 telephone-event/8000\r\n";
   auto m=[&](const char*w,const std::string&b){std::string t=std::string(w)+" sip:1@"+sa+" SIP/2.0\r\nVia: SIP/2.0/UDP "+sb+";branch=z9hG4bK"+id+"\r\nMax-Forwards: 70\r\nFrom: <sip:2@"+sb+">;tag=f"+id+"\r\nTo: <sip:1@"+sa+">\r\nCall-ID: c"+id+"\r\nCSeq: 1 "+w+"\r\nContact: <sip:2@"+sb+">\r\nContent-Type: application/sdp\r\nContent-Length: "+std::to_string(b.size())+"\r\n\r\n"+b;sendto(s,t.data(),t.size(),0,(sockaddr*)&to,sizeof to);};
   a.cip=0;a.log="";a.down=false;m("INVITE",sdp);until(1,{&a},[&]{return a.cip!=0;});printf("offer %s: cip %d\n",types,a.cip);CHECK(a.cip==cip);until(.3,{&a},[]{return false;});}
  close(s);}
 else if(mode=="two"){ // both channels are called at once
  isdn_account_t ab{sa.c_str(),"","",P+1,1};Card b{isdn_b1_open(&ab),"B"};CHECK(b.start());b.reg();usleep(100000);b.msg(5,0x80,1,{0,0,0,0,4,0,1,0,0,0,0,0,0,0});until(.2,{&b},[]{return false;});
  Many ma{a},mb{b};std::vector<Card*>both{&a,&b};const std::string n1="5561",n2="5562";auto all=[&](auto f){return f(ma.ch[n1])&&f(ma.ch[n2])&&f(mb.ch[n1])&&f(mb.ch[n2]);};
  auto dial=[&](std::vector<std::string>ns){for(auto&n:ns)ma.call(n);bool ok=until(5,both,[&]{for(auto&n:ns)if(!ma.ch[n].active)return false;return true;});if(ok)for(auto&n:ns)a.msg(0x82,0x80,ma.ch[n].plci,{0});
   ok=ok&&until(3,both,[&]{for(auto&n:ns)if(!ma.ch[n].b3||!mb.ch[n].b3)return false;return true;});for(auto&n:ns)printf("%s: caller %s, called %s\n",n.c_str(),ma.ch[n].b3?"up":ma.ch[n].down?"refused":"no answer",mb.ch[n].b3?"up":mb.ch[n].plci?"rang":"never rang");return ok;};
  auto swap=[&](std::vector<std::string>ns,int count){size_t sum=0;for(auto&n:ns)for(auto*m:{&ma,&mb}){auto&x=m->ch[n];x.frames.clear();x.give.clear();x.at=0;for(int i=0;i<count;i++){x.give.push_back(rnd(1+rand()%2048));sum+=x.give.back().size();}}
   auto t=C::now();until(40,both,[&]{ma.pump();mb.pump();for(auto&n:ns)if(ma.ch[n].frames.size()<size_t(count)||mb.ch[n].frames.size()<size_t(count)||ma.ch[n].out||mb.ch[n].out)return false;return true;});
   for(auto&n:ns){CHECK(ma.ch[n].frames==mb.ch[n].give);CHECK(mb.ch[n].frames==ma.ch[n].give);CHECK(!ma.ch[n].info&&!mb.ch[n].info);printf("%s: %zu there, %zu back of %d blocks\n",n.c_str(),mb.ch[n].frames.size(),ma.ch[n].frames.size(),count);}printf("%zu octets in all, %.1fs\n",sum,since(t));};
  if(!dial({n1,n2})){puts("not both");return 1;}
  CHECK(ma.ch[n1].plci!=ma.ch[n2].plci&&mb.ch[n1].plci!=mb.ch[n2].plci);swap({n1,n2},50);
  // a third has no channel. One ends and the other goes on, and then its channel takes a new call
  ma.call("5563");until(.5,both,[]{return false;});CHECK(ma.ch["5563"].info==0x2003);ma.ch.erase("5563");
  for(auto&n:{n1,n2}){a.msg(4,0x80,ma.ch[n].plci,{0});CHECK(until(3,both,[&]{return ma.ch[n].down&&mb.ch[n].down;}));const std::string o=n==n1?n2:n1;CHECK(!ma.ch[o].down&&!mb.ch[o].down);swap({o},8);until(.3,both,[]{return false;});CHECK(dial({n}));swap({n1,n2},8);}
  for(auto&n:{n1,n2})b.msg(4,0x80,mb.ch[n].plci,{0});CHECK(until(3,both,[&]{return all([](auto&x){return x.down;});}));
  a.hook=b.hook=nullptr;isdn_b1_close(b.d);}
 else if(mode=="busy"){ // two callers ring, a third hears that it is busy. Then one of the two gives up
  int s=socket(AF_INET,SOCK_DGRAM,0);sockaddr_in me{},to{};me.sin_family=to.sin_family=AF_INET;me.sin_addr.s_addr=to.sin_addr.s_addr=htonl(INADDR_LOOPBACK);me.sin_port=htons(P+1);to.sin_port=htons(P);CHECK(!bind(s,(sockaddr*)&me,sizeof me));fcntl(s,F_SETFL,O_NONBLOCK);
  int rings=0,gone=0;a.hook=[&](const B&m,const B&){uint32_t id=Card::g(m,8,4);if(m[5]==0x82&&m[4]==2)rings++;if(m[5]==0x82&&m[4]==4){gone++;a.msg(4,0x83,id,{});}};
  a.msg(5,0x80,1,{0,0,0,0,4,0,1,0,0,0,0,0,0,0});until(.2,{&a},[]{return false;});
  auto send=[&](const char*w,int n){std::string id=std::to_string(n),b=*w=='I'?"v=0\r\no=- 1 1 IN IP4 127.0.0.1\r\ns=x\r\nc=IN IP4 127.0.0.1\r\nt=0 0\r\nm=audio 9 RTP/AVP 98\r\na=rtpmap:98 CLEARMODE/8000\r\n":"";
   std::string t=std::string(w)+" sip:1@"+sa+" SIP/2.0\r\nVia: SIP/2.0/UDP "+sb+";branch=z9hG4bK"+id+"\r\nFrom: <sip:2@"+sb+">;tag=f"+id+"\r\nTo: <sip:1@"+sa+">\r\nCall-ID: c"+id+"\r\nCSeq: 1 "+w+"\r\nContact: <sip:2@"+sb+">\r\nContent-Type: application/sdp\r\nContent-Length: "+std::to_string(b.size())+"\r\n\r\n"+b;sendto(s,t.data(),t.size(),0,(sockaddr*)&to,sizeof to);
   std::string all;until(.3,{&a},[&]{char q[4096];ssize_t k;while((k=recv(s,q,sizeof q,0))>0)all+=std::string(q+8,3)+" ";return false;});printf("%s %d: %s\n",w,n,all.c_str());return all;};
  CHECK(send("INVITE",1)=="180 ");CHECK(send("INVITE",2)=="180 ");CHECK(rings==2);CHECK(send("INVITE",3)=="486 ");
  CHECK(send("INVITE",2)=="180 ");CHECK(send("INVITE",1)=="180 ");CHECK(rings==2); // repeated
  CHECK(send("CANCEL",1)=="200 487 ");CHECK(gone==1);CHECK(send("INVITE",2)=="180 ");CHECK(rings==2);
  CHECK(send("INVITE",4)=="180 ");CHECK(rings==3);CHECK(send("CANCEL",2)=="200 487 ");CHECK(send("CANCEL",4)=="200 487 ");CHECK(gone==3);CHECK(send("BYE",9)=="481 ");a.hook=nullptr;close(s);}
 else if(mode!="peer"){bool hd=mode!="speech";isdn_account_t ab{sa.c_str(),"","",P+1,1};Card b{isdn_b1_open(&ab),"B"};CHECK(b.start());b.reg();usleep(100000);
  // errors first
  auto refused=[&](B p,int with){a.bproto=p;a.cinfo=0xffff;a.call("1",2);until(1,{&a},[&]{return a.cinfo!=0xffff;});printf("refused with %04x\n",a.cinfo);CHECK(a.cinfo==with);a.cinfo=0xffff;};
  refused(proto(0,3),0x3002);refused(proto(1,0),0x3007);refused({14,0,0,0,0,0,0,0,5,3,1,8,8,0,0},0x3005);
  // no choice is X.75, and all that is given is its defaults or 127 frames of modulo 128
  bool x=mode[0]=='x';a.bproto=b.bproto=!x?proto(!hd):mode!="x75e"?B{0}:B{14,0,0,0,0,0,0,0,5,3,1,128,127,0,0};
  a.call("5551",hd?2:1);until(3,{&a,&b},[&]{return a.down;});printf("nobody listens: A [%s] reason %04x\n",a.log.c_str(),a.reason);
  if(!a.down){a.msg(4,0x80,a.plci,{0});until(2,{&a,&b},[&]{return a.down;});CHECK(a.down);}
  a.down=false;a.log="";a.plci=0;until(1,{&a,&b},[]{return false;});
  b.msg(5,0x80,1,{0,0,0,0,uint8_t(hd?4:0x12),0,1,0,0,0,0,0,0,0});until(.2,{&b},[]{return false;});b.log="";
  for(int round=0;round<2;round++){a.log=b.log="";a.rx.clear();b.rx.clear();a.frames.clear();b.frames.clear();
   auto t=C::now();a.call("5551",hd?2:1);if(!until(4,{&a,&b},[&]{return a.active&&(x?b.active:b.b3);})){printf("no call: A [%s] B [%s]\n",a.log.c_str(),b.log.c_str());return 1;}a.msg(0x82,0x80,a.plci,{0});CHECK(until(2,{&a,&b},[&]{return a.b3&&b.b3;}));
   // the far end hears of X.75 only from its link
   printf("up in %.2fs plci %x ncci %x cip %d called %s window %d\n",since(t),a.plci,a.ncci,b.cip,b.called.c_str(),a.window);CHECK(b.called=="5551");
   until(.4,{&a,&b},[]{return false;});a.rx.clear();b.rx.clear();a.frames.clear();b.frames.clear();
   std::vector<B>fa,fb;for(int i=0;i<(round?20:60);i++){int most=mode=="x75l"?512:2048;fa.push_back(rnd(hd?1+rand()%most:512));fb.push_back(rnd(hd?1+rand()%most:512));}
   size_t ia=0,ib=0,want=0;t=C::now();for(auto&f:fb)want+=f.size();size_t wa=0;for(auto&f:fa)wa+=f.size();
   // a block is confirmed once it has been sent: 2048 octets take 256 ms
   if(hd){wa-=fa[0].size();fa[0]=rnd(2048);wa+=2048;a.data(fa[ia++]);until(.1,{&a,&b},[]{return false;});CHECK(a.outstanding==1);}
   if(mode=="x75l")harm=30;
   bool ok=until(40,{&a,&b},[&]{while(ia<fa.size()&&a.outstanding<7)a.data(fa[ia++]);while(ib<fb.size()&&b.outstanding<7)b.data(fb[ib++]);
     return ia==fa.size()&&ib==fb.size()&&!a.outstanding&&!b.outstanding&&(hd?a.frames.size()>=fb.size()&&b.frames.size()>=fa.size():a.rx.size()>=want+6000&&b.rx.size()>=wa+6000);});CHECK(ok);if(harm){harm=0;printf("%d packets harmed\n",harmed.load());CHECK(harmed>5);}
   if(hd){CHECK(a.frames==fb);CHECK(b.frames==fa);}
   else{auto has=[](const B&r,const std::vector<B>&f){B all;for(auto&x:f)all.insert(all.end(),x.begin(),x.end());return std::search(r.begin(),r.end(),all.begin(),all.end())!=r.end();};CHECK(has(a.rx,fb));CHECK(has(b.rx,fa));}
   printf("%zu+%zu octets in %zu+%zu blocks, %.1fs = %.0f bit/s each way, bad confs %d\n",wa,want,b.frames.size(),a.frames.size(),since(t),8.*wa/since(t),a.badinfo+b.badinfo);
   auto has=[](Card&c,const char*w){return c.log.find(w)!=std::string::npos;};
   if(x){ // layer 2 can be set up anew, and ended and set up again in the same call, from either side
    a.msg(0x87,0x80,a.ncci,{0});CHECK(until(2,{&a,&b},[&]{return has(a,"87.82")&&has(b,"87.82");}));a.frames.clear();b.frames.clear();a.data(fa[0]);b.data(fb[0]);CHECK(until(3,{&a,&b},[&]{return a.frames.size()&&b.frames.size();}));CHECK(b.frames[0]==fa[0]&&a.frames[0]==fb[0]);
    b.msg(0x84,0x80,b.ncci,{0});CHECK(until(2,{&a,&b},[&]{return has(a,"84.82")&&has(b,"84.82");}));CHECK(a.active&&b.active);until(.2,{&a,&b},[]{return false;});a.b3=b.b3=false;
    b.msg(0x82,0x80,b.plci,{0});CHECK(until(2,{&a,&b},[&]{return a.b3&&b.b3;}));a.outstanding=b.outstanding=0;}
   if(round==0)a.msg(0x84,0x80,a.ncci,{0}),until(.3,{&a,&b},[]{return false;}),a.msg(4,0x80,a.plci,{0});else b.msg(4,0x80,b.plci,{0});
   CHECK(until(3,{&a,&b},[&]{return a.down&&b.down;}));printf(" A [%s] %04x\n B [%s] %04x\n",a.log.c_str(),a.reason,b.log.c_str(),b.reason);a.down=b.down=false;until(.3,{&a,&b},[]{return false;});}
  // released application: its call ends
  a.log=b.log="";a.call("5551",hd?2:1);CHECK(until(4,{&a,&b},[&]{return a.active&&b.active;}));a.pb(0x14);a.pw(1);CHECK(until(3,{&a,&b},[&]{return a.gone&&b.down;}));
  printf("irqs %d/%d spurious %d/%d\n",a.irqs,b.irqs,a.spurious,b.spurious);isdn_b1_close(b.d);}
 else{std::string link="./cpty"+std::to_string(P),lp=std::to_string(P+1),rp=std::to_string(P+20);unlink(link.c_str());pid_t pid=fork();
  if(!pid){int f=open(("cpeer"+std::to_string(P)+".log").c_str(),O_CREAT|O_TRUNC|O_WRONLY,0644);dup2(f,1);dup2(f,2);setenv("ME_CLEARMODE","1",1);setenv("ME_JB_MS","40",0);setenv("ME_DATA_FRAMING","ppp",1);
   execl(getenv("V90MODEM"),"sip_v90_modem","--no-register","--bind-addr","127.0.0.1","--sip-server","127.0.0.1","--username","peer","--password","x","--local-port",lp.c_str(),"--rtp-port",rp.c_str(),"--pty-link",link.c_str(),"--auto-answer","1",(char*)0);_exit(9);}
  int fd=-1;for(int i=0;i<100&&fd<0;i++){usleep(100000);fd=open(link.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK);}CHECK(fd>=0);termios t;tcgetattr(fd,&t);cfmakeraw(&t);tcsetattr(fd,TCSANOW,&t);usleep(1500000);
  (void)!write(fd,"ATE0S0=1+MS=CLEAR,0\r",20);usleep(500000);std::string got;auto prd=[&]{char b[4096];ssize_t n;while((n=read(fd,b,sizeof b))>0)got.append(b,n);};
  a.bproto=proto(0);a.call("5551",2);CHECK(until(8,{&a},[&]{return a.active;}));a.msg(0x82,0x80,a.plci,{0});CHECK(until(2,{&a},[&]{prd();return a.b3&&got.find("CONNECT")!=std::string::npos;}));until(.7,{&a},[]{return false;});prd();got="";a.frames.clear();
  auto fcs=[](const B&s){uint16_t f=0xffff;for(uint8_t c:s){f^=c;for(int i=0;i<8;i++)f=(f&1)?(f>>1)^0x8408:f>>1;}return uint16_t(~f);};
  std::vector<B>fa,fb;std::string wire;for(int i=0;i<50;i++){fa.push_back(rnd(40+rand()%1400));fb.push_back(rnd(40+rand()%1400));B p=fb.back();uint16_t f=fcs(p);p.push_back(f);p.push_back(f>>8);wire+='~';for(uint8_t c:p)if(c<32||c==0x7d||c==0x7e){wire+=char(0x7d);wire+=char(c^32);}else wire+=char(c);wire+='~';}
  size_t ia=0,iw=0;auto t0=C::now();std::vector<B>fp;auto parse=[&]{fp.clear();B cur;bool e=false;for(uint8_t c:got){if(c=='~'){if(cur.size()>2){B x(cur.begin(),cur.end()-2);uint16_t f=fcs(x);if(cur[cur.size()-2]==(f&255)&&cur.back()==f>>8)fp.push_back(x);}cur.clear();e=false;}else if(c==0x7d)e=true;else{cur.push_back(e?c^32:c);e=false;}}};
  until(25,{&a},[&]{while(ia<fa.size()&&a.outstanding<7)a.data(fa[ia++]);if(iw<wire.size()&&iw<7000*since(t0)){ssize_t n=write(fd,wire.data()+iw,std::min<size_t>(64,wire.size()-iw));if(n>0)iw+=n;}prd();if(ia==fa.size()&&iw==wire.size()&&!a.outstanding&&a.frames.size()>=fb.size()){parse();return fp.size()>=fa.size();}return false;});parse();
  CHECK(fp==fa);CHECK(a.frames==fb);printf("card->v90modem %zu/%zu frames, v90modem->card %zu/%zu, %.1fs\n",fp.size(),fa.size(),a.frames.size(),fb.size(),since(t0));
  a.msg(4,0x80,a.plci,{0});CHECK(until(3,{&a},[&]{prd();return a.down&&got.find("NO CARRIER")!=std::string::npos;}));printf(" A [%s] %04x\n",a.log.c_str(),a.reason);kill(pid,15);waitpid(pid,0,0);}
 isdn_b1_close(a.d);printf("%s %s in %.1fs, %d failures\n",mode.c_str(),fails?"FAILED":"PASSED",since(T),fails);return fails!=0;}
