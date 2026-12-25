// x75_test: the link layer alone, in simulated time, on a line that loses frames
#include "../../../src/device/isdn/isdn_x75.hpp"
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
using B=std::vector<uint8_t>;
static int fails;
#define CHECK(x) do{if(!(x)){printf("FAIL line %d: %s\n",__LINE__,#x);fails++;}}while(0)
static std::mt19937 rng;
static double chance(){return std::uniform_real_distribution<>(0,1)(rng);}
static B rnd(size_t n){B b(n);for(auto&x:b)x=uint8_t(rng());return b;}
struct Side{X75 x;std::vector<B>tosend,got;size_t given=0,confirmed=0;bool able=true;int resets=0;std::string log;
 std::deque<std::pair<int64_t,B>>line;int64_t free=0;
 Side(){x.deliver=[this](const B&d){if(!able)return false;got.push_back(d);return true;};x.sent=[this](size_t n){confirmed+=n;};}};
// one ms at a time; frames take their time at 64 kbit/s and then the line's delay
struct Net{Side a,b;double loss=0;int64_t now=1,delay=80;double deaf=0;std::function<bool(const B&,bool)>drop;
 void half(Side&s,Side&o,bool froma){B f;while(s.free<=now&&s.x.next(f,now)){s.free=now+(int64_t(f.size())+4)*8/64+1;bool gone=chance()<loss||(drop&&drop(f,froma));if(!gone)s.line.push_back({s.free+delay,f});}
  while(!s.line.empty()&&s.line.front().first<=now){o.x.receive(s.line.front().second,now);s.line.pop_front();ev(o);}
  ev(s);if(s.x.up()&&s.given<s.tosend.size()&&s.given-s.confirmed<8)s.x.send(s.tosend[s.given++]);
  if(deaf>0){if(s.able?chance()<deaf/40:chance()<.01){s.able=!s.able;if(s.able)s.x.ready();}}}
 void ev(Side&s){for(auto e=s.x.event();e!=X75::NONE;e=s.x.event()){s.log+="?ICRDF"[e];if(e==X75::RESET)s.resets++;if(e==X75::RELEASED||e==X75::FAILED)s.x.willing(false);}}
 void run(int64_t ms){for(int64_t e=now+ms;now<e;now++){half(a,b,true);half(b,a,false);}}
 template<class F>bool until(int64_t ms,F f){for(int64_t e=now+ms;now<e;now++){half(a,b,true);half(b,a,false);if(f())return true;}return false;}
 void start(bool ext,unsigned win){X75::Setup s;s.extended=ext;s.window=win;a.x.start(s);std::swap(s.local,s.remote);s.adapt=true;b.x.start(s);b.x.willing(true);a.x.connect();}
 bool done(){return a.confirmed==a.tosend.size()&&b.confirmed==b.tosend.size();}};
// g is some of all, in order and none twice
static bool some(const std::vector<B>&g,const std::vector<B>&all){size_t i=0;for(auto&x:g){while(i<all.size()&&all[i]!=x)i++;if(i++>=all.size())return false;}return true;}
static void transfer(bool ext,unsigned win,double loss,double deaf,int frames,size_t most){Net n;n.loss=loss;n.deaf=deaf;n.start(ext,win);size_t oct=0,other=0;
 for(int i=0;i<frames;i++){n.a.tosend.push_back(rnd(1+rng()%most));n.b.tosend.push_back(rnd(1+rng()%most));oct+=n.a.tosend.back().size();other+=n.b.tosend.back().size();}oct=std::max(oct,other);
 bool ok=n.until(4000000,[&]{return n.done();});CHECK(ok);
 // one poll in N2 gets through, or the link is reset (2.4.5.9) and both ends hear of it; with less lost than this that is not to be seen
 bool reset=n.a.resets||n.b.resets;if(reset){printf("reset after N2: %zu and %zu of %d arrive\n",n.b.got.size(),n.a.got.size(),frames);CHECK(loss>.15);CHECK(n.a.resets&&n.b.resets);CHECK(some(n.a.got,n.b.tosend)&&some(n.b.got,n.a.tosend));}
 else{CHECK(n.a.got==n.b.tosend);CHECK(n.b.got==n.a.tosend);CHECK(n.a.log=="C"&&n.b.log=="I");}
 printf("modulo %3d window %3u loss %4.1f%% busy %3.0f%%: %3zu+%3zu frames in %6.1fs, %5.0f bit/s\n",ext?128:8,win,loss*100,deaf*100,n.b.got.size(),n.a.got.size(),n.now/1000.,oct*8000./n.now);
 if(!loss&&!deaf)CHECK(oct*8000./n.now>(most>500?50000:20000));
 n.a.x.release();CHECK(n.until(60000,[&]{return n.a.log.back()=='D';}));if(!loss)CHECK(n.b.log=="ID");}
static B one(X75&x){B f;return x.next(f,1)?f:B();}
int main(int,char**v){rng.seed(v[1]?unsigned(atoi(v[1])):1u);
 {// as Tables 7, 8 and 12 have them
  X75 x;X75::Setup s;std::vector<B>got;x.deliver=[&](const B&d){got.push_back(d);return got.size()<4;};x.start(s);x.connect();CHECK(one(x)==(B{1,0x3f}));x.receive({1,0x73},1);CHECK(x.event()==X75::CONNECTED);
  x.receive({3,0x00,'h','i'},1);CHECK(got.size()==1&&got[0]==(B{'h','i'}));CHECK(one(x)==(B{3,0x21}));x.send({9});CHECK(one(x)==(B{1,0x20,9}));
  x.receive({3,0x32,7},1);CHECK(one(x)==(B{3,0x51}));                      // N(S) 1, polled: RR with F, N(R) 2
  x.receive({3,0x26,7},1);CHECK(one(x)==(B{3,0x49}));CHECK(one(x)==B());   // N(S) 3: REJ 2, only once
  x.receive({3,0x28,7},1);CHECK(one(x)==(B{3,0x41}));
  x.receive({3,0x24,7},1);CHECK(got.size()==3);x.receive({3,0x26,8},1);CHECK(one(x)==(B{3,0x65})); // taken no more: RNR 3
  x.ready();CHECK(one(x)==(B{3,0x69}));                                    // it lost one: REJ 3
  x.receive({3,0x61},1);CHECK(one(x)==(B{3,0x87,0x61,0x62,0x08}));         // N(R) 3 of one sent: FRMR, Z
  x.receive({3,0x43},1);CHECK(one(x)==(B{3,0x63}));CHECK(x.event()==X75::RELEASED);x.receive({3,0x11},1);CHECK(one(x)==(B{3,0x1f}));
  s.extended=true;s.window=100;x.start(s);x.connect();CHECK(one(x)==(B{1,0x7f}));x.receive({1,0x73},1);x.event();x.send({5});CHECK(one(x)==(B{1,0,0,5}));got.clear();x.receive({3,0,3,7},1);CHECK(one(x)==(B{3,1,3}));
  // too long, and what is not defined
  s=X75::Setup();s.longest=4;x.start(s);x.connect();one(x);x.receive({1,0x73},1);x.event();x.receive({3,0,1,2,3,4,5},1);CHECK(one(x)==(B{3,0x87,0,0,4}));
  // the other way about, for a caller that takes the called side's address
  s=X75::Setup();std::swap(s.local,s.remote);s.adapt=true;x.start(s);x.willing(true);x.receive({3,0x3f},1);CHECK(one(x)==(B{3,0x73}));x.send({1});CHECK(one(x)==(B{1,0,1}));}
 for(bool e:{false,true}){transfer(e,7,0,0,60,2048);transfer(e,7,.05,0,150,600);transfer(e,7,.2,0,100,300);transfer(e,7,.05,.3,100,600);}
 transfer(true,100,.05,0,300,200);transfer(false,1,.1,0,60,300);
 for(int i=0;i<30;i++)transfer(i&1,1+rng()%7,chance()*.25,chance()*.5,40,400);
 {Net n;int k=0;n.drop=[&](const B&f,bool a){return !a&&f[1]==0x73&&!k++;};n.start(false,7);n.b.tosend={{1},{2}};CHECK(n.until(20000,[&]{return n.done()&&n.b.tosend.size()==n.a.got.size();}));CHECK(n.a.got==n.b.tosend&&!n.b.resets);puts("first UA lost: nothing is");}
 {Net n;n.start(false,7);for(int i=0;i<80;i++){n.a.tosend.push_back(rnd(100));n.b.tosend.push_back(rnd(100));}n.run(700);n.a.x.reset();CHECK(n.until(60000,[&]{return n.done();}));n.run(500);CHECK(n.a.resets==1&&n.b.resets==1);
  CHECK(some(n.b.got,n.a.tosend)&&some(n.a.got,n.b.tosend));printf("reset: %zu and %zu of 80 arrive, in order and once\n",n.b.got.size(),n.a.got.size());CHECK(n.b.got.size()>65&&n.a.got.size()>65);}
 {Net n;n.start(false,7);n.a.tosend={{1}};n.run(1000);n.loss=1;n.a.tosend.push_back({2});CHECK(n.until(120000,[&]{return n.a.log=="CF";}));printf("line dead: known after %.0fs\n",(n.now-1000)/1000.);}
 {Net n;n.start(false,7);n.b.x.willing(false);CHECK(n.until(60000,[&]{return n.a.log=="F";}));printf("nobody answers: given up after %.0fs\n",n.now/1000.);}
 {Net n;n.loss=.1;n.start(false,7);n.b.x.connect();CHECK(n.until(60000,[&]{return n.a.log=="C"&&n.b.log=="C";}));puts("both set up at once");}
 printf("%s, %d failures\n",fails?"FAILED":"PASSED",fails);return fails!=0;}
