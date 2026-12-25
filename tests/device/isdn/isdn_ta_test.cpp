// ta_test loop <proto> | ta_test peer <server> <number> <ms string>
#include "char_isdn_ta.hpp"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
extern "C" void pclog(const char*f,...){va_list a;va_start(a,f);vfprintf(stderr,f,a);va_end(a);}
using C=std::chrono::steady_clock;
static std::string rd(IsdnTa&t){uint8_t b[4096];size_t n=t.read(b,sizeof b);return std::string((char*)b,n);}
static bool waitfor(IsdnTa&t,const char*w,int ms,std::string&got){auto e=C::now()+std::chrono::milliseconds(ms);while(C::now()<e){got+=rd(t);if(got.find(w)!=std::string::npos)return true;std::this_thread::sleep_for(std::chrono::milliseconds(5));}return false;}
static void at(IsdnTa&t,std::string s){s+="\r";t.write((const uint8_t*)s.data(),s.size());}
static uint16_t fcs(const std::string&s){uint16_t f=0xffff;for(uint8_t c:s){f^=c;for(int i=0;i<8;i++)f=(f&1)?(f>>1)^0x8408:f>>1;}return ~f;}
static std::string frame(std::string p){uint16_t f=fcs(p);p+=char(f&255);p+=char(f>>8);std::string o="~";for(uint8_t c:p)if(c==0x7e||c==0x7d||c<32){o+=char(0x7d);o+=char(c^32);}else o+=char(c);return o+"~";}
static IsdnTa::Settings mk(std::string srv,int port,int proto){IsdnTa::Settings s;s.account.server=srv;s.account.port=port;s.account.octets=true;s.account.name="TA";s.protocol=proto;s.rate=38400;return s;}
int main(int c,char**v){
  int proto=atoi(v[1]);int P=getenv("PORT")?atoi(getenv("PORT")):25061;size_t total=c>2?atoi(v[2]):40000;bool g=c>3;
  auto A=mk("127.0.0.1:"+std::to_string(P+1),P,proto),B=mk("127.0.0.1:"+std::to_string(P),P+1,proto);A.g711=B.g711=g;
  IsdnTa a(A),b(B);a.control(3);b.control(3);std::this_thread::sleep_for(std::chrono::milliseconds(200));
  std::string ga,gb;at(b,"ATE0S0=1");waitfor(b,"OK",500,gb);at(a,"ATE0");waitfor(a,"OK",500,ga);ga=gb="";
  auto t0=C::now();at(a,"ATDT5551");
  bool ok=waitfor(a,"CONNECT",12000,ga)&&waitfor(b,"CONNECT",12000,gb);
  printf("connect=%d %.2fs a=[%s] b=[%s] dcd=%02x\n",ok,std::chrono::duration<double>(C::now()-t0).count(),ga.c_str(),gb.c_str(),a.status());
  if(!ok)return 1;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));rd(a);rd(b);ga=gb="";
  std::string pa,pb;srand(7);
  for(int k=0;k<2;k++){std::string&p=k?pb:pa;while(p.size()<total){std::string f;int n=proto==0?200+rand()%1200:1000;for(int i=0;i<n;i++)f+=char(rand());
     if(proto==4){for(char&x:f)if((uint8_t)x==0xff)x=0;}
     p+=proto==0?frame(f):f;}}
  size_t ia=0,ib=0;t0=C::now();auto last=t0;size_t seen=0;
  auto busy=[](const std::string&s){size_t n=0;for(char ch:s)n+=(uint8_t)ch!=0xff;return n;};
  while(C::now()-last<std::chrono::seconds(2)&&C::now()-t0<std::chrono::seconds(40)){
    // CTS respected, 115200-ish feed
    for(int k=0;k<2;k++){IsdnTa&t=k?b:a;std::string&p=k?pb:pa;size_t&i=k?ib:ia;if(i<p.size()&&(t.status()&0x10)){size_t n=std::min<size_t>(57,p.size()-i);t.write((const uint8_t*)p.data()+i,n);i+=n;}}
    {std::string x=rd(a),y=rd(b);ga+=x;gb+=y;if(proto==4?busy(x)+busy(y):x.size()+y.size())last=C::now();}(void)seen;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));}
  double el=std::chrono::duration<double>(last-t0).count();
  auto norm=[&](std::string s,bool strip){if(proto==0){std::string o;bool e=false,f=true;for(char ch:s){if(ch=='~'){if(!f)o+='~';f=true;continue;}f=false;if(ch==0x7d){e=true;continue;}if(e){ch^=32;e=false;}o+=ch;}return o;}
     if(proto==4){std::string o;for(char ch:s)if((uint8_t)ch!=0xff)o+=ch;return o;}return s;};
  bool x=norm(gb,1)==norm(pa,0),y=norm(ga,1)==norm(pb,0);
  printf("sent %zu/%zu got %zu/%zu in %.1fs exact a->b=%d b->a=%d\n",pa.size(),pb.size(),gb.size(),ga.size(),el,x,y);
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));a.write((const uint8_t*)"+++",3);ga="";bool esc=waitfor(a,"OK",2500,ga);ga="";at(a,"ATI6");waitfor(a,"OK",500,ga);printf("esc=%d %s\n",esc,ga.c_str());
  ga="";gb="";at(a,"ATH");bool h=waitfor(a,"OK",500,ga),n=waitfor(b,"NO CARRIER",2000,gb);printf("hangup=%d remote=%d dcd=%02x/%02x\n",h,n,a.status(),b.status());
  return !(x&&y&&esc&&h&&n);}
