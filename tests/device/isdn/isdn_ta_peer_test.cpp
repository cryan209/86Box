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

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/wait.h>
#include <signal.h>
int main(int,char**v){
  int proto=atoi(v[1]),P=atoi(v[2]);const char*ms=v[3];
  std::string link="./pty"+std::to_string(P),lp=std::to_string(P+1),rp=std::to_string(P+20);unlink(link.c_str());
  pid_t pid=fork();if(!pid){int f=open(("peer"+std::to_string(P)+".log").c_str(),O_CREAT|O_TRUNC|O_WRONLY,0644);dup2(f,1);dup2(f,2);setenv("ME_CLEARMODE","1",1);setenv("ME_JB_MS","40",0);
    if(proto==0)setenv("ME_DATA_FRAMING","ppp",1);if(proto==2)setenv("ME_V120_ACK","1",1);
    execl(getenv("V90MODEM"),"sip_v90_modem","--no-register","--bind-addr","127.0.0.1","--sip-server","127.0.0.1","--username","peer","--password","x","--local-port",lp.c_str(),"--rtp-port",rp.c_str(),"--pty-link",link.c_str(),"--auto-answer","1",(char*)0);_exit(9);}
  int fd=-1;for(int i=0;i<100&&fd<0;i++){usleep(100000);fd=open(link.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK);}
  if(fd<0){puts("no pty");kill(pid,15);return 2;}
  termios t;tcgetattr(fd,&t);cfmakeraw(&t);tcsetattr(fd,TCSANOW,&t);
  auto prd=[&]{char b[4096];ssize_t n=read(fd,b,sizeof b);return n>0?std::string(b,n):std::string();};
  auto pw=[&](const char*w,int msx,std::string&g){auto e=C::now()+std::chrono::milliseconds(msx);while(C::now()<e){g+=prd();if(g.find(w)!=std::string::npos)return true;usleep(5000);}return false;};
  std::string gp,ga;usleep(1500000);std::string cmd=std::string("ATE0S0=1")+ms+"\r";(void)!write(fd,cmd.data(),cmd.size());pw("OK",3000,gp);printf("peer setup [%s]\n",gp.c_str());gp="";
  int rc=1;{IsdnTa a(mk("127.0.0.1:"+lp,P,proto));a.control(3);usleep(200000);at(a,"ATE0");waitfor(a,"OK",500,ga);ga="";
  at(a,"ATDT5551");bool ok=waitfor(a,"CONNECT",15000,ga);bool ok2=pw("CONNECT",15000,gp);
  printf("connect ta=%d peer=%d [%s][%s]\n",ok,ok2,ga.c_str(),gp.c_str());
  if(ok&&ok2){auto se=C::now()+std::chrono::milliseconds(1000);while(C::now()<se){rd(a);prd();usleep(5000);}ga=gp="";
   std::string pa,pb;srand(P);for(int k=0;k<2;k++){std::string&p=k?pb:pa;while(p.size()<60000){std::string f;int n=200+rand()%1200;for(int i=0;i<n;i++)f+=char(rand());p+=proto==0?frame(f):f;}}
   size_t ia=0,ib=0;auto t0=C::now(),last=t0;
   while(C::now()-last<std::chrono::seconds(3)&&C::now()-t0<std::chrono::seconds(40)){
     if(ia<pa.size()&&(a.status()&0x10)){size_t n=std::min<size_t>(57,pa.size()-ia);a.write((const uint8_t*)pa.data()+ia,n);ia+=n;}
     // peer DTE paced under the line rate
     double lim=(proto==3?3600.:7000.)*std::chrono::duration<double>(C::now()-t0).count();
     if(ib<pb.size()&&ib<lim){ssize_t n=write(fd,pb.data()+ib,std::min<size_t>(64,pb.size()-ib));if(n>0)ib+=n;}
     std::string x=rd(a),y=prd();ga+=x;gp+=y;if(x.size()+y.size())last=C::now();usleep(4000);}
   auto n=[&](const std::string&s){if(proto)return s;std::string o;bool e=false,f=true;for(char ch:s){if(ch=='~'){if(!f)o+='~';f=true;continue;}f=false;if(ch==0x7d){e=true;continue;}if(e){ch^=32;e=false;}o+=ch;}return o;};
   bool x=n(gp)==n(pa),y=n(ga)==n(pb);printf("sent %zu/%zu got %zu/%zu %.1fs exact ta->peer=%d peer->ta=%d\n",pa.size(),pb.size(),gp.size(),ga.size(),std::chrono::duration<double>(last-t0).count(),x,y);
   gp="";at(a,"");a.control(0);bool h=pw("NO CARRIER",4000,gp);printf("DTR drop -> peer NO CARRIER=%d\n",h);rc=!(x&&y&&h);}
  }kill(pid,15);waitpid(pid,0,0);return rc;}
