// esp32 [-usb <link>] [-addr <ip>] [-pulses <file>] [-reason n] [-seconds s] [-events <file>]
#include "WiFiUdp.h"
#include <arpa/inet.h>
#include <fcntl.h>
#include <pty.h>
#include <signal.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <vector>
uint32_t FAKE_US=0, ECHO_US=3000; int RESET_REASON=1; SerialT Serial; void setup(); void loop(); void hw(uint32_t,uint32_t); static int M=-1; static std::string RX; static size_t RP=0; static const char*ADDR="127.0.0.1"; static FILE*PF=0,*EF=0; WiFiClass WiFi; static volatile bool STOP=false;
static double wall(){ timespec t; clock_gettime(CLOCK_MONOTONIC,&t); return t.tv_sec+t.tv_nsec*1e-9; } static double T0; static uint32_t HWT=0;
uint32_t micros(){ uint32_t n=(wall()-T0)*1e6; if(n!=HWT){ hw(HWT,n); HWT=n; } FAKE_US=n; return n; }
void advance(uint32_t us){ timespec t{(time_t)(us/1000000),(long)(us%1000000)*1000}; nanosleep(&t,0); micros(); }
static double epoch(){ timespec t; clock_gettime(CLOCK_REALTIME,&t); return t.tv_sec+t.tv_nsec*1e-9; }
static int MON=-1; static sockaddr_in MA{};
void on_pulse(int pin,uint32_t t,uint32_t len){ if(MON>=0){ char b[40]; int n=snprintf(b,40,"%d %u",pin,len); sendto(MON,b,n,0,(sockaddr*)&MA,sizeof MA); } if(PF) fprintf(PF,"%.6f %d %u\n",t*1e-6,pin,len); }
int SerialT::available(){ if(M<0) return 0; if(RP>=RX.size()){ RX.clear(); RP=0; char b[512]; ssize_t n=::read(M,b,512); if(n>0) RX.assign(b,n); } return RX.size()-RP; } int SerialT::read(){ return (unsigned char)RX[RP++]; } void SerialT::print(const char*s){ if(M>=0) (void)!::write(M,s,strlen(s)); }
bool WiFiClass::softAP(const char*n,const char*p,int c){ delay(600); if(EF){ fprintf(EF,"%.3f network '%s' open, channel %d\n",epoch(),n,c); fflush(EF);} return strlen(p)>=8; }
uint8_t WiFiUDP::begin(uint16_t p){ fd=socket(AF_INET,SOCK_DGRAM|SOCK_NONBLOCK,0); int one=1; setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&one,sizeof one); sockaddr_in a{}; a.sin_family=AF_INET; a.sin_port=htons(p); inet_pton(AF_INET,ADDR,&a.sin_addr); return bind(fd,(sockaddr*)&a,sizeof a)==0; }
int WiFiUDP::parsePacket(){ if(full) return 0; char b[1460]; sockaddr_in a{}; socklen_t l=sizeof a; ssize_t n=recvfrom(fd,b,sizeof b,0,(sockaddr*)&a,&l); if(n<=0) return 0; rx.assign(b,n); at=0; full=true; ip=IPAddress(a.sin_addr.s_addr); port=ntohs(a.sin_port); return n; }
int WiFiUDP::endPacket(){ sockaddr_in a{}; a.sin_family=AF_INET; a.sin_port=htons(port); a.sin_addr.s_addr=ip.a; return sendto(fd,tx.data(),tx.size(),0,(sockaddr*)&a,sizeof a)==(ssize_t)tx.size(); }
extern "C" { extern char __start_rtcmem[], __stop_rtcmem[]; } // RTC memory = a file: it survives a reset, not a power cut
static void rtc(bool save){ const char*f=getenv("RTC"); if(!f) return; FILE*h=fopen(f,save?"wb":"rb"); if(!h) return; size_t n=__stop_rtcmem-__start_rtcmem; if(save) fwrite(__start_rtcmem,1,n,h); else if(fread(__start_rtcmem,1,n,h)!=n) memset(__start_rtcmem,0,n); fclose(h); }
int main(int c,char**v){ rtc(false); double secs=1e9; const char*link=0; for(int i=1;i+1<c;i+=2){ std::string k=v[i]; if(k=="-usb") link=v[i+1]; if(k=="-addr") ADDR=v[i+1]; if(k=="-pulses") PF=fopen(v[i+1],"w"); if(k=="-reason") RESET_REASON=atoi(v[i+1]); if(k=="-seconds") secs=atof(v[i+1]); if(k=="-events") EF=fopen(v[i+1],"a"); if(k=="-monitor"){ MON=socket(AF_INET,SOCK_DGRAM,0); MA.sin_family=AF_INET; MA.sin_port=htons(atoi(v[i+1])); inet_pton(AF_INET,"127.0.0.1",&MA.sin_addr); } }
 signal(SIGTERM,[](int){STOP=true;}); signal(SIGINT,[](int){STOP=true;});
 if(link){ int s; char n[100]; if(openpty(&M,&s,n,0,0)) return 1; termios t; tcgetattr(s,&t); cfmakeraw(&t); tcsetattr(s,TCSANOW,&t); fcntl(M,F_SETFL,O_NONBLOCK); unlink(link); if(symlink(n,link)) return 1; close(s); }
 if(EF){ fprintf(EF,"%.3f start, reset reason %d\n",epoch(),RESET_REASON); fflush(EF);} if(PF) fprintf(PF,"# epoch %.6f\n",epoch()); T0=wall(); setup(); while(!STOP&&micros()<secs*1e6){ loop(); timespec t{0,200000}; nanosleep(&t,0); } rtc(true); if(PF) fclose(PF); return 0; }
