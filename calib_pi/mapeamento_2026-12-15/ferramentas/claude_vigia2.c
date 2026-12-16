#include <stdio.h>
#include <stdlib.h>
#include <sys/time.h>
#include <wiringPi.h>
static double agora(){struct timeval t;gettimeofday(&t,0);return t.tv_sec+t.tv_usec*1e-6;}
int main(int c,char**v){ double T=atof(v[1]); int p[2]={6,9},last[2],cand[2],ant[2]; unsigned tc[2]; long limpo[2]={0},bruto[2]={0},alto[2]={0},n=0;
 wiringPiSetupGpio(); for(int i=0;i<2;i++){last[i]=cand[i]=ant[i]=digitalRead(p[i]);tc[i]=micros();}
 double t0=agora(),tb=t0;
 while(agora()-t0<T){ unsigned u=micros(); n++; for(int i=0;i<2;i++){int x=digitalRead(p[i]); alto[i]+=x; if(x<ant[i])bruto[i]++; ant[i]=x;
   if(x!=cand[i]){cand[i]=x;tc[i]=u;} else if(x!=last[i]&&u-tc[i]>=200){last[i]=x;if(!x)limpo[i]++;}}
  if(agora()-tb>=.5){printf("%.2f %ld %ld %ld %ld %.0f %.0f\n",agora(),limpo[0],limpo[1],bruto[0],bruto[1],100.*alto[0]/n,100.*alto[1]/n);fflush(stdout);tb+=.5;n=alto[0]=alto[1]=0;}
  delayMicroseconds(5);} return 0;}
