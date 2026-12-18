#include "arm6_config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"%s:%d: %s\n",__FILE__,__LINE__,#x); exit(1); } } while(0)
static const char *good = "device=/dev/ttyUSB0\nbaud=115200\ntimeout_ms=250\nduration_ms=300\ncalibrated=0\n"
 "axis1=1,-90,90,500,2500,0\naxis2=2,-90,90,500,2500,0\naxis3=3,-90,90,500,2500,0\n"
 "axis4=4,-90,90,500,2500,0\naxis5=5,-90,90,500,2500,0\naxis6=6,-90,90,500,2500,0\n";
static void write_text(const char *path,const char *text) {
 FILE *f=fopen(path,"wb"); CHECK(f); CHECK(fputs(text,f)>=0); CHECK(fclose(f)==0);
}
int main(void) {
 const char *path="arm6_config_test.tmp";
 arm6_config_t c,before,out;
 char err[256],buf[4096],*p;
 arm6_config_defaults(&c); CHECK(c.calibrated==0); CHECK(arm6_config_validate(&c)==0);
 CHECK(arm6_config_save(path,&c)==0); CHECK(arm6_config_load(path,&out,err,sizeof err)==0);
 CHECK(out.axes[5].id==6 && out.axes[0].degree_min==-90 && out.baud==115200);
 before=c;
 write_text(path,"baud=115200\n"); CHECK(arm6_config_load(path,&c,err,sizeof err)<0); CHECK(!memcmp(&before,&c,sizeof c));
 snprintf(buf,sizeof buf,"%sbaud=9600\n",good); write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)<0);
 snprintf(buf,sizeof buf,"%sunknown=0\n",good); write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)<0);
 strcpy(buf,good); p=strstr(buf,"axis6=6"); CHECK(p); p[6]='1'; write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)<0);
 strcpy(buf,good); p=strstr(buf,"-90"); CHECK(p); memcpy(p,"nan",3); write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)<0);
 strcpy(buf,good); p=strstr(buf,"115200"); CHECK(p); memcpy(p,"-15200",6); write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)<0);
 snprintf(buf,sizeof buf,"\xef\xbb\xbf%s# final comment\n",good); write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)==0);
 { FILE *f=fopen(path,"wb"); CHECK(f); CHECK(fwrite(good,1,strlen(good)-1,f)==strlen(good)-1);
   CHECK(fputc(0,f)==0); CHECK(fputs("trailing-corrupt-bytes",f)>=0); CHECK(fclose(f)==0);
   before=c; CHECK(arm6_config_load(path,&c,err,sizeof err)<0); CHECK(!memcmp(&before,&c,sizeof c)); }
 strcpy(buf,good); buf[strlen(buf)-1]=0; write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)==0);
 memset(buf,'a',sizeof buf-1); buf[sizeof buf-1]=0; write_text(path,buf); CHECK(arm6_config_load(path,&c,err,sizeof err)<0);
 c.baud=128000; CHECK(arm6_config_validate(&c)==0); c.baud=256000; CHECK(arm6_config_validate(&c)==0);
 c.baud=12345; CHECK(arm6_config_validate(&c)<0); c=before; c.timeout_ms=0; CHECK(arm6_config_validate(&c)<0);
 c=before; c.duration_ms=50001; CHECK(arm6_config_validate(&c)<0);
 c=before; c.calibrated=2; CHECK(arm6_config_validate(&c)<0);
 CHECK(remove(path)==0); puts("config tests: PASS"); return 0;
}
