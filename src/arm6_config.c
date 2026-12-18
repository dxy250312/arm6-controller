#include "arm6_config.h"
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int baud_ok(unsigned b) {
    static const unsigned rates[] = {9600,19200,38400,57600,115200,128000,256000,1000000};
    size_t i;
    for (i=0; i<sizeof rates/sizeof rates[0]; ++i) if (b==rates[i]) return 1;
    return 0;
}
void arm6_config_defaults(arm6_config_t *c) {
    unsigned i;
    if (!c) return;
    memset(c,0,sizeof *c);
    strcpy(c->device,"/dev/ttyUSB0");
    c->baud=115200; c->timeout_ms=250; c->duration_ms=300;
    for (i=0;i<ARM6_AXES;++i) {
        c->axes[i].id=i+1;
        c->axes[i].degree_min=-90; c->axes[i].degree_max=90;
        c->axes[i].pulse_min=500; c->axes[i].pulse_max=2500;
    }
}
int arm6_config_validate(const arm6_config_t *c) {
    if (!c || !memchr(c->device,0,sizeof c->device) || !c->device[0] ||
        strchr(c->device,'\n') || strchr(c->device,'\r') || strchr(c->device,'#') ||
        !baud_ok(c->baud) || c->timeout_ms<50 || c->timeout_ms>2000 ||
        c->duration_ms>50000 || (c->calibrated!=0 && c->calibrated!=1)) return ARM6_ECONFIG;
    return arm6_validate_axes(c->axes)==ARM6_OK ? ARM6_OK : ARM6_ECONFIG;
}
static char *trim(char *s) {
    char *e;
    while (isspace((unsigned char)*s)) ++s;
    e=s+strlen(s);
    while (e>s && isspace((unsigned char)e[-1])) *--e=0;
    return s;
}
static int number(const char *s, unsigned *v) {
    char *end;
    unsigned long x;
    if (!s || !isdigit((unsigned char)*s)) return 0;
    errno=0; x=strtoul(s,&end,10);
    if (errno || *end || x>UINT_MAX) return 0;
    *v=(unsigned)x; return 1;
}
static int real_number(const char *s, double *v) {
    char *end;
    double x;
    if (!s || !*s) return 0;
    errno=0; x=strtod(s,&end);
    if (errno || *end || !isfinite(x)) return 0;
    *v=x; return 1;
}
static int axis_value(char *value, arm6_axis_t *a) {
    char *fields[6], *p=value;
    unsigned i, reversed;
    for (i=0;i<6;++i) {
        char *comma=strchr(p,',');
        if ((i<5 && !comma) || (i==5 && comma)) return 0;
        if (comma) *comma=0;
        fields[i]=trim(p);
        if (comma) p=comma+1;
    }
    if (!number(fields[0],&a->id) || !real_number(fields[1],&a->degree_min) ||
        !real_number(fields[2],&a->degree_max) || !number(fields[3],&a->pulse_min) ||
        !number(fields[4],&a->pulse_max) || !number(fields[5],&reversed) || reversed>1) return 0;
    a->reversed=(int)reversed;
    return 1;
}
static int fail(char *error,size_t cap,unsigned line,const char *detail) {
    if (error && cap) snprintf(error,cap,"line %u: %s",line,detail);
    return ARM6_ECONFIG;
}
/* Count bytes explicitly: fgets/strlen could hide a NUL and trailing bytes. */
static int read_config_line(FILE *f,char *out,size_t cap) {
    size_t used=0;
    int ch;
    while ((ch=fgetc(f))!=EOF) {
        if (ch==0 || used+1>=cap) return -1;
        out[used++]=(char)ch;
        if (ch=='\n') break;
    }
    out[used]=0;
    return used ? 1 : 0;
}
int arm6_config_load(const char *path, arm6_config_t *c, char *error, size_t cap) {
    FILE *f;
    arm6_config_t next;
    char line[1024];
    unsigned lineno=0, seen=0;
    int result=ARM6_OK, read_result;
    if (error && cap) error[0]=0;
    if (!path || !c) return ARM6_EINVAL;
    f=fopen(path,"rb");
    if (!f) { if (error && cap) snprintf(error,cap,"cannot open %s: %s",path,strerror(errno)); return ARM6_EIO; }
    arm6_config_defaults(&next);
    while ((read_result=read_config_line(f,line,sizeof line))!=0) {
        char *p, *eq, *key, *value, *comment;
        unsigned bit=0;
        ++lineno;
        if (read_result<0) { result=fail(error,cap,lineno,"line too long or embedded NUL byte"); break; }
        p=line;
        if (lineno==1 && (unsigned char)p[0]==0xef && (unsigned char)p[1]==0xbb && (unsigned char)p[2]==0xbf) p+=3;
        comment=strchr(p,'#'); if (comment) *comment=0;
        p=trim(p); if (!*p) continue;
        eq=strchr(p,'=');
        if (!eq) { result=fail(error,cap,lineno,"expected key=value"); break; }
        *eq=0; key=trim(p); value=trim(eq+1);
        if (!strcmp(key,"device")) {
            bit=1u;
            if (!*value || strlen(value)>=sizeof next.device) result=ARM6_ECONFIG;
            else strcpy(next.device,value);
        } else if (!strcmp(key,"baud")) {
            bit=2u; if (!number(value,&next.baud)) result=ARM6_ECONFIG;
        } else if (!strcmp(key,"timeout_ms")) {
            bit=4u; if (!number(value,&next.timeout_ms)) result=ARM6_ECONFIG;
        } else if (!strcmp(key,"duration_ms")) {
            bit=8u; if (!number(value,&next.duration_ms)) result=ARM6_ECONFIG;
        } else if (!strcmp(key,"calibrated")) {
            unsigned n; bit=16u;
            if (!number(value,&n) || n>1) result=ARM6_ECONFIG; else next.calibrated=(int)n;
        } else if (strlen(key)==5 && !strncmp(key,"axis",4) && key[4]>='1' && key[4]<='6') {
            unsigned i=(unsigned)(key[4]-'1'); bit=1u<<(5+i);
            if (!axis_value(value,&next.axes[i])) result=ARM6_ECONFIG;
        } else { result=fail(error,cap,lineno,"unknown key"); break; }
        if (result!=ARM6_OK) { result=fail(error,cap,lineno,"invalid value"); break; }
        if (seen&bit) { result=fail(error,cap,lineno,"duplicate key"); break; }
        seen|=bit;
    }
    if (ferror(f)) {
        if (error && cap) snprintf(error,cap,"cannot read configuration file");
        result=ARM6_EIO;
    }
    fclose(f);
    if (result!=ARM6_OK) return result;
    if (seen!=2047u) return fail(error,cap,lineno,"missing required key (device, baud, timeout_ms, duration_ms, calibrated, axis1..axis6)");
    if (arm6_config_validate(&next)!=ARM6_OK) return fail(error,cap,lineno,"invalid calibration, duplicate ID, baud or timing range");
    *c=next; return ARM6_OK;
}
int arm6_config_save(const char *path,const arm6_config_t *c) {
    FILE *f;
    unsigned i;
    int failed=0;
    if (!path || arm6_config_validate(c)!=ARM6_OK) return ARM6_ECONFIG;
    f=fopen(path,"wb"); if (!f) return ARM6_EIO;
    if (fprintf(f,"# ARM6 configuration; degrees and pulse values require physical calibration.\n"
                "device=%s\nbaud=%u\ntimeout_ms=%u\nduration_ms=%u\ncalibrated=%d\n",
                c->device,c->baud,c->timeout_ms,c->duration_ms,c->calibrated)<0) failed=1;
    for (i=0;i<ARM6_AXES;++i) {
        const arm6_axis_t *a=&c->axes[i];
        if (fprintf(f,"axis%u=%u,%.17g,%.17g,%u,%u,%d\n",i+1,a->id,a->degree_min,a->degree_max,
                    a->pulse_min,a->pulse_max,a->reversed)<0) failed=1;
    }
    if (fclose(f)!=0) failed=1;
    return failed ? ARM6_EIO : ARM6_OK;
}
