/* Jerk-constrained projection of the TOPP-RA envelope onto the V6 wire law.
 * Edge cost for each pair of admissible junction velocities. Derivatives
 * and arc mesh are in SI units. Validate signed acceleration on all wheels. */
#include <math.h>
static int feasible(int n,const double *s,const double *g,const double *dg,const double *cap,
                    double limit,double a,double peak,double v0,double v1,double *seconds) {
    const double tau=.085, j=a/tau;
    double up=peak-v0,down=peak-v1;
    if(peak<=1.e-7 || up<0 || down<0)return 0;
    double ra=fmin(tau,sqrt(up/j)),rb=fmin(tau,sqrt(down/j));
    double ha=fmax(0.,up/a-ra),hb=fmax(0.,down/a-rb);
    double left=s[n]-.5*((v0+peak)*(2*ra+ha)+(v1+peak)*(2*rb+hb));
    /* V6 integrates float32 arclength via Gaussian quadrature. */
    if(left < -1.e-10 || (v0!=v1 && left<3.e-6 && peak==fmax(v0,v1)))return 0;
    double coast=fmax(0.,left/peak);
    *seconds=2*(ra+rb)+ha+hb+coast;
    if(*seconds>50.)return 0;
    double dt[]={ra,ha,ra,coast,rb,hb,rb};
    double jerk[]={j,0,-j,0,-j,0,j};
    double x=0,v=v0,acc=0;
    int k=0;
    for(int i=0;i<7;i++) {
        int samples=1+(int)ceil(dt[i]*400);
        double h=dt[i]/samples;
        for(int l=0;l<samples;l++) {
            while(k+1<n && x>s[k+1]) k++;
            double u=(x-s[k])/(s[k+1]-s[k]),vv=v*v;
            if(v>cap[k]+u*(cap[k+1]-cap[k])+1e-9) return 0;
            for(int w=0;w<4;w++){
                int m=4*k+w;
                double q=g[m]+u*(g[m+4]-g[m]),r=dg[m]+u*(dg[m+4]-dg[m]);
                if(fabs(q*acc+r*vv)>limit) return 0;
            }
            x+=h*(v+h*(acc*.5+h*jerk[i]/6));
            v+=h*(acc+.5*h*jerk[i]);
            acc+=h*jerk[i];
        }
    }
    return fabs(x-s[n])<1e-6 && fabs(v-v1)<1e-6;
}
int jerk_fit(int n,const double *s,const double *g,const double *dg,const double *cap,
             double acc_max,double peak_max,double limit,double v0,double v1,double *out) {
    double best=1.e8,low=fmax(v0,v1);
    if(low>peak_max || v0>cap[0] || v1>cap[n])return 0;
    for(int i=0;i<=10;i++) {
        double a=acc_max*(1.-i*.075),lo=low,hi=peak_max;
        for(int k=0;k<=11;k++) {
            double peak=k==0?hi:k==11?low:.5*(lo+hi),duration;
            if(feasible(n,s,g,dg,cap,limit,a,peak,v0,v1,&duration)){
                lo=peak;
                if(duration<best) {best=duration;out[0]=peak;out[1]=a;out[2]=duration;}
                if(!k) break;
            } else hi=peak;
            if(hi-lo<1.e-6 && k<10)k=10;
        }
        /* At a fixed pair of endpoint speeds the fastest kinematic profile
         * uses the largest peak and acceleration. */
        if(!i && best<1.e8 && out[0]==peak_max)break;
    }
    return best<1.e8;
}

/* Coupled rolling-chain projection. At 100 Hz the relative acceleration is
 * zero at either side of a moving join. Use the same 85 ms jerk law as the
 * MCU, preserving a single junction speed and leaving room for float32 arc
 * quadrature. Bounds are on absolute wheel contributions for both signs.
 * Firmware rechecks each interval and may stretch the whole chain. */
#define MAX_SPANS 24
#define BINS 26
static double slew(double v,double a){
    return v>=.085*a?v/a+.085:2*sqrt(fmax(0.,.085*v/a));
}
static double limit_a(const double *s,double v){
    double t=v*v;
    return fmin(s[1],fmin((1.894-s[4]*t)/s[3],(7.31-s[6]*t)/fmax(1.e-6,s[5])));
}
static double cost_at(const double *s,double vi,double vf,double peak,double *acc){
    double a=limit_a(s,peak);
    if(peak<=0.||peak>1.0001||peak<vi||peak<vf)return 1.e9;
    if(peak==vi && peak==vf){ *acc=s[1]; return s[0]/peak; }
    if(a<=1.e-4)return 1.e9;
    double up=slew(peak-vi,a),down=slew(peak-vf,a);
    double rest=s[0]-.5*((peak+vi)*up+(peak+vf)*down);
    if(rest<3.e-6)return 1.e9;
    *acc=a;
    return up+down+rest/peak;
}
static double edge(const double *s,double vi,double vf,double *best_v,double *best_a){
    double lo=fmax(vi,vf),hi=s[2],a=0.;
    if(lo>hi+1.e-10)return 1.e9;
    double best=cost_at(s,vi,vf,lo,&a);
    if(best>1.e7 && lo>0.)return 1.e9;
    *best_v=lo;*best_a=a;
    if(hi-lo<1.e-8)return best;
    /* T(v)=(L+sum((v-vi)*ramp_time)/2)/v. The numerator is convex.
       Find the end of the reachable interval and check its interior. */
    double dur=cost_at(s,vi,vf,hi,&a);
    if(dur<best){best=dur;*best_v=hi;*best_a=a;}
    if(dur<1.e7 && limit_a(s,hi)>=s[1]-1.e-9)return best;
    double p=lo,q=hi;
    for(int k=0;k<15;k++){
        double m=(p+q)*.5;
        double t=cost_at(s,vi,vf,m,&a);
        if(t<best){best=t;*best_v=m;*best_a=a;}
        if(t>1.e7){q=m;continue;}
        double u=cost_at(s,vi,vf,m+1.e-6,&a);
        if(u>t)q=m;else p=m;
    }
    return best;
}
#define SUMMARY (14+16*6)
static int coarse(int n,const double *spans,const double *junction,double *out){
    if(n<=0||n>MAX_SPANS)return -1;
    double choices[MAX_SPANS+1][BINS]={{0}},time[MAX_SPANS+1][BINS]={{0}};
    int count[MAX_SPANS+1]={1},prior[MAX_SPANS+1][BINS];
    double velocity[MAX_SPANS+1][BINS],acc[MAX_SPANS+1][BINS];
    int last=1;
    for(int k=0;k<n;k++){
        const double *s=spans+SUMMARY*k;
        int m=k+1,cnt=0;
        double cap=junction[m];
        if(!(s[0]>0 && s[1]>0 && s[2]>0))return -2;
        if(!cap)choices[m][cnt++]=0;
        else {
            const double anchor[]={.02,.04,.06,.08,.10,.125,.15,.18,.20,.225,.25,.275,.30,.325,.35,
                                    .375,.40,.45,.50,.55,.60,.65,.70,.80,.90};
            for(unsigned a=0;a<sizeof(anchor)/sizeof(*anchor) && cnt<BINS-4;a++)
                if(anchor[a]<cap-.001)choices[m][cnt++]=anchor[a];
            choices[m][cnt++]=cap*.83;choices[m][cnt++]=cap*.934;
            choices[m][cnt++]=cap*.98;choices[m][cnt++]=cap;
        }
        count[m]=cnt;
        int live=0;
        for(int j=0;j<cnt;j++){
            double vf=choices[m][j],best=1.e7;
            for(int i=0;i<last;i++){
                double v=0.,a=0.;
                if(time[k][i]>=best)continue;
                double t=time[k][i]+edge(s,choices[k][i],vf,&v,&a);
                if(t<best){best=t;velocity[m][j]=v;acc[m][j]=a;prior[m][j]=i;}
            }
            time[m][j]=best;
            if(best<1.e7)live++;
        }
        if(!live)return m;
        last=cnt;
    }
    if(count[n]!=1)return -3;
    int j=0;
    for(int m=n;m>0;m--){
        int i=prior[m][j];
        double *p=out+5*(m-1);
        p[0]=choices[m-1][i];p[1]=velocity[m][j];p[2]=choices[m][j];
        p[3]=acc[m][j];p[4]=time[m][j]-time[m-1][i];j=i;
    }
    return 0;
}

/* Refine along an admissible chain. A single bound over a long span
 * pessimistically combines a peak rate in the middle with acceleration at
 * the ends. Evaluate acceleration only in the two ramps. The peer proves
 * full-interval bounds and coordinates any residual time stretch. */
static double refine_cost(const double *s,double vi,double vf,double peak,double a){
    if(peak<=0.||peak<vi||peak<vf)return 1.e9;
    double up=slew(peak-vi,a),dn=slew(peak-vf,a);
    double ul=.5*(vi+peak)*up,dl=.5*(vf+peak)*dn,rest=s[0]-ul-dl;
    if(rest<3.e-6)return 1.e9;
    double j=a/.085;
    double A=fmin(a,sqrt((peak-vi)*j)),D=fmin(a,sqrt((peak-vf)*j));
    double limit=fmax(A,D);
    for(int i=0;i<16;++i){
        const double *c=s+14+6*i;
        double left=c[0]-.000002,right=c[1]+.000002;
        double u=left>ul?0.:(vi>0.?fmin(A,j*right/vi):A);
        double d=s[0]-right>dl?0.:(vf>0.?fmin(D,j*(s[0]-left)/vf):D);
        double acc=fmax(u,d);
        double v2=fmin(peak*peak,fmin(vi*vi+2*limit*right,vf*vf+2*limit*(s[0]-left)));
        if(c[2]*acc+c[3]*v2>1.894 || c[4]*acc+c[5]*v2>7.31)return 1.e9;
    }
    return up+dn+rest/peak;
}
static double fine_edge(const double *s,double vi,double vf,double *v,double *a){
    double best=edge(s,vi,vf,v,a);
    double low=fmax(vi,vf),high=s[2];
    if(low>high || (low==high && vi==vf) || (best<1.e7 && *a>=s[1]-.000001) ||
       .5*(vi+vf)*slew(fabs(vi-vf),s[1])>s[0])return best;
    for(int k=0;k<8;k++){
        double x=s[1]*(1.-.1*k);
        if(best<1.e7 && *a>=x)break;
        double p=low,q=high;
        double t=refine_cost(s,vi,vf,p,x);
        if(t>1.e7 && low>0.)continue;
        if(t<best){best=t;*a=x;*v=p;}
        for(int i=0;i<10 && q-p>2.e-5;i++){
            double m=i==0?q:.5*(q+p);
            t=refine_cost(s,vi,vf,m,x);
            if(t>1.e7)q=m;
            else{
                p=m;
                if(t<best){best=t;*a=x;*v=p;}
            }
        }
        if(best<1.e7 && *v>=high-1.e-6)break;
    }
    return best;
}
#define NEIGHBORS 10
int r1_project(int n,const double *spans,const double *junction,double *out){
    int rc=coarse(n,spans,junction,out);
    if(rc)return rc;
    double dp[MAX_SPANS+1][NEIGHBORS]={{0}},val[MAX_SPANS+1][NEIGHBORS]={{0}};
    double v[MAX_SPANS+1][NEIGHBORS],a[MAX_SPANS+1][NEIGHBORS];
    int prior[MAX_SPANS+1][NEIGHBORS],last=1;
    for(int k=0;k<n;k++){
        int m=k+1,count=1;
        double *p=out+5*k,b=p[2],cap=junction[m];
        const double *s=spans+k*SUMMARY;
        val[m][0]=b;
        if(m<n){
            const double tries[]={cap,b+.012,b+.027,b+.055,b-.012,b-.026,b+.005,p[0],p[7]};
            for(unsigned j=0;j<sizeof tries/sizeof *tries;j++){
                double x=tries[j];
                if(x<=.005 || x>cap)continue;
                int same=0;
                for(int l=0;l<count;l++)same|=fabs(x-val[m][l])<.0005;
                if(!same)val[m][count++]=x;
            }
        }
        for(int i=0;i<count;i++){
            double vi=0.,ai=0.;
            dp[m][i]=1.e8;
            for(int j=0;j<last;j++){
                if(dp[k][j]+s[0]/s[2]>=dp[m][i])continue;
                double t=fine_edge(s,val[k][j],val[m][i],&vi,&ai)+dp[k][j];
                if(t<dp[m][i]){
                    dp[m][i]=t;v[m][i]=vi;a[m][i]=ai;prior[m][i]=j;
                }
            }
        }
        last=count;
    }
    if(dp[n][0]>1.e7)return 0; /* keep the initial admissible chain */
    int j=0;
    for(int m=n;m>0;m--){
        double *p=out+5*(m-1);
        int i=prior[m][j];
        p[0]=val[m-1][i];p[1]=v[m][j];p[2]=val[m][j];
        p[3]=a[m][j];p[4]=dp[m][j]-dp[m-1][i];j=i;
    }
    return 0;
}
