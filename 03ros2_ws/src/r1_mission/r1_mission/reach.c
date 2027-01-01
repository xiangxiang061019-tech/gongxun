/* TOPP-RA on squared speeds. Each interval has two variables x=v_i^2,
 * y=v_{i+1}^2; s''=(y-x)/(2 ds). Intersect the exact four wheel half
 * planes at both ends. Project onto x by eliminating y in the backward
 * pass. The reachable set contains zero, so only its upper end is stored. */
#include <math.h>
typedef struct {double p,q,r;} row;
static int constraints(row *c,double ds,const double *g,const double *dg,double acc,double limit) {
    int n=0;
    double inv=.5/ds;
    c[n++]=(row){0,-1,0};
    c[n++]=(row){-inv,inv,acc};
    c[n++]=(row){inv,-inv,acc};
    for(int j=0;j<8;j++) {
        double a=g[j]*inv, p=-a+(j<4?dg[j]:0), q=a+(j>=4?dg[j]:0);
        c[n++]=(row){p,q,limit};
        c[n++]=(row){-p,-q,limit};
    }
    return n;
}
int reach(int n,const double *ds,const double *g,const double *dg,const double *acc,
          const double *v2,double wheel_acc,double *ctrl,double *x) {
    row c[20];
    ctrl[n]=0;
    for(int i=n-1;i>=0;i--) {
        int m=constraints(c,ds[i],g+i*8,dg+i*8,acc[i],wheel_acc);
        c[m++]=(row){0,1,ctrl[i+1]};
        double cap=v2[i];
        for(int k=0;k<m;k++) {
            if(fabs(c[k].q)<1e-12) {
                if(c[k].p>0) cap=fmin(cap,c[k].r/c[k].p);
            } else if(c[k].q<0) {
                for(int j=0;j<m;j++) if(c[j].q>1e-12) {
                    double p=c[k].p*c[j].q-c[j].p*c[k].q;
                    if(p>0) cap=fmin(cap,(c[k].r*c[j].q-c[j].r*c[k].q)/p);
                }
            }
        }
        ctrl[i]=cap;
    }
    x[0]=0;
    for(int i=0;i<n;i++) {
        int m=constraints(c,ds[i],g+i*8,dg+i*8,acc[i],wheel_acc);
        double upper=ctrl[i+1],lower=0;
        for(int j=0;j<m;j++) {
            if(c[j].q>1e-12) upper=fmin(upper,(c[j].r-c[j].p*x[i])/c[j].q);
            if(c[j].q< -1e-12) lower=fmax(lower,(c[j].r-c[j].p*x[i])/c[j].q);
        }
        if(!isfinite(upper) || upper+1e-8<lower || ds[i]<=0) return i+1;
        x[i+1]=fmax(0,upper);
    }
    return 0;
}

/* Build the geometry and signed wheel constraints in one pass so interactive
 * replanning does not call through Python for each sample. SI arc derivatives,
 * millimetres for FieldSDF. Return [arclength, A, v, B, D_s, h, h_s, gap,
 * left, right, margin, max support, geometry limit, signed k max]. */
extern void r1_sdf(const double*,int,double,double,double,double,double*);
extern double r1_clear(const double*,int,double,double,double,double,double,double);
extern int r1_corridor(const double*,int,double,const double*,double*);
#define LEVER .2246
#define LATERAL 1.45
#define VEL .9516
#define ACC 1.894
#define CURVE .644
static double eval(const double *c,double u,double *q,double *d,double *e){
    for(int k=0;k<3;k++){
        double x=k<2?c[k]:c[8];
        double delta=k<2?c[2+k]-x:c[9];
        double a=k<2?c[4+k]:c[10],b=k<2?c[6+k]:c[11];
        double mid=3*delta-2*a-b,end=a+b-2*delta;
        q[k]=x+u*(a+u*(mid+u*end));
        d[k]=a+u*(2*mid+3*u*end);e[k]=2*mid+6*u*end;
    }
    for(int k=0;k<2;k++){d[k]*=.001;e[k]*=.001;}
    return hypot(d[0],d[1]);
}
static double clearance_cap(double d){
    double t=fmin(1.,fmax(0.,(d-5.)/7.));
    return .255+.745*t*t*(3.-2*t);
}
int r1_mesh(const double *o,int ns,double size,const double *c,double scale,int n,
            double *ds,double *g,double *dg,double *cap,double *summary){
    if(n<16||n%16||!(scale>=.5&&scale<=1.))return -1;
    double L=0.,gap=1.e6,support=0.,sides[2]={655.35,655.35},prev=0.;
    double B=1.,R=0.,H=0.,E=0.,K=0.,V=1.;
    double q[3],d[3],e[3];
    for(int k=14;k<110;k++)summary[k]=0.;
    for(int j=0;j<=n;j++){
        double u=(double)j/n,rate=eval(c,u,q,d,e);
        if(!(rate>1.5e-5))return -2;
        double tx=d[0]/rate,ty=d[1]/rate,co=cos(q[2]),si=sin(q[2]);
        double bx=co*tx+si*ty,by=co*ty-si*tx;
        double h=d[2]/rate;
        double k=(tx*e[1]-ty*e[0])/(rate*rate);
        double dh=(e[2]-h*(tx*e[0]+ty*e[1]))/(rate*rate);
        double bound=fabs(bx)+LATERAL*fabs(by)+LEVER*fabs(h);
        /* F429 bounds |psi''| + |h|*|p''| rather than assuming cancellation. */
        double hs=(fabs(e[2])+fabs(h)*hypot(e[0],e[1]))/(rate*rate);
        double slope=(fabs(by)+LATERAL*fabs(bx))*fabs(k-h)+LEVER*hs;
        B=fmax(B,bound);R=fmax(R,slope);H=fmax(H,fabs(h));E=fmax(E,hs);K=fmax(K,fabs(k));
        for(int w=0;w<4;w++){
            double t=w%2?LATERAL:-LATERAL,z=w==1||w==2?LEVER:-LEVER;
            g[4*j+w]=bx+t*by+z*h;
            dg[4*j+w]=(-by+t*bx)*(k-h)+z*dh;
        }
        if(!(j%(n/16))){
            double sample[5];
            r1_sdf(o,ns,size,q[0],q[1],q[2],sample);
            gap=fmin(gap,sample[0]);
            double span=145*fabs(by)+140*fabs(bx);
            sides[0]=fmin(sides[0],span+r1_clear(o,ns,size,q[0],q[1],q[2],-ty,tx));
            sides[1]=fmin(sides[1],span+r1_clear(o,ns,size,q[0],q[1],q[2],ty,-tx));
        }
        support=fmax(support,145*fabs(by)+140*fabs(bx));
        double v=fmin(VEL/bound,fmin(3.18/fmax(.001,fabs(h)),sqrt(CURVE/fmax(.001,fabs(k)))));
        cap[j]=scale*v;
        V=fmin(V,v);
        if(j){
            double mid=eval(c,u-.5/n,q,d,e);
            ds[j-1]=(prev+4*mid+rate)/(6*n);
            L+=ds[j-1];
        }
        /* Sixteen subintervals for a second DP. Record both endpoints
         * of each, so a change of limiting wheel is retained. */
        int stride=n/16;
        for(int i=j==0?0:(j-1)/stride;i<=j/stride && i<16;i++){
            double *cell=summary+14+6*i;
            if(j==stride*i)cell[0]=L;
            cell[1]=L;
            cell[2]=fmax(cell[2],bound);cell[3]=fmax(cell[3],slope);
            cell[4]=fmax(cell[4],fabs(h));cell[5]=fmax(cell[5],hs);
        }
        prev=rate;
    }
    double v=fmin(V,clearance_cap(gap))*scale;
    v=fmin(v,fmin(sqrt(ACC/fmax(.01,R)),sqrt(7.31/fmax(.01,E))));
    double margin=fmin(4.,.30*gap);
    if(!(L>.002 && margin>.1))return -3;
    if(!r1_corridor(o,ns,size,c,sides))return -4;
    summary[0]=L;summary[1]=1.486/B;summary[2]=v;summary[3]=B;summary[4]=R;
    summary[5]=H;summary[6]=E;summary[7]=gap;
    summary[8]=floor(sides[0]*100);summary[9]=floor(sides[1]*100);
    /* A short guarded span may have different support at its two ends.
       Keep the whole side inside the certified tube, at least 1.5 mm
       CBF margin and another millimetre for projection error. */
    margin=fmin(margin,fmin(sides[0],sides[1])-support-1.10);
    summary[10]=floor(margin*100);summary[11]=support;summary[12]=V*scale;summary[13]=K;
    for(int j=0;j<=n;j++)cap[j]=fmin(cap[j],v);
    return summary[10] < 149. ? 1:0;
}

/* Along the reference, projecting each corner one gamma interval ahead
 * estimates the CBF demand. In the tangent frame let b=(cos beta,sin beta),
 * beta_s = curvature - yaw_s. The lateral coordinate of a corner is
 * z=-b.y*vx+b.x*vy.  The maximum of z+z_dot/gamma over all FOUR corners
 * is the sum of the two absolute coefficients times their half lengths.
 * This ranks optional splits and anticipates short-span speed demand. It
 * never sets a certified tube width. If cap is given, intersect the four
 * affine inequalities in speed for each station including both end clamps.
 * room includes the margin, and an additional allowance for tracking. */
static double projected_support(const double *c, double speed, double room, double *cap) {
    double high=0.,q[3],u[3],a[3];
    for(int j=0;j<=32;j++){
        double l=eval(c,j/32.,q,u,a);
        if(l<1.e-5) {
            if (cap) *cap=0.;
            return 1.e6;
        }
        double co=cos(q[2]),si=sin(q[2]);
        double bx=(co*u[0]+si*u[1])/l,by=(co*u[1]-si*u[0])/l;
        double k=(u[0]*a[1]-u[1]*a[0])/(l*l*l);
        for(int p=0;p<=((j==0)||(j==32));p++){
            double h=(p?0.:k)-u[2]/l;
            double r=h*speed/30.;
            high=fmax(high,145.*fabs(by+r*bx)+140.*fabs(bx-r*by));
            if (!cap) continue;
            for (int i=0;i<4;i++) {
                double x=(i&1)?145.:-145., y=(i&2)?140.:-140.;
                double pos=y*bx-x*by, slope=-h*(x*bx+y*by)/30.;
                if (pos>=room) *cap=0.;
                else if (slope>0.) *cap=fmin(*cap,(room-pos)/slope);
            }
        }
    }
    return high;
}
double r1_support_ahead(const double *c,double speed) {
    return projected_support(c,speed,0.,0);
}
double r1_barrier_limit(const double *c,double speed,double room,double trigger,double reserve) {
    double cap=speed;
    double high=projected_support(c,speed,room-reserve,&cap);
    return high>room+trigger ? cap:speed;
}
