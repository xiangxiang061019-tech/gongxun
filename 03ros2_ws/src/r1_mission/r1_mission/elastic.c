/* SE(2) cardinal cubic control points. Positions in m, third coordinate
 * 0.2246 * unwrapped yaw to put translations and turns on wheel scale.
 * Endpoints use linear extrapolation. Knot positions AND tangents depend on
 * these variables, so every line search stays on the parametric C2 manifold.
 * Geometry is subsequently certified on the full interval and in binary32. */
#include <math.h>
#include <string.h>
#define ARM .2246
#define DOF (25*3)
#define HISTORY 6
#define SAMPLES 8
extern void r1_sdf(const double*,int,double,double,double,double,double*);
static double sq(double x){return x*x;}
static double inner(const double *x,const double *y,int m){
    double t=0.;
    for(int i=0;i<m;i++)t+=x[i]*y[i];
    return t;
}
typedef struct {
    const double *obs,*origin,*move,*weights;
    int count,n,calls;
    double width,target,coupling;
    double span[24],stats[6];
} problem;

/* Reverse-mode derivatives of the quadrature integrand. P, D, E mean
 * centre pose, first and second derivatives in the knot parameter u. */
static double integrand(problem *p,int seg,double u,const double *P,const double *D,const double *E,
                        double *dP,double *dD,double *dE){
    double x=D[0],y=D[1],z=D[2],i=E[0],j=E[1],q=E[2];
    double r2=x*x+y*y+1.e-14,r=sqrt(r2),dot=x*i+y*j,cross=x*j-y*i;
    double k=cross/(r*r2),h=z/(ARM*r),hs=(q-z*dot/r2)/(ARM*r2);
    double c=cos(P[2]/ARM),s=sin(P[2]/ARM),bx=c*x+s*y,by=c*y-s*x;
    double ax=hypot(bx,.004),ay=hypot(by,.004),w=hypot(z,.003);
    double ak=hypot(k,.010),ah=hypot(h,.010);
    double motor=(ax+1.45*ay+w)/.953;
    double turn=r*sqrt(ak/.646);
    double mix=hypot(motor-turn,.012);
    double T=.5*(motor+turn+mix);
    double f=.5*(1+(motor-turn)/mix);
    const double *W=p->weights;
    /* Smooth the envelope around a change of lane direction. A cubic
     * penalty uses both limiting ratios for a chosen corner speed. This
     * does not replace the exact time projection or the sweep certificate.
     * The window is a function of knot parameter only, independent of P. */
    double extra=0.,dextra=0.,turn_cost=0.,dturn=0.;
    if(W[8]>0.){
        double wgt=W[8]*exp(-.5*sq(((seg+u)-.5*(p->n-1))/W[9]));
        double v=W[10],ratio=motor*v/r,turn_ratio=ak*v*v/.644;
        double excess=fmax(0.,ratio-1.),ct=fmax(0.,turn_ratio-1.);
        extra=wgt*sq(excess)*excess;
        dextra=3.*wgt*sq(excess)*v;
        turn_cost=wgt*sq(ct)*ct;
        dturn=3.*wgt*sq(ct)*v*v*k/(.644*ak);
    }
    double gbx=(f+dextra)*bx/(ax*.953),gby=1.45*(f+dextra)*by/(ay*.953);
    double gx=gbx*c-gby*s,gy=gbx*s+gby*c,gz=(f+dextra)*z/(w*.953);
    dP[2]=(gbx*by-gby*bx)/ARM;
    double kr=W[0], hr=W[1], couple=p->coupling;
    double C=kr*k*k+hr*hs*hs+couple*ak*ah;
    double dk=(1-f)*.5*turn*k/(ak*ak)+r*(2*kr*k+couple*ah*k/ak);
    double dh=r*couple*ak*h/ah;
    double dhs=r*2*hr*hs;
    /* L4/L6 costs flatten the peaks that set the MCU's per-SEG cap.
     * The relative turn k-h is also the translational wheel slew term. */
    double k2=k*k;
    C+=W[2]*k2*k2+W[3]*sq(h)+W[4]*sq(k-h)+W[6]*k2*k2*k2;
    dk+=r*(4*W[2]*k2*k+2*W[4]*(k-h)+6*W[6]*k2*k2*k);
    dh+=r*(2*W[3]*h+2*W[4]*(h-k));
    C+=turn_cost+extra;
    dk+=r*dturn;
    double grd=(1-f)*turn/r+C-dextra*motor/r;
    double v[5];
    r1_sdf(p->obs,p->count,p->width,P[0]*1000,P[1]*1000,P[2]/ARM,v);
    /* Cubic hinge, zero slope outside the preferred clearance. */
    double lack=fmax(0.,p->target-v[0])*.025;
    double penalty=p->weights[7]*6.*lack*lack*lack;
    double dd=-p->weights[7]*.45*lack*lack*r;
    dP[0]=dd*1000*v[1]; dP[1]=dd*1000*v[2]; dP[2]+=dd*v[3]/ARM;
    grd+=penalty;
    double d_cross=dk/(r*r2),d_dot=-dhs*z/(ARM*r2*r2);
    grd+=(-3*dk*k-dh*h-2*dhs*hs-2*d_dot*dot)/r;
    gz+=dh/(ARM*r)-dhs*dot/(ARM*r2*r2);
    /* Mesh regularisation prevents singular speed and collapsing spans. */
    double a=p->span[seg];
    double residual=r/a-1., reg=.22*a*sq(residual)+.022*sq(dot/r)/a;
    grd+=.44*residual-.044*sq(dot/r)/(a*r);
    d_dot+=.044*dot/(r2*a);
    dD[0]=gx+grd*x/r+d_cross*j+d_dot*i;
    dD[1]=gy+grd*y/r-d_cross*i+d_dot*j;
    dD[2]=gz;
    dE[0]=-d_cross*y+d_dot*x;
    dE[1]= d_cross*x+d_dot*y;
    dE[2]=dhs/(ARM*r2);
    p->stats[0]+=T; p->stats[1]+=r*sq(k); p->stats[2]+=r*sq(hs);
    p->stats[3]+=r*ak*ah; p->stats[4]+=r*penalty; p->stats[5]=fmin(p->stats[5],v[0]);
    return T+r*(C+penalty)+reg;
}
static double objective(problem *p,const double *x,double *g){
    double b[DOF+6],grad[DOF+6]={0},value=0;
    int n=p->n,m=3*n;
    p->calls++;
    memset(p->stats,0,sizeof p->stats);
    p->stats[5]=1.e9;
    memcpy(b+3,x,m*sizeof(double));
    for(int l=0;l<3;l++){
        b[l]=2*x[l]-x[l+3];
        b[m+3+l]=2*x[m-3+l]-x[m-6+l];
    }
    for(int j=0;j<n-1;j++)for(int s=0;s<SAMPLES;s++){
        double u=(s+.5)/SAMPLES,v=1-u;
        const double basis[3][4]={{v*v*v/6,(4-6*u*u+3*u*u*u)/6,(4-6*v*v+3*v*v*v)/6,u*u*u/6},
          {-.5*v*v,-2*u+1.5*u*u,2*v-1.5*v*v,.5*u*u},{v,3*u-2,3*v-2,u}};
        double Q[3][3]={{0}},adj[3][3];
        for(int k=0;k<3;k++)for(int h=0;h<4;h++)for(int l=0;l<3;l++)
            Q[k][l]+=basis[k][h]*b[3*(j+h)+l];
        value+=integrand(p,j,u,Q[0],Q[1],Q[2],adj[0],adj[1],adj[2]);
        for(int k=0;k<3;k++)for(int h=0;h<4;h++)for(int l=0;l<3;l++)
            grad[3*(j+h)+l]+=basis[k][h]*adj[k][l];
    }
    for(int k=0;k<5;k++) p->stats[k]/=SAMPLES;
    for(int l=0;l<3;l++){
        grad[3+l]+=2*grad[l]; grad[6+l]-=grad[l];
        grad[m+l]+=2*grad[m+3+l]; grad[m-3+l]-=grad[m+3+l];
    }
    value/=SAMPLES;
    for(int k=0;k<m;k++){
        double d=x[k]-p->origin[k];
        double w=p->weights[5]*(k%3==2?.27:.46);
        value+=w*d*d;
        g[k]=p->move[k] ? grad[k+3]/SAMPLES+2*w*d:0.;
    }
    return value;
}

/* cap=0 exposes gradients for finite-difference checks. In solve mode use
 * limited-memory BFGS with projected fixed coordinates and Armijo descent. */
int r1_optimize(const double *obs,int count,double width,int n,double *x,const double *move,
                int cap,double target,double coupling,const double *weights,double *out){
    if(!weights || !(coupling>=0.) || !isfinite(coupling))return 0;
    for(int k=0;k<11;k++)if(!(weights[k]>=0.)||!isfinite(weights[k]))return 0;
    if(weights[9]<=0. || weights[10]>1.)return 0;
    if(n<3||n>25||count<1||cap<0||cap>150||!(target>=8 && target<100))return 0;
    int m=3*n;
    double initial[DOF],g[DOF],z[DOF],y[DOF],next[DOF];
    double S[HISTORY][DOF],Y[HISTORY][DOF],rho[HISTORY],alpha[HISTORY];
    memcpy(initial,x,m*sizeof(double));
    problem p={.obs=obs,.count=count,.width=width,.origin=initial,.move=move,.n=n,
               .target=target,.coupling=coupling,.weights=weights};
    for(int i=0;i<n-1;i++)
        p.span[i]=fmax(.06,hypot(x[3*i+3]-x[3*i],x[3*i+4]-x[3*i+1]));
    double fx=objective(&p,x,g);
    out[0]=fx;
    int iter=0,steps=0;
    for(;iter<cap;iter++){
        memcpy(z,g,m*sizeof(double));
        int sz=steps<HISTORY?steps:HISTORY;
        for(int k=steps-1;k>=steps-sz;k--){
            int a=k%HISTORY;
            alpha[a]=rho[a]*inner(S[a],z,m);
            for(int j=0;j<m;j++)z[j]-=alpha[a]*Y[a][j];
        }
        int last=(steps+HISTORY-1)%HISTORY;
        double scale=steps?1./(rho[last]*inner(Y[last],Y[last],m)):.025;
        for(int j=0;j<m;j++)z[j]*=scale;
        for(int k=steps-sz;k<steps;k++){
            int a=k%HISTORY;
            double beta=rho[a]*inner(Y[a],z,m);
            for(int j=0;j<m;j++)z[j]+=(alpha[a]-beta)*S[a][j];
        }
        double norm=sqrt(inner(z,z,m)),slope=inner(g,z,m);
        if(!(norm>1.e-8 && slope>1.e-12))break;
        double t=fmin(1.,.165/norm),new_f=fx;
        int ok=0;
        for(int line=0;line<13;line++,t*=.5){
            for(int j=0;j<m;j++)next[j]=x[j]-t*z[j];
            new_f=objective(&p,next,y);
            if(isfinite(new_f) && new_f<=fx-1.e-4*t*slope){ok=1;break;}
        }
        if(!ok)break;
        double den=0.;
        for(int j=0;j<m;j++)den+=(next[j]-x[j])*(y[j]-g[j]);
        if(den>1.e-13){
            int a=steps%HISTORY;
            for(int j=0;j<m;j++){S[a][j]=next[j]-x[j];Y[a][j]=y[j]-g[j];}
            rho[a]=1./den; steps++;
        }
        double diff=fx-new_f;
        memcpy(x,next,m*sizeof(double)); memcpy(g,y,m*sizeof(double)); fx=new_f;
        if(diff<1.e-8)break;
    }
    fx=objective(&p,x,g);
    out[1]=fx;out[2]=iter;out[3]=p.calls;
    memcpy(out+4,p.stats,sizeof p.stats);
    memcpy(out+10,g,m*sizeof(double));
    return isfinite(fx);
}

/* Independent finite differences must keep the reference net and the
 * quadrature mesh fixed when differentiating w.r.t. the optimization DOF. */
int r1_gradient_test(const double *obs,int count,double width,int n,const double *origin,
                     const double *x,const double *weights,double *out){
    if(n<3||n>25||count<1)return 0;
    double mask[DOF];
    for(int i=0;i<3*n;i++)mask[i]=1;
    problem p={.obs=obs,.count=count,.width=width,.origin=origin,.move=mask,.n=n,
               .target=36.,.coupling=.026,.weights=weights};
    for(int i=0;i<n-1;i++)
        p.span[i]=fmax(.06,hypot(origin[3*i+3]-origin[3*i],origin[3*i+4]-origin[3*i+1]));
    out[0]=objective(&p,x,out+1);
    out[3*n+1]=p.stats[4];
    return isfinite(out[0]);
}
