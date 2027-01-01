/* 48 x 41 bounded BGR strips, identical geometry to frustum._python_fit.
 * No OpenCV ABI, globals, heap allocations or worker threads. The caller
 * performs the calibrated projective map and cv::remap before entering.
 */
#include <math.h>
#include <stdint.h>
#include <stddef.h>

#ifdef _WIN32
#define PUBLIC __declspec(dllexport)
#else
#define PUBLIC __attribute__((visibility("default")))
#endif

enum { N=48, S=41, P=35 };

static double clamp(double a,double lo,double hi) {
    return a<lo ? lo : (a>hi ? hi : a);
}

/* J = (nx,ny,1). Eliminate the intercept and solve the weighted scatter
 * equations for the two centre corrections before updating the radius.
 * Reject degenerate angular support instead of amplifying a near-zero pivot.
 */
static int step(double p[N][2],const int *valid,double band,int trim,double *x,double *y,double *r) {
    double w=0.,xw=0.,yw=0.,x2=0.,xy=0.,y2=0.,d=0.,dx=0.,dy=0.;
    for(int i=0;i<N;i++) {
        if(!valid[i]) continue;
        double a=p[i][0]-*x,b=p[i][1]-*y;
        double length=sqrt(a*a+b*b);
        if(!(length>1.e-6)) return 0;
        double err=length-*r,e=fabs(err);
        if(trim && e>5.*band) continue;
        double wt=e>band ? band/e : 1.;
        double nx=a/length,ny=b/length;
        w+=wt;
        xw+=wt*nx;
        yw+=wt*ny;
        x2+=wt*nx*nx;
        xy+=wt*nx*ny;
        y2+=wt*ny*ny;
        d+=wt*err;
        dx+=wt*nx*err;
        dy+=wt*ny*err;
    }
    if(w<=1.e-5) return 0;
    x2-=xw*xw/w;
    xy-=xw*yw/w;
    y2-=yw*yw/w;
    dx-=xw*d/w;
    dy-=yw*d/w;
    double det=x2*y2-xy*xy;
    if(!(det>1.e-10*w*w)) return 0;
    double u=(dx*y2-dy*xy)/det;
    double v=(dy*x2-dx*xy)/det;
    *x+=u;
    *y+=v;
    *r+=(d-u*xw-v*yw)/w;
    return 1;
}

PUBLIC int r1_fit48(const uint8_t pix[N][S][3], const double unit[N][2],
                    double radius,double out[4]) {
    if(!pix || !unit || !out || !(radius>=10. && radius<=260.)) return 0;
    double score[N][P],p[N][2];
    float amp[N][P+2];
    int valid[N],shift[N],votes=0;
    for(int i=0;i<N;i++) {
        for(int j=0;j<P+2;j++) {
            int power=0;
            for(int c=0;c<3;c++) {
                int diff=(int)pix[i][j+4][c]-(int)pix[i][j][c];
                power+=diff*diff;
            }
            amp[i][j]=sqrtf((float)power);
        }
        int k=0;
        double best=0.;
        for(int j=0;j<P;j++) {
            double a=amp[i][j+1];
            score[i][j]=(a>=8. && a>=amp[i][j] && a>amp[i][j+2]) ? clamp(a,0.,20.) : 0.;
            double t=(j-17)/13.;
            double q=score[i][j]/(1.+t*t);
            if(q>best) { k=j; best=q; }
        }
        valid[i]=(best>0.);
        votes+=valid[i];
        shift[i]=k-17;
    }
    if(votes<27) return 0;

    double bx=0.,by=0.,largest=-1.;
    for(int i=0;i<N;i++) {
        int other=(i+12)%N;
        double x=unit[i][0]*shift[i]+unit[other][0]*shift[other];
        double y=unit[i][1]*shift[i]+unit[other][1]*shift[other];
        double consensus=0.;
        for(int j=0;j<N;j++) {
            if(!valid[j]) continue;
            double residual=fabs(x*unit[j][0]+y*unit[j][1]-shift[j]);
            if(residual<3.) consensus+=3.-residual;
        }
        if(consensus>largest) { largest=consensus; bx=x; by=y; }
    }
    for(int i=0;i<N;i++) {
        int k=1;
        double target=unit[i][0]*bx+unit[i][1]*by;
        double best=0.;
        for(int j=0;j<P;j++) {
            double t=(j-17-target)/3.;
            double q=score[i][j]/(1.+t*t);
            if(q>best) { k=j+1; best=q; }
        }
        float a=amp[i][k-1],b=amp[i][k],c=amp[i][k+1];
        float denom=2.f*b-a-c;
        double delta=clamp(.5f*(c-a)/(denom>1.e-6f ? denom : 1.e-6f),-.5,.5);
        double length=radius*(1.+(k-18.+delta)/80.);
        p[i][0]=unit[i][0]*length;
        p[i][1]=unit[i][1]*length;
    }

    double sc=clamp(radius/40.,1.,2.);
    double x=bx*radius/80.,y=by*radius/80.,r=radius;
    const double bands[4]={1.*sc,.5*sc,.32*sc,.20*sc};
    for(int j=0;j<4;j++)
        if(!step(p,valid,bands[j],j>=2,&x,&y,&r)) return 0;

    double sum=0.,u=0.,v=0.;
    int count=0;
    for(int i=0;i<N;i++) {
        if(!valid[i]) continue;
        double a=p[i][0]-x,b=p[i][1]-y;
        double err=sqrt(a*a+b*b)-r;
        if(fabs(err)<.72*sc) {
            u+=unit[i][0];
            v+=unit[i][1];
            sum+=err*err;
            count++;
        }
    }
    if(count<27 || sqrt(u*u+v*v)>.45*count || fabs(r-radius)>.07*radius ||
       x*x+y*y>(.24*radius)*(.24*radius)) return 0;
    double rms=sqrt(sum/count);
    if(!isfinite(rms) || rms*sqrt(2./count)>.11*sc) return 0;
    out[0]=x;
    out[1]=y;
    out[2]=r;
    out[3]=rms;
    return count;
}
