/* Exact convex distances, millimetres and radians. An obstacle is (cx,cy,hx,hy,r).
 * The returned normal is d(distance)/d(robot position). At a tie choose one
 * active face deterministically. Only the angular component has units mm/rad.
 */
#include <math.h>
#include <float.h>

#define A 145.0
#define B 140.0
#define FAR_MM 1e9
static double signum(double x) {return (x>0)-(x<0);}
static double bound(double x, double w) {return fmax(-w, fmin(w,x));}
static void keep(double *r, double d, double nx, double ny, double w, int id) {
    if(d<r[0]) { r[0]=d; r[1]=nx; r[2]=ny; r[3]=w; r[4]=id; }
}
static double side(double x) {return x<0?-1.:1.;}

static void disk(double x,double y,double c,double s,double radius,double *out,int id) {
    const double u=c*x+s*y, v=-s*x+c*y, a=fabs(u)-A,b=fabs(v)-B;
    double du,dv,d;
    if (a>0 && b>0) { d=hypot(a,b); du=side(u)*a/d; dv=side(v)*b/d; }
    else if(a>b) {d=a; du=side(u); dv=0;}
    else {d=b; du=0; dv=side(v);}
    keep(out,d-radius,du*c-dv*s,du*s+dv*c,du*v-dv*u,id);
}

static void box(double x,double y,double c,double s,double hx,double hy,double *out,int id) {
    double ac=fabs(c),as=fabs(s),dc=-s*signum(c),ds=c*signum(s);
    double gx=fabs(x)-hx-A*ac-B*as, gy=fabs(y)-hy-A*as-B*ac;
    if (gx>=out[0] || gy>=out[0]) return;
    double u=c*x+s*y, v=-s*x+c*y, gu=fabs(u)-A-hx*ac-hy*as, gv=fabs(v)-B-hx*as-hy*ac;
    double d=fmax(fmax(gx,gy),fmax(gu,gv));
    if (d>=out[0]) return;
    if (d<=0) { /* SAT gives exact translational penetration depth for a box pair. */
        if (d==gx) keep(out,d,side(x),0,-A*dc-B*ds,id);
        else if (d==gy) keep(out,d,0,side(y),-A*ds-B*dc,id);
        else if (d==gu) keep(out,d,side(u)*c,side(u)*s,side(u)*v-hx*dc-hy*ds,id);
        else keep(out,d,-side(v)*s,side(v)*c,-side(v)*u-hx*ds-hy*dc,id);
        return;
    }
    /* For disjoint polygons the SAT gap alone is NOT the corner distance.
       Evaluate both vertex/edge families; this also covers vertex/vertex. */
    double best=out[0]*out[0], nx=0,ny=0,rot=0;
    for(int i=-1;i<=1;i+=2) for(int j=-1;j<=1;j+=2) {
        double rx=c*i*A-s*j*B,ry=s*i*A+c*j*B;
        double dx=x+rx-bound(x+rx,hx), dy=y+ry-bound(y+ry,hy), q=dx*dx+dy*dy;
        if(q<best) {best=q; nx=dx; ny=dy; rot=rx*dy-ry*dx;}
        double pu=u-c*i*hx-s*j*hy, pv=v+s*i*hx-c*j*hy;
        double du=pu-bound(pu,A),dv=pv-bound(pv,B);
        q=du*du+dv*dv;
        if(q<best) {best=q; nx=c*du-s*dv; ny=s*du+c*dv; rot=du*pv-dv*pu;}
    }
    if(best>0) {d=sqrt(best); keep(out,d,nx/d,ny/d,rot/d,id);}
}
void r1_sdf(const double *obs,int count,double size,double x,double y,double angle,double *out) {
    double c=cos(angle),s=sin(angle),dc=-s*signum(c),ds=c*signum(s);
    double ex=A*fabs(c)+B*fabs(s),ey=A*fabs(s)+B*fabs(c);
    out[0]=DBL_MAX;
    keep(out,x-ex,1,0,-A*dc-B*ds,-1);
    keep(out,size-x-ex,-1,0,-A*dc-B*ds,-2);
    keep(out,y-ey,0,1,-A*ds-B*dc,-3);
    keep(out,size-y-ey,0,-1,-A*ds-B*dc,-4);
    for(int i=0;i<count;i++,obs+=5) {
        if(obs[4]>0) disk(x-obs[0],y-obs[1],c,s,obs[4],out,i);
        else box(x-obs[0],y-obs[1],c,s,obs[2],obs[3],out,i);
    }
}

/* Ray cast the robot centre against exact configuration-space obstacles.
   Four separating-axis intervals give a dilated box. A dilated disk is a
   rounded rectangle in body coordinates: two boxes and four corner disks. */
static int slab(double x,double dx,double h,double *lo,double *hi){
    if(fabs(dx)<1e-12) return fabs(x)<=h;
    double a=(-h-x)/dx,b=(h-x)/dx;
    *lo=fmax(*lo,fmin(a,b)); *hi=fmin(*hi,fmax(a,b));
    return *lo<=*hi;
}
static double hit_disk(double u,double v,double du,double dv,double radius,double best){
    for(int i=0;i<=1;i++) {
        double lo=0, hi=best;
        if(slab(u,du,A+(i?radius:0),&lo,&hi) && slab(v,dv,B+(i?0:radius),&lo,&hi))
            best=fmin(best,lo);
    }
    for(int i=-1;i<=1;i+=2) for(int j=-1;j<=1;j+=2) {
        double x=u-A*i,y=v-B*j,b=x*du+y*dv,k=x*dv-y*du,t=radius*radius-k*k;
        if(t>=0 && -b+sqrt(t)>=0) best=fmin(best,fmax(0,-b-sqrt(t)));
    }
    return best;
}
double r1_clear(const double *obs,int count,double size,double x,double y,double angle,double dx,double dy) {
    double c=cos(angle),s=sin(angle), ac=fabs(c),as=fabs(s);
    double ex=A*ac+B*as,ey=A*as+B*ac, du=dx*c+dy*s,dv=-dx*s+dy*c;
    double best=FAR_MM;
    if(fabs(dx)>1e-12) best=(dx>0 ? size-ex-x : x-ex)/fabs(dx);
    if(fabs(dy)>1e-12) best=fmin(best,(dy>0 ? size-ey-y : y-ey)/fabs(dy));
    for(int i=0;i<count;i++,obs+=5) {
        double rx=x-obs[0],ry=y-obs[1],u=c*rx+s*ry,v=c*ry-s*rx;
        double hx=obs[2],hy=obs[3],lo=0,hi=best;
        if(obs[4]>0) best=hit_disk(u,v,du,dv,obs[4],best);
        else if(slab(rx,dx,ex+hx,&lo,&hi) && slab(ry,dy,ey+hy,&lo,&hi) &&
                slab(u,du,A+ac*hx+as*hy,&lo,&hi) && slab(v,dv,B+as*hx+ac*hy,&lo,&hi))
            best=fmin(best,lo);
    }
    return fmax(0,best);
}
