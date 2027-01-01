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
    if(d<r[0]) { r[0]=fabs(d)<1.e-11?0.:d; r[1]=nx; r[2]=ny; r[3]=w; r[4]=id; }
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
    /* The SAT gap may be a few ulps above zero at exact ray contact
       while the rounded vertex-to-edge squared distance is already zero. */
    if (d<=1.e-9) { /* SAT gives exact translational penetration depth. */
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
        /* A circle's axis-aligned box and the rotated footprint supply
           lower bounds even in penetration. Preserve the active face on ties. */
        if(obs[4]>0) {
            double u=x-obs[0],v=y-obs[1];
            if(fabs(u)-ex-obs[4]>out[0]+1e-9 || fabs(v)-ey-obs[4]>out[0]+1e-9)continue;
            disk(u,v,c,s,obs[4],out,i);
        }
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
static double hit_disk(double u,double v,double du,double dv,double radius,double best,double hx_body,double hy_body){
    for(int i=0;i<=1;i++) {
        double lo=0, hi=best;
        if(slab(u,du,hx_body+(i?radius:0),&lo,&hi) && slab(v,dv,hy_body+(i?0:radius),&lo,&hi))
            best=fmin(best,lo);
    }
    for(int i=-1;i<=1;i+=2) for(int j=-1;j<=1;j+=2) {
        double x=u-hx_body*i,y=v-hy_body*j,b=x*du+y*dv,k=x*dv-y*du,t=radius*radius-k*k;
        if(t>=0 && -b+sqrt(t)>=0) best=fmin(best,fmax(0,-b-sqrt(t)));
    }
    return best;
}
static double ray(const double *obs,int count,double size,double x,double y,double angle,double dx,double dy,
                  double hx_body,double hy_body) {
    double c=cos(angle),s=sin(angle), ac=fabs(c),as=fabs(s);
    double ex=hx_body*ac+hy_body*as,ey=hx_body*as+hy_body*ac, du=dx*c+dy*s,dv=-dx*s+dy*c;
    if(x<ex || x>size-ex || y<ey || y>size-ey)return 0.;
    double best=FAR_MM;
    if(fabs(dx)>1e-12) best=(dx>0 ? size-ex-x : x-ex)/fabs(dx);
    if(fabs(dy)>1e-12) best=fmin(best,(dy>0 ? size-ey-y : y-ey)/fabs(dy));
    for(int i=0;i<count;i++,obs+=5) {
        double rx=x-obs[0],ry=y-obs[1],hx=obs[2],hy=obs[3];
        /* Broad phase only. Before first contact the swept AABB is
           contained in the hull of the initial and current best AABBs. */
        double tx=rx+best*dx,ty=ry+best*dy;
        double w=ex+hx+1e-8,h=ey+hy+1e-8;
        if ((rx>w && tx>w) || (rx<-w && tx<-w) ||
            (ry>h && ty>h) || (ry<-h && ty<-h)) continue;
        double u=c*rx+s*ry,v=c*ry-s*rx,lo=0,hi=best;
        if(obs[4]>0) best=hit_disk(u,v,du,dv,obs[4],best,hx_body,hy_body);
        else if(slab(rx,dx,ex+hx,&lo,&hi) && slab(ry,dy,ey+hy,&lo,&hi) &&
                slab(u,du,hx_body+ac*hx+as*hy,&lo,&hi) && slab(v,dv,hy_body+as*hx+ac*hy,&lo,&hi))
            best=fmin(best,lo);
    }
    return fmax(0,best);
}

double r1_clear(const double *obs,int count,double size,double x,double y,double angle,double dx,double dy) {
    return ray(obs,count,size,x,y,angle,dx,dy,A,B);
}

#define TUBE_TOL .18

typedef struct {double p,d,b,k;} cubic;
static cubic axis(double a,double b,double l,double r){
    return (cubic){a,l,3*(b-a)-2*l-r,l+r-2*(b-a)};
}
typedef struct {
    cubic x,y,yaw;
    double size,best[2];
    const double *obs;
    int count,nodes;
    double floor[2];
} tube;
/* At interval midpoint enlarge the two half axes enough to cover EVERY
   footprint in the interval, including its displacement along any candidate
   lateral ray. The first contact against that swept superset bounds the
   minimum width from below. Use angular changes of the tangent, not the
   size of its along-track derivative. Millimetres, radians. */
static int enclose(tube *h,double mid,double du,unsigned depth){
    if(++h->nodes>600000 || depth>30)return 0;
    cubic u=h->x,v=h->y;
    double x=u.p+mid*(u.d+mid*(u.b+mid*u.k));
    double y=v.p+mid*(v.d+mid*(v.b+mid*v.k));
    double dx=u.d+mid*(2*u.b+mid*3*u.k),dy=v.d+mid*(2*v.b+mid*3*v.k);
    double hx=u.b+mid*3*u.k,hy=v.b+mid*3*v.k;
    double g=hypot(dx,dy);
    if(g<.009)return 0;
    double nx=-dy/g,ny=dx/g;
    cubic w=h->yaw;
    double yaw=w.p+mid*(w.d+mid*(w.b+mid*w.k)),c=cos(yaw),s=sin(yaw);
    double base=A*fabs(c*nx+s*ny)+B*fabs(c*ny-s*nx);
    int split=0;
    double dv=du*(2*hypot(hx,hy)+3*du*hypot(u.k,v.k));
    if(dv>=g) split=1;
    else {
        double side=du*(2*fabs(nx*hx+ny*hy)+3*du*fabs(nx*u.k+ny*v.k));
        double bend=atan2(side,g-dv);
        double turn=du*(fabs(w.d+mid*(2*w.b+3*mid*w.k))+
                        du*(fabs(w.b+3*mid*w.k)+du*fabs(w.k)));
        double lower=fmax(B,base-A*(turn+bend));
        double pad_x=du*(fabs(dx*c+dy*s)+du*(fabs(hx*c+hy*s)+du*fabs(u.k*c+v.k*s)));
        double pad_y=du*(fabs(dy*c-dx*s)+du*(fabs(hy*c-hx*s)+du*fabs(v.k*c-u.k*s)));
        for(int i=0;i<2;i++,nx=-nx,ny=-ny) {
            double real=base+ray(h->obs,h->count,h->size,x,y,yaw,nx,ny,A,B);
            if(real<h->best[i])h->best[i]=real;
            if(h->best[i]-fmax(lower,h->floor[i])<=TUBE_TOL)continue;
            double shift=202.*turn+(h->best[i]-lower)*bend;
            double bound=lower+ray(h->obs,h->count,h->size,x,y,yaw,nx,ny,
                                    A+pad_x+shift,B+pad_y+shift);
            if(bound<h->best[i]-TUBE_TOL)split=1;
        }
    }
    if(!split)return 1;
    du*=.5;
    return enclose(h,mid-du,du,depth+1) && enclose(h,mid+du,du,depth+1);
}
int r1_corridor(const double *obs,int count,double size,const double *c,double *sides){
    tube h={axis(c[0],c[2],c[4],c[6]),axis(c[1],c[3],c[5],c[7]),
            axis(c[8],c[8]+c[9],c[10],c[11]),size,
            {sides[0],sides[1]},obs,count,0,{0.,0.}};
    /* A parallel wall imposes the same lower bound for every yaw. Its
       lateral coordinate already includes the footprint support, exactly
       cancelling the term subtracted by a ray cast. Cull solids outside the
       full longitudinal sweep using its Bezier hull and the circumscribed
       body radius. Only enable the projection for a constant normal. */
    for(int k=0;k<2;k++) {
        int t=1-k;
        if(c[k]!=c[k+2] || c[k+4]!=0. || c[k+6]!=0.)continue;
        double dt=c[t+2]-c[t];
        if(dt==0. || c[t+4]*dt<=0. || c[t+6]*dt<=0. ||
           (3*dt-c[t+4]-c[t+6])*dt<0.)continue;
        double lo=fmin(c[t],c[t+2])-202.,hi=fmax(c[t],c[t+2])+202.;
        for(int j=0;j<2;j++){
            double sign=(j==k?-1.:1.)*side(dt);
            double lower=sign>0 ? size-c[k]:c[k];
            for(int i=0;i<count;i++){
                const double *o=obs+5*i;
                if(o[t]+o[t+2]<lo || o[t]-o[t+2]>hi)continue;
                double lateral=sign*(o[k]-c[k]);
                if(lateral+o[k+2]<-202.)continue;
                lower=fmin(lower,lateral-o[k+2]);
            }
            h.floor[j]=lower;
        }
    }
    if(!enclose(&h,.5,.5,0))return 0;
    for(int i=0;i<2;i++) sides[i]=fmax(0.,h.best[i]-TUBE_TOL);
    return h.nodes;
}

/* Continuous footprint certificate, with interval-local Taylor bounds.
 * Translating the OBB by r or rotating it by a radians changes every
 * obstacle distance by at most r + hypot(A,B)*|a|. A finite sample set
 * alone cannot certify clearance near a corner. */
typedef struct {
    const double *obs;
    int count,nodes;
    double size,limit,minimum;
    cubic ax[3];
} certificate;
static int certify_cell(certificate *p,double u,double r,unsigned depth){
    if(depth>26 || ++p->nodes>120000) return 0;
    double q[3],v[3],a[3],j[3],out[5];
    for(int k=0;k<3;k++){
        cubic f=p->ax[k];
        q[k]=f.p+u*(f.d+u*(f.b+u*f.k));
        v[k]=f.d+u*(2*f.b+3*u*f.k);
        a[k]=f.b+3*u*f.k;
        j[k]=f.k;
    }
    r1_sdf(p->obs,p->count,p->size,q[0],q[1],q[2],out);
    if(!(out[0]>=p->limit))return 0;
    double dis=r*(hypot(v[0],v[1])+r*(hypot(a[0],a[1])+r*hypot(j[0],j[1])));
    double ang=r*(fabs(v[2])+r*(fabs(a[2])+r*fabs(j[2])));
    double lower=out[0]-dis-202.*ang;
    if(lower>=p->limit){
        p->minimum=fmin(p->minimum,lower);
        return 1;
    }
    r*=.5;
    return certify_cell(p,u-r,r,depth+1) && certify_cell(p,u+r,r,depth+1);
}
int r1_certify(const double *o,int n,double size,const double *c,double gap,double *proof){
    for(int i=0;i<12;i++)if(!isfinite(c[i]))return 0;
    if(!(gap>=0) || n<1 || !isfinite(size))return 0;
    certificate p={o,n,0,size,gap,DBL_MAX,{axis(c[0],c[2],c[4],c[6]),
         axis(c[1],c[3],c[5],c[7]),axis(c[8],c[8]+c[9],c[10],c[11])}};
    /* Straight, constant-attitude berth segments may touch the inclusive
     * lower limit at the endpoint. Test all four boundary distances exactly,
     * then certify an enlarged swept OBB against the interior solids. */
    int axis_id=c[0]==c[2] && c[4]==0 && c[6]==0 ? 1 :
                c[1]==c[3] && c[5]==0 && c[7]==0 ? 0 : -1;
    if(axis_id>=0 && c[9]==0 && c[10]==0 && c[11]==0){
        int k=axis_id;
        double d=c[k+2]-c[k];
        if(d && c[k+4]*d>=0 && c[k+6]*d>=0 && (3*d-c[k+4]-c[k+6])*d>=-1.e-10){
            double ac=fabs(cos(c[8])),as=fabs(sin(c[8]));
            double ex=A*ac+B*as,ey=A*as+B*ac;
            double outer=fmin(fmin(c[0],c[2])-ex,fmin(c[1],c[3])-ey);
            outer=fmin(outer,fmin(size-fmax(c[0],c[2])-ex,size-fmax(c[1],c[3])-ey));
            if(outer+1.e-10<gap)return 0;
            /* Continuous Minkowski expansion in body coordinates, centred
             * on the midpoint of the translation. No endpoint rounding. */
            double buffer[5]={DBL_MAX,0,0,0,0};
            double hx=.5*fabs(c[0]-c[2]),hy=.5*fabs(c[1]-c[3]);
            for(int i=0;i<n;i++){
                const double *b=o+5*i;
                double x=.5*(c[0]+c[2])-b[0],y=.5*(c[1]+c[3])-b[1];
                if(b[4]>0){
                    /* The disk centre sweeps a segment relative to the OBB. */
                    double dx=(c[2]-c[0])/fabs(d),dy=(c[3]-c[1])/fabs(d);
                    double co=cos(c[8]),si=sin(c[8]);
                    x=c[0]-b[0];y=c[1]-b[1];
                    double hit=hit_disk(co*x+si*y,-si*x+co*y,co*dx+si*dy,-si*dx+co*dy,
                                        b[4]+gap,FAR_MM,A,B);
                    if(hit<=fabs(d))return 0;
                }else box(x,y,cos(c[8]),sin(c[8]),b[2]+hx,b[3]+hy,buffer,i);
            }
            if(buffer[0]+1.e-10<gap)return 0;
            proof[0]=gap; proof[1]=1; return 1;
        }
    }
    if(!certify_cell(&p,.5,.5,0))return 0;
    proof[0]=p.minimum; proof[1]=p.nodes;
    return 1;
}

/* Swept fixed-attitude visibility. Slightly conservative square inflation
 * contains the exact Euclidean offset. The returned slack also prices edges. */
double r1_visible(const double *o,int n,double size,double x,double y,double tx,double ty,
                  double yaw,double pad){
    double dx=tx-x,dy=ty-y,d=hypot(dx,dy);
    if(d<1.e-8)return 0.;
    return ray(o,n,size,x,y,yaw,dx/d,dy/d,A+pad,B+pad)-d;
}

/* Visibility graph A*. Reject both the horizontal and vertical swept boxes
 * for the normal guide. The two optional orientation layers can expose a
 * slit where only one of these boxes fits. These are seeds only. Every
 * subsequent rotated cubic must pass the independent OBB certificate. */
typedef struct {
    double cost,heuristic;
    int previous,settled;
} vertex;
static int channel(double x,double y){
    return (y>=1000. && y<=1400. && ((x>=550. && x<=1000.) || (x>=1400. && x<=1850.))) ||
           (x>=1000. && x<=1400. && ((y>=550. && y<=1000.) || (y>=1400. && y<=1850.)));
}
static int prior(const double *p,const double *q){
    return p[0]<q[0] || (p[0]==q[0] && p[1]<q[1]);
}
int r1_graph(const double *obs,int count,double size,int n,const double *xy,
             double margin,int outer,int layer,int *path){
    const double vertical=1.5707963267948966192;
    vertex state[2048];
    if(n<2 || n>2048 || !(margin>0.) || count<1)return -1;
    const double *target=xy+2;
    for(int k=0;k<n;k++){
        const double *p=xy+2*k;
        int skip=0;
        if(k>=2){
            double v[5];
            if(outer && fmax(fabs(p[0]-1200.),fabs(p[1]-1200.))<790.)skip=1;
            for(int j=0;j<2 && !skip;j++){
                if(layer>=0 && j!=layer) continue;
                r1_sdf(obs,count,size,p[0],p[1],j*vertical,v);
                if(v[0]<=margin)skip=1;
            }
        }
        state[k]=(vertex){k?FAR_MM:0.,hypot(p[0]-target[0],p[1]-target[1]),-1,skip};
    }
    for(int it=0;it<n;it++){
        int a=-1;
        double best=FAR_MM;
        for(int k=0;k<n;k++){
            if(state[k].settled)continue;
            double key=state[k].cost+state[k].heuristic;
            if(key<best || (a>=0 && key==best &&
               (state[k].cost<state[a].cost || (state[k].cost==state[a].cost &&
                    prior(xy+2*k,xy+2*a))))) { a=k;best=key; }
        }
        if(a<0)return 0;
        if(a==1){
            int m=0;
            for(int k=1;k>=0 && m<n;k=state[k].previous)path[m++]=k;
            return m;
        }
        state[a].settled=1;
        const double *p=xy+2*a;
        for(int b=1;b<n;b++){
            if(state[b].settled)continue;
            const double *q=xy+2*b;
            double len=hypot(q[0]-p[0],q[1]-p[1]);
            if(len<16.)continue;
            double x=.5*(p[0]+q[0]),y=.5*(p[1]+q[1]);
            if(outer && fmax(fabs(x-1200.),fabs(y-1200.))<733.)continue;
            double cost=state[a].cost+len+(b==1?0.:75.)+(channel(x,y)?90.:0.);
            if(cost>=state[b].cost)continue;
            double gap=margin;
            for(int j=0;j<2;j++)
                if(fmin(fmin(q[j],p[j]),size-fmax(q[j],p[j]))<=150.01)gap=fmin(4.95,gap);
            if(layer!=1 && r1_visible(obs,count,size,p[0],p[1],q[0],q[1],0.,gap)<=0.)continue;
            if(layer!=0 && r1_visible(obs,count,size,p[0],p[1],q[0],q[1],vertical,gap)<=0.)continue;
            double v[5];
            r1_sdf(obs,count,size,x,y,layer==1?vertical:0.,v);
            cost+=fmax(0.,75.-v[0])*1.25;
            if(cost<state[b].cost){state[b].cost=cost;state[b].previous=a;}
        }
    }
    return 0;
}
