/* 192 radial profiles x 25 half-pixel taps, free scale IRLS. Bounded caller
 * stack, no allocation, OpenCV, BLAS or shared mutable scratch. */
#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#define NEON 1
#else
#define NEON 0
#endif
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif
#define N 192
#define S 25

/* Brown-Conrady projection in a levelled camera. Evaluate the native
 * endpoints and centre of each 12 px strip. Quadratic interpolation within
 * that short strip preserves subpixel projection even off-axis. */
static inline int project(const double *m,double x,double y,double *u,double *v){
    if(!m) { *u=x; *v=y; return 1; }
    double z=m[6]*x+m[7]*y+m[8];
    if(!(z>.02)) return 0;
    double a=(m[0]*x+m[1]*y+m[2])/z, b=(m[3]*x+m[4]*y+m[5])/z;
    double r=a*a+b*b;
    const double *d=m+13;
    double den=1+r*(d[5]+r*(d[6]+r*d[7]));
    if(!(den>.05)) return 0;
    double t=(1+r*(d[0]+r*(d[1]+r*d[4])))/den;
    *u=(a*t+2*d[2]*a*b+d[3]*(r+2*a*a)+r*(d[8]+r*d[9]))*m[9]+m[11];
    *v=(b*t+2*d[3]*a*b+d[2]*(r+2*b*b)+r*(d[10]+r*d[11]))*m[10]+m[12];
    return isfinite(*u) && isfinite(*v);
}

#if (defined(__GNUC__) || defined(__clang__)) && (NEON || defined(__SSE2__))
/* Vectorise the three BGR channels together, without a gather table. */
typedef float bgr4 __attribute__((vector_size(16)));
/* One 8-byte load spans two BGR pixels and two bytes of a third.
 * Both sampling coordinates are strictly bounded to [1,width-2)
 * and [1,height-2) before the load, including the scalar tail.
 * Widen once, then reuse the adjacent BGR triple at offset three. */
static inline bgr4 horizontal(const uint8_t *p, float dx) {
#if NEON
    uint16x8_t pair=vmovl_u8(vld1_u8(p));
    bgr4 l=vcvtq_f32_u32(vmovl_u16(vget_low_u16(pair)));
    bgr4 r=vcvtq_f32_u32(vmovl_u16(vget_low_u16(vextq_u16(pair,pair,3))));
#else
    typedef unsigned char px8 __attribute__((vector_size(8)));
    typedef unsigned short px16 __attribute__((vector_size(16)));
    typedef unsigned short vec4 __attribute__((vector_size(8)));
    px8 a;
    memcpy(&a,p,sizeof(a));
    px16 pair=__builtin_convertvector(a,px16);
    vec4 lo,hi;
    memcpy(&lo,&pair,sizeof(lo));
    memcpy(&hi,(const unsigned char *)&pair+3*sizeof(unsigned short),sizeof(hi));
    bgr4 l=__builtin_convertvector(lo,bgr4),r=__builtin_convertvector(hi,bgr4);
#endif
    return l+dx*(r-l);
}
static inline void bilinear(const uint8_t *p,int pitch,float dx,float dy,float *q) {
    bgr4 a=horizontal(p,dx),b=horizontal(p+pitch,dx);
    bgr4 res=a+dy*(b-a);
    memcpy(q,&res,sizeof(res));
}
#else
static inline void bilinear(const uint8_t *p,int pitch,float dx,float dy,float *q) {
    const uint8_t *r=p+pitch;
    for(int c=0;c<3;c++){
        float a=p[c]+dx*(p[c+3]-p[c]);
        float b=r[c]+dx*(r[c+3]-r[c]);
        q[c]=a+dy*(b-a);
    }
}

#endif
static inline float norm2(const float a[3]){
    return a[0]*a[0]+a[1]*a[1]+a[2]*a[2];
}
static inline float dist(const float *a,const float *b){
    float x=a[0]-b[0],y=a[1]-b[1],z=a[2]-b[2];
    return x*x+y*y+z*z;
}
static float median(float *a,int n) {
    /* Deterministic order statistic, no libc sorter on the hot path. */
    int k=n/2,low=0,high=n-1;
    while(low<high){
        int l=low,h=high;
        float p=a[(low+high)/2];
        while(l<=h){
            while(a[l]<p) l++;
            while(a[h]>p) h--;
            if(l<=h){float t=a[l];a[l++]=a[h];a[h--]=t;}
        }
        if(k<=h) high=h;
        else if(k>=l) low=l;
        else break;
    }
    return a[k];
}

static int solve(const double *dirs,const double *offset,const int *active,int n,double radius,double *out) {
    double dx=0,dy=0,dr=0;
    double sc=radius>45.?(radius/45.>2.?2.:radius/45.):1.;
    const double cut[3]={0,.60*sc,.35*sc};
    for(int round=0;round<3;round++){
        double xx=0,xy=0,yy=0,xw=0,yw=0,w=0,xb=0,yb=0,b=0;
        for(int j=0;j<n;j++){
            int i=active[j];
            double x=dirs[i*2],y=dirs[i*2+1],v=offset[i];
            double e=fabs(v-dx*x-dy*y-dr);
            double a=round && e>cut[round]?cut[round]/e:1.;
            a*=a;
            xw+=a*x;yw+=a*y;w+=a;
            xx+=a*x*x;xy+=a*x*y;yy+=a*y*y;
            xb+=a*x*v;yb+=a*y*v;b+=a*v;
        }
        if(w<1e-8)return 0;
        /* Eliminate the third column of the 3x3 normal equations. */
        xx-=xw*xw/w; yy-=yw*yw/w; xy-=xw*yw/w;
        xb-=xw*b/w;yb-=yw*b/w;
        double det=xx*yy-xy*xy;
        if(!(det>1.e-7))return 0;
        dx=(xb*yy-yb*xy)/det;dy=(yb*xx-xb*xy)/det;
        dr=(b-dx*xw-dy*yw)/w;
    }
    int ok=0;
    double sx=0,sy=0;
    for(int j=0;j<n;j++){
        int i=active[j];
        double x=dirs[2*i],y=dirs[2*i+1];
        if(fabs(offset[i]-dx*x-dy*y-dr)<.45*sc){++ok;sx+=x;sy+=y;}
    }
    if(ok<52 || sx*sx+sy*sy>.49*ok*ok || fabs(dr)>3.8*sc || !isfinite(dx+dy+dr))return 0;
    out[0]=dx;out[1]=dy;out[2]=dr;
    return ok;
}

typedef struct {
    float a[3],b[3],s[3],peak,energy;
    int i;
} line_t;

API int r1_narrow(const uint8_t *img,int w,int h,int pitch,const double *dirs,
                  const double *m, const double *state,double *out){
    if(!img || !dirs || !state || !out || w<20 || h<20 || w>16384 || h>16384 ||
       pitch<3*w || pitch>1000000)return 0;
    const double cx=state[0],cy=state[1],x=state[2],y=state[3],radius=state[4];
    /* The levelled solution stays in native camera coordinates. Round
     * projected taps exactly as in a full frame, THEN subtract the integer
     * window origin. Bounds are checked against the decoded pixels only. */
    const float sx=(float)state[6],sy=(float)state[7];
    if(!(sx>=0 && sy>=0 && sx<=16384 && sy<=16384))return 0;
    const double inv=1./(1.+state[5]*radius);
    if(!(radius>5 && radius<500 && inv>0 && inv<=1 && isfinite(x+y+cx+cy)))return 0;
    const double sc=radius>45.?(radius/45.>2.?2.:radius/45.):1.;
    const double half=6.*sc;
    line_t lines[N];
    float weak[6][N];
    int count=0,nw=0;
    float prior[21];
    for(int j=0;j<21;j++){
        float a=(j-10)*.125f;
        prior[j]=1.f/((1.f+a*a)*(1.f+a*a));
    }
    for(int i=0;i<N;i++){
        double nx=dirs[2*i],ny=dirs[2*i+1];
        double px=x+radius*nx,py=y+radius*ny;
        double u0,v0,um,vm,up,vp;
        if(!project(m,px-half*nx,py-half*ny,&um,&vm) || !project(m,px,py,&u0,&v0)
           || !project(m,px+half*nx,py+half*ny,&up,&vp))return 0;
        if(!(um-sx>=2 && um-sx<w-3 && up-sx>=2 && up-sx<w-3 &&
             vm-sy>=2 && vm-sy<h-3 && vp-sy>=2 && vp-sy<h-3))return 0;
        float du=(float)((up-um)/24.),dv=(float)((vp-vm)/24.);
        float cu=(float)((up+um-2*u0)/288.),cv=(float)((vp+vm-2*v0)/288.);
        _Alignas(16) float pix[S][4];
        /* Bound the whole projected strip before the hot loop. A fallback
         * to per-tap checks preserves partially oblique strips at the border. */
        float bu=12.f*fabsf(du)+144.f*fabsf(cu)+.25f;
        float bv=12.f*fabsf(dv)+144.f*fabsf(cv)+.25f;
        int safe=(u0-sx>=1+bu && u0-sx<w-2-bu && v0-sy>=1+bv && v0-sy<h-2-bv);
        int tap=0;
#if (defined(__GNUC__) || defined(__clang__)) && (NEON || defined(__SSE2__))
        if(safe) {
            typedef int ix4 __attribute__((vector_size(16)));
            bgr4 t={-12,-11,-10,-9};
            for(;tap+3<S;tap+=4,t+=4.f) {
                bgr4 u=((float)u0+t*(du+t*cu))-sx,v=((float)v0+t*(dv+t*cv))-sy;
                ix4 iu=__builtin_convertvector(u,ix4),iv=__builtin_convertvector(v,ix4);
                bgr4 dx=u-__builtin_convertvector(iu,bgr4),dy=v-__builtin_convertvector(iv,bgr4);
                for(int p=0;p<4;p++)
                    bilinear(img+(ptrdiff_t)pitch*iv[p]+3*iu[p],pitch,dx[p],dy[p],pix[tap+p]);
            }
        }
#endif
        for(int j=tap;j<S;j++){
            float t=(float)(j-12),u=((float)u0+t*(du+t*cu))-sx,v=((float)v0+t*(dv+t*cv))-sy;
            if(!safe && !(u>=1 && u<w-2 && v>=1 && v<h-2))return 0;
            int iu=(int)u,iv=(int)v;
            bilinear(img+(ptrdiff_t)pitch*iv+3*iu,pitch,u-iu,v-iv,pix[j]);
        }
        float mag2[21];
#if NEON
        for(int j=0;j<20;j+=4) {
            float32x4x4_t a=vld4q_f32(&pix[j][0]),b=vld4q_f32(&pix[j+4][0]);
            float32x4_t x0=vsubq_f32(a.val[0],b.val[0]),y0=vsubq_f32(a.val[1],b.val[1]);
            float32x4_t z0=vsubq_f32(a.val[2],b.val[2]);
            vst1q_f32(mag2+j,vfmaq_f32(vfmaq_f32(vmulq_f32(x0,x0),y0,y0),z0,z0));
        }
        mag2[20]=dist(pix[20],pix[24]);
#else
        for(int j=0;j<21;j++)mag2[j]=dist(pix[j],pix[j+4]);
#endif
        int k=0;
        for(int j=1;j<21;j++)if(mag2[j]*prior[j]>mag2[k]*prior[k])k=j;
        if(k<2 || k>18 || mag2[k]<64.f) continue;
        line_t *line=lines+count;
        line->i=i;line->peak=(float)((k-10)*.5*sc);
#if (defined(__GNUC__) || defined(__clang__)) && (NEON || defined(__SSE2__))
        bgr4 sum={0},l={0},r={0},p,q;
        for(int j=4;j<21;j++){
            memcpy(&p,pix[j],sizeof(p));
            sum+=p;
        }
        for(int j=0;j<4;j++) {
            memcpy(&p,pix[j],sizeof(p));
            memcpy(&q,pix[24-j],sizeof(q));
            l+=p;r+=q;
        }
        l*=.25f;r*=.25f;
        memcpy(line->s,&sum,sizeof(line->s));
        memcpy(line->a,&l,sizeof(line->a));
        memcpy(line->b,&r,sizeof(line->b));
#else
        for(int c=0;c<3;c++){
            float sum=0;
            for(int j=4;j<21;j++)sum+=pix[j][c];
            line->a[c]=(pix[0][c]+pix[1][c]+pix[2][c]+pix[3][c])*.25f;
            line->b[c]=(pix[24][c]+pix[23][c]+pix[22][c]+pix[21][c])*.25f;
            line->s[c]=sum;
        }
#endif
        line->energy=dist(line->a,line->b);
        if(line->energy<=100)continue;
        if(line->energy<3600){
            for(int j=0;j<3;j++){weak[j][nw]=line->a[j];weak[3+j][nw]=line->b[j];}
            nw++;
        }
        count++;
    }
    if(count<87)return 0;
    if(nw>=N/4){
        float mid[6];
        for(int c=0;c<6;c++)mid[c]=median(weak[c],nw);
        float energy=dist(mid,mid+3),limit=.0784f*energy;
        int near[N],nn=0;
        for(int j=0;j<count;j++) {
            line_t *l=lines+j;
            if(l->energy<3600 && dist(l->a,mid)<limit && dist(l->b,mid+3)<limit)near[nn++]=j;
        }
        if(energy>100 && nn>=N/4)for(int j=0;j<nn;j++){
            line_t *l=lines+near[j];
            for(int c=0;c<3;c++){
                l->a[c]=.25f*l->a[c]+.75f*mid[c];
                l->b[c]=.25f*l->b[c]+.75f*mid[3+c];
            }
        }
    }
    int active[N],n=0;
    double offset[N];
    for(int j=0;j<count;j++){
        line_t *l=lines+j;
        int i=l->i;
        float d[3],value=0;
        for(int c=0;c<3;c++){
            d[c]=l->a[c]-l->b[c];
            value+=(l->s[c]-17*l->b[c])*d[c];
        }
        double off=.5*sc*(value/fmaxf(1,norm2(d))-8.5);
        if(fabs(off-l->peak)>=1.4*sc)continue;
        double a=(1-inv)*(x-cx)+radius*dirs[2*i],b=(1-inv)*(y-cy)+radius*dirs[2*i+1];
        if(fabs(radius*(25./15.)*inv-sqrt(a*a+b*b))<=6.1)continue;
        active[n++]=i; offset[i]=off;
    }
    return n>=68?solve(dirs,offset,active,n,radius,out):0;
}
/* Tangential veto on the silhouette. A reflected pair of chords cancels
 * common expansion, independently of the weaker top. The two planes have
 * different radii and parallax. Reject intersections and specular sectors. */
#define M 104
static inline float lum(const uint8_t *p){
    /* Approximate the original JPEG luma. Chroma subsampling otherwise
     * shifts the measured flank when a colour crosses an MCU boundary. */
    return (29*p[0]+150*p[1]+77*p[2])*(1.f/256);
}
static int edge(const uint8_t *img,int w,int h,int pitch,const double *m,
                double px,double py,double nx,double ny,float *out,float sx,float sy){
    double u,v,um,vm,up,vp;
    if(!project(m,px-9*nx,py-9*ny,&um,&vm)|| !project(m,px+9*nx,py+9*ny,&up,&vp)||
       !project(m,px,py,&u,&v))return 0;
    float dx=(float)(up-um)*(1.f/36),dy=(float)(vp-vm)*(1.f/36);
    float ddx=(float)(up+um-2*u)*(1.f/648),ddy=(float)(vp+vm-2*v)*(1.f/648);
    /* Sample both plateaus over a larger baseline. Integrate only the
     * central 13 taps, bounding overshoots at the local extrema. */
    float trace[13],left=0,right=0;
    for(int j=-18;j<=18;j++){
        float x=((float)u+j*(dx+j*ddx))-sx, y=((float)v+j*(dy+j*ddy))-sy;
        if(!(x>=1 && x<w-2 && y>=1 && y<h-2))return 0;
        int i=(int)x,k=(int)y;
        const uint8_t *p=img+pitch*(ptrdiff_t)k+3*i,*q=p+pitch;
        float a=lum(p),b=lum(q);
        a+=(x-i)*(lum(p+3)-a);
        b+=(x-i)*(lum(q+3)-b);
        float l=a+(y-k)*(b-a);
        if(j<-6) left+=l;
        else if(j>6) right+=l;
        else trace[j+6]=l;
    }
    left/=(12.f);right/=(12.f);
    if(fabsf(right-left)<40)return 0;
    float diff=0,inv=1.f/(right-left);
    for(int i=0;i<13;i++){
        float v=(trace[i]-left)*inv;
        v=v<0.f?0.f:(v>1.f?1.f:v);
        diff+=.5f-.5f*v*(1.f+v*(3.f-2.f*v));
    }
    out[0]=diff*.5f;
    out[1]=right-left;
    return fabsf(out[0])<1.4f;
}

API int r1_chord(const uint8_t *img,int w,int h,int pitch,const double *m,
                  const double *s,double tx,double ty,double *out){
    if(!img || !s || !out || w<20 || h<20 || w>16384 || h>16384 ||
       pitch<3*w || pitch>1000000)return 0;
    const double a=1./(1.+s[5]*s[4]), radius=s[4]*a*(25./15.);
    double ox=s[0]+a*(s[2]-s[0]),oy=s[1]+a*(s[3]-s[1]);
    float point[M],proj[M],ratio[M],contrast[2][M],data[M][2];
    int n=0;
    for(int i=0;i<M;i++){
        /* Spread chord offsets over 95 percent of the radius on either side. */
        double v=(i-(M-1)*.5)*(1.90/(M-1)),u=sqrt(1.-v*v);
        float z[2][2];
        int k;
        for(k=0;k<2;k++){
            double d=k?-u:u;
            double nx=d*tx-v*ty,ny=d*ty+v*tx,x=ox+radius*nx,y=oy+radius*ny;
            if((x-s[2])*(x-s[2])+(y-s[3])*(y-s[3])<=(s[4]+5)*(s[4]+5))break;
            if(!edge(img,w,h,pitch,m,x,y,nx,ny,z[k],(float)s[6],(float)s[7]))break;
        }
        if(k!=2)continue;
        proj[n]=(float)u;point[n]=.5f*(z[0][0]-z[1][0]);ratio[n]=point[n]/proj[n];
        for(k=0;k<2;k++) contrast[k][n]=data[n][k]=z[k][1];
        n++;
    }
    if(n<32)return 0;
    float mid=median(ratio,n),a0=median(contrast[0],n),a1=median(contrast[1],n);
    if(fabsf(a0)<40 || fabsf(a1)<40)return 0;
    int count=0;
    float num=0,den=0;
    for(int i=0;i<n;i++){
        float diff=fabsf(point[i]-proj[i]*mid);
        if(diff>.16f || fabsf(data[i][0]/a0-1)>.21f || fabsf(data[i][1]/a1-1)>.21f)continue;
        float wt=diff>.05f?.05f/diff:1.f;
        num+=point[i]*wt*proj[i];
        den+=proj[i]*wt*proj[i];
        count++;
    }
    if(count<27 || den<12)return 0;
    out[0]=((ox-s[0])*tx+(oy-s[1])*ty)+num/den;
    out[1]=radius;
    return count;
}
