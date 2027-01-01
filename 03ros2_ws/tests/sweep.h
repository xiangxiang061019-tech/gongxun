/* Conservative sweep along linearly interpolated plant states. */
#pragma once
#include <math.h>
int r1_certify(const double*,int,double,const double*,double,double*);
static void audit_sweep(const double *obs,int count,double X,double Y,double W,
                        double mx,double my,double mw,double before,double after,
                        double *gap,double *public_gap){
    double bound=500.*(hypot(mx,my)+.202*fabs(mw));
    double end=fmin(before,after),lower=end-bound;
    if(lower<8.5) {
        /* For walls use each vertex's signed projection. Linear interpolation
         * of a rotating vertex has error <= radius * delta_yaw^2 / 8.
         * Interior solids use a separate translating circumscribed disk. */
        double sag=202.*mw*mw/8.;
        double plane=2400.;
        for(int k=0;k<2;k++){
            double w=W-k*mw,cs=fabs(cos(w)),sn=fabs(sin(w));
            double xx=1000.*(X-k*(double)mx),yy=1000.*(Y-k*(double)my);
            /* A derivative with fixed sign has its extremum at an endpoint. */
            double ex=145*cs+140*sn+(fabs(mx)>=.202*fabs(mw)?0.:sag);
            double ey=145*sn+140*cs+(fabs(my)>=.202*fabs(mw)?0.:sag);
            plane=fmin(plane,fmin(fmin(xx,2400.-xx)-ex,fmin(yy,2400.-yy)-ey));
        }
        for(int i=0;i<count;i++){
            const double *o=obs+i*5;
            double dx=fmax(0,fabs(X*1000-o[0])-o[2]-fabs(mx)*1000);
            double dy=fmax(0,fabs(Y*1000-o[1])-o[3]-fabs(my)*1000);
            plane=fmin(plane,hypot(dx,dy)-202.);
        }
        lower=fmax(lower,plane);
    }
    double x=1000.*X,y=1000.*Y,dx=mx*1000.,dy=my*1000.;
    int inside=fmax(y,y-dy)<300. && (fmax(x,x-dx)<300. || fmin(x,x-dx)>2100.);
    if(!inside){
        if(lower<8. && end>=8.){
            /* The plant interpolates X,Y and heading linearly within each
             * fixed dynamics step. Refine only a potentially limiting cell. */
            double c[]={x-dx,y-dy,x,y,dx,dy,dx,dy,W-mw,mw,mw,mw};
            double proof[2];
            if(r1_certify(obs,count,2400.,c,8.,proof))lower=fmax(lower,proof[0]);
        }
        *public_gap=fmin(*public_gap,lower);
    }
    *gap=fmin(*gap,lower);
}
