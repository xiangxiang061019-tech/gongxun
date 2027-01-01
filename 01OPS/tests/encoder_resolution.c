/* Optional sensitivity experiment. Each wheel reports integer crossings
 * from a fixed initial sub-pulse phase. Compare the C position against a
 * separate integral of those same counts and also against the ideal origin. */
#define main regression_entry
#include "test_app.c"
#undef main

int main(void)
{
    const double d = PI_D/256, unit = .02*d/(sqrt(2.0)*PULSE_M);
    double closure = 0, worst = 0, model = 0;
    int within = 0;
    for (int i = 0; i < 16; ++i)
    for (int j = 0; j < 16; ++j)
    {
        ops9_cal_t cal = defaults;
        cal.lx = .05f;
        cal.ly = -.03f;
        boot(0,2);
        Control_set_cal(&cal,0);
        int a = 0, b = 0;
        double x = 0, y = 0, psi = 0, e = 0;
        for (int k = 1; k <= 512; ++k)
        {
            int na = (int)floor(k*unit+i/16.0);
            int nb = (int)floor(k*4*unit+j/16.0);
            ref_step(&x,&y,&psi,d,na-a,nb-b);
            steps(na-a,nb-b);
            a = na;
            b = nb;
            hwt(0x53,(int16_t)(128*k));
            step_tick(1);
            ops_position_t p = position();
            double rx = x+(1-cos(psi))*.05-sin(psi)*.03;
            double ry = y-sin(psi)*.05-(1-cos(psi))*.03;
            double delta = hypot(.01*p.x_cmm-1000*rx,.01*p.y_cmm-1000*ry);
            e = .01*hypot(p.x_cmm,p.y_cmm);
            model = fmax(model,delta);
            CHECK(delta < .008);
        }
        if (i == 8 && j == 8)
        {
            closure = e;
            printf("Unit scales, (50,-30) mm lever, +360 deg, nearest cumulative counts %d/%d\n",a,b);
        }
        worst = fmax(worst,e);
        if (e < .05) ++within;
    }
    printf("Closure to ideal origin %.6f mm nearest, %.6f mm worst, %d/256 below 0.05 mm\n",
           closure,worst,within);
    printf("Max difference from same-count reference %.6f mm at 131072 sample points\n",model);
    return 0;
}
