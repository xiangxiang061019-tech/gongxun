"""Start from distorted P0/PZ/PL/PR/PX readings instead of a perfect scan."""
import cmath
import math

from match92 import project
from r1_mission.hand_eye import fit_ring_motion_scan,solve_from_scan_and_drop
from r1_mission.drop_calibration import fit_three_ring_drop,drop_error
from random import Random

def simulate_scan(k1, random_seed, *,sigma=.3, height=28., assumed=28., slip=.12):
    """A single part and a distorted camera, including the original raw scan."""
    rng=Random(random_seed)
    principal=960.+540j
    def jitter(sig):
        return complex(rng.gauss(0.,sig),rng.gauss(0.,sig))
    def sense(ideal):
        d=ideal-principal
        lo,hi=.6,1.4
        for _ in range(44):
            f=(lo+hi)*.5
            if f*(1+k1*abs(d*f)**2*1.e-6) > 1.:
                hi=f
            else:
                lo=f
        q=principal+(lo+hi)*.5*d+jitter(sigma)
        return (q.real,q.imag)
    def released(x,r):
        return cmath.rect(176.+x, math.radians(r-90.+2.))+jitter(slip)
    marks=[200+1j*y for y in (-150.,0.,150.)]
    def row(z=134.,x=0.,r=90.):
        return dict(z=z,x=x,r=r,centres=[sense(project(p,(z,x,r))) for p in marks])
    scan=fit_ring_motion_scan(row(),row(z=104.),row(r=80.),row(r=100.),row(x=25.))
    seed=solve_from_scan_and_drop(scan,sense(project(released(25.,90.),height=height)),25.,90.,60.,observation='centroid',effective_height_mm=assumed)
    limits=dict(x=dict(min_limit=0.,max_limit=79.),z=dict(min_limit=0.,max_limit=150.),r=dict(min_limit=-110.,max_limit=220.))
    def passes(model,targets=marks):
        rows=[]
        real=[]
        for i,p in enumerate(targets,1):
            target=sense(project(p))
            x,r=(round(v,2) for v in model.inverse(*target,limits=limits))
            if x>77.: raise ValueError("shift required")
            landing=released(x,r)
            real.append(abs(landing-p))
            rows.append(dict(ring_id=i,x_mm=x,r_deg=r,centroid_px=sense(project(landing,height=height)),target_px=sense(project(p))))
        return rows, max(real)
    train,before=passes(seed)
    model,errors=fit_three_ring_drop(scan,seed,train,assumed)
    validation,true=passes(model)
    observed=max(drop_error(model,scan,s,assumed) for s in validation)
    if observed>2.:raise ValueError("verification")
    held=passes(model)[1]
    # Another position inside the stroke, with new optical and release noise.
    shifted=passes(model,[p-12.+15j for p in marks])[1]
    return dict(k1=k1, seed=random_seed, shifted_mm=shifted,before_mm=before,fit_mm=max(errors),measured_mm=observed,validation_mm=true,held_mm=held,
        k1_est=model.k1_radial,ppm=scan['ppm'],H=scan['H_cam_mm'])
