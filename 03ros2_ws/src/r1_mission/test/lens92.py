"""Independent synthetic lens and release error. Not field measurements."""
import cmath
import math
from random import Random
from dataclasses import replace

from match92 import geometry
from r1_mission.drop_calibration import drop_error, fit_three_ring_drop
from r1_mission.workcell_geometry import model_for


def trial(k,seed,*,pixel_sigma=.30,slip_sigma=.12,height=28.,assumed=28.):
    p=geometry()
    nominal=model_for(p)
    scan=p.hand_eye_scan
    optical=complex(scan["cx"],scan["cy"])
    real=replace(nominal,u_O=nominal.u_O+.7,v_O=nominal.v_O-2.,L0_mm=nominal.L0_mm-4.,
                 theta0_rad=nominal.theta0_rad+math.radians(2.),k1_radial=k)
    rng=Random(seed)
    def noise(sigma):
        return complex(rng.gauss(0.,sigma),rng.gauss(0.,sigma))
    def observe(ideal,h):
        u=(ideal-optical)*scan["H_cam_mm"]/(scan["H_cam_mm"]-h)
        lo,hi=.7,1.3
        # Bisection of the independent lens equation without production projection code.
        for _ in range(50):
            mid=(hi+lo)/2
            if mid+real.k1_radial*mid**3*abs(u)**2*1e-6>1.:
                hi=mid
            else:
                lo=mid
        q=optical+u*(lo+hi)/2+noise(pixel_sigma)
        return [q.real,q.imag]
    def release(x,r):
        a=real.theta0_rad+math.radians(r)*real.s_r
        tip=cmath.rect(real.L0_mm+x,a)+noise(slip_sigma)
        return complex(real.u_O,real.v_O)+real.ppm*tip
    ideals=[optical+i*150.*real.ppm for i in (-1,0,1)]
    initial=[observe(q,0.) for q in ideals]
    result=dict(seed=seed,k1=k,pixel_sigma=pixel_sigma,slip_sigma=slip_sigma,height=height,
                assumed=assumed,accepted=False,reason="",before_mm=None,validation_mm=None,
                held_out_mm=None,estimated_k1=None)
    def passes(model,points):
        samples=[]
        errors=[]
        for i,(ideal,uv) in enumerate(zip(ideals,points),1):
            x,r=(round(a,2) for a in model.inverse(*uv,limits=p.limits))
            if x>p.limits["x"]["max_limit"]-p.assist_margin_mm:
                raise ValueError("needs_shift")
            landed=release(x,r)
            samples.append(dict(ring_id=i,x_mm=x,r_deg=r,centroid_px=observe(landed,height),
                                target_px=observe(ideal,0.)))
            errors.append(abs(landed-ideal)/real.ppm)
        return samples,errors
    try:
        training,before=passes(nominal,initial)
        result["before_mm"]=max(before)
        fitted,_=fit_three_ring_drop(scan,nominal,training,assumed)
        result["estimated_k1"]=fitted.k1_radial
        verify,_=passes(fitted,initial)
        result["validation_mm"]=max(drop_error(fitted,scan,s,assumed) for s in verify)
        if result["validation_mm"]>2.:
            raise ValueError("validation > 2 mm")
        # Third independent observation with a new target exposure and new
        # mechanical noise. Score in true ground coordinates, never fit pixels.
        _,held=passes(fitted,[observe(q,0.) for q in ideals])
        result.update(accepted=True,held_out_mm=max(held))
    except ValueError as exc:
        result["reason"]=str(exc)
    return result
