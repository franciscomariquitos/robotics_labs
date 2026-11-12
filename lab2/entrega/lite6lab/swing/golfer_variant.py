"""Experimental shoulder-led geometry; the approved swing remains unchanged."""
import numpy as np
from scipy.interpolate import BPoly


class GolferVariant:
    def __init__(self, original, strength=.6):
        if not np.isfinite(strength) or not 0 < strength <= 1:
            raise ValueError('Use geometry strength in (0,1]')
        self.original=original;self.duration=original.duration
        self.times=np.array(original.times);self.phase_indices=dict(original.phase_indices)
        top,passage,exit=[float(self.times[self.phase_indices[n]]) for n in ('top','passage','exit')]
        keys=[0.,.5*top,top,passage,exit,self.duration]
        # Less elbow collapse and wrist contortion; retain address, crossing and finish.
        offsets=np.deg2rad(np.array([[0,0,0,0,0,0],[5,3,-4,3,1,-3],
            [8,8,-12,12,4,-6],[0,0,0,0,0,0],[-4,5,-7,-4,2,0],[0,0,0,0,0,0]]))*strength
        self.offset=BPoly.from_derivatives(keys,[[q,np.zeros(6),np.zeros(6)] for q in offsets])
        self.strength=float(strength);self.points=self.at(self.times)

    def at(self,t,derivative=0):
        if derivative not in range(4):raise ValueError('Use derivatives 0..3')
        t=np.asarray(t,dtype=float)
        if not np.isfinite(t).all() or np.any(t<0) or np.any(t>self.duration):raise ValueError('Time outside geometry')
        return self.original.at(t,derivative)+self.offset(t,nu=derivative)
