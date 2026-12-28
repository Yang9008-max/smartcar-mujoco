"""Rule-oriented, route-independent scoring. No scoring signal is given to the student DLL."""
from math import atan2,hypot,pi,sin,cos
from track import wrap
from engine import AXLE,TRACK

def polar(v):return atan2(v[1],v[0])
def sub(p,c):return (p[0]-c[0],p[1]-c[1])
def norm(v):return hypot(v[0],v[1])

class Winding:
    """Count distinct revolutions around one island, never the same one twice per lap."""
    def __init__(self,ring,touch,width):
        self.center=ring[:2];self.r=ring[2];self.join=touch;self.band=width/2+.058
        self.reset()
    def reset(self):
        self.prev=None;self.total=0.;self.done=False;self.opposite=False
    def update(self,p):
        if self.done:return False
        rel=sub(p,self.center)
        if abs(norm(rel)-self.r)>self.band:
            self.prev=None;self.total=0.;self.opposite=False
            return False
        pos=polar(rel);near=norm(sub(p,self.join))<.215
        if self.prev is None:
            if near:self.prev=pos
            return False
        self.total+=wrap(pos-self.prev);self.prev=pos
        if abs(self.total)>pi*.9:self.opposite=True
        if near and self.opposite and abs(self.total)>1.88*pi:
            self.done=True
            return True
        return False

class Judge:
    """Measured crossing times, physical contacts and administrative warnings are separate.

    The scoring convention is configurable because the current rules refer to both
    two crossings and the third crossing. Checks use positions, not the guide index.
    """
    def __init__(self,t,laps=2,practice=False):
        self.t=t;self.laps=laps;self.practice=practice
        self.phase='PRACTICE' if practice else 'GARAGE'
        self.events=[];self.stripes=[];self.penalty=0.;self.completed=0
        self.reasons=[];self.unverified=[];self.warnings=[]
        self.prev=None;self.prev_time=0.;self.j_in=None;self.crosses=[]
        self.next_cone=0;self.cone_seen=set()
        self.entry_count=0;self.exit_count=0
        self.off=0;self.frames=0;self.contact_seen=set()
        self.rings={k:Winding(ring,t.single_touch if k=='single' else t.eight_touch,t.width)
                    for k,ring in t.rings.items()}
    def event(self,now,name,detail=''):
        self.events.append(dict(time=round(float(now),5),event=name,detail=str(detail)))
    def fail(self,now,why):
        if why not in self.reasons:self.event(now,'FAIL',why);self.reasons.append(why)
        self.phase='FAIL'
    def manual(self,now,text):
        if text not in self.unverified:self.event(now,'REVIEW',text);self.unverified.append(text)
    def warn(self,now,text):
        if text not in self.warnings:self.event(now,'WARN',text);self.warnings.append(text)
    def wheels(self,p,a):
        sa,ca=sin(a),cos(a)
        return [(p[0]+AXLE*ca,p[1]+AXLE*sa,.009),
                (p[0]-.5*TRACK*sa,p[1]+.5*TRACK*ca,.0105),
                (p[0]+.5*TRACK*sa,p[1]-.5*TRACK*ca,.0105)]
    def crossing(self,p,now):
        j=self.t.junction;dx,dy=sub(p,j)
        d=max(abs(dx),abs(dy));axis=0 if abs(dx)>abs(dy) else 1
        side=1 if (dx if axis==0 else dy)>0 else -1
        if self.j_in is None:
            if d<.345:self.j_in=(axis,side)
        elif d>.374:
            a,sgn=self.j_in;self.j_in=None
            if a!=axis or sgn==side:self.fail(now,'CROSS_TURN');return
            self.crosses.append(axis);self.event(now,'CROSS_STRAIGHT','EW' if axis==0 else 'NS')
    def cones(self,p,now):
        # A check line through each pylon points radially out of its associated bend.
        if self.prev is None:return
        for i,(x,y,cx,cy,r) in enumerate(self.t.cones):
            if i in self.cone_seen:continue
            u,v=x-cx,y-cy;l=hypot(u,v);u/=l;v/=l
            dx,dy=p[0]-cx,p[1]-cy
            if abs(dx)>1.6 or abs(dy)>1.6:continue
            old=(self.prev[0]-cx)*v-(self.prev[1]-cy)*u
            cur=dx*v-dy*u
            radial=dx*u+dy*v
            if (old<0<=cur or old>0>=cur) and r-self.t.width*.75<radial<1.56:
                # Adjacent lanes also cross some rays. Only count a valid progression.
                if i!=self.next_cone:continue
                if radial>l:
                    self.fail(now,'OUTSIDE_CONE_'+str(i+1));return
                self.cone_seen.add(i);self.next_cone+=1
                self.event(now,'CONE_INSIDE',i+1)
    def stripe(self,now):
        self.stripes.append(float(now));self.event(now,'STRIPE',len(self.stripes))
        if len(self.stripes)>1:
            missing=[name for name,x in self.rings.items() if not x.done]
            for name in missing:
                self.event(now,'MISS_RING',name);self.penalty+=30.
            # These prevent a shortcut from getting an unqualified score. They do
            # not invent an official time penalty for an incomplete observation.
            if sorted(self.crosses)!=[0,1]:self.manual(now,'CROSSINGS_NOT_CONFIRMED')
            if self.next_cone!=len(self.t.cones):self.manual(now,'PYLON_SEQUENCE_INCOMPLETE')
            if self.exit_count!=len(self.stripes)-1 or self.entry_count!=len(self.stripes):
                self.manual(now,'PORTALS_NOT_CONFIRMED')
            self.completed+=1
            if self.completed>=self.laps:
                self.phase='FINISHED'
                self.event(now,'FINISH','review' if self.unverified else 'ok')
                return
        for r in self.rings.values():r.reset()
        self.crosses=[];self.j_in=None;self.cone_seen.clear();self.next_cone=0
    def tick(self,p,yaw,now,wheels=None,contacts=()):
        p=(float(p[0]),float(p[1]))
        if self.phase in ('FINISHED','FAIL'):return
        self.frames+=1
        for name in sorted(set(contacts)-self.contact_seen):
            self.event(now,'CONTACT',name);self.contact_seen.add(name)
        if self.prev is None:
            self.prev=p;self.prev_time=now
            return
        t=self.t;px,py=self.prev;x,y=p
        if wheels is None:wheels=self.wheels(p,yaw)
        x0,x1,y0,y1=t.bounds
        if not (x0<x<x1 and y0<y<y1):
            self.manual(now,'OUTSIDE_SIMULATED_ARENA')
        if not self.practice:
            if self.phase in ('GARAGE','TRANSFER'):
                for wx,wy,half in wheels:
                    if not t.touches((wx,wy),half):continue
                    # Only the leading/trailing wheels may overlap a portal while
                    # the axle is within a wheelbase of the cut. Vehicle heading
                    # is not travel direction when driving in reverse.
                    entering=abs(wy)<t.width/2+.015 and abs(wx)<.22 and x>=px-.0005
                    u,v=t.exit_local(wx,wy)
                    leaving=self.phase=='TRANSFER' and abs(v)<t.width/2+.015 and abs(u)<.22 and (x-px)*t.exit_forward[0]+(y-py)*t.exit_forward[1]>=-.0005
                    if not (entering or leaving):
                        self.fail(now,'PVC_IN_GAP');return
                if px<0<=x and abs(y)<t.width/2:
                    self.phase='ON_PVC';self.entry_count+=1
                    self.event(self.prev_time+(now-self.prev_time)*(-px)/(x-px),'ENTRY',self.entry_count)
            elif self.phase=='ON_PVC':
                u0,v0=t.exit_local(px,py)
                u1,v1=t.exit_local(x,y)
                if u0<=0<u1 and abs(v1)<t.width/2:
                    self.phase='TRANSFER';self.exit_count+=1
                    self.event(self.prev_time+(now-self.prev_time)*(-u0)/(u1-u0),'EXIT',self.exit_count)
                elif px<t.stripe_x<=x and abs(y)<t.width/2:
                    ts=self.prev_time+(now-self.prev_time)*(t.stripe_x-px)/(x-px)
                    if not self.stripes or ts-self.stripes[-1]>.8:
                        if self.stripes and len(self.stripes)>=self.entry_count:
                            self.warn(ts,'REPEATED_STRIPE_WITHOUT_REENTRY')
                        else:self.stripe(ts)
        if self.phase in ('ON_PVC','PRACTICE'):
            if not t.touches(p) and (not self.practice or x>=0):self.off+=1
            self.crossing(p,now)
            if not self.practice:self.cones(p,now)
            for name,ring in self.rings.items():
                if ring.update(p):self.event(now,'RING',name)
        self.prev=p;self.prev_time=now
    def sample(self,car):
        # Use actual wheel bodies in 3D, including the current steer angle.
        pos=car.d.xpos
        wheels=[(pos[j,0],pos[j,1],halfwidth) for j,halfwidth in car.wheel_margins]
        self.tick(car.xy,car.yaw,car.now,wheels,car.contacts)
    def result(self):
        if self.phase=='FAIL':status='FAIL'
        elif self.practice:status='PRACTICE'
        elif self.phase!='FINISHED':status='INCOMPLETE'
        elif self.unverified:status='REVIEW'
        else:status='FINISHED'
        times=self.stripes
        raw=times[-1]-times[0] if len(times)>=2 else None
        valid=status=='FINISHED'
        return dict(status=status,phase=self.phase,completed_laps=self.completed,
              stripe_s=[round(x,5) for x in times],splits_s=[round(b-a,5) for a,b in zip(times,times[1:])],
              elapsed_s=round(raw,5) if raw is not None else None,penalty_s=self.penalty,
              training_score_s=round(raw+self.penalty,5) if valid else None,
              entry_count=self.entry_count,exit_count=self.exit_count,
              contacts=sorted(self.contact_seen),off_pvc_samples=self.off,
              failures=self.reasons,review=self.unverified,warnings=self.warnings,events=self.events)

