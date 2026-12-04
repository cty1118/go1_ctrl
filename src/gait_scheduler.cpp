// Owner: Member 3. Gait scheduler.

#include "go1_ctrl/gait_scheduler.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go1 {
namespace {

double wrap(double x){ // wrap phase into one cycle
	return x - std::floor(x); 
	}

double smooth(double x){ // smooth interpolation
	x=std::max(0.,std::min(1.,x)); // first input clamped to [0,1]
	return x*x*(3-2*x); // cubic smoothstep
	} 

int index(GaitType g){ // convert gait into array index
	int i=static_cast<int>(g);
	if(i<0 || i>3) 
		throw std::invalid_argument("invalid gait");
	return i;
	}

double cross(const Vec3& a,const Vec3& b){ // 2d cross product
	return a.x()*b.y()-a.y()*b.x(); }

// Walk sway (Member 6). Feet v[] are relative to the CoM, in the heading frame (x forward,
// y left). The CoM moves by o0 .. o1 (from the velocity command) while the leg is in the air.
// Gives the range [lo, hi] of SIDEWAYS offsets y for which the CoM stays at least m inside the
// triangle over that whole motion; false if there is none.
bool lateralRange(const Vec3 v[3], const Vec3& o0, const Vec3& o1, double m, double& lo, double& hi){
  const double area=cross(v[1]-v[0],v[2]-v[0]);
  if(std::abs(area)<1e-6) return false;
  lo=-1e9; hi=1e9;
  for(int j=0;j<3;++j){
    const Vec3 e=v[(j+1)%3]-v[j];
    const double len=std::hypot(e.x(),e.y());
    const double nx=(area>0?-1:1)*e.y()/len, ny=(area>0?1:-1)*e.x()/len; // inward normal
    for(const Vec3* o : {&o0,&o1}){
      // inside by m:  nx (o.x - v.x) + ny (y + o.y - v.y) >= m
      const double rhs=m-nx*(o->x()-v[j].x())-ny*(o->y()-v[j].y());
      if(ny>1e-9) lo=std::max(lo,rhs/ny);
      else if(ny<-1e-9) hi=std::min(hi,rhs/ny);
      else if(rhs>0) return false;
    }
  }
  return lo<=hi;
}
	}

// gait scheduler functions (compiled defaults, replaced when config loader calls configure() )
GaitParameters GaitScheduler::defaults(GaitType g) {
  switch(g) {
    case GaitType::WALK: return {1.6, {{0,.5,.75,.25}}, {{.8,.8,.8,.8}}};
    case GaitType::TROT: return {.6, {{0,.5,.5,0}}, {{.6,.6,.6,.6}}};
    case GaitType::CANTER: return {.8, {{.6,.3,.3,0}}, {{.50,.50,.50,.50}}};
    case GaitType::GALLOP: return {.7, {{.5,.65,0,.15}}, {{.45,.45,.45,.45}}};
  }
  
  throw std::invalid_argument("invalid gait");
}

GaitScheduler::GaitScheduler(){ // constructor
  for(int i=0;i<4;++i) 
	  table_[i]=defaults(static_cast<GaitType>(i));
  
  current_= table_[index(gait_)]; // fill table_ with gait params
	}

// gait configuration 
void GaitScheduler::configure(GaitType g,const GaitParameters& p){
  const int i=index(g);
  
  if(started_)
	  throw std::logic_error("configure gait before start");
  
  // validation
  if(!std::isfinite(p.period)||p.period<.1||p.period>10) 
	  throw std::invalid_argument("period outside [0.1,10] s");
  
  for(int l=0;l<4;++l) // check all 4 legs for valid ranges
	  
    if(!std::isfinite(p.offset[l])||p.offset[l]<0||p.offset[l]>=1||!std::isfinite(p.duty[l])||p.duty[l]<=0||p.duty[l]>=1)
	  throw std::invalid_argument("offset in [0,1), duty in (0,1) required");
  
  // walk helper
  if(g==GaitType::WALK) {
    for(int a=0;a<4;++a) 
		for(int b=0;b<4;++b) if(a!=b){
			double distance=wrap(p.offset[b]+p.duty[b]-p.offset[a]-p.duty[a]);
    }
  }
  
  table_[i]=p;
}

void GaitScheduler::setTransitionTime(double s){
  if(!std::isfinite(s)||s<.1) 
	  throw std::invalid_argument("transition time >=0.1 s");
  transition_time_=s;
}

void GaitScheduler::start(GaitType g,double t) {  // start gait
  if(!std::isfinite(t)) 
	  throw std::invalid_argument("nonfinite time");
  
  gait_=requested_=g; // select gait
  current_=table_[index(g)]; // load configured params
  last_=t; // record starting controller time
  cycle_=0; // reset accumilated cycle ct
 
  pending_=false; // clear prev transition and walk state
  stage_=RUN; 
  started_=true; 
  shift_.setZero(); 
  blocked_=false;
  
  // leg starting in swing stays planted until first touchdown
  for(int i=0;i<4;++i) 
	  held_[i]=wrap(-current_.offset[i])>=current_.duty[i];
	}

void GaitScheduler::request(GaitType g) {
  index(g); // validate gait
  if(stage_!=RUN) 
	  throw std::logic_error("wait for current transition to finish");
  requested_=g; pending_=(g!=gait_);
}

bool GaitScheduler::prepareWalk(double next,double now) {
  if(!ground_walk_){ 
	shift_.setZero(); 
	return true; 
	}
	
  int leg=-1; // identify swining leg or next leg to lift
  double nearest=2; // start above max possible wrapped phase distance
  
  // swing: retain that leg's support triangle; otherwise prepare next lift.
  for(int i=0;i<4;++i) {
    double ph=wrap(cycle_-current_.offset[i]);
    if(!held_[i] && ph>=current_.duty[i]){ 
		leg=i; break; 
		}
		
    double d=wrap(current_.duty[i]-ph);
	
    if(d<nearest){
		nearest=d; leg=i; 
		}
  }
  
  if(std::abs(now-feedback_.stamp)>.1 || !feedback_.com.allFinite() || !feedback_.world_R_body.allFinite()) 
		return false;
  
  Vec3 v[3]; int n=0;
  
  for(int i=0;i<4;++i) if(i!=leg) {
    if(!feedback_.feet[i].allFinite()) return false;
    v[n++]=feedback_.feet[i];
  }
  
  // CoM target (Member 6). It used to be the centroid of the support triangle: every step
  // the body was pulled ~6 cm forward or back and ~4 cm sideways, which held it over its
  // feet (on the ground the walk made 10-15 % of the commanded speed and waited for support
  // 40 % of the time). Now the body only sways SIDEWAYS, just enough to stay walk_margin_
  // inside the triangle for the whole swing, including how far it travels forward meanwhile.
  // While a leg swings, the target already leans towards the next triangle where both
  // overlap (the two lifts on one side), so the 4-leg pause only has to cover side changes.
  {
    const Mat3& R=feedback_.world_R_body;
    const double yaw=std::atan2(R(1,0),R(0,0));
    const Mat3 Rz=Eigen::AngleAxisd(yaw,Vec3::UnitZ()).toRotationMatrix();
    auto local=[&](const Vec3& p){ Vec3 q=Rz.transpose()*(p-feedback_.com); q.z()=0; return q; };
    const Vec3 vel=feedback_.vel.allFinite() ? Vec3(Rz.transpose()*feedback_.vel) : Vec3::Zero();
    const double T=current_.period;
    const bool swinging=!held_[leg] && wrap(cycle_-current_.offset[leg])>=current_.duty[leg];

    // offsets of the CoM over leg k's (next) swing
    auto window=[&](int k,Vec3& o0,Vec3& o1){
      const double ph=wrap(cycle_-current_.offset[k]);
      const double t_lift=ph>=current_.duty[k] ? 0. : (current_.duty[k]-ph)*T;
      const double t_end=ph>=current_.duty[k] ? (1-ph)*T : t_lift+(1-current_.duty[k])*T;
      o0=vel*t_lift; o0.z()=0; o1=vel*t_end; o1.z()=0;
    };
    auto triangle=[&](int k,Vec3 tri[3]){
      int m=0; for(int i=0;i<4;++i) if(i!=k) tri[m++]=local(feedback_.feet[i]);
    };

    Vec3 tri[3],o0,o1; double lo,hi;
    triangle(leg,tri); window(leg,o0,o1);
    if(lateralRange(tri,o0,o1,walk_margin_,lo,hi)){
      double y_pref=0;  // stay where we are if that is inside
      if(swinging){     // lean towards the next lift's triangle
        int next=-1; double best=2;
        for(int i=0;i<4;++i) if(i!=leg){
          const double d=wrap(current_.duty[i]-wrap(cycle_-current_.offset[i]));
          if(d<best){ best=d; next=i; }
        }
        Vec3 tn[3],n0,n1; double lo2,hi2;
        triangle(next,tn); window(next,n0,n1);
        if(lateralRange(tn,n0,n1,walk_margin_,lo2,hi2)) y_pref=std::max(lo2,std::min(hi2,0.));
      }
      shift_=Vec3(0,std::max(lo,std::min(hi,y_pref)),0);
    } else {  // no sideways position works (e.g. a fast command): the old centroid target
      Vec3 center=(v[0]+v[1]+v[2])/3.; center.z()=feedback_.com.z();
      shift_=feedback_.world_R_body.transpose()*(center-feedback_.com);
    }
  }
  // Only a LIFTOFF waits for support (Member 6). The checks below used to run every cycle,
  // so a support foot that lost contact for a moment froze the whole cycle, even in the
  // middle of a swing: the swing foot then stayed pressed into the ground at the end of its
  // swing, unloaded the diagonal foot, which kept the freeze going (fall in the sim).
  {
    const double ph=wrap(cycle_-current_.offset[leg]);
    const bool crossing=ph<current_.duty[leg] && ph+(next-cycle_)>=current_.duty[leg]-1e-12;
    if(!crossing) return true;
  }
  // contact check after updating shift_, so the CoM target is never stale
  for(int i=0;i<4;++i) if(i!=leg && !feedback_.contact[i]) return false;
  double area=cross(v[1]-v[0],v[2]-v[0]);
  
  if(std::abs(area)<1e-6) return false;
  bool inside=true;
  
  for(int j=0;j<3;++j) {
    Vec3 edge=v[(j+1)%3]-v[j];
    double len=std::hypot(edge.x(),edge.y());
    double distance=(area>0?1:-1)*cross(edge,feedback_.com-v[j])/len;
    
	if(distance<liftoff_margin_) 
		inside=false; // was a fixed 1 cm inward margin
  }
  
  // freeze before lifting, continue publishing the target until COM is inside
  return inside;
}

void GaitScheduler::step(double dt,double now) { // advance scheduler with blending params
  if(stage_==BLEND) {
    double a=std::min(1.,(now-blend_start_)/transition_time_), w=smooth(a);
    current_.period=from_.period+w*(target_.period-from_.period); // interpolate period
    
	for(int i=0;i<4;++i) { // interpolate four duty factors and offsets
      current_.duty[i]=from_.duty[i]+w*(target_.duty[i]-from_.duty[i]);
      current_.offset[i]=from_.offset[i]+w*(target_.offset[i]-from_.offset[i]);
    }
	
    shift_*=1-w; // reduce stored com towards 0
    
	if(a>=1) { // blend
      gait_=requested_; // request gait is active
	  current_=target_; 
	  cycle_=0; // new cycle starts at 0
	  stage_=RUN;
      for(int i=0;i<4;++i) held_[i]=wrap(-current_.offset[i])>=current_.duty[i];
    }
	
    return;
  }
  
  double next=cycle_+dt/current_.period; // next cycle ct
  blocked_=false;
  
  // if fails, cycle_ is unchannged and controller still advances
  if(gait_==GaitType::WALK && stage_==RUN && !prepareWalk(next,now)) {
    blocked_=true; return;
  }
  
  // begin transition at cycle boundary
  if(pending_ && stage_==RUN && std::floor(next)>std::floor(cycle_)) {
    // begin bridge at a global phase boundary
    stage_=DRAIN; pending_=false; // let existing swings finish
    for(int i=0;i<4;++i) held_[i]=held_[i] || wrap(cycle_-current_.offset[i])<current_.duty[i];
  }
  
  // detecting touchdown
  for(int i=0;i<4;++i) {
    bool touchdown=std::floor(next-current_.offset[i])>std::floor(cycle_-current_.offset[i]);
    
	if(touchdown) held_[i]=(stage_==DRAIN);
  }
  
  cycle_=next; // commit phase to advance
  
  if(stage_==DRAIN && std::all_of(held_.begin(),held_.end(),[](bool b){return b;})) {
    stage_=BLEND; blend_start_=now; 
	from_=current_; 
	target_=table_[index(requested_)];
  }
}

GaitState GaitScheduler::sample() const {
  GaitState g; 
  g.period=current_.period; 
  g.com_shift=shift_;
  
  for(int i=0;i<4;++i) { // create output and assign period and com shift
    
	auto& l=g.leg[i]; l.phase=wrap(cycle_-current_.offset[i]);
    
	l.contact=stage_==BLEND || held_[i] || l.phase<current_.duty[i]; // planned contact (transition/startup holds)
    
	if(l.contact) // STANCE
		l.stance_progress=std::min(1.,l.phase/current_.duty[i]);
    
	else // SWING
		l.swing_progress=(l.phase-current_.duty[i])/(1-current_.duty[i]);
  }
  return g;
}

GaitState GaitScheduler::update(double t) {
  if(!std::isfinite(t)) 
	  throw std::invalid_argument("nonfinite time");
  if(!started_) 
	  start(gait_,t);

  // Small substeps avoid skipped events, including a blocked Walk liftoff.
  while(last_<t-1e-12){ 
	double dt=std::min(.001,t-last_); last_+=dt; step(dt,last_); }
  return sample();
}
} // namespace go1
