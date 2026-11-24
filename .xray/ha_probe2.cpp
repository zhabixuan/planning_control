// Read-only probe: run Hybrid A* on the 20 TPCAP cases with each collision model.
#include "planning_control/hybrid_a_star.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <sstream>
#include <cstdlib>
#include <vector>
namespace fs = std::filesystem;
using namespace planning_control;

struct Poly { std::vector<Pose2d> v; };
struct Case { Pose2d s, g; double x0,x1,y0,y1; std::vector<Poly> obs; };

static std::vector<double> nums(const fs::path& f){ std::ifstream in(f); std::string t; std::getline(in,t);
  std::replace(t.begin(),t.end(),',',' '); std::istringstream ss(t); std::vector<double> o; for(double d; ss>>d;) o.push_back(d); return o; }

static double segd(double px,double py,const Pose2d&a,const Pose2d&b){
  double dx=b.x-a.x, dy=b.y-a.y, L2=dx*dx+dy*dy;
  double t = L2>0? std::clamp(((px-a.x)*dx+(py-a.y)*dy)/L2,0.0,1.0):0.0;
  return std::hypot(px-(a.x+t*dx), py-(a.y+t*dy)); }
static bool inp(double x,double y,const Poly& p,double m){
  bool in=false;
  for(std::size_t i=0,j=p.v.size()-1;i<p.v.size();j=i++){
    if(segd(x,y,p.v[j],p.v[i])<=m) return true;
    if(((p.v[j].y>y)!=(p.v[i].y>y)) && x<(p.v[i].x-p.v[j].x)*(y-p.v[j].y)/(p.v[i].y-p.v[j].y)+p.v[j].x) in=!in; }
  return in; }

static Case read(const fs::path& f){
  auto d=nums(f); Case c; c.s={d[0],d[1],d[2]}; c.g={d[3],d[4],d[5]};
  c.x0=std::floor(std::min(c.s.x,c.g.x)-12); c.x1=std::floor(std::max(c.s.x,c.g.x)+12);
  c.y0=std::floor(std::min(c.s.y,c.g.y)-12); c.y1=std::floor(std::max(c.s.y,c.g.y)+12);
  int m=(int)d[6]; std::size_t off=7+m;
  for(int i=0;i<m;i++){ int n=(int)d[7+i]; Poly p;
    for(int k=0;k<n;k++) p.v.push_back({d[off+2*k],d[off+2*k+1],0});
    if(getenv("SORT_VERTS")){ double cx=0,cy=0; for(auto&q:p.v){cx+=q.x;cy+=q.y;} cx/=n; cy/=n;
      std::sort(p.v.begin(),p.v.end(),[&](const Pose2d&a,const Pose2d&b){return std::atan2(a.y-cy,a.x-cx)<std::atan2(b.y-cy,b.x-cx);}); }
    c.obs.push_back(p); off+=2*n; }
  return c; }

static OccupancyGrid raster(const Case& c,double res){
  std::size_t w=(std::size_t)std::ceil((c.x1-c.x0)/res), h=(std::size_t)std::ceil((c.y1-c.y0)/res);
  OccupancyGrid map(w,h,res,c.x0,c.y0); double mg=0.1*res;
  for(const auto& p:c.obs){ double a=1e9,b=-1e9,cc=1e9,dd=-1e9;
    for(const auto& q:p.v){ a=std::min(a,q.x); b=std::max(b,q.x); cc=std::min(cc,q.y); dd=std::max(dd,q.y); }
    int i0,j0,i1,j1; map.worldToGrid(a-mg,cc-mg,&i0,&j0); map.worldToGrid(b+mg,dd+mg,&i1,&j1);
    i0=std::max(0,i0); j0=std::max(0,j0); i1=std::min((int)map.width()-1,i1); j1=std::min((int)map.height()-1,j1);
    for(int y=j0;y<=j1;y++) for(int x=i0;x<=i1;x++){ auto pc=map.gridCenter(x,y); if(inp(pc.x,pc.y,p,mg)) map.setOccupied(x,y); } }
  return map; }

int main(int argc,char**argv){
  fs::path dir = argc>1? argv[1] : "datasets/TPCAP2022/cases";
  VehicleParameters veh;
  for(int model=0; model<2; ++model){
    HybridAStarConfig cfg; cfg.xy_resolution=0.2; cfg.max_expansions=350000;
    cfg.use_two_disc_collision = (model==0);
    std::cout << (model==0? "=== two-disc (r=":"=== exact rectangle") ;
    if(model==0) std::cout << veh.disc_radius() << ")";
    std::cout << " ===\n";
    int ok=0;
    for(int k=1;k<=20;k++){
      Case c=read(dir/("Case"+std::to_string(k)+".csv"));
      OccupancyGrid map=raster(c,cfg.xy_resolution);
      HybridAStar ha(map,veh,cfg);
      auto r=ha.plan(c.s,c.g);
      if(r.success) ok++;
      std::cout<<"Case "<<k<<": "<<(r.success?"OK  ":"FAIL")<<" exp="<<r.expanded_nodes
               <<" pts="<<r.path.size()<<"  "<<r.message<<"\n";
    }
    std::cout<<">>> "<<ok<<"/20\n\n";
  }
}
