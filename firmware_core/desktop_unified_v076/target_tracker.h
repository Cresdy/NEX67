#pragma once
#include <stdint.h>
// Sensor coordinates only. Physical left/right must be calibrated before motion.
namespace desk {
struct TargetConfig { uint16_t minMm=20,maxMm=1200,bandMm=150; uint8_t minCells=3; };
struct Target { bool valid=false; uint16_t mm=0; float row=0,col=0; uint8_t cells=0; bool touchesEdge=false; };
inline const char* zone(float v){return v<2.5f?"LOW":(v>4.5f?"HIGH":"CENTER");}
inline Target detect(const uint16_t* frame,const TargetConfig& cfg=TargetConfig()){
 Target none;
 if(!frame || cfg.minCells==0 || cfg.minCells>64 || cfg.minMm>cfg.maxMm)return none;
 bool seen[64]={false};Target best;uint16_t bestDistance=65535;
 // Nearest sufficiently large 4-connected depth-consistent patch.
 // Single-pixel noise cannot hide a farther valid multi-cell patch.
 for(uint8_t seed=0;seed<64;++seed){
  if(seen[seed] || frame[seed]<cfg.minMm || frame[seed]>cfg.maxMm || frame[seed]>=4000)continue;
  uint8_t queue[64],n=1,head=0;uint16_t distances[64];queue[0]=seed;seen[seed]=true;
  uint32_t sumR=0,sumC=0;bool edge=false;
  const uint16_t anchor=frame[seed];
  while(head<n){
   uint8_t at=queue[head];distances[head]=frame[at];++head;
   int r=at/8,c=at%8;sumR+=r;sumC+=c;edge|=(r==0||r==7||c==0||c==7);
   const int nr[4]={r-1,r+1,r,r},nc[4]={c,c,c-1,c+1};
   for(int k=0;k<4;++k){
    if(nr[k]<0||nr[k]>7||nc[k]<0||nc[k]>7)continue;
    uint8_t j=uint8_t(nr[k]*8+nc[k]);uint16_t d=frame[j];
    uint16_t delta=d>anchor?d-anchor:anchor-d;
    if(!seen[j] && d>=cfg.minMm && d<=cfg.maxMm && d<4000 && delta<=cfg.bandMm){seen[j]=true;queue[n++]=j;}
   }
  }
  if(n<cfg.minCells)continue;
  for(uint8_t a=1;a<n;++a){uint16_t v=distances[a];int b=a-1;while(b>=0 && distances[b]>v){distances[b+1]=distances[b];--b;}distances[b+1]=v;}
  uint16_t median=distances[n/2];
  if(!best.valid || median<bestDistance || (median==bestDistance && n>best.cells)){
   best.valid=true;best.mm=median;best.row=float(sumR)/n;best.col=float(sumC)/n;best.cells=n;best.touchesEdge=edge;bestDistance=median;
  }
 }
 return best;
}
struct TrackedTarget { Target target; bool usable=false; bool stop=true; };
class Tracker {
 bool haveTime=false;uint32_t last=0;TargetConfig config;
public:
 explicit Tracker(TargetConfig c=TargetConfig()):config(c){}
 TrackedTarget update(const uint16_t* f,uint32_t now){
  Target t=detect(f,config);if(!t.valid){haveTime=false;return {};}
  last=now;haveTime=true;return {t,true,false};
 }
 bool stale(uint32_t now,uint32_t timeout=300)const{return !haveTime || uint32_t(now-last)>=timeout;}
 void invalidate(){haveTime=false;}
};
}
