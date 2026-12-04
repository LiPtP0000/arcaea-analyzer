#pragma once
#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>

namespace arcaea::schedule {
// Compare auxiliary presence and geometry outside certified action spans.
// Base-finger edits retain their separate ECO/exterior contract; they must not
// accidentally freeze a simultaneous, independently authorized auxiliary edit.
// Splitting an episode does not itself expand its permission.
inline bool local_roles_scoped(const judgment::Source &s,const json &before,const json &after,const Necessity &nec){
  std::vector<judgment::Interval> spans;
  for(const auto &proof:nec.certificates){
    spans.push_back({proof.at("startMs"),proof.at("endMs")});
    for(const auto &id:proof.value("continuousSources",json::array()))for(const auto &o:s.objects)if(id==o.id){
      double lo=o.time,hi=o.end;
      for(auto ti:o.ticks)for(const auto &w:s.windows(s.ticks[ti])){lo=std::min(lo,w[0]);hi=std::max(hi,w[1]);}
      spans.push_back({lo,hi});
    }
  }
  std::vector<double> clocks;std::set<std::string> fingers;
  for(const auto *cs:{&before,&after})for(const auto &c:*cs){if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")fingers.insert(c.at("finger"));clocks.push_back(c.at("startMs"));clocks.push_back(c.at("endMs"));for(const auto &k:c.at("path"))clocks.push_back(k.at("timeMs"));}
  for(auto w:spans){clocks.push_back(w[0]);clocks.push_back(w[1]);}
  std::sort(clocks.begin(),clocks.end());clocks.erase(std::unique(clocks.begin(),clocks.end()),clocks.end());
  auto covered=[&](double t){for(auto w:spans)if(t>=w[0]&&t<=w[1])return true;return false;};
  for(const auto &finger:fingers){
    std::vector<const json*> old,next;
    for(const auto &c:before)if(c.at("finger")==finger)old.push_back(&c);
    for(const auto &c:after)if(c.at("finger")==finger)next.push_back(&c);
    auto order=[](const json *a,const json *b){return a->at("startMs")<b->at("startMs");};std::sort(old.begin(),old.end(),order);std::sort(next.begin(),next.end(),order);
    auto active=[](const auto &cs,double t)->const json*{auto it=std::upper_bound(cs.begin(),cs.end(),t,[](double t,const json *c){return t<c->at("startMs").template get<double>();});if(it==cs.begin())return nullptr;auto c=*std::prev(it);return t<c->at("endMs").template get<double>()?c:nullptr;};
    for(std::size_t i=1;i<clocks.size();++i){double lo=clocks[i-1],hi=clocks[i],mid=(lo+hi)/2;if(covered(mid))continue;
      auto a=active(old,mid),b=active(next,mid);if(bool(a)!=bool(b))return false;if(!a)continue;
      for(double t:{lo,hi}){auto x=stage2_util::path_at(*a,t),y=stage2_util::path_at(*b,t);if(std::abs(x[0]-y[0])>stage2_util::kEps||std::abs(x[1]-y[1])>stage2_util::kEps)return false;}
    }
  }
  return true;
}
// Proposals only. Callers must replay the complete chart and enforce their
// existing physical, input, dye, scope and perturbation admission contracts.
inline std::vector<json> local_layer_candidates(const judgment::Source &s,const json &p,
                                               const Necessity &nec,double lo,double hi){
  using namespace stage2_util;
  std::vector<json> exchanges,handoffs,ground;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const bool mirrored=source_search_mirror(s);
  auto eligible=[&](std::size_t i){return nec.eligible_extra_sources.count(i)!=0;};
  // Exchange complete local episodes first; this preserves real downs and
  // avoids manufacturing a lift in the middle of a colored controller.
  for(std::size_t i=0;i<p.at("contacts").size();++i){const auto &c=p.at("contacts")[i];
    if(c.at("startMs").get<double>()<lo||c.at("endMs").get<double>()>hi)continue;
    std::string f=c.at("finger");if(!is_index(f))continue;
    for(const std::string digit:{"thumb","middle"}){
      if(exchanges.size()>=12)break;
      std::string extra=f.substr(0,2)+digit;
      auto q=p;bool changed=false,blocked=false;
      for(auto &d:q["contacts"])if(d.at("finger")==extra&&d.at("startMs").get<double>()<hi&&d.at("endMs").get<double>()>lo){
        if(d.at("startMs").get<double>()<lo||d.at("endMs").get<double>()>hi){blocked=true;break;}
        d["finger"]=f;changed=true;
      }
      if(blocked)continue;
      q["contacts"][i]["finger"]=extra;
      if((changed||!c.at("sources").empty())&&exchanges.size()<12)exchanges.push_back(std::move(q));
    }
  }
  // Partial handoff at real action boundaries. Prefix and suffix retain
  // their original finger and down; only the intersecting local episode moves.
  for(std::size_t i=0;i<p.at("contacts").size();++i){const auto &c=p.at("contacts")[i];
    std::string f=c.at("finger");if(!is_index(f)||handoffs.size()>=12)continue;
    for(std::size_t j=0;j<p.at("contacts").size();++j){const auto &d=p.at("contacts")[j];
      if(d.at("finger")!=f.substr(0,2)+"thumb")continue;
      double a=std::max({lo,c.at("startMs").get<double>(),d.at("startMs").get<double>()});
      double b=std::min({hi,c.at("endMs").get<double>(),d.at("endMs").get<double>()});
      if(b<=a+8)continue;
      auto q=p;json contacts=json::array();
      for(std::size_t k=0;k<p.at("contacts").size();++k){const auto &v=p.at("contacts")[k];
        if(k!=i&&k!=j){contacts.push_back(v);continue;}
        double start=v.at("startMs"),end=v.at("endMs");
        bool first_piece=true;
        auto append=[&](double x,double y,bool takeover,const std::string &suffix){if(y<=x)return;
          auto z=clip_contact(v,x,y);if(!first_piece)z["id"]=v.at("id").get<std::string>()+suffix;first_piece=false;
          if(x>start)z["pressSource"]=nullptr;
          if(takeover)z["finger"]=k==i?d.at("finger"):c.at("finger");contacts.push_back(std::move(z));};
        append(start,a,false,"/before");append(a,b,true,"/handoff");append(b,end,false,"/after");
      }
      q["contacts"]=std::move(contacts);if(handoffs.size()<12)handoffs.push_back(std::move(q));
    }
  }
  // Ground offload is confined to the evidence window. A Hold's activation
  // stays on its original episode when takeover begins after the real down.
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];
    if(!eligible(oi)||(o.kind!="tap"&&o.kind!="hold")||o.end<lo||o.time>hi)continue;
    double a=std::max(lo,o.time+(o.kind=="hold"?phase:0.)),b=o.kind=="tap"?a+8:std::min(hi,o.end);
    if(o.kind=="hold"&&!o.ticks.empty()){
      const auto &windows=s.windows(s.ticks[o.ticks.back()]);
      if(!windows.empty())b=std::min(b,windows.front()[0]+phase+8);
    }
    if(b<=a||b>hi)continue;
    auto ground_point=o.point;
    if(o.kind=="hold")ground_point[0]+=(o.point[0]<.5?1.:-1.)*.25*.75;
    for(int side:{0,1}){
      const std::string f=(side^int(mirrored))?"R.thumb":"L.thumb";
      auto q=p;bool busy=false;std::optional<std::size_t> replace_ground;
      for(const auto &c:p.at("contacts"))if(c.at("finger")==f&&c.at("startMs").get<double>()<b&&c.at("endMs").get<double>()>a)busy=true;
      if(busy&&o.kind=="hold"){
        bool blocked=false,upper=false;
        const std::string index=f.substr(0,2)+"index";
        for(std::size_t ci=0;ci<q.at("contacts").size();++ci){auto &c=q["contacts"][ci];
          if(c.at("finger")!=f||c.at("startMs").get<double>()>=b||c.at("endMs").get<double>()<=a)continue;
          bool own=false,arc=false;for(const auto &id:c.at("sources")){own|=id==o.id;for(const auto &v:s.objects)if(id==v.id&&v.kind=="arc")arc=true;}
          if(!own){blocked=true;break;}
          if(arc){
            for(const auto &other:q.at("contacts"))if(other.at("finger")==index&&other.at("startMs").get<double>()<c.at("endMs").get<double>()&&other.at("endMs").get<double>()>c.at("startMs").get<double>())blocked=true;
            c["finger"]=index;upper=true;
          }else if(!replace_ground)replace_ground=ci;else blocked=true;
        }
        if(!blocked&&upper){busy=false;}
        else {q=p;replace_ground.reset();}
      }
      if(busy){
        bool exchanged=false;
        for(std::size_t si=0;si<q.at("contacts").size();++si){auto sky=q.at("contacts")[si];
          if(sky.at("finger")!=f||sky.at("pressSource").is_null()||sky.at("startMs").get<double>()<a-phase||sky.at("endMs").get<double>()>b+phase)continue;
          const judgment::Object *so=nullptr;for(const auto &v:s.objects)if(sky.at("pressSource")==v.id&&v.kind=="sky")so=&v;
          if(!so)continue;
          double t=sky.at("startMs");
          for(std::size_t ci=0;ci<q.at("contacts").size();++ci){auto carrier=q.at("contacts")[ci];
            if(carrier.at("finger")!=f.substr(0,2)+"index"||carrier.at("startMs").get<double>()>=t-8||carrier.at("endMs").get<double>()<=t+8||!s.accepts(*so,path_at(carrier,t),t))continue;
            auto suffix=clip_contact(carrier,t,carrier.at("endMs"));suffix["id"]=carrier.at("id").get<std::string>()+"/sky-handoff";
            suffix["pressSource"]=so->id;suffix["sources"].push_back(so->id);
            q["contacts"][ci]=clip_contact(carrier,carrier.at("startMs"),t-1);
            q["contacts"].push_back(suffix);replace_ground=si;exchanged=true;break;
          }
          if(exchanged)break;
        }
        if(!exchanged)continue;
      }
      for(auto &c:q["contacts"]){
        const bool offloaded_down=c.at("pressSource")==o.id;
        bool owns_ground=offloaded_down;for(const auto &id:c.at("sources"))owns_ground|=id==o.id;
        if(!owns_ground)continue;
        if(!is_index(c.at("finger"))||(!offloaded_down&&(c.at("startMs").get<double>()>=b||c.at("endMs").get<double>()<=a)))continue;
        const judgment::Object *arc=nullptr;
        for(const auto &h:p.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id"))
          for(const auto &v:s.objects)if(h.at("source")==v.id&&v.kind=="arc"&&v.time<=b&&v.end>=a&&int(v.arc.color)==(c.at("finger").get<std::string>()[0]=='L'?0:1))arc=&v;
        if(!arc&&offloaded_down)for(const auto &id:c.at("sources"))for(const auto &v:s.objects)
          if(id==v.id&&v.kind=="arc"&&v.time<=c.at("startMs").get<double>()&&v.end>=c.at("startMs").get<double>()&&int(v.arc.color)==(c.at("finger").get<std::string>()[0]=='L'?0:1))arc=&v;
        if(!arc)continue;
        if(offloaded_down){
          c["pressSource"]=nullptr;
          double start=c.at("startMs"),end=std::min(c.at("endMs").get<double>(),std::max(b+2*phase,start+2*phase));
          json path=json::array();push_knot(path,start,s.target(*arc,std::clamp(start,arc->time,arc->end)));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>start&&k.at("timeMs").get<double>()<end)push_knot(path,k.at("timeMs"),s.target(*arc,std::clamp(k.at("timeMs").get<double>(),arc->time,arc->end)));
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>=end)path.push_back(k);c["path"]=std::move(path);normalize_path(c);
        }
        c=overlay_fn(c,a,b,[&](double t){auto point=s.target(*arc,std::clamp(t,arc->time,arc->end));point[0]=std::clamp(point[0],ground_point[0]-.9,ground_point[0]+.9);return point;},2*phase,true);
        if(c.at("pressSource")==o.id&&a<=o.time)c["pressSource"]=nullptr;
      }
      std::string id="local-ground/"+o.id+"/"+std::to_string(side)+"/"+std::to_string(a);
      json down={{"id",replace_ground?q.at("contacts")[*replace_ground].at("id"):json(id)},{"finger",f},{"startMs",a},{"endMs",b},{"pressSource",o.kind=="tap"&&a<=o.time?json(o.id):json(nullptr)},
        {"sources",{o.id}},{"judgmentHits",json::array()},{"method","local-ground-takeover"},
        {"path",{{{"timeMs",a},{"point",ground_point}},{{"timeMs",b},{"point",ground_point}}}}};
      if(replace_ground)q["contacts"][*replace_ground]=std::move(down);else q["contacts"].push_back(std::move(down));
      ground.push_back(std::move(q));
    }
    if(ground.size()>=12)break;
  }
  // Keep each duty family alive before any downstream physical ranking.
  std::vector<json> out;
  for(std::size_t i=0;i<12;++i)for(auto *family:{&ground,&exchanges,&handoffs})
    if(i<family->size())out.push_back(std::move((*family)[i]));
  return out;
}
}
