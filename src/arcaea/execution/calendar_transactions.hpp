// Included inside repair.cpp's private namespace. These operators run only
// after the legacy pass and use the same replay and frozen-boundary gate.
static json calendar_crop(json c,double lo,double hi){
  auto original=c;json path=json::array();knot(path,lo,at(original,lo));
  for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);
  knot(path,hi,at(original,hi));c["startMs"]=lo;c["endMs"]=hi;c["path"]=path;return c;
}
static json calendar_color_route(const judgment::Source &s,json c,int color,double lo,double hi){
  auto original=c;lo=std::max(lo,c.at("startMs").get<double>()+8);hi=std::min(hi,c.at("endMs").get<double>());if(lo>=hi)return c;
  json path=json::array();for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<lo-4)path.push_back(k);
  knot(path,lo-4,at(original,lo-4));
  for(double t=lo;;t=std::min(hi,t+4)){
    const judgment::Object *target=nullptr;double distance=1e30;
    for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.auxiliary||int(o.arc.color)!=color)continue;
      double d=std::max({o.time-t,0.,t-o.end});if(d<distance||(d==distance&&target&&o.time>target->time)){distance=d;target=&o;}}
    knot(path,t,target?s.target(*target,std::clamp(t,target->time,target->end)):at(original,t));if(t>=hi)break;
  }
  if(hi<c.at("endMs").get<double>())knot(path,hi+1,at(original,hi+1));
  for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>hi+1)path.push_back(k);c["path"]=path;return c;
}
// Release a peer around another calendar's genuine down, retaining its fixed
// absolute tail. The continuing owner and input transfer are one transaction.
static std::optional<json> CorrectOwnerReleaseAndDownMigration(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");const auto &cs=plan.at("contacts");
  std::set<std::string> tried;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006"||e.at("rule")=="T003")for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=e.at("sources")[0])continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];double end=c.at("endMs");if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;if(end<target.time-10*phase||end>target.end+10*phase)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &down=cs[j];double t=down.at("startMs");if(down.at("pressSource").is_null()||down.at("finger")!=c.at("finger")||t<end||t>end+4*phase||down.at("endMs").get<double>()>t+8+eps)continue;
        double stop=target.end+4*phase;for(const auto &next:cs)if(next.at("finger")==c.at("finger")&&next.at("id")!=down.at("id")&&next.at("startMs").get<double>()>t)stop=std::min(stop,next.at("startMs").get<double>()-phase-8);
        for(std::size_t k=0;k<cs.size();++k){const auto &peer=cs[k];if(peer.at("finger")==c.at("finger")||(peer.at("finger")!="L.index"&&peer.at("finger")!="R.index")||peer.at("startMs").get<double>()>=t-4*phase||peer.at("endMs").get<double>()<=t+4*phase)continue;
          if(!tried.insert(c.at("id").get<std::string>()+down.at("id").get<std::string>()+peer.at("id").get<std::string>()).second)continue;
          for(double pad:{3*phase,2*phase+8,4*phase}){
            auto make=[&](double a,double b){auto out=plan;double cut=t-pad+b,entry=t+phase+9+b;
              out["contacts"][i]=calendar_color_route(s,calendar_crop(c,c.at("startMs"),stop+a),int(target.arc.color),end-6*phase,stop+a);
              out["contacts"][j]["finger"]=peer.at("finger");out["contacts"][k]=calendar_crop(peer,peer.at("startMs"),cut);
              auto tail=calendar_crop(peer,entry,peer.at("endMs"));tail["pressSource"]=nullptr;tail["id"]=peer.at("id").get<std::string>()+"/down-migration-tail";out["contacts"].push_back(tail);return out;};
            repair_checkpoint();auto trial=make(0,0);auto r=check(s,trial);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,trial,r,false))continue;
            bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"ownerReleaseShiftMs",a},{"peerReleaseAndTailShiftMs",b},{"passed",ok}});}
            audit.push_back({{"method","CorrectOwnerReleaseAndDownMigration"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){trial["report"]=r;return trial;}
          }
        }
      }
    }
  }
  return {};
}
