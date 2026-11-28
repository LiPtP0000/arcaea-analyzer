// Included inside repair.cpp's private namespace. These operators run only
// after the legacy pass and use the same replay and frozen-boundary gate.
static json calendar_crop(json c,double lo,double hi){
  auto original=c;json path=json::array();knot(path,lo,at(original,lo));
  for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);
  knot(path,hi,at(original,hi));c["startMs"]=lo;c["endMs"]=hi;c["path"]=path;return c;
}
static json calendar_suffix(json c,const json &tail,double join,double end){
  auto original=c;c=calendar_crop(c,c.at("startMs"),end);json path=json::array();
  for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<join)path.push_back(k);
  knot(path,join,at(tail,join));for(const auto &k:tail.at("path"))if(k.at("timeMs").get<double>()>join&&k.at("timeMs").get<double>()<end)path.push_back(k);
  knot(path,end,at(tail,end));c["path"]=path;return c;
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
static std::optional<json> TailTrajectoryDownTransfer(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  std::set<std::string> tried;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=e.at("sources")[0])continue;
    const auto &cs=plan.at("contacts");
    for(std::size_t i=0;i<cs.size();++i){const auto &carrier=cs[i];double end=carrier.at("endMs");
      if(end>=target.time||end<target.time-judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())continue;
      if(carrier.at("finger")!="L.index"&&carrier.at("finger")!="R.index")continue;
      std::size_t next=cs.size();double down=1e30;
      for(std::size_t j=0;j<cs.size();++j)if(cs[j].at("finger")==carrier.at("finger")&&!cs[j].at("pressSource").is_null()&&cs[j].at("startMs").get<double>()>=end&&cs[j].at("startMs").get<double>()<down){next=j;down=cs[j].at("startMs");}
      if(next==cs.size()||down<target.time||down>target.end+4*phase)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &peer=cs[j];if(peer.at("finger")==carrier.at("finger")||(peer.at("finger")!="L.index"&&peer.at("finger")!="R.index")||peer.at("startMs").get<double>()>=end||peer.at("endMs").get<double>()<=down+8)continue;
        if(!tried.insert(carrier.at("id").get<std::string>()+peer.at("id").get<std::string>()).second)continue;
        for(double lead:{3*phase,4*phase,2*phase+8}){
          auto make=[&](double a,double b){auto out=plan;auto c=calendar_crop(carrier,carrier.at("startMs"),cs[next].at("endMs").get<double>()+2*phase+b);
            c=calendar_color_route(s,c,int(target.arc.color),end-2*phase,down);
            c=calendar_suffix(c,cs[next],down,c.at("endMs"));
            out["contacts"][i]=c;out["contacts"][j]=calendar_crop(peer,peer.at("startMs"),down-lead+a);
            auto tail=cs[next];tail["finger"]=peer.at("finger");tail=calendar_suffix(tail,peer,down+8,peer.at("endMs").get<double>()+2*phase+b);out["contacts"][next]=tail;return out;};
          repair_checkpoint();auto c=make(0,0);auto r=check(s,c);auto nominal=hit_ids(r);
          if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false))continue;
          bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"releaseShiftMs",a},{"tailShiftMs",b},{"passed",ok}});}
          audit.push_back({{"method","TailTrajectoryDownTransfer"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){c["report"]=r;return c;}
        }
      }
    }
  }return {};
}
static std::optional<json> FusedColorCalendarClosure(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");auto &cs=plan.at("contacts");
  std::set<std::string> tried;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=e.at("sources")[0])continue;
    for(std::size_t i=0;i<cs.size();++i){auto carrier=cs[i];double end=carrier.at("endMs");if(end>=target.time||end<target.time-20*phase)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &tail=cs[j];double start=tail.at("startMs");if(!tail.at("pressSource").is_null()||tail.at("finger")!=carrier.at("finger")||start<=end||start>target.time||tail.at("endMs").get<double>()<target.end)continue;
        if(!tried.insert(carrier.at("id").get<std::string>()+tail.at("id").get<std::string>()).second)continue;
        for(int colorMode:{0,1})for(double lead:{2*phase,4*phase}){
          auto make=[&](double a,double b){auto out=plan;auto c=calendar_suffix(carrier,tail,start,tail.at("endMs").get<double>()+2*phase+b);
            c=calendar_color_route(s,c,int(target.arc.color),end-lead+a,c.at("endMs"));out["contacts"][i]=c;
            if(colorMode)for(std::size_t k=0;k<cs.size();++k)if(cs[k].at("finger")!=carrier.at("finger")&&(cs[k].at("finger")=="L.index"||cs[k].at("finger")=="R.index")&&cs[k].at("endMs").get<double>()>end&&cs[k].at("startMs").get<double>()<tail.at("endMs").get<double>())out["contacts"][k]=calendar_color_route(s,cs[k],1-int(target.arc.color),std::max(end-lead+a,cs[k].at("startMs").get<double>()+8),std::min(cs[k].at("endMs").get<double>(),tail.at("endMs").get<double>()));
            out["contacts"].erase(out["contacts"].begin()+j);return out;};
          repair_checkpoint();auto c=make(0,0);auto r=check(s,c);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,c,r,false))continue;
          bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"entryShiftMs",a},{"releaseShiftMs",b},{"passed",ok}});}
          audit.push_back({{"method","FusedColorCalendarClosure"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){c["report"]=r;return c;}
        }
      }
    }
  }return {};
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
  }return {};
}
static std::optional<json> BifurcatedRouteCalendarClosure(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");const auto &cs=plan.at("contacts");
  for(const auto &e:old.at("issues"))if(e.at("rule")=="T003"&&e.at("sources").size()>1)for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=e.at("sources")[0])continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &main=cs[i];if(main.at("id")!=e.at("sources")[1])continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &tail=cs[j];if(!tail.at("pressSource").is_null()||tail.at("finger")!=main.at("finger")||std::abs(tail.at("startMs").get<double>()-main.at("endMs").get<double>())>4||tail.at("startMs").get<double>()>target.end+2*phase)continue;
        for(std::size_t k=0;k<cs.size();++k){const auto &peer=cs[k];if(peer.at("finger")==main.at("finger")||(peer.at("finger")!="L.index"&&peer.at("finger")!="R.index")||peer.at("startMs").get<double>()>target.time||peer.at("endMs").get<double>()<target.time)continue;
          double peerEnd=peer.at("endMs");for(const auto &id:tail.at("sources"))for(const auto &o:s.objects)if(o.id==id&&o.kind=="arc"&&o.arc.color!=target.arc.color)peerEnd=std::max(peerEnd,o.end+phase/4);
          for(const auto &next:cs)if(next.at("id")!=peer.at("id")&&next.at("finger")==peer.at("finger")&&!next.at("pressSource").is_null()&&next.at("startMs").get<double>()>peer.at("endMs").get<double>())peerEnd=std::min(peerEnd,next.at("startMs").get<double>()-2*phase-1);
          auto make=[&](double a,double b){auto out=plan;double finish=target.end+phase+4+b;
            auto c=calendar_crop(main,main.at("startMs"),finish);c=calendar_color_route(s,c,int(target.arc.color),target.time-phase-4+a,finish-4);out["contacts"][i]=c;
            auto p=calendar_crop(peer,peer.at("startMs"),peerEnd+b);p=calendar_color_route(s,p,1-int(target.arc.color),target.time-phase-4+a,peerEnd-4+b);out["contacts"][k]=p;
            out["contacts"].erase(out["contacts"].begin()+j);return out;};
          repair_checkpoint();auto trial=make(0,0);auto r=check(s,trial);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,trial,r,false))continue;
          bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok}});}
          audit.push_back({{"method","BifurcatedRouteCalendarClosure"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){trial["report"]=r;return trial;}
        }
      }
    }
  }return {};
}
static json close_calendar_obligations(const judgment::Source &s,json out,const json &baseline,double a,double b){
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  for(int iteration=0;iteration<12;++iteration){repair_checkpoint();auto r=check(s,out);auto hits=hit_ids(r);std::vector<const judgment::Object*> targets;
    auto add=[&](const json &ids){for(auto ai:s.arc_objects)if(s.objects[ai].id==ids[0]&&std::find(targets.begin(),targets.end(),&s.objects[ai])==targets.end())targets.push_back(&s.objects[ai]);};
    for(const auto &e:r.at("issues"))if(e.at("rule")=="E001"||e.at("rule")=="E006"||e.at("rule")=="T003")add(e.at("sources"));
    for(const auto &h:baseline.at("judgmentHits"))if(!hits.count(h.at("judgment")))add(json::array({h.at("source")}));
    if(targets.empty())break;bool changed=false;
    for(auto target:targets){auto &cs=out["contacts"];std::optional<std::size_t> owner;double latest=-1e30;
      for(std::size_t i=0;i<cs.size();++i){const auto &c=cs[i];if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
        if(c.at("startMs").get<double>()>target->end||c.at("endMs").get<double>()<target->time-judgment::definition("judgment").at("dye").at("maximumCooldownMs").get<double>())continue;
        int color=-1;double acquired=-1e30;for(const auto &d:r.at("timelineAudit").at("dye"))if(d.at("kind")=="acquire"&&d.at("contact")==c.at("id")&&d.at("timeMs").get<double>()<=target->end){color=d.at("color");acquired=d.at("timeMs");}
        if(color==int(target->arc.color)&&acquired>latest){latest=acquired;owner=i;}
      }
      if(!owner)continue;auto c=cs[*owner];auto id=c.at("id");double oldEnd=c.at("endMs"),stop=std::max(oldEnd,target->end+2*phase+b);std::string finger=c.at("finger"),peer=finger=="L.index"?"R.index":"L.index";
      std::set<std::string> remove;
      for(auto &q:cs)if(q.at("id")!=id&&q.at("finger")==finger&&q.at("startMs").get<double>()>=oldEnd&&q.at("startMs").get<double>()<stop){if(q.at("pressSource").is_null())remove.insert(q.at("id"));else q["finger"]=peer;}
      c=calendar_crop(c,c.at("startMs"),stop);c=calendar_color_route(s,c,int(target->arc.color),target->time-2*phase-2+a,target->end+2*phase+b);cs[*owner]=c;
      cs.erase(std::remove_if(cs.begin(),cs.end(),[&](const json &q){return remove.count(q.at("id"));}),cs.end());changed=true;
    }
    if(!changed)break;
  }return out;
}
static std::optional<json> AsymmetricRouteHandoffAndSuffixPermutation(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");const auto &cs=plan.at("contacts");std::set<std::string> tried;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=e.at("sources")[0])continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &shorter=cs[i];double end=shorter.at("endMs");if(end<target.time||end>target.end||shorter.at("startMs").get<double>()>=target.time)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &longer=cs[j];if(shorter.at("finger")==longer.at("finger")||(shorter.at("finger")!="L.index"&&shorter.at("finger")!="R.index")||(longer.at("finger")!="L.index"&&longer.at("finger")!="R.index")||longer.at("startMs").get<double>()>=target.time||longer.at("endMs").get<double>()<=target.end+4*phase)continue;
        if(!tried.insert(shorter.at("id").get<std::string>()+longer.at("id").get<std::string>()).second)continue;
        for(bool close:{true,false}){
          auto make=[&](double a,double b){auto out=plan;auto &cal=out["contacts"];double join=target.time+a;
            cal[i]=calendar_suffix(shorter,longer,join,longer.at("endMs").get<double>()+2*phase+b);
            auto tail=calendar_suffix(longer,shorter,join,end+4*phase+1+b);
            tail=calendar_color_route(s,tail,1-int(target.arc.color),join+phase+9,end+4*phase+1+b);cal[j]=tail;
            for(std::size_t k=0;k<cs.size();++k)if(cs[k].at("startMs").get<double>()>=target.end+1){if(cs[k].at("finger")=="L.index")cal[k]["finger"]="R.index";else if(cs[k].at("finger")=="R.index")cal[k]["finger"]="L.index";}
            // A moved idle visit starts only after the preceding carrier ends.
            for(std::size_t k=0;k<cal.size();++k)if(cal[k].at("pressSource").is_null()&&cal[k].at("startMs").get<double>()>=target.end){double start=cal[k].at("startMs");for(const auto &q:cal)if(q.at("id")!=cal[k].at("id")&&q.at("finger")==cal[k].at("finger")&&q.at("startMs").get<double>()<start&&q.at("endMs").get<double>()>start)start=q.at("endMs").get<double>()+2*phase+13;if(start>cal[k].at("startMs").get<double>())cal[k]=calendar_crop(cal[k],start,start+3*phase);}
            return close?close_calendar_obligations(s,out,old,a,b):out;};
          repair_checkpoint();auto trial=make(0,0);auto r=check(s,trial);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,trial,r,false))continue;
          bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase})for(double b:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,b);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"handoffShiftMs",a},{"releaseShiftMs",b},{"passed",ok}});if(!pass)break;}
          audit.push_back({{"method","AsymmetricRouteHandoffAndSuffixPermutation"},{"status",pass?"replay-admissible":"phase-rejected"},{"phaseVariants",phases}});if(pass){trial["report"]=r;return trial;}
        }
      }
    }
  }return {};
}
static json calendar_overlay(json c,double lo,double hi,const std::function<Point(double)> &point){
  lo=std::max(lo,c.at("startMs").get<double>()+8);hi=std::min(hi,c.at("endMs").get<double>()-4);if(lo>=hi)return c;auto old=c;json path=json::array();
  for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<lo-4)path.push_back(k);knot(path,lo-4,at(old,lo-4));
  knot(path,lo,point(lo));for(double t=std::ceil(lo/4)*4;t<hi;t+=4)if(t>lo)knot(path,t,point(t));knot(path,hi,point(hi));knot(path,hi+4,at(old,hi+4));
  for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()>hi+4)path.push_back(k);c["path"]=path;return c;
}
static std::optional<json> FusedAcquisitionAndIntervalExchange(const judgment::Source &s,const json &plan,json &audit){
  if(!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled",true))return {};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);if(!boundary.supported)return {};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");const auto &cs=plan.at("contacts");std::set<std::string> tried;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006")for(auto ai:s.arc_objects){const auto &target=s.objects[ai];if(target.id!=e.at("sources")[0])continue;
    const judgment::Object *predecessor=nullptr,*opposite=nullptr;
    for(auto aj:s.arc_objects){const auto &o=s.objects[aj];if(o.arc.color==target.arc.color&&o.end>=target.time-2&&o.time<target.time&&(!predecessor||o.time>predecessor->time))predecessor=&o;}
    if(!predecessor)continue;for(auto aj:s.arc_objects){const auto &o=s.objects[aj];if(o.arc.color!=target.arc.color&&std::abs(o.time-predecessor->time)<=2)opposite=&o;}if(!opposite)continue;
    for(std::size_t i=0;i<cs.size();++i){const auto &carrier=cs[i];double end=carrier.at("endMs");if(end>=predecessor->time||end<predecessor->time-4*phase)continue;
      for(std::size_t j=0;j<cs.size();++j){const auto &tail=cs[j];if(!tail.at("pressSource").is_null()||tail.at("finger")!=carrier.at("finger")||tail.at("startMs").get<double>()<=end||tail.at("startMs").get<double>()>=target.time||tail.at("endMs").get<double>()<target.end)continue;
        std::optional<std::size_t> peer,next;double nextTime=1e30;
        for(std::size_t k=0;k<cs.size();++k)if(cs[k].at("finger")!=carrier.at("finger")&&(cs[k].at("finger")=="L.index"||cs[k].at("finger")=="R.index")){
          if(cs[k].at("startMs").get<double>()<predecessor->time&&cs[k].at("endMs").get<double>()>=predecessor->time)peer=k;
          if(!cs[k].at("pressSource").is_null()&&cs[k].at("startMs").get<double>()>=target.end&&cs[k].at("startMs").get<double>()<nextTime){next=k;nextTime=cs[k].at("startMs");}}
        if(!peer||!next||!tried.insert(carrier.at("id").get<std::string>()+tail.at("id").get<std::string>()).second)continue;
        std::vector<double> begins,ends;
        for(auto aj:s.arc_objects){const auto &o=s.objects[aj];if(o.time>=nextTime&&o.time<tail.at("endMs").get<double>()&&o.end-o.time>phase){begins.push_back(o.end-2*phase);ends.push_back(o.end-2*phase);}}
        std::sort(begins.begin(),begins.end());begins.erase(std::unique(begins.begin(),begins.end()),begins.end());ends=begins;
        for(double begin:begins)for(double finish:ends){if(begin>nextTime+target.end-target.time||finish-begin<3*(target.end-target.time)||finish-begin>5*(target.end-target.time))continue;
          auto make=[&](double a,double){auto out=plan;auto c=calendar_suffix(carrier,tail,tail.at("startMs"),tail.at("endMs").get<double>()+2*phase+a);
            c=calendar_overlay(c,predecessor->time+3,predecessor->time+5*phase-5,[&](double t){auto p=s.target(*predecessor,t);p[0]-=.18;return p;});
            out["contacts"][*peer]=calendar_overlay(cs[*peer],predecessor->time+3,predecessor->time+5*phase-5,[&](double t){auto p=s.target(*opposite,t);p[0]+=.18;return p;});
            auto before=c,other=cs[*next];c=calendar_overlay(c,begin,finish,[&](double t){return at(other,t);});out["contacts"][*next]=calendar_overlay(other,begin,finish,[&](double t){return at(before,t);});out["contacts"][i]=c;out["contacts"].erase(out["contacts"].begin()+j);return out;};
          repair_checkpoint();auto trial=make(0,0);auto r=check(s,trial);auto nominal=hit_ids(r);if(!strict_progress(old,r,nominal)||!preserves_extra_boundary(s,boundary,trial,r,false))continue;
          bool pass=true;json phases=json::array();for(double a:{-phase,0.,phase}){repair_checkpoint();auto v=make(a,0);auto q=check(s,v);bool ok=strict_progress(old,q,nominal)&&preserves_extra_boundary(s,boundary,v,q,false);pass&=ok;phases.push_back({{"fusedReleaseShiftMs",a},{"passed",ok}});}
          audit.push_back({{"method","FusedAcquisitionAndIntervalExchange"},{"status",pass?"replay-admissible":"phase-rejected"},{"exchangeBeginMs",begin},{"exchangeEndMs",finish},{"phaseVariants",phases}});if(pass){trial["report"]=r;return trial;}
        }
      }
    }
  }return {};
}
