#include "arcaea/execution/robustness.hpp"
#include "drc_oracle_cases.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/eda/pnr_context.hpp"
#include "arcaea/execution/invocations.hpp"
#include <stdexcept>

void drc_oracle_regressions(){
  using namespace arcaea;
  auto require=[](bool ok,const char *message){if(!ok)throw std::runtime_error(message);};
  {
    using namespace schedule;
    using namespace schedule::eda;
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(0,2);(0,4);"));
    const auto grants=derive_finger_grants(source);
    json rows=json::array();
    for(std::size_t i=0;i<3;++i){
      const auto &o=source.objects[i];
      rows.push_back(timeline_contact_to_json({o.id,
        std::array<const char*,3>{"L.middle","L.index","R.index"}[i],0,8,
        {{0,o.point},{8,o.point}},{o.id},o.id}));
    }
    auto assess=[&]{
      const json plan={{"format","execution-plan/2"},{"contacts",rows}};
      const auto report=DrcOracle(source).assess(plan);
      require(report.at("coverage")==1.,"Finger-scope fixture must consume every down");
      return assess_finger_scope(source,plan,grants,report,json::array());
    };
    require(assess().at("accepted")==true,"Occupied same-hand index must allow a scoped middle");
    rows[0]["finger"]="L.ring";
    require(assess().at("fingerScopeSupported")==false,"A three-finger witness must not grant a ring");
    rows[0]["finger"]="R.middle";
    rows[1]["finger"]="L.index";
    rows[2]["finger"]="L.thumb";
    const auto isolated=assess();
    require(isolated.at("extraEpisodes")[0].at("idleSameHandIndex")==true&&
      isolated.at("extraEpisodes")[0].at("isolatedAuxiliaryFarCross")==true,
      "An idle same-hand index and an isolated far crossing must be reported by fresh Scope");
    require(!same_hand_pair_geometry_compliant("L.thumb",{-.25,.48},"L.index",{-.25,.33},true,false),
      "Ordinary thumb/index geometry must reject visible inversion");
  }
  {
    using namespace schedule;
    using namespace schedule::eda;
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "arc(0,1,0,0,s,1,1,0,none,true)[arctap(0)];"
      "arc(0,600,.18,.25,s,1,1,0,none,false);arc(0,600,.85,.90,s,0,0,1,none,false);"));
    auto design=std::make_shared<const DesignSpec>(elaborate(source));
    const auto graph=project_phrase_actions(partition_phrases(*design),synthesize_macros(*design));
    global_detail::PnrContext context(design,graph,false);
    const auto &sky=source.objects[0];
    require(context.point_lock_arcs[0]==std::vector<std::size_t>{1},
      "Only the Arc head overlapping this Pure down can participate in the point lock");

    const double y=5.5/8.5;
    const TimelineContact red{"red","R.index",0,600,{{0,{.85,1/8.5}},{600,{.90,1/8.5}}},{},{}};
    const TimelineContact locked{"locked","L.index",0,600,{{0,{.08,y}},{100,{.192,y}},{600,{.25,y}}},{},sky.id};
    const TimelineContact down{"down","L.index",0,8,{{0,{-.14,y}},{8,{-.14,y}}},{},sky.id};
    const TimelineContact blue{"blue","L.index",20,600,{{20,{.182,y}},{600,{.25,y}}},{},{}};
    for(const auto &contacts:{std::vector<TimelineContact>{locked,red},std::vector<TimelineContact>{down,blue,red}}){
      json physical=json::array();
      for(const auto &contact:contacts)physical.push_back(timeline_contact_to_json(contact));
      const auto report=DrcOracle(source).assess({{"format","execution-plan/2"},{"contacts",physical}});
      require(report.at("issues").empty()&&report.at("coverage")==1.,"The single down can lock one head or enter separately");
      require(report.at("timelineAudit").at("physicalInputConsumptions").size()==1,"The fork consumed more than one discrete input");
    }
  }
  {
    using namespace schedule::eda;
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "arc(74,75,0,0,s,1,1,0,none,true)[arctap(74)];"
      "arc(75,76,0,0,s,1,1,0,none,true)[arctap(75)];"
      "arc(100,700,0,0,s,1,1,0,none,false);"
      "arc(100,700,.32,.32,s,1,1,1,none,false);"
      "arc(101,102,0,0,s,1,1,0,none,true)[arctap(101)];"));
    auto design=std::make_shared<const DesignSpec>(elaborate(source));
    const auto graph=project_phrase_actions(partition_phrases(*design),synthesize_macros(*design));
    const global_detail::PnrContext context(design,graph,false);
    require(context.point_lock_arcs[0].empty()&&context.point_lock_arcs[4].empty(),
      "Point locks must use only the one-sided Pure window leading to the head");
    require(context.point_lock_arcs[1]==std::vector<std::size_t>{2},
      "Overlapping hit boxes do not lock a head outside the actual landing point");
  }
  {
    using namespace schedule;
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,240,4);"
      "hold(0,1000,2);arc(200,700,.1,.9,s,.5,.5,1,none,false);"));
    const TimelineContext context(source);
    const std::vector<TimelineContact> contacts{
      {"activation","L.index",0,240,{{0,{.25,0}},{240,{.25,0}}},{},{}},
      {"arc","R.index",200,700,{{200,{.1,.32}},{700,{.9,.32}}},{},{}},
      {"ground-return","L.index",440,1000,{{440,{.25,0}},{1000,{.25,0}}},{},{}}
    };
    auto prefix=replay_timeline_checkpoint(context,contacts,350.);
    require(replay_hold_started(prefix.checkpoint,0),"The Hold activation must survive the first release");
    auto resumed=replay_timeline_checkpoint(context,contacts,1100.,prefix.checkpoint);
    const auto ledger=replay_ledger(*resumed.checkpoint);
    require(resumed.reusedSteps>0&&ledger.issues.empty()&&ledger.hold_activations.size()==1,
      "A cross-boundary Hold handoff must reuse the activation and clear all judgments");
    std::size_t on_arc=0;
    for(const auto &hit:ledger.hits)if(source.ticks[hit.tick].object==0&&ledger.contacts[hit.contact].id=="arc")++on_arc;
    require(on_arc==2,"The moving Arc should cover exactly the Hold ticks in its lane windows");
    require(std::any_of(ledger.dye.begin(),ledger.dye.end(),[](const auto &event){
      return std::string_view(event.kind)=="cooldown-start";
    }),"An Arc up should still start native cooldown in a split Hold layout");
  }
  // A low-margin stationary realization can be natively correct. Optional
  // margin diagnostics must not turn that realization into a hard failure.
  {
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,10,.4,.6,s,1,1,0,none,false);"));
    auto point=source.target(source.objects.front(),5);
    json c={{"id","short-control"},{"finger","L.index"},{"startMs",0},{"endMs",10},
      {"pressSource",nullptr},{"sources",json::array()},
      {"path",json::array({{{"timeMs",0},{"point",point}},{{"timeMs",10},{"point",point}}})}};
    json plan={{"format","execution-plan/2"},{"contacts",json::array({c})}};
    schedule::eda::DrcOracle oracle(source);
    auto report=oracle.assess(plan);
    require(!source.ticks.empty()&&report.at("coverage")==1.&&report.at("issues").empty(),"Low perturbation margin rejected a natively correct stationary control");
    bool risk=false;for(const auto &warning:report.at("warnings"))risk|=warning.at("rule")=="T002";
    require(risk,"Optional margin diagnostics lost the low-margin witness");
    auto wrong=plan;wrong["contacts"][0]["finger"]="R.index";
    auto wrong_report=oracle.assess(wrong);bool hand=false;
    for(const auto &issue:wrong_report.at("issues"))hand|=issue.at("rule")=="E007";
    require(hand,"Removing a margin veto waived actual Arc hand responsibility");
    auto empty=plan;empty["contacts"]=json::array();
    auto missing=oracle.assess(empty);
    require(missing.at("coverage")==0.&&!missing.at("issues").empty(),"Removing a margin veto waived actual missed judgments");
  }
  {
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,.2,.2,s,1,1,0,none,false);"));
    auto episode=[](const char *id,const char *finger,double a,double b){
      return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},
        {"sources",json::array()},{"pressSource",nullptr},
        {"path",{{{"timeMs",a},{"point",{.2,5.5/8.5}}},{{"timeMs",b},{"point",{.2,5.5/8.5}}}}}};
    };
    schedule::eda::DrcOracle oracle(source);
    json plan={{"format","execution-plan/2"},{"contacts",{episode("brief","R.index",0,10),episode("owner","L.index",200,1100)}}};
    const auto audit=oracle.assess(plan);
    bool acquired=false,blocked=false,wrong=false;
    for(const auto &e:audit.at("timelineAudit").at("dye"))acquired|=e.at("kind")=="acquire"&&e.at("contact")=="brief";
    for(const auto &e:audit.at("issues")){blocked|=e.at("rule")=="E006";wrong|=e.at("rule")=="E007";}
    require(acquired&&blocked&&!wrong,"A zero-judgment acquisition must remain causal dye evidence without E007");
    plan["contacts"]=json::array({episode("wrong","R.index",0,1100)});
    const auto wrong_report=oracle.assess(plan);
    require(std::any_of(wrong_report.at("issues").begin(),wrong_report.at("issues").end(),[](const auto &e){
      return e.at("rule")=="E007"&&e.at("subtype")=="wrong-hand-judgment";
    }),"An actual nonreleased wrong-hand hit must retain E007");
  }
  {
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,2);(0,3);"
      "arc(0,1,.25,.25,s,1,1,0,none,true)[arctap(0)];arc(0,1,.75,.75,s,1,1,1,none,true)[arctap(0)];"
      "arc(0,250,.25,.25,s,0,0,0,none,false);arc(0,250,.75,.75,s,0,0,1,none,false);"));
    const auto grants=schedule::eda::derive_finger_grants(source);
    require(grants.ground_arc_carry_limits.size()==2,"A true four-down dual-Arc onset must register two exact ground-carry pairs");
    json contacts=json::array();
    for(const auto &o:source.objects)if(o.kind=="tap"||o.kind=="sky"){
      const bool ground=o.kind=="tap";
      const bool right=o.point[0]>.5;
      const std::string finger=std::string(right?"R.":"L.")+(ground?"thumb":"index");
      const double end=ground?250.:8.;
      contacts.push_back({{"id",finger},{"finger",finger},{"startMs",0},{"endMs",end},
        {"pressSource",o.id},{"sources",{o.id}},
        {"path",{{{"timeMs",0},{"point",o.point}},{{"timeMs",end},{"point",o.point}}}}});
    }
    schedule::eda::DrcOracle oracle(source);
    const json plan={{"format","execution-plan/2"},{"contacts",contacts}};
    const auto carried=oracle.assess(plan);
    const auto scope=schedule::eda::assess_finger_scope(source,plan,grants,carried,json::array());
    require(carried.at("coverage")==1.&&carried.at("issues").empty()&&scope.at("fingerScopeSupported")==true,
            "Both certified ground contacts must carry their paired Arcs through native replay");
  }
  {
    using namespace schedule::eda;
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "(100,1);arc(100,101,-.25,-.25,s,1,1,0,none,true)[arctap(100)];(182,3);"
      "(265,4);arc(265,266,1.25,1.25,s,1,1,0,none,true)[arctap(265)];(348,2);"
      "(431,1);arc(431,432,-.25,-.25,s,1,1,0,none,true)[arctap(431)];(514,3);"
      "(598,4);arc(598,599,1.25,1.25,s,1,1,0,none,true)[arctap(598)];(680,2);"
      "(763,1);arc(763,764,-.25,-.25,s,1,1,0,none,true)[arctap(763)];"));
    const auto grants=derive_finger_grants(source);
    const auto proof=std::find_if(grants.certificates.begin(),grants.certificates.end(),[](const auto &p){
      return p.value("supportMethod",std::string())=="outer-chord-anchors-with-ground-bridges";
    });
    require(proof!=grants.certificates.end(),"Intervening single taps must keep the alternating outer-chord evidence");
    require(proof->at("downSources").size()==5,"The ergonomic grant must name just the paired ground downs");
    json contacts=json::array();
    for(auto i:source.discrete_order){
      const auto &o=source.objects[i];
      const bool chord_ground=o.kind=="tap"&&(o.point[0]<0.||o.point[0]>1.);
      const auto &eligible=proof->at("downSources");
      require((std::find(eligible.begin(),eligible.end(),o.id)!=eligible.end())==chord_ground,
              "The isolated bridge tap and high sky down must stay outside the thumb grant");
      const auto finger=std::string(o.point[0]<.5?"L.":"R.")+(chord_ground?"thumb":"index");
      const double end=o.time+8.;
      contacts.push_back({{"id",o.id},{"finger",finger},{"startMs",o.time},{"endMs",end},
        {"pressSource",o.id},{"sources",{o.id}},
        {"path",{{{"timeMs",o.time},{"point",o.point}},{{"timeMs",end},{"point",o.point}}}}});
    }
    const json plan={{"format","execution-plan/2"},{"contacts",contacts}};
    const auto replay=DrcOracle(source).assess(plan);
    const auto scope=assess_finger_scope(source,plan,grants,replay,json::array());
    require(replay.at("issues").empty()&&scope.at("accepted")==true,
            "The outer-chord ground downs must replay on the same-side thumbs within scope");
  }
  for(const auto &notes:{"(0,1);", "hold(0,1000,1);",
      "arc(0,1000,.5,.5,s,1,1,0,none,false);",
      "arc(0,1000,.4,.4,s,1,1,0,none,false);arc(0,1000,.6,.6,s,1,1,1,none,false);",
      "timinggroup(noinput){arc(0,1000,.5,.5,s,1,1,1,none,false);};arc(0,1000,.5,.5,s,1,1,0,none,false);"}){
    judgment::Source source(parse_aff(std::string("AudioOffset:0\n-\ntiming(0,150,4);")+notes));
    const auto &o=source.objects.front();
    auto point=source.target(o,0);
    json records=json::array({{{"id","actual"},{"finger","L.index"},{"startMs",0},{"endMs",1100},
      {"pressSource",nullptr},{"sources",json::array()},
      {"path",json::array({{{"timeMs",0},{"point",point}},{{"timeMs",1100},{"point",point}}})}}});
    std::vector<const json*> contacts{&records[0]};
    schedule::eda::DrcOracle oracle(source);
    auto plain=schedule::replay_timeline(source,contacts);
    auto observed=oracle.observe(contacts);
    require(plain==observed.report,"Observer changed native replay ledger");
    require(observed.frames>0,"Observer never saw a native frame");
    require(&oracle.techfile().judgment_rules()==&judgment::definition("judgment"),"Techfile copied rule truth");
    records[0]["sources"]={"forged"};
    auto changed=oracle.observe(contacts);
    require(changed.report["physicalInputConsumptions"]==plain["physicalInputConsumptions"],"Labels changed physical consumption");
    require(changed.report["dye"]==plain["dye"],"Labels changed native dye");
    require(changed.support.size()==observed.support.size(),"Labels changed eligible physical support");
    require(oracle.observe({}).report==schedule::replay_timeline(source,{}),"Empty observer changed missing judgments");
  }
  // A real state trace must retain activation, cooldown and down/up boundaries.
  for(const auto &notes:{"hold(0,1000,1);","arc(0,2000,.5,.5,s,1,1,0,none,false);"}){
    judgment::Source source(parse_aff(std::string("AudioOffset:0\n-\ntiming(0,150,4);")+notes));
    json contact={{"id","stateful"},{"finger","L.index"},{"startMs",0},{"endMs",2100},{"pressSource",nullptr},{"sources",json::array()},
      {"path",json::array({{{"timeMs",0},{"point",{2.,0.}}},{{"timeMs",200},{"point",{.5,5.5/8.5}}},{{"timeMs",2100},{"point",{.5,5.5/8.5}}}})}};
    json plan={{"contacts",json::array({contact})}};
    schedule::eda::SupportTrace trace(source,plan);
    require(!trace.eligible(0,plan["contacts"][0],2200),"Ended contact supplied support");
    require(!trace.eligible(0,plan["contacts"][0],-10),"Future contact supplied support");
    if(source.objects.front().kind=="hold")require(!trace.eligible(0,plan["contacts"][0],300),"Unactivated Hold supplied support");
  }

  {
    judgment::Source source(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,2000,.5,.5,s,1,1,0,none,false);"));
    auto contact=[](const char *id,const char *finger,double down,double up){return json{{"id",id},{"finger",finger},{"startMs",down},{"endMs",up},{"pressSource",nullptr},{"sources",{"fake"}},
      {"path",json::array({{{"timeMs",down},{"point",{.5,5.5/8.5}}},{{"timeMs",up},{"point",{.5,5.5/8.5}}}})}};};
    json plan={{"contacts",json::array({contact("donor","L.index",0,400),contact("cooling","L.thumb",500,1300)})}};
    schedule::eda::SupportTrace trace(source,plan);
    require(!trace.eligible(0,plan["contacts"][1],600,false),"A cooling color supplied geometric-only support");
    require(!trace.eligible(0,plan["contacts"][0],1900),"Expired tick window supplied support");
    json wrong={{"contacts",json::array({contact("wrong","R.index",0,2100)})}};
    schedule::eda::SupportTrace wrong_trace(source,wrong);
    require(!wrong_trace.eligible(0,wrong["contacts"][0],200),"Illegal hand supplied responsibility support");
    auto failed=schedule::failing_touch_area_witnesses(source,wrong,wrong_trace.native_report());
    require(!failed.empty()&&failed.front().contains("nativeColorReleased")&&failed.front().at("contact")=="wrong","Failure proposal retains a fresh native consumer/release diagnostic even without eligible support");
    json empty={{"contacts",json::array()}};schedule::eda::SupportTrace empty_trace(source,empty);
    require(!empty_trace.best(0,.1).eligible,"An absent physical contact supplied support");
  }

  {
    judgment::Source original(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);hold(200,1200,2);arc(200,1200,.3,.8,s,1,1,0,none,false);timinggroup(noinput){arc(200,1200,.3,.8,s,1,1,1,none,false);};"));
    auto design=schedule::eda::elaborate(original);
    require(&design.source()!=&original&&design.source().serialize()==original.serialize(),"Elaboration owns native state without changing obligations");
    require(design.input_duties().size()==2,"NoInput Arc did not create a physical input duty");
    for(const auto &o:design.source().objects)for(double t:{o.time,(o.time+o.end)/2,o.end})
      for(judgment::Point p:std::vector<judgment::Point>{{-.5,-100},{.5,100},{o.point[0]-.25,0},{o.point[0]+.25,0}})
        require(design.source().region(o,t).contains(p)==original.accepts(original.objects[&o-design.source().objects.data()],p,t),"Native region changed strict or unbounded acceptance");
    auto other=schedule::eda::elaborate(original);
    require(&design.source()!=&other.source(),"Independent elaborations share no Source-owned replay cache");
  }

  {
    using namespace schedule;
    using namespace schedule::eda;
    judgment::Source authored(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);"
      "arc(100,400,.15,.15,s,1,1,0,none,false);arc(100,400,.78,.78,s,1,1,1,none,false);"
      "arc(1600,2000,.6,.6,s,1,1,1,none,false);"));
    const auto &a=authored.objects;
    json tools=json::array({{{"technique","single-hand-dual-arc"},{"id","local-dual"},{"startMs",90},{"endMs",430},
      {"bindings",json::array({{{"source",a[0].id},{"finger","L.index"}},{{"source",a[1].id},{"finger","L.thumb"}}})}}});
    const auto request=explicit_tool_request(tools);
    auto design=std::make_shared<const DesignSpec>(elaborate(authored,request));
    const auto &s=design->source();
    SolveToolScope tool_scope(s,request);
    const auto graph=project_phrase_actions(partition_phrases(*design),synthesize_macros(*design));
    global_detail::PnrContext context(design,graph,false);
    std::vector<TimelineContact> contacts;
    for(std::size_t i=0;i<s.objects.size();++i){
      const auto &o=s.objects[i];
      const auto point=s.target(o,o.time);
      contacts.push_back({"touch-"+std::to_string(i),i?"L.thumb":"L.index",o.time,o.end,{{o.time,point},{o.end,point}},{},{}});
    }
    auto before=replay_timeline_checkpoint(context.timeline,contacts,60.);
    auto no_witness=context.witnessed_tools(replay_prefix_facts(context.timeline,before,60.,60.),contacts);
    require(!no_witness.at(0),"A declared tool cannot witness an actual contact before its segment");
    std::shared_ptr<const TimelineReplayState> previous;
    for(double horizon:{500.,2200.}){
      auto replay=replay_timeline_checkpoint(context.timeline,contacts,horizon,previous);
      auto facts=replay_prefix_facts(context.timeline,replay,horizon,horizon);
      auto witnessed=context.witnessed_tools(facts,contacts);
      require(witnessed.at(0),"The native replay must witness both named simultaneous contacts");
      for(const auto &event:facts.arc_judgments)if(event.object!=0)
        require(context.tool_exempts(event,witnessed)==(event.object==1),"A tool cannot waive later wrong-hand Arc judgments");
      json rows=json::array();
      for(const auto &c:contacts)if(c.start<horizon)rows.push_back(timeline_contact_to_json(c));
      const auto independent=DrcOracle(s).assess({{"format","execution-plan/2"},{"contacts",rows},{"techniqueInvocations",tools}});
      const auto scope=assess_finger_scope(s,{{"contacts",rows},{"techniqueInvocations",tools}},design->finger_grants(),independent,json::array());
      const auto native=assess_prefix_finger_scope(s,design->finger_grants(),contacts,*replay.checkpoint,horizon,context.witnessed_certificates(witnessed));
      require(native.supported==scope.at("fingerScopeSupported")&&native.geometry_compliant==scope.at("sameHandGeometryCompliant"),
              "Native scope and independent replay disagree on auxiliary evidence");
      if(horizon==2200.)require(!native.supported&&replay.reusedSteps>0,"Native reuse must retain the prior tool witness without approving a later auxiliary episode");
      previous=std::move(replay.checkpoint);
    }
  }

}
