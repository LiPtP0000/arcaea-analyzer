#include "arcaea/aff/parse.hpp"
#include "arcaea/common/io.hpp"
#include "arcaea/model/predict.hpp"
#include "arcaea/common/types.hpp"
#include "arcaea/judgment/geometry.hpp"
#include "arcaea/app/store.hpp"
#include "arcaea/demands/extract.hpp"
#include "arcaea/demands/mechanics.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/route_windows.hpp"
#include "arcaea/execution/motion.hpp"
#include <chrono>
#include <cmath>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace arcaea;
static void check(bool v, const char *text) {
  if (!v)
    throw std::runtime_error(text);
}
template <class F> static void rejects(F f) {
  bool threw = false;
  try {
    f();
  } catch (const std::exception &) {
    threw = true;
  }
  check(threw, "Expected rejection");
}
static void multi_contact_regressions() {
  auto test=[](const std::string &notes,bool expected,const char *message) {
    auto record=features::measure(parse_aff("AudioOffset:0\n-\ntiming(0,180,4);"+notes),true);
    check((record.at("features").at("multi").get<double>()>0)==expected,message);
    if(!expected) {
      check(record.at("evidence").at("multi").at("score")==0,"Two-finger mechanics must be exactly zero");
      check(record.at("diagnostics").at("execution").at("candidates").empty(),"Two-finger display cannot retain multi regions");
      for(auto &c:record.at("diagnostics").at("execution").at("clicks"))
        check(!c.at("multifinger").get<bool>(),"Two-finger click cannot retain a multi flag");
    }
    return record;
  };
  test("(1000,1);(1000,2);(1000,4);",true,"Three distinct ground downs require a third contact");
  auto four=test("(1000,1);(1000,2);(1000,3);(1000,4);",true,"Four distinct ground downs retain multi");
  check(four.at("diagnostics").at("execution").at("candidates").at(0).at("demand")==4,
        "Display must preserve the four-contact peak after filtering");
  test("(1000,1);(1000,4);arc(900,1100,-.25,-.25,s,1,1,0,none,true)[arctap(1000)];arc(900,1100,1.25,1.25,s,1,1,1,none,true)[arctap(1000)];",true,"Aligned ground/sky require four distinct consumed downs");
  test("(1000,1);(1000,4);arc(900,1100,0,0,s,1,1,0,none,true)[arctap(1000)];arc(900,1100,1,1,s,1,1,1,none,true)[arctap(1000)];",true,"Adjacent hitboxes do not merge four distinct downs");
  test("hold(1000,1500,1);hold(1000,1500,4);arc(1000,1500,-.25,-.25,s,0,0,0,none,false);arc(1000,1500,1.25,1.25,s,0,0,1,none,false);",false,"Low Arc/hold heads and bodies may share contacts");
  test("arc(1000,3000,0,0,s,1,1,0,none,false);arc(1000,3000,1,1,s,1,1,1,none,false);hold(1500,1500,2);",false,"Zero-duration hold cannot introduce a multi onset");
  const std::string anchors="arc(1000,3000,.42,.42,s,1,1,0,none,false);arc(1000,3000,.58,.58,s,1,1,1,none,false);";
  test(anchors+"arc(1400,1900,.5,.5,s,1,1,0,none,true)[arctap(1500)];",false,"An isolated shared down does not prove an unavoidable multi requirement");
  test(anchors+"arc(1400,1900,.5,.5,s,1,1,0,none,true)[arctap(1500),arctap(1580),arctap(1660),arctap(1740)];",false,"Nearby different-color Arc centers remain released and share one index while the other presses");
  test("arc(1000,1300,-.25,-.5,s,0,0,0,none,false);arc(1000,1300,1.25,1.5,s,0,0,1,none,false);arc(1000,1001,.5,.5,s,1,1,3,none,true)[arctap(1000)];",false,"One head-lock down can precede entry to a new Arc window");
  test("arc(1000,1188,.4,.4,s,0,0,0,none,false);arc(1000,1188,.6,.6,s,0,0,1,none,false);arc(1000,1001,-.25,-.25,s,1,1,3,none,true)[arctap(1000)];arc(1000,1001,1.25,1.25,s,1,1,3,none,true)[arctap(1000)];",false,"Both downs can precede new Arc windows when joint entry replay retains every tick");
  test("arc(1000,3000,-.5,-.5,s,1,1,0,none,false);arc(1000,3000,.5,.5,s,1,1,1,none,false);arc(1000,3000,1.5,1.5,s,1,1,2,none,false);",true,"Three disjoint sustained Arc regions retain multi load");
}
static void thumb_identity_regressions() {
  check(schedule::physical_finger_id("L.thumb")!=schedule::physical_finger_id("L.index"),"Thumb and same-hand index retain distinct physical identities");
  check(schedule::physical_finger_id("R.thumb")%2==schedule::physical_finger_id("R.index")%2,"Thumb keeps actual hand parity");
  for(const std::string side:{"L","R"}){
    auto parsed=parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(1000,1);(1000,"+std::string(side=="L"?"2":"3")+");(1000,4);");
    auto prepared=execution::prepare(parsed);json contacts=json::array();
    for(const auto &o:prepared.judgments->objects){
      std::string name=o.point[0]<0?"L.index":o.point[0]>1?"R.index":side+".middle";
      contacts.push_back({{"id",o.id},{"finger",name},{"startMs",o.time},{"endMs",o.time+8},{"pressSource",o.id},{"sources",{o.id}},
        {"path",{{{"timeMs",o.time},{"point",o.point}},{{"timeMs",o.time+8},{"point",o.point}}}}});
    }
    json middle={{"format","execution-plan/2"},{"contacts",contacts}},thumb=middle;
    for(auto &c:thumb["contacts"])if(c.at("finger")==side+".middle")c["finger"]=side+".thumb";
    auto before=features::measure(parsed,true,nullptr,middle),after=features::measure(parsed,true,nullptr,thumb);
    for(const char *axis:{"burst","endurance","aim","arc","rhythm","coordination","multi","reading"})
      check(std::abs(before.at("features").at(axis).get<double>()-after.at("features").at(axis).get<double>())<1e-10,"Same-geometry same-hand middle/thumb substitution preserves raw formula inputs without collapsing contacts");
    check(after.at("features").at("multi").get<double>()>0,"Thumb does not erase a source-proven third contact");
  }
}
static void frozen_extra_boundary_regressions() {
  auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);(0,1);(0,2);(0,4);(1000,1);"));
  const auto &s=*chart.judgments;json contacts=json::array();
  for(const auto &o:s.objects){std::string finger=o.time==0&&o.point[0]<0?"L.middle":o.time==0&&o.point[0]>1?"R.index":"L.index";
    contacts.push_back({{"id","c"+std::to_string(contacts.size())},{"finger",finger},{"startMs",o.time},{"endMs",o.time+8},
      {"pressSource",o.id},{"sources",{o.id}},{"method","stationary"},{"path",{{{"timeMs",o.time},{"point",o.point}},{{"timeMs",o.time+8},{"point",o.point}}}}});
  }
  json plan={{"format","execution-plan/2"},{"contacts",contacts},{"report",json::object()}};
  // The factory ignores a supplied empty report and derives actual consumption.
  auto boundary=schedule::freeze_extra_boundary(s,plan);auto report=schedule::check(s,plan);
  check(boundary.hasExtras&&boundary.supported,"Fresh three-down necessity authorizes exactly one frozen extra");
  check(report.at("status")=="valid"&&schedule::preserves_extra_boundary(s,boundary,plan,report),"Unchanged complete boundary passes");
  auto moved=plan;for(auto &c:moved["contacts"])if(c.at("finger")=="L.middle")c["path"][0]["point"][0]=c["path"][0]["point"][0].get<double>()+.01;
  auto moved_report=schedule::check(s,moved);check(moved_report.at("status")=="valid","Moving the necessary down within its hitbox is still game legal");
  check(!schedule::preserves_extra_boundary(s,boundary,moved,moved_report),"A legal perturbation cannot alter a frozen extra path");
  auto crossed=plan;for(auto &c:crossed["contacts"])if(c.at("finger")=="L.index")c["finger"]="R.index";else if(c.at("finger")=="R.index")c["finger"]="L.index";
  auto crossed_report=schedule::check(s,crossed);
  check(crossed_report.at("status")=="valid"&&crossed_report.at("judgmentHits")==report.at("judgmentHits"),"Base reorientation keeps the actual game ledger");
  check(!schedule::preserves_extra_boundary(s,boundary,crossed,crossed_report),"Larger same-hand span rejects an otherwise legal base reorientation");
  check(schedule::preserves_extra_boundary(s,boundary,crossed,crossed_report,false),"Legality repair permits geometry increase with identical frozen extra ledger and scope");
  check(!schedule::preserves_extra_boundary(s,boundary,moved,moved_report,false),"Legality repair still rejects changed frozen extra contacts");
  auto optional=plan;for(auto &c:optional["contacts"])if(c.at("startMs")==1000)c["finger"]="L.middle";
  auto optional_report=schedule::check(s,optional);check(optional_report.at("status")=="valid","An optional extra is not itself game-illegal");
  check(!schedule::preserves_extra_boundary(s,boundary,optional,optional_report),"Frozen scope cannot authorize convenient extra work elsewhere");

  auto shadow_chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,700,-.25,-.25,s,0,0,0,none,false);arc(800,1800,-.25,-.25,s,0,0,0,none,false);(1000,1);(1000,2);(1000,4);"));
  const auto &shadow=*shadow_chart.judgments;
  auto make_contact=[](const std::string &id,const std::string &finger,double a,double b,judgment::Point point,json press){
    return json{{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",press},{"sources",json::array()},{"method","explicit"},
      {"path",{{{"timeMs",a},{"point",point}},{{"timeMs",b},{"point",point}}}}};
  };
  json shadow_contacts=json::array({make_contact("controller","L.index",0,1050,{-.25,100/850.},nullptr)});
  for(const auto &o:shadow.objects)if(o.kind=="tap"){
    std::string finger=o.point[0]<0?"L.middle":o.point[0]>1?"R.middle":"R.index";
    shadow_contacts.push_back(make_contact("down-"+o.id,finger,1000,1008,o.point,o.id));
  }
  json shadow_plan={{"format","execution-plan/2"},{"contacts",shadow_contacts}};
  auto shadow_boundary=schedule::freeze_extra_boundary(shadow,shadow_plan,true);
  check(shadow_boundary.supported&&shadow_boundary.diagnosticOnly,"An unresolved extra policy remains an explicit frozen diagnostic");
  auto changed=shadow_plan;changed["contacts"][0]["endMs"]=950;changed["contacts"][0]["path"].back()["timeMs"]=950;
  auto changed_report=schedule::check(shadow,changed);
  check(!schedule::preserves_extra_boundary(shadow,shadow_boundary,changed,changed_report),"Unscored extra color acquisition cannot change a frozen boundary");
  auto all_other_gates=shadow_boundary;all_other_gates.dye=json::array();
  for(const auto &e:changed_report.at("timelineAudit").at("dye"))if(e.contains("contact")&&all_other_gates.ids.count(e.at("contact")))all_other_gates.dye.push_back(e);
  check(!all_other_gates.dye.empty()&&all_other_gates.dye!=shadow_boundary.dye,"Protected basic release changes the fixed extra color events between score ticks");
  check(schedule::preserves_extra_boundary(shadow,all_other_gates,changed,changed_report),"Contacts,actual extra hits,policy and geometry alone would admit this color-state regression");
}
static void route_margin_identity_regressions() {
  auto chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,10,.4,.6,s,1,1,0,none,false);"));
  const auto &s=*chart.judgments;
  json c={{"id","margin-a"},{"finger","L.index"},{"startMs",0},{"endMs",10},{"pressSource",nullptr},{"sources",json::array()},
    {"path",{{{"timeMs",0},{"point",{.5,1.}}},{{"timeMs",10},{"point",{.5,1.}}}}}};
  json p={{"format","execution-plan/2"},{"contacts",{c}}};auto report=schedule::check(s,p);
  auto original=schedule::route_structural_signatures(s,p,report,true);
  check(!original.empty(),"Margin identity fixture must retain an actual T003");
  auto renamed=p;renamed["contacts"][0]["id"]="margin-b";auto renamed_report=schedule::check(s,renamed);
  check(schedule::route_structural_signatures(s,p,report,false)!=schedule::route_structural_signatures(s,renamed,renamed_report,false),"Legacy controller identity detects the renamed old risk");
  check(original==schedule::route_structural_signatures(s,renamed,renamed_report,true),"An exact old Source margin witness survives contact renaming");
  auto displaced=renamed;for(auto &k:displaced["contacts"][0]["path"])k["point"][0]=.5001;
  check(original!=schedule::route_structural_signatures(s,displaced,schedule::check(s,displaced),true),"Changed effective geometry cannot reuse the old margin witness");
  auto released=renamed;released["contacts"][0]["endMs"]=9;released["contacts"][0]["path"].back()["timeMs"]=9;
  check(original!=schedule::route_structural_signatures(s,released,schedule::check(s,released),true),"Changed effective presence cannot reuse the old margin witness");
  auto shared_chart=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,0,1,s,1,1,0,none,false);arc(0,1000,0,1,s,1,1,0,none,false);"));
  const auto &shared=*shared_chart.judgments;
  auto prefix=p;auto &pc=prefix["contacts"][0];pc["startMs"]=-100;pc["endMs"]=1000;
  // At the700ms tick this point is inside the Source box but close enough to
  // its left edge to retain an actual T002/T003 spatial-margin witness.
  pc["path"]={{{"timeMs",-100},{"point",{.528,1.}}},{{"timeMs",-40},{"point",{.478,1.}}},{{"timeMs",0},{"point",{.478,1.}}},{{"timeMs",1000},{"point",{.478,1.}}}};
  auto prefix_report=schedule::check(shared,prefix);auto prefix_key=schedule::route_structural_signatures(shared,prefix,prefix_report,true);
  check(!prefix_key.empty(),"Shared-control fixture retains actual insufficient-margin issues");
  auto outside=prefix;outside["contacts"][0]["path"][0]["point"][0]=.578;
  check(prefix_key==schedule::route_structural_signatures(shared,outside,schedule::check(shared,outside),true),"Distant changed prefix does not alter the actual expanded-window witness");
  auto inside=prefix;json inside_knot={{"timeMs",710},{"point",{.4781,1.}}};
  inside["contacts"][0]["path"].insert(inside["contacts"][0]["path"].end()-1,inside_knot);
  check(prefix_key!=schedule::route_structural_signatures(shared,inside,schedule::check(shared,inside),true),"Expanded-window motion cannot reuse an unchanged-hit margin claim");
  auto changed_source=execution::prepare(parse_aff("AudioOffset:0\n-\ntiming(0,150,4);arc(0,1000,0,1.001,s,1,1,0,none,false);arc(0,1000,0,1,s,1,1,0,none,false);"));
  check(prefix_key!=schedule::route_structural_signatures(*changed_source.judgments,prefix,schedule::check(*changed_source.judgments,prefix),true),"Changed Source geometry cannot reuse the old margin witness");
}
static void contact_motion_regressions() {
  auto plan=[](double duration,bool divided=false,bool mirror=false,double shift=0){
    json path=json::array({{{"timeMs",shift},{"point",{mirror?1.:0.,0.}}}});
    if(divided)path.push_back({{"timeMs",shift+duration*.25},{"point",{mirror?.75:.25,0.}}});
    path.push_back({{"timeMs",shift+duration},{"point",{mirror?0.:1.,0.}}});
    return json{{"contacts",{{{"id","motion"},{"finger",mirror?"R.index":"L.index"},{"startMs",shift},{"endMs",shift+duration},{"path",path}}}}};
  };
  auto slow=schedule::measure_contact_motion(plan(1000)).at("allContacts");
  check(std::abs(slow.at("lengthCoordinates").get<double>()-1)<1e-12,"One-coordinate motion length");
  check(std::abs(slow.at("energyCoordinateSquaredPerSecond").get<double>()-1)<1e-12,"One coordinate per second has energy1coordinate squared/second");
  check(std::abs(slow.at("peakSpeedCoordinatesPerSecond").get<double>()-1)<1e-12,"Contact speed has coordinate/second units");
  auto fast=schedule::measure_contact_motion(plan(100)).at("allContacts");
  check(std::abs(fast.at("energyCoordinateSquaredPerSecond").get<double>()-10)<1e-12,"Same route ten times faster has ten times the energy");
  for(auto p:{plan(1000,true),plan(1000,true,true,3000)}){
    auto m=schedule::measure_contact_motion(p).at("allContacts");
    check(std::abs(m.at("energyCoordinateSquaredPerSecond").get<double>()-1)<1e-12,"Collinear subdivision,translation and hand-mirror preserve motion energy");
  }
  auto paused=plan(1500);paused["contacts"][0]["path"][0]["timeMs"]=500;
  json idle_start={{"timeMs",0},{"point",{0.,0.}}};paused["contacts"][0]["path"].insert(paused["contacts"][0]["path"].begin(),idle_start);
  auto pm=schedule::measure_contact_motion(paused).at("allContacts");
  check(std::abs(pm.at("energyCoordinateSquaredPerSecond").get<double>()-1)<1e-12&&pm.at("stationarySeconds")==.5,"A pause is reported separately and does not change moving-route energy");
  auto tiny=plan(1000);tiny["contacts"][0]["path"].back()["point"][0]=1e-9;
  check(schedule::measure_contact_motion(tiny).at("allContacts").at("energyCoordinateSquaredPerSecond").get<double>()>0,"Small positive motion is not erased by a geometric admission epsilon");
  auto duplicate=plan(1000);json same={{"timeMs",0},{"point",{0.,0.}}};duplicate["contacts"][0]["path"].insert(duplicate["contacts"][0]["path"].begin()+1,same);
  check(schedule::measure_contact_motion(duplicate).at("allContacts").at("measurementComplete"),"A zero-distance repeated clock is measurable");
  duplicate["contacts"][0]["path"][1]["point"][0]=.1;
  auto invalid=schedule::measure_contact_motion(duplicate).at("allContacts");
  check(!invalid.at("measurementComplete").get<bool>()&&invalid.at("energyCoordinateSquaredPerSecond").is_null(),"An untimed nonzero jump is not assigned cheap finite energy");
  auto two=plan(1000);auto extra=two.at("contacts")[0];extra["id"]="extra";extra["finger"]="R.middle";two["contacts"].push_back(extra);
  auto breakdown=schedule::measure_contact_motion(two);
  check(breakdown.at("baseIndices").at("energyCoordinateSquaredPerSecond")==1&&breakdown.at("extraFingers").at("energyCoordinateSquaredPerSecond")==1&&breakdown.at("allContacts").at("energyCoordinateSquaredPerSecond")==2,"Necessary/unresolved extra motion remains in a separate raw account");
}
int main() {
  try {
    std::vector<int> fingers{0,2,1,3};
    std::vector<geometry::Point> slow{{0,0},{.1,0},{0,0},{0,0}},fast_other=slow;
    fast_other[2]=fast_other[3]={5,0};
    double independent=mechanics::independent_motion_rate(fingers,slow);
    check(independent>0,"A moving finger against its same-hand anchor has independent demand");
    check(std::abs(mechanics::independent_motion_rate(fingers,fast_other)-independent)<1e-12,"Other-hand common speed cannot inflate independent demand");
    check(mechanics::independent_motion_rate(fingers,{{1,0},{1,0},{-1,0},{-1,0}})==0,"Opposite hand translations have no same-hand independence");
    slow[1]={.2,0};check(mechanics::independent_motion_rate(fingers,slow)>independent,"Same-pair speed raises independent demand");
    check(mechanics::independent_motion_rate({0,2},{{0,0},{1,0}})==0,"Two contacts do not invent extra-finger demand");
    multi_contact_regressions();
    frozen_extra_boundary_regressions();
    route_margin_identity_regressions();
    contact_motion_regressions();
    thumb_identity_regressions();
    auto feasible_tail=schedule::feasible_role_tail_minimum({{100,100},{90,120}},92.7);
    check(feasible_tail&&*feasible_tail==120,"An infeasible cheap-pressure original cannot exclude every W-feasible role candidate");
    check(schedule::feasible_role_tail_minimum({{90,120},{1000,0},{100,100}},92.7)==feasible_tail,"Infeasible additions and order cannot set a feasible tail band");
    check(!schedule::feasible_role_tail_minimum({{100,100}},92.7),"No W-feasible role candidate has no fabricated tail anchor");
    auto chart =
        parse_aff("\xef\xbb\xbf"
                  "AudioOffset:0\r\n-\r\ntiming(0,180,4);timinggroup(noinput){(20,2);};(100,1);"
                  "hold(200,500,3);arc(500,1000,0,1,siso,0,1,0,none,false)[arctap(750)];");
    check(chart["events"].size() == 5, "Event count");
    check(chart["events"][1]["noinput"] == true, "Nested noinput");
    check(chart["events"][4]["taps"][0] == 750, "Sky tap");
    auto a = arc_position(chart["events"][4], 500), b = arc_position(chart["events"][4], 1000);
    check(std::abs(a[0]) < 1e-12 && std::abs(b[0] - 1) < 1e-12, "Arc endpoints");
    rejects([] { parse_aff("AudioOffset:0\n-\ntiming(0,180,4);(10,6);"); });
    rejects([] { parse_aff("AudioOffset:nan\n-\ntiming(0,180,4);"); });
    rejects([] { parse_aff("AudioOffset:0\n-\n(10,1);"); });
    rejects([] { parse_aff("AudioOffset:0\n-\ntiminggroup(noinput){timing(0,180,4);"); });
    auto measured = measure_events(chart);
    check(measured["legalityStatus"] == "not-evaluated", "Must not claim a legal contact plan");
    check(measured["values"].size() == 11, "Measurement duration");
    check(measured["events"].size() == 5, "Events preserved");
    auto negative = measure_events(
        parse_aff("AudioOffset:0\n-\ntiming(-200,180,4);(-150,1);(-50,2);hold(-100,100,3);"));
    check(negative["startMs"] == -200 && negative["values"][0][0] == 1 &&
              negative["values"][1][0] == 1,
          "Negative chart times keep distinct measurement bins");
    auto arc = geometry::make_arc(chart["events"][4]);
    arc.end = arc.time + 99;
    auto short_requests=geometry::requests(arc,100,false);
    check(short_requests.size()==1&&short_requests[0].lo==arc.time,"Short continuation uses the source tick");
    arc.end=arc.time+100;
    auto strict=geometry::requests(arc,100,false);
    check(strict.size()==1&&strict[0].rule=="source-judgment"&&strict[0].hi==arc.end,"Quarter-beat source window at the half-beat boundary");
    auto geometry = geometry::inspect(chart);
    check(geometry["chains"].size() == 1, "Native chain construction");
    check(geometry["contactStateLegality"] == "not-evaluated",
          "Geometric witness cannot prove contact state");
    json refs = json::object(), features = json::object();
    for (auto &axis : axes) {
      refs[axis] = 10;
      features[axis] = 5;
    }
    json low = {{"reference", refs}, {"components", json::array()}, {"parameters", {7., 2.}}};
    low["definition"] =
        json::array({{{"axis", 0}, {"feature", "burst"}, {"start", 0}, {"end", nullptr}}});
    json model = {{"modelVersion", "test"}};
    model["predictor"] = {{"method", "simple-additive"}, {"lowModel", low}};
    auto scored = score_record({{"features", features}}, model);
    double expected = 7 + 2 * std::log1p(5) / std::log1p(10);
    check(std::abs(scored["estimate"].get<double>() - expected) < 1e-12, "Score formula");
    check(std::abs(scored["contributions"]["burst"].get<double>() +
                   scored["scoreOffset"].get<double>() - expected) < 1e-12,
          "Contribution reconciliation");
    auto missing = features;
    missing.erase("aim");
    rejects([&] { score_record({{"features", missing}}, model); });
    // Difficulty metadata and manual reading labels survive repeated imports.
    auto fixture_root = fs::temp_directory_path() /
        ("arcaea-import-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(fixture_root / "corpus/songs/fixture");
    atomic_write(fixture_root / "corpus/songs/fixture/fixture_2.aff",
                 "AudioOffset:0\n-\ntiming(0,180,4);(0,1);(100,2);");
    atomic_write(fixture_root / "corpus/songlist/songlist",
        R"({"songs":[{"id":"fixture","title_localized":{"en":"Fixture"},"side":0,"bg":"base_light","difficulties":[{"ratingClass":2,"rating":9,"side":1,"bg":"base_conflict"}]}]})");
    atomic_write(fixture_root / "catalog.json",
        R"([{"song_id":"fixture","difficulty":"future","constant":9.0}])");
    {
      Store library(":memory:");
      library.import_library(fixture_root / "corpus", fixture_root / "catalog.json");
      auto item = library.chart("fixture:future").at("metadata");
      check(item.at("visualContext").at("readingClass") == "dark", "Difficulty background wins");
      item["visualContext"] = {{"readingClass", "light"}, {"source", "manual"}};
      library.put_chart(item);
      library.import_library(fixture_root / "corpus", fixture_root / "catalog.json");
      check(library.charts()[0].at("visualContext").at("readingClass") == "light",
            "Reimport must preserve manual background");
    }
    fs::remove_all(fixture_root);
    Store db(":memory:");
    std::promise<void> entered, release;
    auto entered_future = entered.get_future(), release_future = release.get_future();
    std::thread writer([&] {
      db.transaction([&] {
        db.execute("INSERT INTO settings VALUES('transaction-owner','committed')");
        entered.set_value();
        release_future.wait();
      });
    });
    entered_future.wait();
    auto concurrent = std::async(std::launch::async, [&] {
      db.execute("INSERT INTO settings VALUES('transaction-other','committed')");
    });
    bool isolated =
        concurrent.wait_for(std::chrono::milliseconds(20)) == std::future_status::timeout;
    release.set_value();
    writer.join();
    concurrent.get();
    check(isolated, "Transaction must exclude other connection users until commit");
    rejects([&] {
      db.transaction([&] {
        db.execute("INSERT INTO settings VALUES('rolled-back','never-visible')");
        throw std::runtime_error("rollback fixture");
      });
    });
    check(db.query("SELECT * FROM settings WHERE key='rolled-back'").empty(),
          "Transaction rollback");

    auto job = db.create_job("extract", {});
    check(job["status"] == "queued", "Job creation");
    db.update_job(job["id"], "completed", {{"done", 1}});
    check(db.job(job["id"])["progress"]["done"] == 1, "Job completion");
    db.save_draft("client", {{"revision", 2}, {"text", "new"}});
    db.save_draft("client", {{"revision", 1}, {"text", "old"}});
    check(db.get_draft("client")["text"] == "new", "Stale draft cannot overwrite");
    db.execute("INSERT INTO annotation_tasks VALUES(?,?,?,?,0)",
               {"task", "burst", "aspects/1", "{}"});
    db.annotate({{"taskId", "task"}, {"definitionVersion", "aspects/1"}, {"answer", "left"}});
    db.annotate({{"taskId", "task"}, {"definitionVersion", "aspects/1"}, {"answer", "tie"}});
    check(db.annotations().size() == 1 && db.annotations()[0]["revision"] == 2,
          "Annotation history");
    rejects([&] {
      db.annotate({{"taskId", "task"}, {"definitionVersion", "wrong"}, {"answer", "left"}});
    });
    std::cout << "native core: passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
