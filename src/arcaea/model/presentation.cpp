
#include "arcaea/model/predictor.hpp"
#include "arcaea/model/score.hpp"
#include "arcaea/aff/view.hpp"
#include <algorithm>
#include <cmath>
namespace arcaea::risk {
json present(const json &record,const json &bundle) {
  auto raw=score(record,bundle,true);
  raw["baseEstimate"]=raw.at("estimate");raw["backgroundAdjustment"]=0;raw["readingFactor"]=1;
  raw["visualContext"]=visual::resolve(record.value("visualContext",json::object()));
  raw["effectiveFeatures"]=raw["baseFeatures"]=raw.at("features");
  raw["environmentEvidence"]="Recognition lead and arrival prediction under the frozen display policy";
    const auto &features=raw.at("features");const auto &display=bundle.at("display");
    auto radar_profile=[&](const json &values,const json &units,const json &distributions) {
      json scores=json::object(),grades=json::object(),percentiles=json::object(),clipped=json::array();
      for(const auto &axis:axes) {
        double value=values.at(axis),unit=units.at(axis),score=10*value/unit;
        scores[axis]=std::clamp(score,0.,10.);if(score>10)clipped.push_back(axis);
        int positive=0,below=0,equal=0;
        for(const auto &v:distributions.at(axis))if(v.get<double>()>0){++positive;if(v.get<double>()<value)++below;else if(v.get<double>()==value)++equal;}
        double p=positive&&value>0?100.*(below+equal*.5)/positive:0;
        percentiles[axis]=positive?json(p):json(nullptr);
        std::string grade=p>=95?"S":p>=80?"A":p>=60?"B":p>=40?"C":p>=20?"D":"F";
        grades[axis]={{"grade",positive?json(grade):json(nullptr)},{"percentile",positive?json(p):json(nullptr)}};
      }
      return json{{"method","frozen-linear-units/1"},{"scores",scores},{"raw",values},{"referenceMax",units},
        {"grades",grades},{"percentiles",percentiles},{"clipped",clipped},{"range",{0,10}},
        {"referenceCount",display.at("sampleCount")},{"referenceGeneratedAt",nullptr}};
    };
    auto intensity=radar_profile(features,bundle.at("demandReferences"),display.at("distributions"));
    auto burden=radar_profile(raw.at("burden"),display.at("burdenReferences"),display.at("burdenDistributions"));
    auto equivalents=radar_profile(raw.at("singleAxisEquivalent"),display.at("equivalentReferences"),display.at("equivalentDistributions"));
    json flags=json::array();
    if(record.contains("diagnostics")) {
      auto unresolved=record.at("diagnostics").at("execution").at("unresolved").size();
      if(unresolved)flags.push_back({{"code","unresolved-hand-order"},{"count",unresolved}});
    }
    bool extrapolated=false;
    if(bundle.contains("range")) {
      for(const auto &axis:axes) {
        double maximum=bundle.at("range").at("features").at(axis).at("max");
        if(features.at(axis).get<double>()>maximum*(1+1e-9)) {
          extrapolated=true;flags.push_back({{"code","beyond-training-range"},{"axis",axis},
                                            {"value",features.at(axis)},{"trainingMax",maximum}});
        }
      }
      extrapolated=extrapolated||raw.at("estimate").get<double>()>bundle.at("range").at("score").at("max").get<double>()+1e-9;
    }
    json out=raw;
    out.update({{"format","arcaea-analyzer-score/1"},{"featureVersion",bundle.at("featureVersion")},
      {"appliedFeatureVersion",risk::facts_version},{"profile",intensity},
      {"riskProfile",{{"intensity",intensity},{"burden",burden},{"equivalent",equivalents}}},
      {"componentLoads",features},{"highFeatures",features},
      {"highEvidence",record.value("evidence",json::object())},{"coverage",record.value("coverage",1.)},
      {"sensitivity",scoring::sensitivity(record,bundle)},{"interval",nullptr},{"extrapolated",extrapolated},
      {"status",flags.empty()?"ok":"review"},{"flags",flags},
      {"calculation",{{"directLayer",{{"method","calibrated-risk"},{"estimate",raw.at("estimate")},
        {"baseEstimate",raw.at("estimate")},{"demandIndex",scoring::demand_index(features,bundle)},
        {"intercept",0},{"contributions",raw.at("contributions")},{"segments",raw.at("segments")},
        {"z",raw.at("z")},{"raw",raw.at("estimate")},{"scaleAdjustment",0},{"bonus",0}}},
        {"specializationBonus",0},{"estimate",raw.at("estimate")}}},
      {"reliability",{{"flags",flags}}}});
    if(record.value("evidenceTimeBase",std::string())=="aff") {
      for(auto &spot:out["hotspots"])for(auto key:{"start","end"})spot[key]=spot[key].get<double>()+record.value("timeOriginMs",0.);
      for(auto &point:out["riskSeries"])point["time"]=point["time"].get<double>()+record.value("timeOriginMs",0.);
    }
    return out;
}
}
