
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
// Packed rows have one hand each; exposure already includes orientation averaging.
// This evaluator fits total conversion only. Formula parameters never enter here.
extern "C" int arcaea_risk_forward(const double *q,const double *log_q,const double *base,
    const double *history,const double *exposure,const double *control,const int64_t *offsets,
    int64_t charts,int exposure_mean,const double *parameters,double *output,double *jacobian) {
  if(charts<0||exposure_mean<0||exposure_mean>1048575)return 1;
  unsigned finite_mask=unsigned(exposure_mean)>>12;
  bool mean=exposure_mean&1,local_load=exposure_mean&2,shared_density=exposure_mean&4,separate=exposure_mean&8;
  bool linear_cognitive=exposure_mean&16;
  bool per_axis=exposure_mean&32,spline=exposure_mean&512,independent_density=exposure_mean&2048;int dimension=(spline?34:per_axis?20:14)+int(independent_density);
  bool hinge=exposure_mean&64,shifted=exposure_mean&128,tail=exposure_mean&256,presence=exposure_mean&1024;
  if(per_axis&&linear_cognitive)return 1;
  if(independent_density&&(!per_axis||shared_density||spline||hinge||shifted||tail))return 1;
  if(presence&&(!per_axis||hinge||shifted||tail||spline))return 1;
  if(finite_mask&&(!per_axis||hinge||shifted||tail||spline||presence||(finite_mask&2)))return 1;
  if(int(hinge)+int(shifted)+int(tail)+int(spline)>1||((hinge||shifted||tail||spline)&&(!per_axis||shared_density)))return 1;
  auto curvature_index=[&](int k){return per_axis&&k>=2?12+k:13;};
  for(int k=0;k<dimension;++k)if(!std::isfinite(parameters[k]))return 2;
  for(int k=13;k<dimension;++k)if(parameters[k]<=0)return 3;
  for(int k=0;k<8;++k)if(parameters[k]<0)return 3;
  double compound=parameters[8],p=parameters[9],a=parameters[10],b=parameters[11],curvature=parameters[13];
  if(compound<0||p<=0||a<=0||b<=0||parameters[12]<=0||parameters[1]<0||(!local_load&&parameters[1]>1)||curvature<=0)return 3;
  std::array<double,8> shape_denominator{},shape_anchor_log_derivative{};
  if(shifted||finite_mask)for(int k=0;k<8;++k)if(shifted||(finite_mask&(1u<<k))) {
    double response=parameters[curvature_index(k)];
    shape_denominator[k]=std::expm1(response*std::log(2.));
    shape_anchor_log_derivative[k]=std::log(2.)/(-std::expm1(-response*std::log(2.)));
  }
  constexpr std::array<bool,8> physical{true,false,true,true,false,true,true,false};
  for(int64_t c=0;c<charts;++c) {
    double fresh=0,loaded=0,control_fresh=0,control_loaded=0,mass=0,control_mass=0;std::array<double,34> df{},dl{};
    for(int64_t i=offsets[c];i<offsets[c+1];++i) {
      if(exposure[i]==0)continue;
      mass+=exposure[i]+(parameters[12]-1)*control[i];control_mass+=control[i];
      std::array<double,8> powered{},shape_log_derivative{};
      double density_exponent=independent_density?parameters[20]:curvature;
      double base_value=(shared_density||independent_density)?std::pow(base[i],density_exponent):base[i];
      double base_log_derivative=(shared_density||independent_density)&&base[i]>0?base_value*std::log(base[i]):0;
      for(int k=0;k<8;++k)if(q[8*i+k]>0) {
        double response=parameters[curvature_index(k)];
        if(presence&&k==6) {
          powered[k]=(1+response*q[8*i+k])/(1+response);
          shape_log_derivative[k]=q[8*i+k]/(1+response*q[8*i+k])-1/(1+response);
        } else if(spline) {
          int offset=13+3*(k==0?0:k-1);double z=q[8*i+k],s0=parameters[offset],s2=parameters[offset+1],s3=parameters[offset+2];
          powered[k]=(s0*std::min(z,.05)+std::clamp(z-.05,0.,.95)+s2*std::clamp(z-1.,0.,1.)+s3*std::max(z-2.,0.))/(.05*s0+.95);
        } else if(hinge||(tail&&q[8*i+k]>1)) {
          powered[k]=std::min(q[8*i+k],1.)+response*std::max(q[8*i+k]-1.,0.);
          shape_log_derivative[k]=std::max(q[8*i+k]-1.,0.)/powered[k];
        } else if(shifted||(finite_mask&(1u<<k))) {
          powered[k]=std::expm1(response*log_q[8*i+k])/shape_denominator[k];
          shape_log_derivative[k]=log_q[8*i+k]/(-std::expm1(-response*log_q[8*i+k]))-shape_anchor_log_derivative[k];
        } else {
          powered[k]=response==1||(linear_cognitive&&(k==4||k==7))?q[8*i+k]:std::exp(response*log_q[8*i+k]);
          shape_log_derivative[k]=log_q[8*i+k];
        }
      }
      auto add_shape_derivative=[&](auto &derivative,int k,double factor) {
        if(!spline){derivative[curvature_index(k)]+=factor*shape_log_derivative[k];return;}
        if(k==1||powered[k]<=0)return;
        int offset=13+3*(k==0?0:k-1);double z=q[8*i+k],denominator=.05*parameters[offset]+.95,numerator=powered[k]*denominator;
        derivative[offset]+=factor*(std::min(z,.05)/numerator-.05/denominator);
        derivative[offset+1]+=factor*std::clamp(z-1.,0.,1.)/numerator;
        derivative[offset+2]+=factor*std::max(z-2.,0.)/numerator;
      };
      for(int mode=0;mode<2;++mode) {
        double multiplier=mode?1+(local_load?parameters[1]:1)*history[i]:1,maximum=0,sum=0;
        std::array<double,8> terms{},units{};int winner=0;
        for(int k=0;k<8;++k) {
          units[k]=powered[k]*(mode&&physical[k]?multiplier:1);
          terms[k]=parameters[k]*units[k];sum+=terms[k];
          if(terms[k]>maximum){maximum=terms[k];winner=k;}
        }
        if(separate) {
          auto &derivative=mode?dl:df;
          double effective=exposure[i]+(parameters[12]-1)*control[i];
          double base_term=base_value*multiplier,local_risk=0,dp=0,dcurve=0,dh=0;
          if(base_term>0) {
            double part=std::pow(base_term,p);local_risk+=part;dp+=part*std::log(base_term);
            if(base[i]>0&&(shared_density||independent_density))dcurve+=p*part*std::log(base[i]);
            if(mode&&local_load)dh+=p*part/multiplier*history[i];
          }
          for(int k=0;k<8;++k)if(terms[k]>0) {
            double part=std::pow(terms[k],p);local_risk+=part;dp+=part*std::log(terms[k]);
            derivative[k]+=effective*p*part/parameters[k];
            if(!(linear_cognitive&&(k==4||k==7)))add_shape_derivative(derivative,k,effective*p*part);
            if(mode&&local_load&&physical[k])dh+=p*part/multiplier*history[i];
          }
          derivative[9]+=effective*dp;derivative[independent_density?20:13]+=effective*dcurve;
          if(mode&&local_load)derivative[1]+=effective*dh;
          if(mode){loaded+=effective*local_risk;control_loaded+=control[i]*local_risk;}
          else{fresh+=effective*local_risk;control_fresh+=control[i]*local_risk;}
          continue;
        }
        double local=base_value*multiplier+maximum+compound*(sum-maximum);
        if(local<=0)continue;
        double local_risk=std::pow(local,p),effective=exposure[i]+(parameters[12]-1)*control[i];
        double risk=effective*local_risk,slope=p*risk/local;
        auto &derivative=mode?dl:df;
        if(mode){loaded+=risk;control_loaded+=control[i]*local_risk;}
        else{fresh+=risk;control_fresh+=control[i]*local_risk;}
        for(int k=0;k<8;++k)
          derivative[k]+=slope*units[k]*(compound+(k==winner?1-compound:0));
        if(mode&&local_load) {
          double challenge=base_value;
          for(int k=0;k<8;++k)if(physical[k])challenge+=parameters[k]*powered[k]*(compound+(k==winner?1-compound:0));
          derivative[1]+=slope*history[i]*challenge;
        }
        derivative[8]+=slope*(sum-maximum);
        derivative[9]+=risk*std::log(local);
        derivative[independent_density?20:13]+=slope*multiplier*base_log_derivative;
        for(int k=0;k<8;++k)if(q[8*i+k]>0&&!(linear_cognitive&&(k==4||k==7)))
          add_shape_derivative(derivative,k,slope*terms[k]*(compound+(k==winner?1-compound:0)));
      }
    }
    if(mean&&mass>0) {
      fresh/=mass;loaded/=mass;
      for(int k=0;k<dimension;++k){df[k]/=mass;dl[k]/=mass;}
      control_fresh=(control_fresh-fresh*control_mass)/mass;
      control_loaded=(control_loaded-loaded*control_mass)/mass;
    }
    double extra=std::max(0.,loaded-fresh),risk=local_load?loaded:fresh+parameters[1]*extra;
    double log=std::log1p(risk/b),slope=a/(b+risk);
    output[c]=a*log;
    for(int k=0;k<10;++k)
      jacobian[c*dimension+k]=slope*(local_load?dl[k]:(1-parameters[1])*df[k]+parameters[1]*dl[k]+(k==1?extra:0));
    jacobian[c*dimension+10]=log;
    jacobian[c*dimension+11]=risk>0?-a/b*(risk/(b+risk)):0;
    jacobian[c*dimension+12]=slope*(local_load?control_loaded:control_fresh+parameters[1]*(control_loaded-control_fresh));
    for(int k=13;k<dimension;++k)jacobian[c*dimension+k]=slope*(local_load?dl[k]:(1-parameters[1])*df[k]+parameters[1]*dl[k]);
    if(!std::isfinite(output[c]))return 4;
  }
  return 0;
}
