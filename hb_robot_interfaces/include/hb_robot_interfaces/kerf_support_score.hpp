#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <limits>
#include <exception>

namespace hb_robot::recovery {
// Resolved regions and the measured canned-entry join travel in existing policy
// metadata. Producer, bag replay and BT use identical bounds; no IDL change.
inline std::string kerfBasePolicy(const std::string& p) {return p.substr(0,p.find(';'));}
inline double kerfPolicyNumber(const std::string& value) {
  if(value.empty() || value.find_first_not_of("0123456789.eE+-")!=std::string::npos)
    return std::numeric_limits<double>::quiet_NaN();
  try {std::size_t used=0;const double x=std::stod(value,&used);
    if(used==value.size() && std::isfinite(x)) return x;
  } catch(const std::exception&) {}
  return std::numeric_limits<double>::quiet_NaN();
}
struct KerfReentryJoin {bool present=false,valid=true;double s0=0.,s1=0.;};
inline KerfReentryJoin kerfReentryJoin(const std::string& p) {
  KerfReentryJoin j;const auto pos=p.find(';');if(pos==std::string::npos) return j;
  j.present=true;j.valid=false;const std::string prefix=";reentry_join_v1:";
  if(p.compare(pos,prefix.size(),prefix)!=0)return j;
  const auto values=p.substr(pos+prefix.size());const auto sep=values.find(':');
  if(sep==std::string::npos)return j;
  j.s0=kerfPolicyNumber(values.substr(0,sep));j.s1=kerfPolicyNumber(values.substr(sep+1));
  j.valid=std::isfinite(j.s0)&&std::isfinite(j.s1)&&0.<j.s0&&j.s0<j.s1&&j.s1<.5;
  return j;
}
inline bool kerfGapLedPolicy(const std::string& p) {
  return kerfBasePolicy(p).rfind("gap_led_fraction_v1:",0)==0;
}
inline bool kerfQualifiedGap(double g,double gc) {
  return std::isfinite(g)&&std::isfinite(gc)&&g>=1.-1e-9&&gc>=1.-1e-9;
}
inline bool kerfMeasuredNoGap(double g,double gc) {
  return std::isfinite(g)&&std::isfinite(gc)&&g<=1e-9&&gc>=1.-1e-9;
}
inline bool kerfExtremityPolicy(const std::string& p) {
  const auto base=kerfBasePolicy(p);
  return base=="extremity_10_80_10" || base.rfind("extremity_fraction_v1:",0)==0 || kerfGapLedPolicy(p);
}
inline double kerfEdgeFraction(const std::string& p) {
  const auto base=kerfBasePolicy(p);
  if(base=="extremity_10_80_10")return .1;
  const std::string prefix=kerfGapLedPolicy(p)?"gap_led_fraction_v1:":"extremity_fraction_v1:";
  if(base.rfind(prefix,0)!=0)return 0.;
  const double f=kerfPolicyNumber(base.substr(prefix.size()));
  return std::isfinite(f)&&f>=0.&&f<.5?f:std::numeric_limits<double>::quiet_NaN();
}
inline bool kerfExtremityInterval(double s0,double s1,double f=.1) {
  return std::isfinite(f)&&f>0.&&std::isfinite(s0)&&std::isfinite(s1)&&
      s0>=0.&&s0<s1&&s1<=1.&&(s1<=f+1e-10||s0>=1.-f-1e-10);
}
inline bool validKerfSupportInterval(const std::string& policy,double s0,double s1) {
  const double f=kerfEdgeFraction(policy);const auto j=kerfReentryJoin(policy);
  const auto crosses=[&](double x){return s0<x-1e-10&&s1>x+1e-10;};
  return j.valid && (!j.present || (!crosses(j.s0)&&!crosses(j.s1))) &&
      (!kerfExtremityPolicy(policy)||(std::isfinite(f)&&!crosses(f)&&!crosses(1.-f)));
}
inline double kerfGapWeight(const std::string& policy,double weight,double s0,double s1) {
  return kerfExtremityPolicy(policy)&&kerfExtremityInterval(s0,s1,kerfEdgeFraction(policy))?.8:weight;
}
inline bool validKerfSupportPolicy(const std::string& policy,double weight) {
  const auto base=kerfBasePolicy(policy);const auto j=kerfReentryJoin(policy);
  if(!j.valid || (kerfGapLedPolicy(policy)&&j.present))return false;
  if(base.empty()||base=="minimum")return !j.present;
  return (base=="gap_weighted"||(kerfExtremityPolicy(policy)&&std::isfinite(kerfEdgeFraction(policy))))&&
      std::isfinite(weight)&&weight>=.5&&weight<=1.;
}
struct KerfSupportBounds {double lower=0.,upper=1.;};
inline KerfSupportBounds kerfSupportBounds(const std::string& policy,double weight,
    double p,double pc,double g,double gc,double s0=0.,double s1=1.) {
  p=std::isfinite(p)?p:0.;g=std::isfinite(g)?g:0.;
  const auto j=kerfReentryJoin(policy);
  if(j.present&&j.valid&&s0>=j.s0-1e-10&&s1<=j.s1+1e-10&&pc<1.-1e-8&&g>=1.-1e-9&&gc>=1.-1e-9)
    return {g,g}; // Explicit gap-authoritative join; no fabricated P.
  if(kerfBasePolicy(policy)=="gap_weighted"||kerfExtremityPolicy(policy)) {
    weight=kerfGapWeight(policy,weight,s0,s1);const double lower=weight*g+(1.-weight)*p;
    return {lower,std::min(1.,lower+weight*(1.-gc)+(1.-weight)*(1.-pc))};
  }
  return {std::min(p,g),std::min(p+1.-pc,g+1.-gc)};
}
}
