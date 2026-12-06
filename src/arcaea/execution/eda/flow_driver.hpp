#pragma once
#include "arcaea/execution/eda/global_pnr.hpp"
namespace arcaea::schedule::eda {
json run_eda_flow(const judgment::Source &,const json &settings);
void sanitize_layout_scope(const judgment::Source &,json &,const Necessity &);
json first_unmet_layout_certificate(const Necessity &,const json &);
std::size_t layout_constraint_errors(const json &);
json remove_unused_auxiliary(const judgment::Source &,const json &,std::size_t maximum=32);
json complete_missing_continuous(const judgment::Source &,const json &,std::size_t maximum=32);
}
