#include "cloop_consensus_shadow.hpp"

#include "cloop_visual_pnp.hpp"
#include <algorithm>
#include <cstdlib>
#include <map>
#include <numeric>

namespace cloop_consensus_shadow
{
namespace
{
uint64_t ns() { return acq::ns(); }

CAM camera(const Model & m, std::array<double, 5> & distortion)
{
  const auto & c = m.calibration;
  distortion = {c[5], c[6], 0., 0., 0.};
  return {distortion.data(), {c[2], c[3]}, {c[0], c[1]}, c[4]};
}

bool valid(const Model & m) { return m.tracks.size() >= 4 && std::isfinite(m.scale) && m.scale > 0; }

Pose shifted(Pose value, const Vec & dx)
{
  value.C += dx;
  return value;
}

double med(std::vector<double> v) { return geo::distribution(std::move(v)).median; }

double finite_or(double value, double fallback)
{
  return std::isfinite(value) ? value : fallback;
}

auto quality(const Model & a)
{
  return std::make_tuple(-a.rank, -a.fraction, finite_or(a.condition, INFINITY),
    finite_or(a.rp, INFINITY), a.id);
}

std::size_t intersect(const std::set<uint64_t> & a, const std::set<uint64_t> & b)
{
  return std::count_if(a.begin(), a.end(), [&](auto id) { return b.count(id); });
}

std::array<double, 5> significance(const Model & model, const Vec & dx)
{
  std::array<double, 5> k{};
  auto cam = camera(model,k);
  const auto g = geo::evaluate(model.fixed, {model.current, model.fitted, shifted(model.current, dx)},
    cam, model.width, model.height);
  return {g.shift.median, g.g_mean, g.residuals[0].median, g.residuals[1].median, g.residuals[2].median};
}

Model native(const Fit & f)
{
  Model m;
  m.id=f.id; m.closing=f.closing_pose->id; m.historical=f.historical; m.reference=f.reference;
  m.current={f.closing_pose->rotation,f.closing_pose->centre};
  m.fitted={f.fitted_rotation,f.fitted_centre};
  m.calibration=f.calibration;
  m.width=f.image_width; m.height=f.image_height;
  m.rank=f.rank.value_or(0);
  m.condition=f.condition.value_or(geo::missing);
  m.rp=f.rp.value_or(geo::missing);
  m.fraction=f.total_input ? static_cast<double>(f.scored_count)/f.total_input : 0.;
  for (const auto & x : f.input) { m.input_ids.insert(x.landmark); }
  for (auto i : f.scored_offsets) {
    const auto & x=f.input.at(i);
    m.fixed.push_back({LandmarkId{x.landmark},x.raw,x.xyz_at_verification});
  }
  return m;
}

Model refresh(const Fit & f, const Common & packet, Cost & cost, bool always)
{
  const auto begin=ns();
  Model m=native(f);
  const auto close=std::find_if(packet.frames.begin(),packet.frames.end(),
    [&](const auto & p) { return p.id==m.closing; });
  const auto has_frame=[&](auto id) {
      return std::any_of(packet.frames.begin(),packet.frames.end(),[&](const auto & p) {return p.id==id;});
    };
  if (close==packet.frames.end() || !has_frame(m.historical) || !has_frame(m.reference) ||
    f.total_input!=f.input.size() || !f.closing_pose->local_valid)
  {
    m.fixed.clear();
    m.refresh="missing_frame_input_or_local_provenance";
    cost.fresh+=ns()-begin;
    return m;
  }
  bool same=arma::approx_equal(m.current.C,close->centre,"absdiff",0.) &&
    arma::approx_equal(m.current.R,close->rotation,"absdiff",0.);
  m.current={close->rotation,close->centre};
  std::vector<cv::Point3f> xyz;
  std::vector<cv::Point2f> pixels;
  std::vector<geo::Pair> fixed;
  std::set<int> offsets(f.scored_offsets.begin(),f.scored_offsets.end());
  for (std::size_t i=0;i<f.input.size();++i) {
    const auto & input=f.input[i];
    const auto found=std::lower_bound(packet.landmarks.begin(),packet.landmarks.end(),input.landmark,
      [](const auto & l, auto id) {return l.id<id;});
    if (found==packet.landmarks.end() || found->id!=input.landmark || !found->xyz ||
      std::find(found->owners.begin(),found->owners.end(),m.historical)==found->owners.end())
    {
      same=false;
      continue;
    }
    const auto & point=*found->xyz;
    same &= arma::approx_equal(point,input.xyz_at_verification,"absdiff",0.);
    xyz.emplace_back(point[0],point[1],point[2]);
    pixels.push_back(input.solver_uv);
    if (offsets.count(i)) {
      fixed.push_back({LandmarkId{input.landmark},input.raw,point});
      m.owners[input.landmark]=found->owners;
    }
  }
  m.fixed=std::move(fixed);
  cost.fresh+=ns()-begin;
  if (!same || always) {
    const auto solve_start=ns();
    std::array<double,5> d{};
    const auto cam=camera(m,d);
    // Retain the existing seeded native PnP semantics without consuming the
    // thread's operational RNG sequence.
    struct RestoreRng {
      uint64_t state{cv::theRNG().state};
      ~RestoreRng() { cv::theRNG().state=state; }
    } restore;
    cv::setRNGSeed(321);
    const auto fitted=globalslam::cloop_visual_pnp::solve_and_accept(xyz,pixels,m.current.R,
      m.current.C,cam,f.radius_m,f.xy_gate_m,f.mean_px_limit);
    cost.pnp+=ns()-solve_start;
    ++cost.refits;
    if (!fitted.accepted || fitted.n_inliers<4) {
      m.fixed.clear();
      m.refresh="refresh_rejected";
      return m;
    }
    m.fitted={fitted.R_cv,fitted.C_nav};
    m.fraction=static_cast<double>(fitted.n_inliers)/xyz.size();
    m.refresh=xyz.size()==f.input.size() ? "refreshed" : "refreshed_survivors";
  } else {
    m.refresh="exact_native_reuse";
  }
  const auto description=ns();
  describe(m);
  // A2c ranks by refreshed support fraction and the original native fit diagnostics.
  m.rank=f.rank.value_or(0);
  m.condition=f.condition.value_or(geo::missing);
  m.rp=f.rp.value_or(geo::missing);
  cost.fresh+=ns()-description;
  if (!valid(m)) { m.refresh="invalid_support_or_depth"; }
  return m;
}

}  // namespace

Model refresh_fit(const Fit & fit, const Common & packet, Cost & cost, bool always)
{
  return refresh(fit, packet, cost, always);
}

namespace
{
void context_fields(geo::Object & r, const Context & c)
{
  r.put("lifetime",c.lifetime); r.put("generation",c.generation);
  r.put("correction_epoch",c.correction_epoch); r.put("map_sequence",c.sequence);
}
}  // namespace

Vec Model::innovation() const
{
  Vec d=fitted.C-current.C;
  d[2]=0.;
  return d;
}

void describe(Model & m)
{
  std::vector<double> depth;
  m.tracks.clear();
  double sq=0.;
  cv::Point2d centre{};
  for (const auto & p:m.fixed) {
    m.tracks.insert(p.id.value);
    const Vec v=m.current.R*(p.xyz-m.current.C);
    if (v.is_finite() && v[2]>geo::minimum_depth) { depth.push_back(v[2]); }
    centre+=p.image; sq+=p.image.dot(p.image);
  }
  m.depth=med(std::move(depth));
  m.scale=std::isfinite(m.depth) && m.depth>geo::minimum_depth ?
    (m.calibration[0]+m.calibration[1])/(2.*m.depth) : geo::missing;
  if (!m.fixed.empty()) {
    centre*=1./m.fixed.size();
    m.spread_px=std::sqrt(std::max(0.,sq/m.fixed.size()-centre.dot(centre)));
  }
  std::array<double,5> d{};
  const auto c=geo::condition(m.fixed,m.fitted,camera(m,d));
  m.rank=c.rank; m.condition=c.condition;
  m.rp=significance(m,m.innovation())[3];
}

double agreement(const Model & a, const Model & b)
{
  if (!valid(a) || !valid(b)) { return geo::missing; }
  return arma::norm(a.innovation()-b.innovation())*std::max(a.scale,b.scale);
}

RelativeMetrics relative_metrics(const Model & a, const Model & b, const AgreementConfig & config)
{
  RelativeMetrics out;
  if (!valid(a) || !valid(b)) { return out; }
  const Vec da=a.innovation(), db=b.innovation();
  if (!da.is_finite() || !db.is_finite()) { return out; }
  out.mag_a=arma::norm(da); out.mag_b=arma::norm(db);
  const bool neg_a=out.mag_a<epsilon_mag, neg_b=out.mag_b<epsilon_mag;
  out.near_zero=neg_a && neg_b ? "both_negligible" : neg_a || neg_b ? "mixed" : "both_meaningful";
  const double e_abs=arma::norm(da-db);
  const double denom=std::max(out.mag_a,out.mag_b);
  // Numerical protection only; does not authorize agreement for negligible corrections.
  out.d_rel=denom>0. ? e_abs/denom : (e_abs==0. ? 0. : geo::missing);
  if (!neg_a && !neg_b && denom>0.) {
    const double cos=std::clamp(arma::dot(da,db)/(out.mag_a*out.mag_b),-1.,1.);
    out.theta_deg=std::acos(cos)*180./std::acos(-1.);
    out.r_ratio=std::min(out.mag_a,out.mag_b)/denom;
    // Principal pairwise agreement depends on selectable policy (A5d).
    if (config.mode==AgreementMode::DirectionMedian) {
      out.agrees=std::isfinite(out.theta_deg) && out.theta_deg<=config.theta_max_deg;
    } else {
      out.agrees=std::isfinite(out.d_rel) && out.d_rel<=config.tau_rel;
    }
    // C2 diagnostic remains the fixed legacy direction+ratio reference.
    out.agrees_direction_magnitude=
      std::isfinite(out.theta_deg) && out.theta_deg<=tau_angle_deg &&
      std::isfinite(out.r_ratio) && out.r_ratio>=tau_ratio;
  }
  return out;
}

bool magnitude_consistent(
  const std::vector<Model> & models, const std::vector<unsigned> & members,
  double magnitude_factor, double * median_out)
{
  if (members.empty() || !(magnitude_factor>=1.)) { return false; }
  std::vector<double> mags;
  mags.reserve(members.size());
  for (auto i:members) {
    if (i>=models.size()) { return false; }
    const double m=arma::norm(models[i].innovation());
    if (!(m>=epsilon_mag) || !std::isfinite(m)) { return false; }
    mags.push_back(m);
  }
  std::sort(mags.begin(),mags.end());
  const std::size_t n=mags.size();
  // Match Python statistics.median: average of two central values for even n.
  const double med=n%2 ? mags[n/2] : 0.5*(mags[n/2-1]+mags[n/2]);
  if (median_out) { *median_out=med; }
  if (!(med>=epsilon_mag)) { return false; }
  for (double m:mags) {
    const double r=m/med;
    if (!(r>=1./magnitude_factor && r<=magnitude_factor)) { return false; }
  }
  return true;
}

Link relationship(const Model & a, const Model & b, const Common & packet)
{
  Link l;
  if (!valid(a) || !valid(b)) { return l; }
  l.shared=intersect(a.tracks,b.tracks);
  const auto seen=[](const auto & m, auto history) {
      return std::count_if(m.owners.begin(),m.owners.end(),[&](const auto & track) {
        return std::find(track.second.begin(),track.second.end(),history)!=track.second.end();
      });
    };
  l.owned_a=seen(a,b.historical);
  l.owned_b=seen(b,a.historical);
  for (const auto & [i,j,w] : packet.visibility) {
    if ((i==a.historical && j==b.historical) || (i==b.historical && j==a.historical)) { l.weight=w; }
  }
  if (a.historical==b.historical) { l.reason="exact_endpoint"; }
  else if (l.weight>0 && (l.shared>=4 || std::min(l.owned_a,l.owned_b)>=2)) {
    l.reason="direct_visibility_and_tracks";
  } else if (l.shared>=4 && 10*l.shared>=std::min(a.tracks.size(),b.tracks.size())) {
    l.reason="substantial_verified_tracks";
  } else {
    l.reason=std::isfinite(l.weight) ? "incompatible_or_unproven" : "visibility_unavailable";
    return l;
  }
  l.compatible=true;
  return l;
}

Transfer transfer(const Model & target, const Vec & delta, const std::set<uint64_t> * exclude)
{
  Transfer out;
  std::vector<double> r0,r1;
  std::array<double,5> d{};
  const auto cam=camera(target,d);
  geo::ProjectionCounts a,b;
  double j0=0.,j1=0.;
  for (const auto & p:target.fixed) {
    if (exclude && exclude->count(p.id.value)) {continue;}
    ++out.count;
    const auto uv=Undistort_a_point(p.image,cam,1);
    const auto p0=geo::predict(target.current.R*(p.xyz-target.current.C),cam,target.width,target.height,a);
    const auto p1=geo::predict(target.current.R*(p.xyz-target.current.C-delta),cam,target.width,target.height,b);
    if (!p0 || !p1 || !std::isfinite(uv.x) || !std::isfinite(uv.y)) { continue; }
    r0.push_back(cv::norm(uv-*p0));
    r1.push_back(cv::norm(uv-*p1));
    j0+=geo::huber(r0.back()); j1+=geo::huber(r1.back());
  }
  out.invalid_before=out.count-a.valid;
  out.invalid_after=out.count-b.valid;
  out.bad_depth_after=b.bad_depth;
  if (out.count && r0.size()==out.count) {
    out.j0=j0/out.count; out.j1=j1/out.count; out.gain=(j0-j1)/out.count;
    out.rg=med(std::move(r0)); out.rc=med(std::move(r1));
  }
  return out;
}

Score score(
  const std::vector<Model> & m, const Common & packet, Cost & cost, const AgreementConfig & config)
{
  Score out;
  const auto n=m.size();
  if (n>support_limit) { throw std::invalid_argument("Consensus support window exceeds capacity"); }
  std::set<uint64_t> closings;
  for (const auto & candidate:m) {
    if (!closings.insert(candidate.closing).second) {
      throw std::invalid_argument("Consensus support window repeats a closing KF");
    }
  }
  unsigned valid_mask=0;
  std::array<std::array<Link,support_limit>,support_limit> links{};
  std::array<std::array<double,support_limit>,support_limit> absolute{};
  std::array<std::array<RelativeMetrics,support_limit>,support_limit> relative{};
  for (unsigned i=0;i<n;++i) {
    if (!valid(m[i])) { continue; }
    valid_mask|=1u<<i;
    for (unsigned j=0;j<i;++j) {
      const auto start=ns();
      links[i][j]=links[j][i]=relationship(m[i],m[j],packet);
      absolute[i][j]=absolute[j][i]=agreement(m[i],m[j]);
      relative[i][j]=relative[j][i]=relative_metrics(m[i],m[j],config);
      cost.compatibility+=ns()-start;
    }
  }
  std::vector<unsigned> groups;
  for (unsigned mask=valid_mask;mask;mask=(mask-1)&valid_mask) {
    if (std::any_of(groups.begin(),groups.end(),[&](auto g) { return (g&mask)==mask; })) {continue;}
    bool coherent=true;
    for (unsigned i=0;i<n;++i) for (unsigned j=i+1;j<n;++j) {
      if ((mask&(1u<<i)) && (mask&(1u<<j)) && !links[i][j].compatible) { coherent=false; }
    }
    if (coherent) {groups.push_back(mask);}
  }
  std::array<std::array<std::optional<std::size_t>,support_limit>,support_limit> cells{};
  for (unsigned i=0;i<n;++i) for (unsigned j=0;j<n;++j) {
    if (i==j || !valid(m[i]) || !valid(m[j])) {continue;}
    const auto start=ns();
    const auto & rel=relative[i][j];
    PairResult pair{};
    pair.source=i; pair.target=j; pair.link=links[i][j];
    pair.disagreement=absolute[i][j];
    pair.d_rel=rel.d_rel; pair.theta_deg=rel.theta_deg; pair.r_ratio=rel.r_ratio;
    pair.mag_source=rel.mag_a; pair.mag_target=rel.mag_b; pair.near_zero=rel.near_zero;
    pair.agrees_absolute=std::isfinite(pair.disagreement) && pair.disagreement<=agreement_px;
    pair.agrees_relative=rel.agrees;
    pair.agrees_direction_magnitude=rel.agrees_direction_magnitude;
    if (pair.link.compatible) {
      pair.all=transfer(m[j],m[i].innovation());
      pair.disjoint=transfer(m[j],m[i].innovation(),&m[i].input_ids);
    }
    cost.transfer+=ns()-start;
    cells[i][j]=out.pairs.size();
    out.pairs.push_back(pair);
  }

  const auto fill_diversity=[&](Hypothesis & h) {
      const auto div=ns();
      std::set<uint64_t> distinct, shared=m[h.source].tracks, historical;
      for (auto i:h.members) {
        distinct.insert(m[i].tracks.begin(),m[i].tracks.end()); historical.insert(m[i].historical);
        for (auto j:h.members) {
          h.max_dispersion=std::max(h.max_dispersion,absolute[i][j]);
        }
        for (auto it=shared.begin();it!=shared.end();) {
          if (!m[i].tracks.count(*it)) {it=shared.erase(it);} else {++it;}
        }
      }
      h.unique_tracks=distinct.size(); h.shared_tracks=shared.size(); h.histories=historical.size();
      std::vector<double> progression, overlap;
      for (std::size_t a=0;a<h.members.size();++a) for (std::size_t b=0;b<a;++b) {
        const auto & left=m[h.members[a]];
        const auto & right=m[h.members[b]];
        progression.push_back(arma::norm(left.current.C-right.current.C));
        const auto common=intersect(left.tracks,right.tracks);
        overlap.push_back(static_cast<double>(common)/(left.tracks.size()+right.tracks.size()-common));
      }
      h.median_progression=progression.empty() ? 0. : med(std::move(progression));
      if (!overlap.empty()) { h.overlap=std::accumulate(overlap.begin(),overlap.end(),0.)/overlap.size(); }
      cost.diversity+=ns()-div;
    };

  const auto fill_significance=[&](Hypothesis & h) {
      const auto sig_start=ns();
      std::array<std::vector<double>,5> values;
      bool known=true;
      for (auto target:h.members) {
        const auto result=significance(m[target],m[h.source].innovation());
        for (unsigned k=0;k<result.size();++k) {
          values[k].push_back(result[k]); known &= std::isfinite(result[k]);
        }
      }
      if (known) {
        for (unsigned k=0;k<values.size();++k) { h.metrics[k]=med(std::move(values[k])); }
        h.significant=h.metrics[0]>=significance_px && h.metrics[1]>0. && h.metrics[4]<h.metrics[2];
      }
      h.selected_metrics=significance(m[h.source],m[h.source].innovation());
      h.selected_significant=std::isfinite(h.selected_metrics[0]) &&
        h.selected_metrics[0]>=significance_px && h.selected_metrics[1]>0. &&
        h.selected_metrics[4]<h.selected_metrics[2];
      cost.significance+=ns()-sig_start;
    };

  const auto medoid_of=[&](const std::vector<unsigned> & members, unsigned src) {
      double score=0.;
      for (auto j:members) {
        if (j==src) { continue; }
        score+=std::isfinite(relative[src][j].d_rel) ? relative[src][j].d_rel : 0.;
      }
      return score;
    };

  const auto mutually_relative=[&](unsigned mask) {
      std::vector<unsigned> set;
      for (unsigned i=0;i<n;++i) {
        if (mask&(1u<<i)) { set.push_back(i); }
      }
      for (std::size_t a=0;a<set.size();++a) for (std::size_t b=a+1;b<set.size();++b) {
        if (!relative[set[a]][set[b]].agrees) { return false; }
      }
      // Family C: pairwise direction is necessary but not sufficient — subset magnitude too.
      if (config.mode==AgreementMode::DirectionMedian) {
        return magnitude_consistent(m,set,config.magnitude_factor);
      }
      return true;
    };

  for (auto group:groups) {
    std::vector<unsigned> members;
    for (unsigned i=0;i<n;++i) if (group&(1u<<i)) {members.push_back(i);}
    out.groups.push_back(members);
    const bool group_overlap=std::any_of(groups.begin(),groups.end(),
      [&](auto g) {return g!=group && (g&group);});

    // ---- C0 absolute lane (diagnostic comparison; hypothesis-centred) ----
    std::vector<Hypothesis> absolute_candidates;
    unsigned absolute_agreement_only=1;
    for (auto src:members) {
      const auto start=ns();
      Hypothesis h; h.lane="absolute"; h.source=src; h.members.push_back(src);
      std::vector<double> gains;
      unsigned agreement_count=1;
      for (auto tgt:members) {
        if (src==tgt) {continue;}
        const auto & cell=out.pairs.at(*cells[src][tgt]);
        if (cell.agrees_absolute) { ++agreement_count; }
        if (cell.agrees_absolute && std::isfinite(cell.all.gain) && cell.all.gain>=0.) {
          h.members.push_back(tgt); gains.push_back(cell.all.gain);
        }
      }
      absolute_agreement_only=std::max(agreement_count,absolute_agreement_only);
      h.gain=med(std::move(gains));
      h.transfer_eligible=h.members.size()>1;
      cost.enumerate+=ns()-start;
      fill_diversity(h); fill_significance(h);
      absolute_candidates.push_back(std::move(h));
    }
    std::array<Decision,3> absolute_decisions{};
    for (unsigned threshold=2;threshold<=4;++threshold) {
      Decision & d=absolute_decisions[threshold-2];
      d.minimum=threshold; d.lane="absolute"; d.nomination="a3a_quality";
      if (members.size()<threshold) { continue; }
      const auto rank_start=ns();
      const auto top=std::max_element(absolute_candidates.begin(),absolute_candidates.end(),
        [](const auto & a,const auto & b) {return a.members.size()<b.members.size();})->members.size();
      if (top<threshold) {
        d.state=absolute_agreement_only>=threshold ? "poor_cross_kf_transfer" : "disagreement";
        cost.ranking+=ns()-rank_start;
        continue;
      }
      std::vector<const Hypothesis *> best;
      for (const auto & h:absolute_candidates) if (h.members.size()==top) {best.push_back(&h);}
      bool ambiguity=group_overlap;
      for (auto a:best) for (auto b:best) {
        ambiguity |= absolute[a->source][b->source]>agreement_px;
      }
      if (ambiguity) {
        d.state="ambiguous_modes_or_group";
        cost.ranking+=ns()-rank_start;
        continue;
      }
      const auto * selected=*std::min_element(best.begin(),best.end(),[&](auto a,auto b) {
        auto key=[&](auto h) {return std::make_tuple(-static_cast<int>(h->unique_tracks),
            -finite_or(h->gain,-INFINITY),h->max_dispersion,quality(m[h->source]));};
        return key(a)<key(b);
      });
      d.source=selected->source; d.members=selected->members;
      d.metrics=selected->metrics; d.selected_metrics=selected->selected_metrics;
      cost.ranking+=ns()-rank_start;
      d.state=!std::isfinite(d.metrics[0]) ? "significance_unavailable" :
        selected->significant ? "mature_shadow" : "reliable_but_insignificant";
    }

    // ---- C1 relative lane (principal): mutual coherence + medoid ----
    std::vector<unsigned> coherent_masks;
    for (unsigned sub=group; sub; sub=(sub-1)&group) {
      if (__builtin_popcount(sub)<2) { continue; }
      if (!mutually_relative(sub)) { continue; }
      if (std::any_of(coherent_masks.begin(),coherent_masks.end(),
          [&](auto g) { return (g&sub)==sub; })) { continue; }
      coherent_masks.push_back(sub);
    }
    // Drop masks that are proper subsets of a larger coherent mask already retained.
    coherent_masks.erase(std::remove_if(coherent_masks.begin(),coherent_masks.end(),
      [&](auto mask) {
        return std::any_of(coherent_masks.begin(),coherent_masks.end(),
          [&](auto other) { return other!=mask && (other&mask)==mask; });
      }), coherent_masks.end());

    std::vector<Hypothesis> relative_candidates;
    unsigned relative_agree_only=1;
    for (auto mask:coherent_masks) {
      std::vector<unsigned> set;
      for (unsigned i=0;i<n;++i) if (mask&(1u<<i)) { set.push_back(i); }
      relative_agree_only=std::max<unsigned>(relative_agree_only,set.size());
      for (auto src:set) {
        const auto start=ns();
        Hypothesis h; h.lane="relative"; h.source=src; h.members={src};
        std::vector<double> gains;
        for (auto tgt:set) {
          if (src==tgt) { continue; }
          const auto & cell=out.pairs.at(*cells[src][tgt]);
          if (std::isfinite(cell.all.gain) && cell.all.gain>=0.) {
            h.members.push_back(tgt); gains.push_back(cell.all.gain);
          }
        }
        // Candidate-specific transfer support must remain mutually agreeing (subset of coherent set).
        // Family C additionally requires magnitude consistency on the transfer-eligible membership.
        if (h.members.size()<2) {
          cost.enumerate+=ns()-start;
          h.transfer_eligible=false;
          relative_candidates.push_back(std::move(h));
          continue;
        }
        bool still_coherent=true;
        for (std::size_t a=0;a<h.members.size() && still_coherent;++a) {
          for (std::size_t b=a+1;b<h.members.size();++b) {
            if (!relative[h.members[a]][h.members[b]].agrees) { still_coherent=false; break; }
          }
        }
        if (still_coherent && config.mode==AgreementMode::DirectionMedian) {
          still_coherent=magnitude_consistent(m,h.members,config.magnitude_factor);
        }
        h.transfer_eligible=still_coherent;
        if (!still_coherent) { h.members={src}; gains.clear(); }
        h.gain=med(std::move(gains));
        h.medoid_score=medoid_of(h.members,src);
        cost.enumerate+=ns()-start;
        fill_diversity(h); fill_significance(h);
        relative_candidates.push_back(std::move(h));
      }
    }
    // Also record single-member placeholders when no coherent multi set exists.
    if (relative_candidates.empty()) {
      for (auto src:members) {
        Hypothesis h; h.lane="relative"; h.source=src; h.members={src};
        fill_diversity(h); fill_significance(h);
        relative_candidates.push_back(std::move(h));
      }
    }

    std::array<Decision,3> relative_decisions{};
    for (unsigned threshold=2;threshold<=4;++threshold) {
      Decision & d=relative_decisions[threshold-2];
      d.minimum=threshold; d.lane="relative"; d.nomination="native_medoid";
      if (members.size()<threshold) { continue; }
      const auto rank_start=ns();
      std::vector<const Hypothesis *> eligible;
      unsigned best_size=0;
      for (const auto & h:relative_candidates) {
        if (!h.transfer_eligible || h.members.size()<threshold) { continue; }
        best_size=std::max<unsigned>(best_size,h.members.size());
      }
      if (best_size<threshold) {
        // If no mutually coherent set reaches the threshold, report disagreement.
        // poor_cross_kf_transfer only when a coherent set was large enough but transfer failed.
        d.state=relative_agree_only>=threshold ? "poor_cross_kf_transfer" : "disagreement";
        if (!coherent_masks.empty()) {
          auto largest=*std::max_element(coherent_masks.begin(),coherent_masks.end(),
            [](auto a,auto b) {return __builtin_popcount(a)<__builtin_popcount(b);});
          std::vector<unsigned> set;
          for (unsigned i=0;i<n;++i) if (largest&(1u<<i)) { set.push_back(i); }
          if (!set.empty()) {
            d.unconstrained_medoid=*std::min_element(set.begin(),set.end(),
              [&](auto a,auto b) {return medoid_of(set,a)<medoid_of(set,b);});
            d.exclusion=relative_agree_only>=threshold ?
              "transfer_or_support_insufficient" : "insufficient_coherent_support";
          }
        }
        cost.ranking+=ns()-rank_start;
        continue;
      }
      for (const auto & h:relative_candidates) {
        if (h.transfer_eligible && h.members.size()==best_size) { eligible.push_back(&h); }
      }
      // Competing modes: distinct member-sets of equal best size that are not identical.
      bool ambiguity=group_overlap;
      for (std::size_t a=0;a<eligible.size() && !ambiguity;++a) {
        for (std::size_t b=a+1;b<eligible.size();++b) {
          auto sa=eligible[a]->members, sb=eligible[b]->members;
          std::sort(sa.begin(),sa.end()); std::sort(sb.begin(),sb.end());
          if (sa!=sb) {
            // Sets compete if their sources disagree relatively.
            ambiguity |= !relative[eligible[a]->source][eligible[b]->source].agrees;
          }
        }
      }
      if (ambiguity) {
        d.state="ambiguous_modes_or_group";
        cost.ranking+=ns()-rank_start;
        continue;
      }
      // Unconstrained medoid among the shared member set.
      auto set=eligible.front()->members;
      std::sort(set.begin(),set.end());
      d.unconstrained_medoid=*std::min_element(set.begin(),set.end(),
        [&](auto a,auto b) {return medoid_of(set,a)<medoid_of(set,b);});
      // Eligible native candidates: transfer-eligible hypotheses with full significance.
      std::vector<const Hypothesis *> nominated;
      for (auto h:eligible) {
        if (!h->significant || !h->selected_significant) { continue; }
        if (!std::isfinite(h->metrics[0]) || !std::isfinite(h->selected_metrics[0])) { continue; }
        nominated.push_back(h);
      }
      if (nominated.empty()) {
        const bool any_support_sig=std::any_of(eligible.begin(),eligible.end(),
          [](auto h) {return h->significant;});
        const bool any_selected_sig=std::any_of(eligible.begin(),eligible.end(),
          [](auto h) {return h->selected_significant;});
        d.exclusion=!any_support_sig ? "support_insignificant" :
          !any_selected_sig ? "selected_insignificant" : "significance_unavailable";
        d.state=std::string_view(d.exclusion)=="significance_unavailable" ?
          "significance_unavailable" : "reliable_but_insignificant";
        // Still expose unconstrained medoid identity without labeling it selected.
        cost.ranking+=ns()-rank_start;
        continue;
      }
      const auto * selected=*std::min_element(nominated.begin(),nominated.end(),[&](auto a,auto b) {
        auto key=[&](auto h) {
          return std::make_tuple(finite_or(h->medoid_score,INFINITY),
            -finite_or(h->gain,-INFINITY), quality(m[h->source]));
        };
        return key(a)<key(b);
      });
      if (d.unconstrained_medoid && *d.unconstrained_medoid!=selected->source) {
        d.exclusion="unconstrained_medoid_ineligible";
      }
      d.source=selected->source; d.members=selected->members;
      d.metrics=selected->metrics; d.selected_metrics=selected->selected_metrics;
      d.medoid_score=selected->medoid_score;
      d.nomination="native_medoid";
      d.state="mature_shadow";
      cost.ranking+=ns()-rank_start;
    }

    out.absolute_supports.push_back(std::move(absolute_candidates));
    out.supports.push_back(std::move(relative_candidates));
    out.absolute_decisions.push_back(std::move(absolute_decisions));
    out.decisions.push_back(std::move(relative_decisions));
  }
  return out;
}

Shadow::Shadow(const char * directory, AgreementConfig config)
: agreement_(std::move(config))
{
  agreement_.validate();
  if (directory && *directory) {
    output_.open(std::string(directory)+"/consensus_shadow.jsonl", std::ios::app);
    output_failed_=!output_;
    event("start",[&](auto & row) {
      row.put("support_capacity",support_limit); row.put("episode_capacity",episodes_limit);
      row.put("pending_capacity",pending_limit); row.put("pairs_per_fit",acq::pair_limit);
      row.put("agreement_px",agreement_px); row.put("significance_px",significance_px);
      row.put("agreement_mode",agreement_.mode_name());
      row.put("tau_rel",agreement_.tau_rel);
      row.put("theta_max_deg",agreement_.theta_max_deg);
      row.put("magnitude_factor",agreement_.magnitude_factor);
      row.put("epsilon_mag_m",epsilon_mag); row.put("tau_angle_deg",tau_angle_deg);
      row.put("tau_ratio",tau_ratio);
      row.put("ordinal_horizon",acq::ordinal_horizon); row.put("residence_s",acq::residence.count());
    });
  }
}

void Shadow::event(const char * stage, const std::function<void(geo::Object &)> & report) noexcept
{
  if (output_failed_) { ++dropped_; return; }
  if (!output_.is_open()) { return; }
  try {
    const auto start=ns();
    std::ostringstream buffer;
    buffer.precision(17);
    {
      geo::Object row(buffer);
      row.put("schema",1); row.put("stage",stage); row.put("ordinal",ordinal_);
      row.put("time_ns",now_); row.put("dropped",dropped_); row.put("evaluation",evaluations_);
      if (context_) { context_fields(row,*context_); }
      report(row);
    }
    auto line=buffer.str();
    render_ns_+=ns()-start;
    constexpr uint64_t output_limit=64*1024*1024;
    if (bytes_+line.size()+1>output_limit) {
      output_failed_=true; ++dropped_; return;
    }
    const auto write_start=ns();
    output_ << line << '\n';
    output_.flush();
    sink_ns_+=ns()-write_start;
    if (!output_) { output_failed_=true; ++dropped_; }
    bytes_+=line.size()+1;
  } catch (...) { output_failed_=true; ++dropped_; }
}

void Shadow::enqueue(Fit && fit, uint64_t proposal, const char * dispatch)
{
  if (!fit.accepted || !fit.closing_pose) { return; }
  fit.id=++next_fit_;
  if (pending_.size()==pending_limit) {
    const auto dropped=pending_.front().fit.id;
    pending_.pop_front(); ++dropped_;
    event("pending_overflow",[&](auto & row) {row.put("fit",dropped);});
  }
  pending_.push_back({std::move(fit),proposal,dispatch});
}

void Shadow::boundary(Context state)
{
  if (context_ && !context_->compatible(state)) {
    const char * reason=context_->lifetime!=state.lifetime ? "map_lifetime" :
      context_->generation!=state.generation ? "local_generation" : "graph_epoch";
    for (const auto & ep:episodes_) {
      event("invalidated",[&](auto & row) {
        row.put("episode",ep.id); row.put("was_mature",ep.maturity[1].mature); row.put("reason",reason);
      });
    }
    event("boundary",[&](auto & row) {
      row.put("reason",reason); row.put("new_lifetime",state.lifetime);
      row.put("new_generation",state.generation); row.put("new_epoch",state.correction_epoch);
      row.put("retired",retained_.size());
    });
    retained_.clear(); episodes_.clear(); requested_.clear(); models_.clear();
    latest_={}; completed_.reset(); retry_=false;
    last_operational_.reset();
    last_operational_outcome_="epoch_or_generation_invalidated";
  }
  context_=state;
}

bool Shadow::prepare(Context state, uint64_t ordinal, uint64_t now, bool always)
{
  const auto start=ns();
  cost_={};
  render_ns_=0; sink_ns_=0;
  ordinal_=ordinal; now_=now;
  const bool new_geometry=!context_ || context_->sequence!=state.sequence;
  boundary(state);
  const auto expired=[&](uint64_t o,uint64_t t) {
      return (ordinal>o && ordinal-o>acq::ordinal_horizon) || (now>t && now-t>=static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(acq::residence).count()));
    };
  for (auto it=episodes_.begin();it!=episodes_.end();) {
    if (!expired(it->ordinal,it->time)) { ++it; continue; }
    event("episode_expired",[&](auto & row) {row.put("episode",it->id); row.put("was_mature",it->maturity[1].mature);});
    it=episodes_.erase(it);
  }
  bool changed=false;
  for (auto it=retained_.begin();it!=retained_.end();) {
    if (!expired(it->fit.ordinal,it->fit.finish_ns)) { ++it; continue; }
    event("member_expired",[&](auto & row) {row.put("fit",it->fit.id);});
    it=retained_.erase(it); changed=true;
  }
  for (bool consume=!pending_.empty(); consume; consume=false) {
    Entry entry=std::move(pending_.front());
    pending_.pop_front();
    auto & f=entry.fit;
    if (!f.seed.compatible(state) || expired(f.ordinal,f.finish_ns) ||
      f.total_input!=f.input.size() || f.scored_offsets.size()<4 || !f.closing_pose->local_valid)
    {
      event("fit_unavailable",[&](auto & row) {
        row.put("fit",f.id); row.put("closing",f.closing_pose->id);
        row.put("seed_lifetime",f.seed.lifetime); row.put("seed_generation",f.seed.generation);
      row.put("seed_epoch",f.seed.correction_epoch);
      row.put("reason",!f.seed.compatible(state) ? "incompatible_seed" :
          expired(f.ordinal,f.finish_ns) ? "expired" : "incomplete_fit_or_provenance");
      });
      continue;
    }
    const auto describe_start=ns();
    const auto existing=std::find_if(retained_.begin(),retained_.end(),
      [&](const auto & other) {return other.fit.closing_pose->id==f.closing_pose->id;});
    auto incoming=native(f);
    describe(incoming);
    f.rank=f.rank.value_or(incoming.rank);
    f.condition=f.condition.value_or(incoming.condition);
    f.rp=f.rp.value_or(incoming.rp);
    incoming.rank=*f.rank;
    incoming.condition=*f.condition;
    incoming.rp=*f.rp;
    std::optional<Model> alternative;
    if (existing!=retained_.end()) { alternative=native(existing->fit); }
    const bool take=!alternative || quality(incoming)<quality(*alternative);
    cost_.preliminary+=ns()-describe_start;
    event("native_representative",[&](auto & row) {
      row.put("fit",f.id); row.put("closing",incoming.closing); row.put("historical",f.historical);
      row.put("reference",f.reference); row.put("fit_ordinal",f.ordinal);
      row.put("proposal",entry.proposal); row.put("dispatch",entry.dispatch);
      row.put("seed_sequence",f.seed.sequence); row.put("pnp_ns",f.finish_ns-f.start_ns);
      row.put("fit_diagnostic_ns",f.diagnostic_ns); row.put("origin_image_ms",f.closing_pose->image_ms);
      row.put("original_local_camera",std::vector<double>(f.closing_pose->original_local_camera.begin(),
          f.closing_pose->original_local_camera.end()));
      const auto dx=incoming.innovation();
      row.put("native_xy",std::vector<double>{dx[0],dx[1]});
      row.put("rank",incoming.rank); row.put("inlier_fraction",incoming.fraction);
      row.put("condition",incoming.condition); row.put("native_rp",incoming.rp);
      row.put("scored",incoming.fixed.size()); row.put("input",f.total_input);
      row.put("selected",take);
      row.put("reason",!alternative ? "new_closing" : take ? "higher_native_quality" : "existing_native_quality");
      if (alternative) {
        row.put("alternative",alternative->id); row.put("alternative_history",alternative->historical);
        const auto prior=alternative->innovation();
        row.put("alternative_xy",std::vector<double>{prior[0],prior[1]});
      }
    });
    if (!take) { continue; }
    if (existing!=retained_.end()) { retained_.erase(existing); }
    if (retained_.size()==support_limit) {
      const auto retired=retained_.front().fit.id;
      retained_.pop_front();
      event("window_overflow",[&](auto & row) {row.put("fit",retired);});
    }
    retained_.push_back(std::move(entry)); changed=true;
  }
  requested_.clear();
  if (!always && retained_.size()<2 && (!changed || episodes_.empty())) {
    latest_={}; models_.clear();
    cost_.retention=ns()-start-cost_.preliminary;
    return false;
  }
  if (!always && !new_geometry && !changed && !retry_) { return false; }
  for (const auto & entry:retained_) {
    const auto & f=entry.fit;
    acq::Evidence e;
    e.event = f.id;
    e.ordinal = f.ordinal;
    e.closing = f.closing_pose->id;
    e.historical = f.historical;
    e.reference = f.reference;
    e.seed = f.seed;
    e.finish_ns = f.finish_ns;
    e.source_time_ms = f.closing_pose->image_ms;
    e.closing_xy_nav = std::array<double, 2>{f.closing_pose->centre[0], f.closing_pose->centre[1]};
    e.complete = true;
    for (const auto & p:f.input) { e.landmarks.push_back(p.landmark); }
    requested_.push_back(std::move(e));
  }
  cost_.retention=ns()-start-cost_.preliminary;
  return true;
}

void Shadow::evaluate(Common packet, bool always, bool recheck_boundary)
{
  eval_start_=ns();
  prepare_render_ns_=render_ns_; prepare_sink_ns_=sink_ns_;
  render_ns_=0; sink_ns_=0;
  cost_.snapshot=packet.copy_ns; cost_.lock_wait=packet.lock_wait_ns;
  if (!context_ || !context_->compatible(packet.state)) {
    boundary(packet.state);
    return;
  }
  models_.clear();
  for (const auto & entry:retained_) {
    if (packet.complete) { models_.push_back(refresh(entry.fit,packet,cost_,always)); }
    else {
      auto m=native(entry.fit);
      m.fixed.clear(); m.refresh="snapshot_incomplete";
      models_.push_back(std::move(m));
    }
  }
  refits_+=cost_.refits;
  latest_=score(models_,packet,cost_,agreement_);
  completed_=std::move(packet);
  if (!recheck_boundary) { confirm(completed_->state); }
}

void Shadow::confirm(Context state)
{
  if (!completed_) { return; }
  if (!completed_->state.compatible(state)) { boundary(state); return; }
  if (state.sequence!=completed_->state.sequence) {
    context_=state;
    event("snapshot_superseded",[&](auto & row) {row.put("snapshot_sequence",completed_->state.sequence);});
    latest_={}; models_.clear(); completed_.reset(); retry_=true;
    return;
  }
  context_=state; retry_=false; ++evaluations_;
  for (const auto & m:models_) {
    event("refresh",[&](auto & row) {
      row.put("fit",m.id); row.put("closing",m.closing); row.put("historical",m.historical);
      row.put("reference",m.reference); row.put("outcome",m.refresh);
      row.put("tracks",m.tracks.size()); row.put("input",m.input_ids.size());
      const auto dx=m.innovation();
      row.put("fresh_xy",std::vector<double>{dx[0],dx[1]});
      row.put("native_condition",m.condition); row.put("native_rank",m.rank); row.put("native_rp",m.rp);
      row.put("coherent_inlier_fraction",m.fraction);
      row.put("depth_m",m.depth); row.put("px_per_m",m.scale); row.put("image_spread_px",m.spread_px);
    });
  }
  for (const auto & p:latest_.pairs) {
    event("cross_kf",[&](auto & row) {
      row.put("source",models_[p.source].closing); row.put("target",models_[p.target].closing);
      row.put("compatibility",p.link.reason); row.put("compatible",p.link.compatible);
      row.put("visibility",p.link.weight); row.put("shared_tracks",p.link.shared);
      row.put("source_owned",p.link.owned_a); row.put("target_owned",p.link.owned_b);
      row.put("disagreement_px",p.disagreement);
      row.put("d_rel",p.d_rel); row.put("theta_deg",p.theta_deg); row.put("r_ratio",p.r_ratio);
      row.put("mag_source",p.mag_source); row.put("mag_target",p.mag_target);
      row.put("near_zero",p.near_zero);
      row.put("agrees_absolute",p.agrees_absolute); row.put("agrees_relative",p.agrees_relative);
      row.put("agrees_direction_magnitude",p.agrees_direction_magnitude);
      row.put("count",p.all.count); row.put("invalid_before",p.all.invalid_before);
      row.put("invalid_after",p.all.invalid_after); row.put("bad_depth_after",p.all.bad_depth_after);
      row.put("j0",p.all.j0); row.put("j1",p.all.j1); row.put("gain",p.all.gain);
      row.put("rg",p.all.rg); row.put("rc",p.all.rc);
      row.put("disjoint_count",p.disjoint.count); row.put("disjoint_gain",p.disjoint.gain);
      row.put("disjoint_invalid_before",p.disjoint.invalid_before);
      row.put("disjoint_invalid_after",p.disjoint.invalid_after);
      row.put("disjoint_bad_depth_after",p.disjoint.bad_depth_after);
    });
  }
  const auto preparation_ns=cost_.retention+cost_.preliminary;
  const auto preliminary_start=ns();
  std::vector<Model> preliminary;
  for (const auto & entry:retained_) {
    auto model=native(entry.fit);
    describe(model);
    preliminary.push_back(std::move(model));
  }
  for (std::size_t i=0;i<preliminary.size();++i) for (std::size_t j=i+1;j<preliminary.size();++j) {
    const auto prelim=relative_metrics(preliminary[i],preliminary[j],agreement_);
    const auto coherent=relative_metrics(models_[i],models_[j],agreement_);
    event("preliminary",[&](auto & row) {
      row.put("source",preliminary[i].closing); row.put("target",preliminary[j].closing);
      row.put("disagreement_px",agreement(preliminary[i],preliminary[j]));
      row.put("coherent_disagreement_px",agreement(models_[i],models_[j]));
      row.put("d_rel",prelim.d_rel); row.put("coherent_d_rel",coherent.d_rel);
      row.put("theta_deg",prelim.theta_deg); row.put("coherent_theta_deg",coherent.theta_deg);
      row.put("agrees_relative",prelim.agrees); row.put("coherent_agrees_relative",coherent.agrees);
      row.put("agreement_mode",agreement_.mode_name());
      row.put("near_zero",prelim.near_zero);
    });
  }
  cost_.preliminary+=ns()-preliminary_start;
  const auto lifecycle_start=ns();
  lifecycle(*completed_);
  cost_.lifecycle=ns()-lifecycle_start;
  cost_.total=ns()-eval_start_+preparation_ns+cost_.snapshot+cost_.lock_wait;
  event("cost",[&](auto & row) {
    row.put("retention_ns",cost_.retention); row.put("preliminary_ns",cost_.preliminary);
    row.put("snapshot_ns",cost_.snapshot); row.put("lock_wait_ns",cost_.lock_wait);
    row.put("measured_copy_lock_hold_ns",cost_.snapshot);
    row.put("fresh_ns",cost_.fresh); row.put("refresh_pnp_ns",cost_.pnp); row.put("refits",cost_.refits);
    row.put("compatibility_ns",cost_.compatibility); row.put("enumerate_ns",cost_.enumerate);
    row.put("transfer_ns",cost_.transfer); row.put("diversity_ns",cost_.diversity);
    row.put("significance_ns",cost_.significance); row.put("ranking_ns",cost_.ranking);
    row.put("lifecycle_ns",cost_.lifecycle); row.put("render_ns",render_ns_+prepare_render_ns_);
    row.put("sink_ns",sink_ns_+prepare_sink_ns_);
    row.put("total_ns",cost_.total); row.put("members",models_.size());
    row.put("episodes",episodes_.size()); row.put("copied_landmarks",completed_->landmarks.size());
    std::size_t retained_pairs=0;
    for (const auto & e:retained_) { retained_pairs+=e.fit.input.size(); }
    row.put("retained_pairs",retained_pairs);
  });
  completed_.reset();
}

void Shadow::lifecycle(const Common & packet)
{
  const auto previous=episodes_;
  std::set<uint64_t> observed;
  for (std::size_t g=0;g<latest_.groups.size();++g) {
    const auto & group=latest_.groups[g];
    std::set<uint64_t> history,tracks;
    uint64_t new_ordinal=0;
    uint64_t new_time=0;
    for (auto i:group) {
      history.insert(models_[i].historical);
      tracks.insert(models_[i].tracks.begin(),models_[i].tracks.end());
      new_ordinal=std::max<uint64_t>(new_ordinal,retained_[i].fit.ordinal);
      new_time=std::max(new_time,retained_[i].fit.finish_ns);
    }
    std::vector<uint64_t> matches;
    for (const auto & ep:previous) {
      if (intersect(history,ep.history) || intersect(tracks,ep.tracks)>=4) { matches.push_back(ep.id); }
    }
    const bool overlaps=std::any_of(latest_.groups.begin(),latest_.groups.end(),[&](const auto & other) {
        return &other!=&group && std::any_of(group.begin(),group.end(),[&](auto member) {
            return std::find(other.begin(),other.end(),member)!=other.end();
          });
      });
    Episode * episode=nullptr;
    if (group.size()>1 && !overlaps && matches.size()<2) {
      if (matches.empty() && episodes_.size()<episodes_limit) {
        episodes_.push_back({++next_episode_,new_ordinal,new_time,history,tracks,{}});
        episode=&episodes_.back();
      } else if (!matches.empty() && !observed.count(matches.front())) {
        auto it=std::find_if(episodes_.begin(),episodes_.end(),[&](const auto & e) {return e.id==matches.front();});
        if (it!=episodes_.end()) { episode=&*it; }
      }
    }
    const auto closings=[&](const std::vector<unsigned> & members) {
        std::vector<uint64_t> ids;
        for (auto i:members) { ids.push_back(models_[i].closing); }
        return ids;
      };
    const auto emit_support=[&](const Hypothesis & h) {
        double support_median=geo::missing;
        double max_pair_angle=geo::missing;
        std::vector<double> member_ratios;
        const char * agreement_rejection="none";
        if (!h.members.empty()) {
          std::vector<double> mags;
          for (auto i:h.members) {
            const double m=arma::norm(models_[i].innovation());
            mags.push_back(m);
          }
          auto sorted=mags;
          std::sort(sorted.begin(),sorted.end());
          const auto n=sorted.size();
          support_median=n%2 ? sorted[n/2] : 0.5*(sorted[n/2-1]+sorted[n/2]);
          for (double m:mags) {
            member_ratios.push_back(support_median>0. ? m/support_median : geo::missing);
          }
          for (std::size_t a=0;a<h.members.size();++a) for (std::size_t b=a+1;b<h.members.size();++b) {
            const auto rm=relative_metrics(models_[h.members[a]],models_[h.members[b]],agreement_);
            if (std::isfinite(rm.theta_deg)) {
              max_pair_angle=std::isfinite(max_pair_angle) ?
                std::max(max_pair_angle,rm.theta_deg) : rm.theta_deg;
            }
          }
          if (agreement_.mode==AgreementMode::DirectionMedian && h.members.size()>=2) {
            if (std::isfinite(max_pair_angle) && max_pair_angle>agreement_.theta_max_deg) {
              agreement_rejection="directional";
            } else if (!magnitude_consistent(models_,h.members,agreement_.magnitude_factor)) {
              agreement_rejection="magnitude";
            }
          }
        }
        event("support",[&](auto & row) {
          row.put("group",g); row.put("lane",h.lane); row.put("source",models_[h.source].closing);
          row.put("members",closings(h.members)); row.put("unique_tracks",h.unique_tracks);
          row.put("shared_tracks",h.shared_tracks); row.put("historical_endpoints",h.histories);
          row.put("median_gain",h.gain); row.put("span_px",h.max_dispersion);
          row.put("medoid_score",h.medoid_score); row.put("transfer_eligible",h.transfer_eligible);
          row.put("median_camera_progression_m",h.median_progression); row.put("mean_pair_jaccard",h.overlap);
          row.put("intersection_fraction",h.unique_tracks ?
            static_cast<double>(h.shared_tracks)/h.unique_tracks : 0.);
          row.put("qc",h.metrics[0]); row.put("gc",h.metrics[1]); row.put("rg",h.metrics[2]);
          row.put("rp",h.metrics[3]); row.put("rc",h.metrics[4]); row.put("significant",h.significant);
          row.put("selected_qc",h.selected_metrics[0]); row.put("selected_gc",h.selected_metrics[1]);
          row.put("selected_rg",h.selected_metrics[2]); row.put("selected_rp",h.selected_metrics[3]);
          row.put("selected_rc",h.selected_metrics[4]);
          row.put("selected_significant",h.selected_significant);
          row.put("agreement_mode",agreement_.mode_name());
          row.put("theta_max_deg",agreement_.theta_max_deg);
          row.put("magnitude_factor",agreement_.magnitude_factor);
          row.put("support_median_magnitude",support_median);
          row.put("maximum_pairwise_angle",max_pair_angle);
          row.put("member_median_relative_magnitudes",member_ratios);
          row.put("agreement_rejection_reason",agreement_rejection);
          row.put("selected_native_identity",models_[h.source].closing);
        });
      };
    for (const auto & h:latest_.supports[g]) { emit_support(h); }
    if (g<latest_.absolute_supports.size()) {
      for (const auto & h:latest_.absolute_supports[g]) { emit_support(h); }
    }
    const auto emit_decision=[&](const Decision & d) {
        event("decision",[&](auto & row) {
          row.put("group",g); row.put("lane",d.lane); row.put("historical_group",closings(group));
          row.put("episode",episode ? episode->id : 0); row.put("minimum",d.minimum);
          row.put("state",d.state); row.put("members",closings(d.members));
          row.put("episode_assigned",episode!=nullptr);
          row.put("nomination",d.nomination); row.put("exclusion",d.exclusion);
          row.put("medoid_score",d.medoid_score);
          row.put("agreement_mode",agreement_.mode_name());
          row.put("theta_max_deg",agreement_.theta_max_deg);
          row.put("magnitude_factor",agreement_.magnitude_factor);
          if (d.unconstrained_medoid) {
            row.put("unconstrained_medoid_closing",models_[*d.unconstrained_medoid].closing);
          }
          row.put("qc",d.metrics[0]); row.put("gc",d.metrics[1]); row.put("rg",d.metrics[2]);
          row.put("rp",d.metrics[3]); row.put("rc",d.metrics[4]);
          row.put("selected_qc",d.selected_metrics[0]); row.put("selected_gc",d.selected_metrics[1]);
          row.put("selected_rg",d.selected_metrics[2]); row.put("selected_rp",d.selected_metrics[3]);
          row.put("selected_rc",d.selected_metrics[4]);
          if (d.source) {
            const auto & f=retained_[*d.source].fit;
            row.put("nominated_fit",f.id); row.put("nominated_closing",f.closing_pose->id);
            row.put("nominated_history",f.historical); row.put("nominated_reference",f.reference);
            row.put("original_image_ms",f.closing_pose->image_ms);
            row.put("pending_local_sync",packet.pending_local_sync);
            row.put("selected_native_identity",f.closing_pose->id);
          }
        });
      };
    for (const auto & d:latest_.decisions[g]) { emit_decision(d); }
    if (g<latest_.absolute_decisions.size()) {
      for (const auto & d:latest_.absolute_decisions[g]) { emit_decision(d); }
    }
    if (!episode) {
      if (group.size()>1) { event("episode_unassigned",[&](auto & row) {
          row.put("group",g); row.put("matches",matches);
          row.put("reason",overlaps ? "overlapping_historical_groups" : matches.size()>1 || (!matches.empty() && observed.count(matches.front())) ?
            "ambiguous_episode_identity" : "episode_capacity");
        }); }
      continue;
    }
    episode->history=std::move(history); episode->tracks=std::move(tracks);
    episode->ordinal=new_ordinal; episode->time=new_time;
    observed.insert(episode->id);
    for (unsigned i=0;i<episode->maturity.size();++i) {
      const auto & d=latest_.decisions[g][i];
      auto & state=episode->maturity[i];
      const bool mature=d.source && std::string_view(d.state)=="mature_shadow";
      const Model * model=mature ? &models_[*d.source] : nullptr;
      const uint64_t representative=model ? model->id : 0;
      bool contradicted=false;
      if (model && state.mature) {
        const Vec now=model->innovation();
        const double mag_now=arma::norm(now), mag_prior=arma::norm(state.vector);
        if (mag_now>=epsilon_mag && mag_prior>=epsilon_mag) {
          if (agreement_.mode==AgreementMode::DirectionMedian) {
            const double cos=std::clamp(arma::dot(now,state.vector)/(mag_now*mag_prior),-1.,1.);
            const double theta=std::acos(cos)*180./std::acos(-1.);
            // Pairwise direction + two-sample magnitude band (median of two = average).
            const double med=0.5*(mag_now+mag_prior);
            const double lo=med/agreement_.magnitude_factor, hi=med*agreement_.magnitude_factor;
            contradicted=!(theta<=agreement_.theta_max_deg &&
              mag_now>=lo && mag_now<=hi && mag_prior>=lo && mag_prior<=hi);
          } else {
            const double denom=std::max(mag_now,mag_prior);
            contradicted=arma::norm(now-state.vector)/denom>agreement_.tau_rel;
          }
        } else if ((mag_now>=epsilon_mag) != (mag_prior>=epsilon_mag)) {
          contradicted=true;
        }
      }
      const char * transition=mature ?
        (!state.mature ? (state.ever_mature ? "regained_maturity" : "first_maturity") :
         contradicted ? "coherent_mode_changed" :
         state.representative!=representative ? "representative_changed" : "continued_maturity") :
        state.mature ? "loss_of_maturity" : "observed";
      event("lifecycle",[&](auto & row) {
        row.put("episode",episode->id); row.put("minimum",d.minimum);
        row.put("transition",transition); row.put("reason",d.state);
        row.put("representative",representative); row.put("previous_representative",state.representative);
        row.put("members",closings(d.members));
      });
      state.mature=mature; state.ever_mature|=mature; state.representative=representative;
      if (model) { state.vector=model->innovation(); state.scale=model->scale; }
    }
  }
  for (auto & ep:episodes_) {
    if (observed.count(ep.id)) { continue; }
    for (unsigned i=0;i<ep.maturity.size();++i) {
      auto & state=ep.maturity[i];
      if (!state.mature) { continue; }
      event("lifecycle",[&](auto & row) {
        row.put("episode",ep.id); row.put("minimum",i+2); row.put("transition","loss_of_maturity");
        row.put("reason","missing_compatible_fresh_group"); row.put("previous_representative",state.representative);
      });
      state.mature=false; state.representative=0;
    }
  }
}

bool Shadow::same_attempt(const OperationalAttempt & a, const OperationalNomination & n) const
{
  return a.fit_id==n.fit_id && a.closing==n.closing && a.epoch==n.seed.correction_epoch &&
    a.lifetime==n.seed.lifetime && a.generation==n.seed.generation && a.support==n.supporting_closings;
}

bool Shadow::operational_submit_suppressed(const OperationalNomination & nomination) const
{
  return last_operational_ && same_attempt(*last_operational_, nomination);
}

void Shadow::note_operational_submit(const OperationalNomination & nomination)
{
  last_operational_={nomination.fit_id, nomination.closing, nomination.seed.correction_epoch,
    nomination.seed.lifetime, nomination.seed.generation, nomination.supporting_closings, false};
  last_operational_outcome_="submitted";
  event("operational_submit",[&](auto & row) {
    row.put("fit",nomination.fit_id); row.put("closing",nomination.closing);
    row.put("support",nomination.supporting_closings); row.put("support_count",nomination.support_count);
    row.put("episode",nomination.episode);
    row.put("innovation_xy",std::vector<double>{
      nomination.authorized_innovation[0], nomination.authorized_innovation[1]});
  });
}

void Shadow::note_operational_rejection(const char * reason)
{
  if (last_operational_) { last_operational_->rejected=true; }
  last_operational_outcome_=reason && *reason ? reason : "rejected";
  event("operational_rejection",[&](auto & row) {
    row.put("reason",last_operational_outcome_);
    if (last_operational_) {
      row.put("fit",last_operational_->fit_id); row.put("closing",last_operational_->closing);
    }
  });
}

OperationalNomination Shadow::operational_nomination(unsigned minimum_support) const
{
  OperationalNomination out;
  out.reason="insufficient_support";
  if (minimum_support<3 || minimum_support>4 || latest_.decisions.empty() || models_.empty() ||
    retained_.empty())
  {
    return out;
  }
  const unsigned lane=minimum_support-2;
  // Prefer the first historically grouped decision that is fully eligible.
  for (std::size_t g=0;g<latest_.decisions.size();++g) {
    const auto & d=latest_.decisions[g][lane];
    if (!d.source || std::string_view(d.state)!="mature_shadow") { continue; }
    if (d.members.size()<minimum_support) { continue; }
    if (*d.source>=models_.size() || *d.source>=retained_.size()) {
      out.reason="invalid_selected_index";
      continue;
    }
    const auto & model=models_[*d.source];
    const auto & entry=retained_[*d.source];
    if (!entry.fit.closing_pose || !entry.fit.reference_pose || !entry.fit.closing_pose->local_valid) {
      out.reason="missing_selected_provenance";
      continue;
    }
    if (entry.fit.closing_pose->id!=model.closing) {
      out.reason="selected_closing_mismatch";
      continue;
    }
    out.eligible=true;
    out.reason="mature_operational";
    out.fit_id=entry.fit.id;
    out.closing=model.closing;
    out.historical=model.historical;
    out.reference=model.reference;
    out.source=*d.source;
    out.members=d.members;
    out.support_count=static_cast<unsigned>(d.members.size());
    out.decision=d;
    out.model=model;
    out.fit=entry.fit;
    out.authorized_innovation=model.innovation();
    out.fitted_centre=model.fitted.C;
    out.current_centre=model.current.C;
    out.t_ref=entry.fit.reference_pose->centre;
    out.p_L_original=entry.fit.closing_pose->original_local_camera;
    out.local_valid=entry.fit.closing_pose->local_valid;
    out.seed=entry.fit.seed;
    out.supporting_closings.reserve(d.members.size());
    for (auto i:d.members) {
      if (i<models_.size()) { out.supporting_closings.push_back(models_[i].closing); }
    }
    std::sort(out.supporting_closings.begin(),out.supporting_closings.end());
    out.supporting_closings.erase(
      std::unique(out.supporting_closings.begin(),out.supporting_closings.end()),
      out.supporting_closings.end());
    // Bind the first matching mature episode when available.
    for (const auto & ep:episodes_) {
      if (ep.maturity[lane].mature && ep.maturity[lane].representative==model.id) {
        out.episode=ep.id;
        break;
      }
    }
    if (operational_submit_suppressed(out)) {
      out.eligible=false;
      out.reason=last_operational_ && last_operational_->rejected ?
        "unchanged_rejected" : "duplicate_submit";
    }
    return out;
  }
  // Surface the most informative non-eligible state for telemetry.
  for (const auto & row:latest_.decisions) {
    const auto & d=row[lane];
    if (std::string_view(d.state)!="insufficient_support") {
      out.reason=d.state;
      out.decision=d;
      break;
    }
  }
  return out;
}

gmap_loop::LoopProposal build_operational_proposal(
  const OperationalNomination & nomination, uint64_t proposal_id)
{
  gmap_loop::LoopProposal prop;
  const auto & fit=nomination.fit;
  const auto & pose=*fit.closing_pose;
  prop.proposal_id=proposal_id;
  prop.map_lifetime=nomination.seed.lifetime;
  prop.correction_epoch=nomination.seed.correction_epoch;
  prop.closing_keyframe_id=nomination.closing;
  prop.pose_graph_ref_keyframe_id=nomination.reference;
  prop.matched_historical_keyframe_id=static_cast<int64_t>(nomination.historical);
  prop.closing_query_generation=nomination.seed.generation;
  // Use the consensus-evaluated (possibly refreshed) native centre.
  prop.pnp_C_nav=nomination.fitted_centre;
  prop.p_L_original=nomination.p_L_original;
  prop.t_ref_at_verification=nomination.t_ref;
  prop.t_loop=prop.t_ref_at_verification-prop.pnp_C_nav;
  prop.kind=gmap_loop::Kind::Visual;
  prop.source_label="visual_loop";
  prop.closing_kf.keyframe_id=pose.id;
  prop.closing_kf.session_id=pose.session;
  prop.closing_kf.epoch_id=pose.estimator_epoch;
  prop.closing_kf.t_c2n=pose.centre;
  prop.closing_kf.Rn2c=pose.rotation;
  prop.closing_kf.Rr2c=pose.body_to_camera;
  prop.closing_kf.t_c2r=pose.camera_lever;
  prop.closing_kf.t_c2n_local_original=pose.original_local_camera;
  prop.closing_kf.local_original_valid=pose.local_valid;
  prop.closing_kf.radius_uncertainty=fit.radius_m;
  if (pose.image_ms) {
    prop.closing_kf.source_time_ms=*pose.image_ms;
    prop.closing_kf.source_stamp_valid=true;
  }
  // Prefer refreshed coherent landmark geometry when available.
  std::map<uint64_t,Vec> refreshed;
  for (const auto & pair:nomination.model.fixed) {
    refreshed[pair.id.value]=pair.xyz;
  }
  for (auto offset:fit.scored_offsets) {
    if (static_cast<std::size_t>(offset)>=fit.input.size()) { continue; }
    const auto & row=fit.input[static_cast<std::size_t>(offset)];
    prop.inlier_landmark_ids.push_back(LandmarkId{row.landmark});
    prop.inlier_uvs.push_back(row.raw);
    const auto found=refreshed.find(row.landmark);
    prop.inlier_xyz_at_verification.push_back(
      found!=refreshed.end() ? found->second : row.xyz_at_verification);
  }
  gmap_loop::VisualFit visual;
  visual.nav_to_camera=nomination.model.fitted.R;
  visual.input_count=fit.total_input;
  visual.ransac_count=fit.returned_count;
  visual.scored_count=fit.scored_count;
  visual.mean_px=fit.mean_px;
  prop.visual_fit=visual;
  prop.detection_map_sequence=nomination.seed.sequence;
  prop.detection_direct_weight=0;
  gmap_loop::LoopProposal::ConsensusAuthorization auth;
  auth.fit_id=nomination.fit_id;
  auth.selected_closing=nomination.closing;
  auth.supporting_closings=nomination.supporting_closings;
  auth.authorized_innovation_xy=nomination.authorized_innovation;
  auth.authorized_pnp_C_nav=nomination.fitted_centre;
  auth.tau_rel=tau_rel;
  auth.epsilon_mag_m=epsilon_mag;
  auth.correction_epoch=nomination.seed.correction_epoch;
  auth.map_lifetime=nomination.seed.lifetime;
  auth.closing_query_generation=nomination.seed.generation;
  prop.consensus_authorization=std::move(auth);
  return prop;
}
}  // namespace cloop_consensus_shadow
