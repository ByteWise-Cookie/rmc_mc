// cam_bench.cpp  --  behavioral benchmark for the req_cam cross-direction-hazard redesign.
//
// OLD design (rmc_mc_req_cam.sv:172-180): cross_haz is a standing DEPTH x DEPTH comparator grid,
//   recomputed every cycle: entry i (this cam) is held while ANY valid complement entry shares its
//   line with an OLDER timestamp. O(DEPTH^2) compares/cycle, always on. Correct by construction
//   (continuously re-evaluated) -- used here as the ordering ORACLE and the logic-cost baseline.
//
// NEW design (this study): admit is free (write line/ts/meta into RAM at wr_ptr, no self-compare).
//   One search of the COMPLEMENT cam per admit finds older same-line ops. A single blocking pointer
//   + stall bit are patched into the just-written slot via a follow pointer (stall_ptr trails wr_ptr
//   by one cycle). The complement broadcasts the slot index it issues; a stalled entry whose
//   blocking_ptr matches clears (pulse unstall). O(DEPTH) compares per ADMIT, zero standing.
//
// The bench runs NEW as the live controller. Every issue is checked against the ORACLE (safety: no
// older same-line complement present) and every request must drain (liveness). Issue is rate-gated
// (bank-busy proxy, issue_prob<1) so same-line ops actually co-reside and exercise the hazard logic.
// It compares a NAIVE pointer scheme against a ROBUST one and reports the compare-op reduction.
//
// Shortcomings probed:
//   * multi-blocker: >1 older same-line complement op -> a single pointer must name the YOUNGEST of
//     the older ones (the nearest predecessor), else it unstalls early = ordering violation.
//   * admit/issue race: the chosen blocker is issued the same cycle the dependent is admitted, so the
//     unstall pulse is missed -> orphan stall (waits on a slot that already left) -> deadlock.
//   * slot reuse (ABA): the freed blocker slot is reused; a later unrelated issue of that index
//     falsely unstalls the dependent -> early issue = ordering violation.
//
// build:  g++ -O2 -std=c++17 cam_bench.cpp -o cam_bench && ./cam_bench

#include <cstdio>
#include <cstdint>
#include <vector>
#include <deque>
#include <random>
#include <algorithm>
using namespace std;

enum Dir { RD = 0, WR = 1 };
enum BlockPolicy { BLOCK_OLDEST, BLOCK_YOUNGEST_OF_OLDER };

struct Entry {
  bool     valid=false;
  uint32_t line=0;
  uint64_t ts=0;
  bool     patched=false;   // follow-ptr stall info applied yet
  bool     stall=false;
  int      block=-1;        // complement slot waited on
  uint32_t block_line=0;    // line the blocker had (for robust line-checked unstall)
};

struct Req { Dir dir; uint32_t line; };

struct Metrics {
  long violations=0, deadlocks=0, issued=0, admits=0, cycles=0;
  long orphan_stall=0, aba_unstall=0;
  long cov_noblock=0, cov_single=0, cov_multi=0, cov_race=0, cov_reuse=0, cov_full=0, cov_cross=0, cov_rearm=0;
};

struct Cam {
  int depth; vector<Entry> e;
  bool patch_pending=false; int stall_ptr=-1; bool pend_stall=false; int pend_block=-1; uint32_t pend_bline=0;
  Cam(int d):depth(d),e(d){}
  int  free_slot() const { for(int k=0;k<depth;k++) if(!e[k].valid) return k; return -1; }
  bool full() const { return free_slot()<0; }
};

struct Config {
  BlockPolicy pol;
  bool race_aware;    // at admit, ignore a blocker the complement is issuing THIS cycle
  bool line_checked;  // unstall only if the issued complement entry's line matches the recorded one
  bool rearm;         // on unstall, re-search complement; re-point if an older same-line op remains
  bool cross_admit;   // compare the two same-cycle admits directly (same line, opposite dir)
  double issue_prob;
  double issue_prob1; // per-cam-1 issue prob (0 => use issue_prob); asymmetry forces out-of-age-order drain
  const char* name;
};

static bool oracle_ok(const Cam& other, uint32_t line, uint64_t ts) {
  for (const auto& o: other.e) if (o.valid && o.line==line && o.ts<ts) return false;
  return true;
}

static int search_blocker(const Cam& other, uint32_t line, uint64_t ts, BlockPolicy pol,
                          int skip, int& n_older) {
  int best=-1; uint64_t bt = (pol==BLOCK_OLDEST)?UINT64_MAX:0; n_older=0;
  for (int j=0;j<other.depth;j++) {
    const auto& o=other.e[j];
    if (o.valid && o.line==line && o.ts<ts) {
      if (j==skip) continue;                    // race-aware: this one is leaving this cycle
      n_older++;
      if (pol==BLOCK_OLDEST ? (o.ts<bt) : (o.ts>bt)) { bt=o.ts; best=j; }
    }
  }
  return best;
}

static int pick_issue(const Cam& c) {
  int best=-1; uint64_t bt=UINT64_MAX;
  for (int i=0;i<c.depth;i++){ const auto&x=c.e[i]; if(x.valid&&x.patched&&!x.stall&&x.ts<bt){bt=x.ts;best=i;} }
  return best;
}

// Synchronous model: all decisions are COMBINATIONAL off the start-of-cycle (registered) state;
// nothing mutates until the edge COMMIT at the bottom. This is the only faithful timing: the
// complement op a new admit searches against is still valid_q during the same cycle it issues,
// so the admit/issue race is exposed exactly as in RTL.
static Metrics run(int depth, const vector<Req>& stream, Config cfg, unsigned seed) {
  Metrics m; Cam cam[2]={Cam(depth),Cam(depth)};
  uint64_t ts=1; deque<Req> inq(stream.begin(),stream.end());
  mt19937 g(seed); uniform_real_distribution<double> U(0,1);
  long idle=0; int last_issued[2]={-1,-1};
  auto any_valid=[&](int d){ for(auto&x:cam[d].e) if(x.valid) return true; return false; };

  while (!inq.empty() || any_valid(0) || any_valid(1)) {
    m.cycles++;
    if (m.cycles > (long)stream.size()*(depth+4)+100000) { m.deadlocks++; break; }
    bool progress=false;

    // ---------- COMBINATIONAL (reads start-of-cycle state only) ----------
    // issue grant per cam (rate-gated bank-busy proxy); grant is visible to the complement search
    int isl[2]={-1,-1}; uint32_t iln[2]={0,0};
    for (int d=0; d<2; d++){
      double p = (d==1 && cfg.issue_prob1>0.0) ? cfg.issue_prob1 : cfg.issue_prob;
      if (U(g) > p) continue;
      int s=pick_issue(cam[d]);
      if (s>=0){
        if (!oracle_ok(cam[1-d], cam[d].e[s].line, cam[d].e[s].ts)) m.violations++;
        isl[d]=s; iln[d]=cam[d].e[s].line;
      }
    }
    // admit decision + complement search (blocker still valid_q now; skip the op whose grant is up)
    struct Adm { bool go=false; int slot=-1; Req r; int blk=-1; } adm[2];
    for (int d=0; d<2; d++){ Cam& c=cam[d];
      if (!inq.empty() && inq.front().dir==(Dir)d && !c.full()){
        adm[d].go=true; adm[d].r=inq.front(); inq.pop_front(); adm[d].slot=c.free_slot();
        int skip = cfg.race_aware ? isl[1-d] : -1;          // exclude the op being issued this cycle
        int n_older=0;
        adm[d].blk = search_blocker(cam[1-d], adm[d].r.line, ts /*prospective*/, cfg.pol, skip, n_older);
        // ts here is only compared as "older than new"; every resident op predates this admit
        if (n_older==0) m.cov_noblock++; else if (n_older==1) m.cov_single++; else m.cov_multi++;
        if (adm[d].blk>=0 && isl[1-d]==adm[d].blk) m.cov_race++;
      } else if (c.full() && !inq.empty() && inq.front().dir==(Dir)d) m.cov_full++;
    }
    // cross-admit: both cams admit the same line the same cycle. The d=0 entry gets the smaller ts
    // (older), so the d=1 entry must block on the d=0 slot -- neither saw the other in its search.
    if (cfg.cross_admit && adm[0].go && adm[1].go && adm[0].r.line==adm[1].r.line){
      adm[1].blk = adm[0].slot; m.cov_cross++;
    }

    // ---------- EDGE COMMIT ----------
    // (a) patch last cycle's search result onto the trailed slot (follow pointer)
    for (int d=0; d<2; d++){ Cam& c=cam[d];
      if (c.patch_pending){
        Entry& se = c.e[c.stall_ptr];
        if (se.valid){ se.patched=true; se.stall=c.pend_stall; se.block=c.pend_block; se.block_line=c.pend_bline;
          if (c.pend_stall && c.pend_block>=0){ const Entry& b=cam[1-d].e[c.pend_block];
            if (!(b.valid && b.line==se.line && b.ts<se.ts)) m.orphan_stall++; }  // stalling on a departed op
        }
        c.patch_pending=false;
      }
    }
    // (b) unstall: a complement issue this cycle clears any entry pointing at that slot. Runs after (a)
    //     so a just-patched entry whose blocker issues the same edge is released. With rearm, re-search
    //     the complement for a remaining older same-line op (same-line ops do NOT drain in age order,
    //     so an older-but-delayed op may still be resident) and re-point instead of clearing.
    for (int d=0; d<2; d++) if (isl[d]>=0){ Cam& other=cam[1-d];
      for (auto& x: other.e) if (x.valid && x.stall && x.block==isl[d]){
        if (x.block_line!=iln[d]){ m.aba_unstall++; if (cfg.line_checked) continue; }  // slot reused by other line
        if (cfg.rearm){
          int n=0; int nb = search_blocker(cam[d], x.line, x.ts, cfg.pol, isl[d], n); // exclude the departing op
          if (nb>=0){ x.block=nb; x.block_line=cam[d].e[nb].line; m.cov_rearm++; continue; } // older remains -> re-point
        }
        x.stall=false;
      }
    }
    // (c) free issued slots
    for (int d=0; d<2; d++) if (isl[d]>=0){ cam[d].e[isl[d]]=Entry{}; m.issued++; progress=true; }
    // (d) admit writes + stage next-cycle patch via the follow pointer
    for (int d=0; d<2; d++) if (adm[d].go){ Cam& c=cam[d]; int slot=adm[d].slot;
      bool was_issued=(isl[d]==slot); (void)was_issued;      // can't reuse a slot freed this same edge
      if (slot==last_issued[d]) m.cov_reuse++;              // admitting into a slot freed last cycle
      c.e[slot]=Entry{}; c.e[slot].valid=true; c.e[slot].line=adm[d].r.line; c.e[slot].ts=ts++;
      m.admits++; progress=true;
      c.patch_pending=true; c.stall_ptr=slot; c.pend_stall=(adm[d].blk>=0); c.pend_block=adm[d].blk;
      c.pend_bline=(adm[d].blk>=0)? cam[1-d].e[adm[d].blk].line : 0;
    }
    for (int d=0; d<2; d++) last_issued[d] = isl[d];

    (void)progress; (void)idle;   // liveness is judged by the cycle budget above, not a no-progress
                                   // heuristic: rate-gating legitimately yields many no-progress cycles.
  }
  return m;
}

static vector<Req> gen_stream(int n, int n_lines, unsigned seed){
  mt19937 g(seed); uniform_int_distribution<int> dl(0,n_lines-1), dd(0,1);
  vector<Req> s; s.reserve(n); for(int i=0;i<n;i++) s.push_back({(Dir)dd(g),(uint32_t)dl(g)}); return s;
}

static void add(Metrics& a, const Metrics& b){
  a.violations+=b.violations; a.deadlocks+=b.deadlocks; a.issued+=b.issued; a.admits+=b.admits;
  a.cycles+=b.cycles; a.orphan_stall+=b.orphan_stall; a.aba_unstall+=b.aba_unstall;
  a.cov_noblock+=b.cov_noblock; a.cov_single+=b.cov_single; a.cov_multi+=b.cov_multi;
  a.cov_race+=b.cov_race; a.cov_reuse+=b.cov_reuse; a.cov_full+=b.cov_full;
  a.cov_cross+=b.cov_cross; a.cov_rearm+=b.cov_rearm;
}

static void report(const char* tag, Config cfg, const Metrics& m, int depth){
  long old_ops=(long)depth*depth*m.cycles, new_ops=(long)depth*m.admits;
  printf("%-14s %-26s | viol=%-4ld dead=%-3ld orphan=%-4ld aba=%-4ld issued=%ld\n",
         tag, cfg.name, m.violations, m.deadlocks, m.orphan_stall, m.aba_unstall, m.issued);
  printf("    cov: noblk=%ld single=%ld multi=%ld race=%ld reuse=%ld full=%ld cross=%ld rearm=%ld | "
         "ops OLD=%ld NEW=%ld (%.1fx)\n",
         m.cov_noblock,m.cov_single,m.cov_multi,m.cov_race,m.cov_reuse,m.cov_full,m.cov_cross,m.cov_rearm,
         old_ops,new_ops, new_ops?(double)old_ops/new_ops:0.0);
}

int main(){
  const int DEPTH=24; const int SEEDS=100;
  //                  pol                       race   line   rearm  cross  ip     ip1   name
  Config cfgs[] = {
    { BLOCK_OLDEST,            false, false, false, false, 0.45, 0.0, "oldest" },
    { BLOCK_YOUNGEST_OF_OLDER, false, false, false, false, 0.45, 0.0, "young-only" },
    { BLOCK_YOUNGEST_OF_OLDER, true,  false, false, false, 0.45, 0.0, "young+race" },
    { BLOCK_YOUNGEST_OF_OLDER, true,  false, false, true,  0.45, 0.0, "young+race+cross" },
    { BLOCK_YOUNGEST_OF_OLDER, true,  false, true,  true,  0.45, 0.0, "CORRECT(race+rearm+cross)" },
  };
  printf("=== ISOLATION: 300 reqs, 6 lines, issue_prob=0.45, %d seeds ===\n", SEEDS);
  for (auto c : cfgs){ Metrics a{};
    for (unsigned s=0;s<SEEDS;s++){ auto st=gen_stream(300,6,s+7); add(a, run(DEPTH,st,c,s)); }
    report("rand", c, a, DEPTH); }

  printf("\n=== ISOLATION heavy: 300 reqs, 2 lines, issue_prob=0.30, %d seeds ===\n", SEEDS);
  for (auto c : cfgs){ c.issue_prob=0.30; Metrics a{};
    for (unsigned s=0;s<SEEDS;s++){ auto st=gen_stream(300,2,s+7); add(a, run(DEPTH,st,c,s)); }
    report("heavy", c, a, DEPTH); }

  // ADVERSARIAL: strongly asymmetric per-cam issue rates on 1 line -> same-line complement ops are
  // forced to drain out of age order. Does cross+race WITHOUT rearm now violate? (if yes, rearm is
  // necessary; if still 0, rearm is provably unneeded given cross+race.)
  printf("\n=== ADVERSARIAL: 400 reqs, 1 line, cam0 ip=0.9 cam1 ip=0.08, %d seeds ===\n", SEEDS);
  Config no_rearm{ BLOCK_YOUNGEST_OF_OLDER, true, false, false, true, 0.9, 0.08, "cross+race (no rearm)" };
  Config w_rearm { BLOCK_YOUNGEST_OF_OLDER, true, false, true,  true, 0.9, 0.08, "CORRECT (+rearm)" };
  Metrics anr{}, awr{};
  for (unsigned s=0;s<SEEDS;s++){ auto st=gen_stream(400,1,s+7);
    add(anr, run(DEPTH,st,no_rearm,s)); add(awr, run(DEPTH,st,w_rearm,s)); }
  report("adv", no_rearm, anr, DEPTH);
  report("adv", w_rearm,  awr, DEPTH);
  // swap the asymmetry
  Config no_rearm2=no_rearm, w_rearm2=w_rearm; no_rearm2.issue_prob=0.08; no_rearm2.issue_prob1=0.9;
  w_rearm2.issue_prob=0.08; w_rearm2.issue_prob1=0.9;
  Metrics anr2{}, awr2{};
  for (unsigned s=0;s<SEEDS;s++){ auto st=gen_stream(400,1,s+7);
    add(anr2, run(DEPTH,st,no_rearm2,s)); add(awr2, run(DEPTH,st,w_rearm2,s)); }
  report("adv-swap", no_rearm2, anr2, DEPTH);
  report("adv-swap", w_rearm2,  awr2, DEPTH);

  // SWEEP: the minimal correct scheme across depth x issue_prob x contention. viol/dead MUST be 0.
  printf("\n=== SWEEP (minimal correct = young+race+cross): viol/dead must be 0 ===\n");
  printf("%-6s %-7s %-6s %-6s %-6s %-9s %-9s %s\n","scen","depth","ip","viol","dead","admits","cycles","reduction");
  int depths[]={8,16,24,32}; double probs[]={0.3,0.6,0.9};
  double red_min=1e18, red_max=0;
  for (int si=0; si<2; si++){ int nlines = si? 2:6; const char* sn = si?"heavy":"rand";
    for (int dp : depths) for (double pp : probs){
      Config c{ BLOCK_YOUNGEST_OF_OLDER, true, false, false, true, pp, 0.0, "min-correct" };
      Metrics a{};
      for (unsigned s=0;s<50;s++){ auto st=gen_stream(300,nlines,s+7); add(a, run(dp,st,c,s)); }
      double red = (double)dp*dp*a.cycles / ((double)dp*a.admits);
      if (red<red_min) red_min=red; if (red>red_max) red_max=red;
      printf("%-6s %-7d %-6.1f %-6ld %-6ld %-9ld %-9ld %.1fx\n",
             sn, dp, pp, a.violations, a.deadlocks, a.admits, a.cycles, red);
    }
  }
  printf("reduction range over sweep: %.1fx .. %.1fx\n", red_min, red_max);
  return 0;
}
