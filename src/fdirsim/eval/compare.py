"""Paired comparison of two arms flown on identical scenarios (rules: docs/EVALUATION.md, amendment A2).

python -m fdirsim.eval.compare results/<baseline> results/<fdir> --out docs/PHASE2_RESULTS.md --title "..."
Differences are FDIR minus baseline with a bootstrap over seeds (runs sharing a seed are not independent).
"""
from __future__ import annotations

import argparse
import json
from math import comb
from pathlib import Path

import numpy as np
import pandas as pd

from fdirsim.eval.report import fp, summary_rows
from fdirsim.scenario.schema import REPO_ROOT

NB = 10_000


def mcnemar(b_only, f_only):
    """Exact two-sided p for discordant pairs (lost only in the baseline / only with FDIR)."""
    n, k = b_only + f_only, min(b_only, f_only)
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, i) for i in range(k + 1)) / 2**n)


def paired_diff(m, col, scale=1.0):
    """Mean FDIR - baseline over pairs, 95 % cluster-bootstrap interval over seeds."""
    d = (m[f"{col}_f"].astype(float) - m[f"{col}_b"].astype(float)) * scale
    ok = d.notna()
    g = pd.DataFrame({"seed": m.seed_b[ok], "d": d[ok]}).groupby("seed").d.agg(["sum", "count"])
    s, c = g["sum"].values, g["count"].values
    rng = np.random.default_rng(0)
    idx = rng.integers(0, len(g), (NB, len(g)))
    b = s[idx].sum(1) / c[idx].sum(1)
    return float(s.sum() / c.sum()), float(np.percentile(b, 2.5)), float(np.percentile(b, 97.5))


def dfmt(t, unit="pp", d=1):
    return f"{t[0]:+.{d}f} [{t[1]:+.{d}f}, {t[2]:+.{d}f}] {unit}"


def headline(m, b, f, w):
    sb, sf = summary_rows(b), summary_rows(f)
    mf = m[m.category_b != "none"]
    w("| Metric | Baseline | FDIR | Paired difference |\n|---|---|---|---|")
    bo, fo = int((mf.lost_b & ~mf.lost_f).sum()), int((~mf.lost_b & mf.lost_f).sum())
    mf = mf.assign(surv_b=~mf.lost_b, surv_f=~mf.lost_f)
    w(f"| **Mission survival** | {fp(sb['survival'])} | {fp(sf['survival'])} | {dfmt(paired_diff(mf, 'surv', 100))}; "
      f"saved {bo}, newly lost {fo}, McNemar p = {mcnemar(bo, fo):.3g} |")
    w(f"| **Science time lost vs twin (mean)** | {fp(sb['sci_lost_frac'])} | {fp(sf['sci_lost_frac'])} | "
      f"{dfmt(paired_diff(mf, 'science_lost_frac', 100))} |")
    w(f"| Fault detected on board | {fp(sb['detected'])} | {fp(sf['detected'])} | {dfmt(paired_diff(mf, 'detected', 100))} |")
    w(f"| Time to detect, on board (median of detected) | {fp(sb['t_detect_min'], False)} min | {fp(sf['t_detect_min'], False)} min | different run sets, not paired |")
    both = mf[mf.detected_b.astype(bool) & mf.detected_f.astype(bool)]
    if len(both):
        w(f"| ... on the {len(both)} runs both detect (median) | {both.t_detect_s_b.median() / 60:.1f} min | {both.t_detect_s_f.median() / 60:.1f} min | "
          f"median difference {((both.t_detect_s_f - both.t_detect_s_b) / 60).median():+.1f} min |")
    w(f"| Correct isolation, subsystem (of detected) | {fp(sb['iso_sub'])} | {fp(sf['iso_sub'])} | |")
    w(f"| Correct isolation, component (of detected) | {fp(sb['iso_comp'])} | {fp(sf['iso_comp'])} | |")
    w(f"| Runs with an outage of 5 min or more | {sb['n_disrupted']} / {len(mf)} | {sf['n_disrupted']} / {len(mf)} | {dfmt(paired_diff(mf, 'disrupted', 100))} |")
    w(f"| Recovered within the run (of disrupted) | {fp(sb['recovered'])} | {fp(sf['recovered'])} | |")
    w(f"| Time to recover (median of recovered) | {fp(sb['t_recover_h'], False, 2)} h | {fp(sf['t_recover_h'], False, 2)} h | |")
    for s in ("false_safe_per_day",):
        w(f"| False safe-mode entries per fault-free orbit-day | {sb[s][0]:.3f} ({sb[s][1]} in {sb[s][2]:.1f} d) | {sf[s][0]:.3f} ({sf[s][1]} in {sf[s][2]:.1f} d) | |")
    fd = f.declared_false.sum()
    w(f"| False fault declarations per orbit-day, all runs | n/a | {fd / len(f):.3f} ({int(fd)} in {len(f)} d; {int(f.declared_true.sum())} true) | |")
    w(f"| Unplanned OBC resets beyond injected ones | {extra_resets(b)} | {extra_resets(f)} | |\n")


def extra_resets(d):
    return int(sum(sum(1 for x in r.split(",") if x and x != "fault:obc_reset") for r in d.reset_reasons.fillna("")))


def render(rb: Path, rf: Path, title: str) -> str:
    b, f = pd.read_parquet(rb / "runs.parquet"), pd.read_parquet(rf / "runs.parquet")
    L = []
    w = L.append
    assert len(b) == len(f) and set(b.run_id) == set(f.run_id), "arms were not flown on the same scenarios"
    for k in ("seed", "contact", "fault_types", "onset_t"):
        j = b.set_index("run_id")[k].fillna(-1), f.set_index("run_id")[k].fillna(-1)
        assert (j[0] == j[1].reindex(j[0].index)).all(), f"scenario mismatch in {k}"
    # science lost is measured against the BASELINE twin for both arms: one common reference
    tw = b[b.category == "none"].set_index("run_id").science_s
    # ... unless the baseline twin was itself lost: it then sets no reference, and the FDIR twin is used (stated in the report)
    tl = b[b.category == "none"].set_index("run_id").lost.astype(bool)
    swapped = sorted(tl[tl].index)
    if swapped:
        tw = tw.where(~tl, f[f.category == "none"].set_index("run_id").science_s)
    for d in (b, f):
        ref = d.twin_id.map(tw)
        d["science_lost_s"] = ref - d.science_s
        d["science_lost_frac"] = d.science_lost_s / ref
    m = b.merge(f, on="run_id", suffixes=("_b", "_f"))
    mb, mf_ = (json.loads((r / "manifest.json").read_text()) for r in (rb, rf))
    w(f"# {title}\n")
    w(f"Generated by `python -m fdirsim.eval.compare {rb.relative_to(REPO_ROOT)} {rf.relative_to(REPO_ROOT)}`. "
      f"Baseline {mb['n_scored']}/{mb['n_runs']} and FDIR {mf_['n_scored']}/{mf_['n_runs']} runs scored; run errors: "
      f"{(mb['errors'] + mf_['errors']) or 'none'}. Same scenarios in both arms. Brackets are 95 % intervals. "
      "Definitions and comparison rules: `docs/EVALUATION.md`.\n")
    if swapped:
        w(f"Science reference: the baseline no-fault twin was itself lost in {', '.join(swapped)}; "
          "the FDIR twin of the same day is the reference there, for both arms.\n")
    w("## Headline (all faulted runs)\n")
    headline(m, b, f, w)

    w("## Every mission loss, either arm\n")
    q = m[m.lost_b | m.lost_f]
    if len(q):
        w("| Run | contact | faults | baseline | FDIR |\n|---|---|---|---|---|")
        for _, r in q.sort_values("run_id").iterrows():
            w(f"| {r.run_id} | {r.contact_b} | {r.fault_types_b} | {r.loss_reasons_b or 'survived'} | {r.loss_reasons_f or 'survived'} |")
    w("")
    w("## By contact configuration\n")
    w("| Contact | survival base / FDIR | science lost base / FDIR | paired science difference |\n|---|---|---|---|")
    for c in ("normal", "sparse", "degraded"):
        g = m[(m.contact_b == c) & (m.category_b != "none")]
        w(f"| {c} | {100 * (1 - g.lost_b.mean()):.1f} % / {100 * (1 - g.lost_f.mean()):.1f} % | {100 * g.science_lost_frac_b.mean():.1f} % / "
          f"{100 * g.science_lost_frac_f.mean():.1f} % | {dfmt(paired_diff(g, 'science_lost_frac', 100))} |")
    w("\n## By fault type (single-fault runs)\n")
    w("| Fault | n | lost b/F | detected b/F | component right (FDIR) | median t_detect b / F [min] | outage b/F | science lost b / F |\n|---|---|---|---|---|---|---|---|")

    def md(x):
        x = x.dropna() / 60
        return f"{x.median():.1f}" if len(x) else "-"
    for ft, g in sorted(m[m.category_b == "single"].groupby("fault_types_b")):
        w(f"| {ft} | {len(g)} | {int(g.lost_b.sum())}/{int(g.lost_f.sum())} | {int(g.detected_b.sum())}/{int(g.detected_f.sum())} | "
          f"{int(g.iso_component_ok_f.eq(True).sum())} | {md(g.t_detect_s_b)} / {md(g.t_detect_s_f)} | "
          f"{int(g.disrupted_b.sum())}/{int(g.disrupted_f.sum())} | {100 * g.science_lost_frac_b.mean():.1f} % / {100 * g.science_lost_frac_f.mean():.1f} % |")
    g = m[m.category_b == "multi"]
    w(f"\n## Multi-fault runs (n = {len(g)})\n")
    w(f"Survival {100 * (1 - g.lost_b.mean()):.1f} % / {100 * (1 - g.lost_f.mean()):.1f} %; science lost {100 * g.science_lost_frac_b.mean():.1f} % / "
      f"{100 * g.science_lost_frac_f.mean():.1f} % (difference {dfmt(paired_diff(g, 'science_lost_frac', 100))}).\n")
    g = m[m.category_b == "none"]
    w(f"## No-fault twins (n = {len(g)})\n")
    w(f"Science time {g.science_s_b.mean() / 3600:.3f} h (baseline) / {g.science_s_f.mean() / 3600:.3f} h (FDIR); safe entries after commissioning "
      f"{int(g.false_safe_b.sum())} / {int(g.false_safe_f.sum())}; fault declarations with FDIR {int((g.declared_false_f + g.declared_true_f).sum())}.\n")
    g = f[f.declared_false > 0]
    w("## False declarations\n")
    w("None." if not len(g) else "| Run | faults injected | wrong component(s) declared | count |\n|---|---|---|---|")
    for _, r in g.iterrows():
        w(f"| {r.run_id} | {r.fault_types or '(none)'} | {r.declared_false_kinds} | {int(r.declared_false)} |")
    w("\n## Without `obc_reset` runs (operator-model sensitivity)\n")
    keep = ~m.fault_types_b.str.contains("obc_reset")
    g = m[keep & (m.category_b != "none")]
    w(f"{len(g)} faulted runs: science lost {100 * g.science_lost_frac_b.mean():.1f} % / {100 * g.science_lost_frac_f.mean():.1f} %, "
      f"difference {dfmt(paired_diff(g, 'science_lost_frac', 100))}.\n")
    w("## Without `st_frozen` runs (EVALUATION.md, A4 item 6)\n")
    g = m[~m.fault_types_b.str.contains("st_frozen") & (m.category_b != "none")]
    bo, fo = int((g.lost_b & ~g.lost_f).sum()), int((~g.lost_b & g.lost_f).sum())
    w(f"{len(g)} faulted runs: missions lost {int(g.lost_b.sum())} / {int(g.lost_f.sum())} (saved {bo}, newly lost {fo}, McNemar p = {mcnemar(bo, fo):.3g}); "
      f"science lost {100 * g.science_lost_frac_b.mean():.1f} % / {100 * g.science_lost_frac_f.mean():.1f} %, "
      f"difference {dfmt(paired_diff(g, 'science_lost_frac', 100))}.\n")
    return "\n".join(L)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("base")
    ap.add_argument("fdir")
    ap.add_argument("--out", required=True)
    ap.add_argument("--title", default="Phase 2: FDIR vs baseline")
    ap.add_argument("--notes", default=None, help="hand-written markdown appended after the generated tables")
    a = ap.parse_args()
    r = [REPO_ROOT / x if not Path(x).is_absolute() else Path(x) for x in (a.base, a.fdir)]
    txt = render(*r, a.title)
    if a.notes:
        txt += "\n" + Path(a.notes).read_text()
    Path(a.out).write_text(txt)
    print(txt)
