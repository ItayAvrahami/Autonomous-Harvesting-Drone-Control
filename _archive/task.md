# TEVEL Upgrade Task Tracker

> Scope: interview-strength engineering upgrade (simulation-first, production-aware, no hardware claims).

## 0) Guardrails (must stay true)
- [ ] Keep assignment core: equations of motion + classical control tools + realistic disturbances.
- [ ] No “deployment-ready” claims; only “simulation-proven + production-aware reasoning”.
- [ ] Every new section must improve interview defensibility.

---

## 1) Phase 1 — Physics credibility envelope

### 1.1 Report additions
- [ ] Add explicit validity bounds for small-angle linearization.
- [ ] Add decoupling validity assumptions (X/Y coupling limits).
- [ ] Add parameter sensitivity slices (mass, inertia, motor authority, surrogate flexibility).
- [ ] Add “what breaks first” narrative when assumptions are violated.

### 1.2 Artifacts / files
- [ ] Update `outputs/FULL_DESIGN_REPORT.md` with Phase 1 section.
- [ ] Add/refresh supporting plots in `outputs/plots/` (2–3 focused figures).

### 1.3 Completion check
- [ ] A reviewer can answer: “where is this model valid, and why?”

---

## 2) Phase 2 — Robustness evidence beyond pass/fail

### 2.1 Disturbance model upgrades
- [ ] Add gust-type disturbance profile (not only simple step).
- [ ] Add bias-drift style disturbance case.
- [ ] Add delay/quantization sweep case.
- [ ] Add actuator asymmetry case.

### 2.2 Evidence structure
- [ ] Build robustness matrix (scenario family × requirement × safety margin).
- [ ] Add uncertainty-aware PM/GM trend notes.
- [ ] Add bandwidth-separation checks under parameter variation.

### 2.3 Artifacts / files
- [ ] Update `outputs/analysis_results.md` with robustness summary.
- [ ] Update `outputs/FULL_DESIGN_REPORT.md` robustness section.
- [ ] If needed, update `tevel_extended_sim.py` disturbance scenarios.
- [ ] If needed, update `tevel_design_comparison.py` for robustness comparison figures.

### 2.4 Completion check
- [ ] A reviewer can answer: “why should I trust this controller beyond nominal runs?”

---

## 3) Phase 3 — Production-thinking addendum (simulation-backed)

### 3.1 Engineering assumptions
- [ ] Add estimator interface assumptions (state availability/noise/latency).
- [ ] Add actuator and mixer assumptions (limits, saturation behavior).
- [ ] Add timing assumptions (control rate, delay budget, update pipeline).

### 3.2 Safety logic framing
- [ ] Define safety monitor triggers in equation/threshold form.
- [ ] Define fallback behavior logic (abort/retreat/hold) as design intent.
- [ ] Add “what we validate next” roadmap (short, honest, non-HIL claim).

### 3.3 Artifacts / files
- [ ] Update `outputs/FULL_DESIGN_REPORT.md` production-thinking section.
- [ ] Update `PRESENTATION_DEFENSE_GUIDE.md` with production-oriented Q&A framing.
- [ ] Update `START_HERE.md` pointers if new sections/artifacts are added.

### 3.4 Completion check
- [ ] A reviewer can answer: “does this candidate think like an engineer, not just a simulator user?”

---

## 4) Cross-file consistency and narrative cleanup
- [ ] Ensure canonical numbers are consistent across report, summary, and presentation docs.
- [ ] Ensure terminology is consistent: tip error, no-crossing, PASS criteria, disturbance naming.
- [ ] Ensure all new claims are backed by either equations, plots, or explicit assumptions.

Files:
- [ ] `outputs/FULL_DESIGN_REPORT.md`
- [ ] `outputs/analysis_results.md`
- [ ] `PRESENTATION_DEFENSE_GUIDE.md`
- [ ] `START_HERE.md`

---

## 5) Final interview package check
- [ ] One short “engineering story” summary exists (problem → design → limits → evidence → next step).
- [ ] The project can be presented in 5–10 minutes with clear tradeoff defense.
- [ ] The package is honest about scope and strong on engineering reasoning.

---

## Status board

| Phase | Owner | Status | Notes |
|---|---|---|---|
| Phase 1 | You + Copilot | ✅ Done | §18 validity envelope + 3 plots |
| Phase 2 | You + Copilot | ✅ Done | §19 robustness matrix, GM=∞ proof, delay/asymmetry analysis |
| Phase 3 | You + Copilot | ✅ Done | §20 production-readiness assumptions and gaps |
| Consistency | You + Copilot | ✅ Done | 3/3 tests green, outer PM 59°→64° fixed everywhere |
| Final package | You + Copilot | ✅ Done | §12 1-2 min narrative + §13 extended Q&A added to defense guide |
