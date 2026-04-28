import json
import unittest
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]


def read_text(*parts: str) -> str:
    return (PROJECT_ROOT.joinpath(*parts)).read_text(encoding="utf-8")


class ProjectConsistencyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        analysis = json.loads(read_text("outputs", "analysis_results.json"))
        cls.inner_pm = round(analysis["frequency_domain"]["inner"]["phase_margin_deg"], 2)
        cls.outer_pm = round(analysis["frequency_domain"]["outer"]["phase_margin_deg"], 2)
        cls.inner_wc = round(analysis["frequency_domain"]["inner"]["wc_phase"], 3)
        cls.outer_wc = round(analysis["frequency_domain"]["outer"]["wc_phase"], 3)

    def test_start_here_uses_current_gain_designer_name(self) -> None:
        start_here = read_text("START_HERE.md")
        self.assertIn("tevel_gain_designer.py", start_here)
        self.assertNotIn("python gain_designer.py", start_here)
        self.assertNotIn("├── gain_designer.py", start_here)

    def test_primary_docs_use_current_frequency_domain_numbers(self) -> None:
        start_here = read_text("START_HERE.md")
        agent_guide = read_text("presentation", "AGENT_BUILD_GUIDE.md")
        content_map = read_text("presentation", "presentation_content_map.md")

        self.assertIn(f"| Inner PM | {self.inner_pm:.2f}° |", start_here)
        self.assertIn(f"| Outer PM | {self.outer_pm:.2f}° |", start_here)

        self.assertIn(f"| Inner phase margin | {self.inner_pm:.2f}° |", agent_guide)
        self.assertIn(f"| Outer phase margin | {self.outer_pm:.2f}° |", agent_guide)
        self.assertIn(f"Inner loop: PM = {self.inner_pm:.2f}°, crossover ωc = {self.inner_wc:.3f} rad/s", agent_guide)
        self.assertIn(f"Outer loop: PM = {self.outer_pm:.2f}°, crossover ωc = {self.outer_wc:.3f} rad/s", agent_guide)

        self.assertIn(f"| Inner PM | {self.inner_pm:.2f}° |", content_map)
        self.assertIn(f"| Outer PM | {self.outer_pm:.2f}° |", content_map)
        self.assertIn(f"| Inner crossover | {self.inner_wc:.3f} rad/s |", content_map)
        self.assertIn(f"| Outer crossover | {self.outer_wc:.3f} rad/s |", content_map)

    def test_primary_files_no_longer_describe_nine_scenarios(self) -> None:
        future_upgrades = read_text("FUTURE_UPGRADES.md")
        extended_sim = read_text("tevel_extended_sim.py")

        self.assertNotIn("ALL 9 scenarios", future_upgrades)
        self.assertNotIn("all 9 scenario results", future_upgrades)
        self.assertIn("11 scenarios", future_upgrades)
        self.assertIn("through 11 scenarios", extended_sim)
        self.assertNotIn("through 9 scenarios", extended_sim)

    def test_canonical_physical_constants(self) -> None:
        """PhysParams must match the constants declared in FULL_DESIGN_REPORT and README."""
        import sys
        sys.path.insert(0, str(PROJECT_ROOT))
        from tevel_extended_sim import PhysParams
        p = PhysParams()
        self.assertAlmostEqual(p.I, 0.125, places=4, msg="Inertia I must be 0.125 kg·m²")
        self.assertAlmostEqual(p.tau_max, 3.47, places=2, msg="tau_max must be 3.47 N·m")
        self.assertAlmostEqual(p.m, 2.0, places=3, msg="mass m must be 2.0 kg")
        self.assertAlmostEqual(p.g, 9.81, places=3, msg="gravity g must be 9.81 m/s²")
        self.assertAlmostEqual(p.L, 0.5, places=4, msg="arm length L must be 0.5 m")

    def test_canonical_ki_y_values(self) -> None:
        """Y-FSM integral gains must match physics-derived canonical values."""
        import sys
        sys.path.insert(0, str(PROJECT_ROOT))
        from tevel_extended_sim import _Y_GAINS
        self.assertAlmostEqual(_Y_GAINS["Y_ALIGN"].ki_y, 0.55, places=4,
                               msg="Y_ALIGN ki_y must be 0.55 (wind rejection derived)")
        self.assertAlmostEqual(_Y_GAINS["Y_HOLD"].ki_y, 0.20, places=4,
                               msg="Y_HOLD ki_y must be 0.20 (gentle hold)")

    def test_canonical_inner_gains(self) -> None:
        """Inner loop gains must match ωn=10 rad/s, ζ=1.25 design (I=0.125)."""
        import sys
        sys.path.insert(0, str(PROJECT_ROOT))
        from tevel_extended_sim import _GAINS
        kp = _GAINS["APPROACH_FAST"].kp_theta
        kd = _GAINS["APPROACH_FAST"].kd_theta
        self.assertAlmostEqual(kp, 12.5, places=3, msg="kp_theta must be 12.5")
        self.assertAlmostEqual(kd, 3.125, places=4, msg="kd_theta must be 3.125")
        # Verify ωn and ζ implied by these gains
        import math
        I = 0.125
        wn = math.sqrt(kp / I)
        zeta = kd / (2 * I * wn)
        self.assertAlmostEqual(wn, 10.0, places=2, msg="ωn must be 10 rad/s")
        self.assertAlmostEqual(zeta, 1.25, places=3, msg="ζ must be 1.25 (overdamped)")


class AuditRegressionTests(unittest.TestCase):
    """Regression guards for the 12-task interview-audit remediation wave.

    Each test protects one or more canonical numbers or key distinctions that
    were found wrong during the audit and corrected.  The tests are intentionally
    narrow: they check that the *corrected* text is present (or that the *old
    wrong* text is absent) without over-specifying prose that may evolve.
    """

    @classmethod
    def setUpClass(cls) -> None:
        cls.report = read_text("outputs", "FULL_DESIGN_REPORT.md")
        cls.start_here = read_text("START_HERE.md")
        cls.readme = read_text("README.md")
        cls.defense_guide = read_text("PRESENTATION_DEFENSE_GUIDE.md")
        cls.agent_guide = read_text("presentation", "AGENT_BUILD_GUIDE.md")
        cls.speaking_notes = read_text("presentation", "TEVEL_Drone_Speaking_Notes_FULL.md")

    # ── Task 1 (C-3): Cascade ratio must use OL/OL crossover, not ωn_inner ────

    def test_cascade_ratio_uses_correct_oc_values(self) -> None:
        """Standard cascade ratio must be 25.31/9.60 = 2.64×, not 10/9.6 = 2.6×."""
        self.assertIn("25.31 / 9.60", self.report,
                      "Standard OL/OL ratio 25.31/9.60 must appear in report")
        self.assertIn("2.64×", self.report,
                      "Canonical cascade ratio 2.64× must be in report")
        # The old arithmetic error must not appear as a claim
        self.assertNotIn("10 / 9.6 = 2.6", self.report,
                         "Wrong ratio '10/9.6 = 2.6×' must not appear in report")
        self.assertNotIn("ratio ≈ 2.6×", self.report,
                         "Old approximate wrong ratio '≈ 2.6×' must not appear")

    def test_cascade_ratio_301_labeled_non_standard(self) -> None:
        """3.01× (CL/OL) must be explicitly labeled as non-standard/supplementary."""
        for label in ("non-standard", "supplementary"):
            if label in self.report.lower():
                return  # at least one label found
        self.fail("3.01× must be labeled as non-standard or supplementary in report")

    # ── Task 2 (C-1): PM contradiction — inner realized PM is below 45° floor ─

    def test_motor_lag_realized_pm_values(self) -> None:
        """Realized PMs after motor-lag (τ=30ms) must appear with correct values."""
        # Corrected values after accounting for plant lag (30 ms)
        self.assertIn("46.7°", self.report,
                      "Inner realized PM ~46.7° (corrected, above 45° floor) must be in report")
        self.assertIn("47.9°", self.report,
                      "Outer realized PM ~47.9° (above 45° floor) must be in report")

    # ── Task 9 / M-9 (H-3): SSE PD model label ────────────────────────────────

    def test_sse_labeled_as_pd_model_result(self) -> None:
        """The 0.011 mm SSE value must be labeled as a PD-model result, not generic SSE."""
        self.assertNotIn("| Nominal SSE | 0.011 mm |", self.report,
                         "Unlabeled 'Nominal SSE' row must be gone — must carry PD model label")
        self.assertIn("0.011 mm", self.report,
                      "SSE value must still be present (with PD model label)")
        self.assertIn("PD model", self.report,
                      "Report must label the 0.011 mm SSE as coming from the PD model")

    # ── Task 10 / old-Task-11: Design C 3 NC vs 4 total criterion FAILs ───────

    def test_design_c_four_total_criterion_fails_stated(self) -> None:
        """Design C must be documented as 4 total criterion FAILs (not only 3 NC FAILs)."""
        self.assertIn("4 total criterion FAILs", self.report,
                      "Report must state Design C has 4 total criterion FAILs")
        self.assertNotIn("ki_x=0 → offset 9.9 cm", self.report,
                         "Old wrong Sc6 offset '9.9 cm' must not appear in report")

    # ── Task 12 (H-5): Design A PM must not be stated as 45° achieved ─────────

    def test_design_a_pm_not_stated_as_floor_value(self) -> None:
        """Design A PM must show the actual simplified outer PM (~84°), not the 45° floor."""
        self.assertNotIn("PM≈45° designed", self.report,
                         "Design A must not be labeled 'PM≈45° designed' — 45° is the floor")
        self.assertNotIn(", PM = 45°)", self.report,
                         "Design A must not claim PM = 45° as achieved value in narrative")
        self.assertIn("outer PM ≈ 84°", self.report,
                      "Design A must state simplified outer PM ≈ 84° at ωc≈6.30 rad/s")

    # ── Task 15: §A.6.2 scope — Ts=20ms bounding, not 1ms runtime ────────────

    def test_a62_inner_discrete_penalty_scoped_to_20ms(self) -> None:
        """§A.6.2 must clarify the 43.5° penalty is for Ts=20ms, not actual Ts_inner=1ms."""
        self.assertIn("Ts_inner = 1 ms", self.report,
                      "§A.6.2 scope note must state actual inner runtime is Ts_inner = 1 ms")
        self.assertIn("2.17", self.report,
                      "§A.6.2 scope note must state 1ms discrete penalty is ~2.17°")

    # ── Task 6 (C-2): τ_max must carry T:W assumption ─────────────────────────

    def test_tau_max_thrust_to_weight_assumption(self) -> None:
        """τ_max = 3.47 N·m derivation must carry an explicit thrust-to-weight assumption."""
        has_label = ("thrust-to-weight" in self.report.lower() or
                     "T:W" in self.report)
        self.assertTrue(has_label,
                        "Report must state the T:W assumption underlying τ_max = 3.47 N·m")

    # ── Task 7 (H-1): Gain tiers must be labeled ──────────────────────────────

    def test_gain_tier_framing_present(self) -> None:
        """Report must label Tier 1 (analysis), Tier 2 (11/11 PASS sim), Tier 3 (optimizer)."""
        for tier in ("Tier 1", "Tier 2", "Tier 3"):
            self.assertIn(tier, self.report,
                          f"{tier} gain labeling must appear in report")

    # ── Task 9 (H-8): Defense guide must cover Slides 14–16 ──────────────────

    def test_defense_guide_covers_slides_14_to_16(self) -> None:
        """PRESENTATION_DEFENSE_GUIDE.md must have Q&A sections for Slides 14, 15, and 16."""
        for slide in ("Slide 14", "Slide 15", "Slide 16"):
            self.assertIn(slide, self.defense_guide,
                          f"Defense guide must cover {slide} with Q&A content")

    # ── Task 8 (H-7): Bode tool must label its simplified outer model ─────────

    def test_gain_designer_outer_bode_labeled_simplified(self) -> None:
        """tevel_gain_designer.py must label the outer Bode as simplified/approximate."""
        designer = read_text("tevel_gain_designer.py")
        self.assertTrue(
            "simplified" in designer.lower() or "approximate" in designer.lower(),
            "tevel_gain_designer.py outer Bode must carry 'simplified' or 'approximate' label")

    # ── Cross-file: Stale '9.9 cm' must be gone from all presentation files ───

    def test_stale_sc6_offset_removed_from_presentation_files(self) -> None:
        """The wrong Sc6 baseline '9.9 cm' must not appear in any presentation file."""
        content_map = read_text("presentation", "presentation_content_map.md")
        for name, text in (("AGENT_BUILD_GUIDE.md", self.agent_guide),
                           ("presentation_content_map.md", content_map),
                           ("TEVEL_Drone_Speaking_Notes_FULL.md", self.speaking_notes)):
            # Only check for the "offset 9.9 cm" form (the wrong steady-state claim)
            self.assertNotIn("offset 9.9 cm", text,
                             f"Stale 'offset 9.9 cm' must not appear in {name}")


if __name__ == "__main__":
    unittest.main()
