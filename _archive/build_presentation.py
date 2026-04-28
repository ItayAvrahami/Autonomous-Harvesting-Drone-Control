import json
from pathlib import Path

from pptx import Presentation
from pptx.util import Inches, Pt


BASE = Path(__file__).resolve().parent
PLOTS = BASE / "outputs" / "plots"
RESULTS_JSON = BASE / "outputs" / "analysis_results.json"
OUT_DIR = BASE / "presentation"
OUT_FILE = OUT_DIR / "TEVEL_Drone_Control_Presentation.pptx"


def add_bullets_slide(prs, title, bullets):
    slide = prs.slides.add_slide(prs.slide_layouts[1])
    slide.shapes.title.text = title
    tf = slide.shapes.placeholders[1].text_frame
    tf.clear()
    for i, b in enumerate(bullets):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.text = b
        p.level = 0
        p.font.size = Pt(24)


def add_image_slide(prs, title, img_path, bullets=None):
    slide = prs.slides.add_slide(prs.slide_layouts[5])
    slide.shapes.title.text = title
    if bullets:
        box = slide.shapes.add_textbox(Inches(0.5), Inches(1.2), Inches(4.2), Inches(5.8))
        tf = box.text_frame
        tf.clear()
        for i, b in enumerate(bullets):
            p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
            p.text = b
            p.level = 0
            p.font.size = Pt(18)
        slide.shapes.add_picture(str(img_path), Inches(4.8), Inches(1.2), Inches(8.2), Inches(5.8))
    else:
        slide.shapes.add_picture(str(img_path), Inches(0.8), Inches(1.3), Inches(12.0), Inches(5.6))


def add_two_images_slide(prs, title, left_img, right_img, bullets=None):
    slide = prs.slides.add_slide(prs.slide_layouts[5])
    slide.shapes.title.text = title
    top = Inches(1.5)
    if bullets:
        box = slide.shapes.add_textbox(Inches(0.5), Inches(1.1), Inches(12.5), Inches(0.8))
        tf = box.text_frame
        tf.clear()
        text = " | ".join(bullets)
        tf.paragraphs[0].text = text
        tf.paragraphs[0].font.size = Pt(16)
        top = Inches(2.0)
    slide.shapes.add_picture(str(left_img), Inches(0.5), top, Inches(6.2), Inches(4.8))
    slide.shapes.add_picture(str(right_img), Inches(6.8), top, Inches(6.2), Inches(4.8))


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    data = json.loads(RESULTS_JSON.read_text(encoding="utf-8"))
    nm = data["time_domain_second_order_metrics"]
    margins = data["frequency_domain"]
    final_err = data["disturbance"]["final_tip_errors"]
    peak_err = data["disturbance"]["peak_abs_tip_errors_after_2s"]
    damping = data["second_order_model_view"]

    prs = Presentation()
    prs.slide_width = Inches(13.333)
    prs.slide_height = Inches(7.5)

    add_bullets_slide(prs, "Drone Fruit-Picking Control Challenge: Tip Positioning", [
        "Classical cascade control with disturbance analysis",
        "Goal: Bring spoon tip to fruit center with defendable engineering design",
    ])

    add_bullets_slide(prs, "Problem Definition", [
        "Mission objective: control spoon tip position, not only drone center",
        "Arm length L = 0.5 m, fruit radius = 0.04 m",
        "Tip error: e_tip = x_fruit - x_tip",
    ])

    add_bullets_slide(prs, "Why This Is Not Trivial", [
        "Tip is offset from center of mass",
        "x_tip ≈ x + L*theta",
        "Small angle error creates large tip-position error",
        "theta = 0.08 rad (~4.6 deg) -> L*theta = 0.04 m",
    ])

    add_bullets_slide(prs, "Scope and Assumptions", [
        "2D model, one horizontal axis, hover, small angles",
        "Cascade architecture: inner angle loop + outer position loop",
        "Out of scope: full 3D coupling and advanced nonlinear control",
    ])

    add_bullets_slide(prs, "Dynamic Model", [
        "Angle: I*theta_ddot = tau",
        "Horizontal: x_ddot ≈ g*theta",
        "Theta(s)/Tau(s) = 1/(I*s^2), X(s)/Theta(s) = g/s^2",
    ])

    add_bullets_slide(prs, "Controller Design", [
        "Inner PD: Kp_theta = 8.0, Kd_theta = 2.5",
        "Outer PD: Kp_x = 0.8, Kd_x = 0.9",
        "Practical limits included: torque saturation, theta_ref clipping",
    ])

    add_two_images_slide(
        prs,
        "Root Locus Analysis",
        PLOTS / "root_locus_inner_marked.png",
        PLOTS / "root_locus_outer_marked.png",
        bullets=["Inner and outer loop pole migration support stable damped behavior"],
    )

    add_two_images_slide(
        prs,
        "Bode Analysis",
        PLOTS / "bode_inner_marked.png",
        PLOTS / "bode_outer_marked.png",
        bullets=[
            f"Inner PM: {margins['inner']['phase_margin_deg']:.2f} deg, wc: {margins['inner']['wc_phase']:.3f} rad/s",
            f"Outer PM: {margins['outer']['phase_margin_deg']:.2f} deg, wc: {margins['outer']['wc_phase']:.3f} rad/s",
        ],
    )

    add_image_slide(
        prs,
        "Nominal Time-Domain Metrics (Marked)",
        PLOTS / "time_nominal_marked_metrics.png",
        bullets=[
            f"Overshoot: {nm['overshoot_percent']:.2f}%",
            f"Rise time (10-90%): {nm['rise_time_10_90_s']:.2f} s",
            f"Peak time: {nm['peak_time_s']:.2f} s",
            f"Settling time (2%): {nm['settling_time_2pct_s']:.2f} s",
            f"Steady-state error: {nm['steady_state_error']:.4f} m",
        ],
    )

    add_image_slide(
        prs,
        "Damping Interpretation",
        PLOTS / "damping_pole_map.png",
        bullets=[
            f"Dominant damping ratio zeta: {damping['damping_ratio_zeta']}",
            f"Dominant natural frequency wn: {damping['natural_frequency_wn_rad_s']} rad/s",
            f"Damping class: {damping['damping_class']}",
        ],
    )

    add_image_slide(
        prs,
        "Disturbance Scenario: Wind",
        PLOTS / "time_wind_disturbance.png",
        bullets=[
            f"Final e_tip: {final_err['wind']:.4f} m",
            f"Peak |e_tip| after transient start: {peak_err['wind']:.4f} m",
        ],
    )

    add_image_slide(
        prs,
        "Disturbance Scenarios: Torque and Saturation+Noise",
        PLOTS / "time_torque_disturbance.png",
        bullets=[
            f"Torque final e_tip: {final_err['torque']:.4f} m, peak: {peak_err['torque']:.4f} m",
            f"Saturation+noise final e_tip: {final_err['saturation_noise']:.4f} m, peak: {peak_err['saturation_noise']:.4f} m",
            "Saturation+noise figure is included in backup material",
        ],
    )

    add_bullets_slide(prs, "Success Criterion and Discussion", [
        "Criterion: |e_tip| <= 0.04 m",
        f"Nominal final |e_tip| = {abs(nm['steady_state_error']):.4f} m (well within criterion scale)",
        "Steady-state accuracy is strong; transient disturbance peaks still exceed fruit radius",
        "Next tuning target: stronger transient disturbance rejection",
    ])

    add_bullets_slide(prs, "Conclusion and Next Steps", [
        "Tip-based control formulation is essential for the mission",
        "Cascade PD gives a clear and defendable baseline design",
        "Classical tools (Root Locus + Bode) support stability/performance claims",
        "Next: improve robustness and extend toward 2-axis/3D validation",
    ])

    prs.save(str(OUT_FILE))
    print(f"Saved presentation: {OUT_FILE}")


if __name__ == "__main__":
    main()
