"""Connect the two public commands to the published study outputs."""


MOTION_TABLES = (
    ("optics/optical_summary.csv", "optical_summary.csv", ("case", "tiles", "mode")),
    ("optics/paired_bus.csv", "paired_bus.csv", ("seed",)),
    ("optics/sensitivity.csv", "optical_sensitivity.csv", ("case", "condition")),
    ("optics/noise_limits_summary.csv", "noise_limits.csv", ("case", "pairwise_noise_correlation")),
    ("mount_and_allocation/mount_summary.csv", "mount_summary.csv", ("case", "mount")),
    ("mount_and_allocation/allocation_choices.csv", "allocation_choices.csv", ("seed", "case", "time_s")),
    ("controller_normalized/heldout_packet_summary.csv", "packet_summary.csv",
     ("variant", "cap", "group_type", "group", "method")),
    ("controller_normalized/paired_ridge_advantage.csv", "paired_ridge_advantage.csv",
     ("variant", "method", "reference", "sampled_delivery")),
    ("controller_normalized/heldout_calibration_error.csv", "calibration_error.csv", ("method", "subset")),
    ("controller_cost_matched/heldout_summary.csv", "cost_matched_summary.csv", ("budget_anchor", "method")),
    ("controller_cost_matched/heldout_paired_differences.csv", "cost_matched_intervals.csv",
     ("budget_anchor", "reference", "sampled_delivery")),
)
DAYLIGHT_TABLES = (
    ("optics/glare_optical_summary.csv", "optical_summary.csv", ("exposure", "tiles", "mode")),
    ("controller/heldout_summary.csv", "packet_summary.csv", ("exposure", "operating_point", "method")),
    ("controller/heldout_paired_comparisons.csv", "paired_comparisons.csv",
     ("exposure", "operating_point", "reference")),
    ("controller/holdout_calibration_errors.csv", "calibration_error.csv", ("method", "subset")),
    ("controller/shade_transition_diagnostic.csv", "shade_transition.csv", ("window", "method")),
)
CONFIRMATION_TABLES = (
    ("optics/glare_optical_summary.csv", "confirmation_optical_summary.csv", ("exposure", "tiles", "mode")),
    ("controller/heldout_summary.csv", "confirmation_packet_summary.csv", ("method",)),
    ("controller/heldout_paired_comparisons.csv", "confirmation_paired_comparisons.csv", ("reference",)),
)


def compact(destination, reference, binary, execute, verify_csv):
    execute("compact_signalized.study_traffic", "--out", destination, *binary)
    for module in ("study_optics", "study_mount", "study_noise"):
        execute(f"compact_signalized.{module}", destination)
    execute("compact_signalized.study_controller", destination)
    execute("compact_signalized.study_resource_match", destination)
    execute("compact_signalized.study_verify", destination)
    for actual, expected, keys in MOTION_TABLES:
        verify_csv(destination / actual, reference / expected, keys)


def daylight(destination, reference, binary, execute, verify_csv):
    destination.mkdir()
    primary, confirmation = destination / "primary", destination / "confirmation"
    execute("compact_signalized.glare_replay", "--out", primary, *binary)
    execute("compact_signalized.glare_optics", primary)
    execute("compact_signalized.glare_control", primary)
    execute("compact_signalized.glare_replay", "--out", confirmation, "--confirm", *binary)
    execute("compact_signalized.glare_optics", confirmation)
    execute("compact_signalized.glare_confirm", primary, confirmation)
    execute("compact_signalized.glare_verify", primary, confirmation)
    for run, tables in ((primary, DAYLIGHT_TABLES), (confirmation, CONFIRMATION_TABLES)):
        for actual, expected, keys in tables:
            verify_csv(run / actual, reference / expected, keys)
