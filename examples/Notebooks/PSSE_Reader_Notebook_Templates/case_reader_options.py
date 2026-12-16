"""Optional, case-specific Reader modelling policies.

Leave this function empty when the input files contain sufficient information
and the Reader supports the models as supplied. Do not add guessed defaults.
Any override must have a physical/modelling justification in its reason string.
"""


def configure_reader(reader, dpsimpy):
    """Register explicit study-level Reader options for this case, if needed."""

    # Examples only. Uncomment and fill in values only after reviewing the
    # Reader diagnostics and the source model documentation.

    # 1) Dynamic-load representation is a modelling choice, not a RAW default.
    # reader.set_dynamic_load_representation(
    #     dpsimpy.PSSEDynamicLoadRepresentation.ConstantImpedance,
    #     "Study assumption: explain why constant impedance is appropriate."
    # )

    # 2) Explicit zero-sequence leakage policy. L0 is intentionally not inferred.
    # l0_policy = dpsimpy.PSSEL0Policy()
    # l0_policy.kind = dpsimpy.PSSEL0PolicyKind.Zero
    # reader.set_default_l0_policy(l0_policy, "ALL")

    # 3) Explicit generator model-order override.
    # reader.set_generator_model_override(
    #     bus=1,
    #     machine_id="1",
    #     model=dpsimpy.PSSEGeneratorModelKind.VBR4,
    #     reason="Document the source-model limitation and intended reduction."
    # )

    # 4) Supply a source parameter that is genuinely absent from DYR/DYD.
    # reader.set_machine_parameter(
    #     bus=1,
    #     machine_id="1",
    #     parameter="Tq0_t",
    #     value=0.25,
    #     reason="Value taken from the documented case data source."
    # )

    # 5) Explicitly select a representation for an ambiguous generator record.
    # reader.set_generator_representation(
    #     1, "1", dpsimpy.PSSEGeneratorRepresentation.DynamicMachine
    # )

    # 6) Map source controllers only when the reduction is acceptable for the
    #    study. EXST1/ESST1A approximations require an explicit opt-in.
    # map_options = dpsimpy.PSSESourceControllerMapOptions()
    # map_options.use_exciter = True
    # map_options.use_pss = True
    # map_options.allow_approximate_exciters = False
    # mapping_summary = reader.map_source_controllers(map_options)
    # print(mapping_summary.exciters, mapping_summary.stabilizers,
    #       mapping_summary.skipped)

    # 7) A non-zero machine saturation curve is not represented by the native
    #    reduced-order VBR API. Ignore only with an explicit study rationale.
    # reader.set_machine_saturation_policy(
    #     dpsimpy.PSSEMachineSaturationPolicy.IgnoreWithWarning,
    #     "Explain why omitting this saturation curve is acceptable."
    # )

    return reader
