"""Case-specific Reader modelling policies for Four Generator (Kundur Two-Area).

Supports all three supplied source variants (`TGR`, `PSSmod`, `PSSori`) of
`Benchmark_4ger_33_2015.{RAW,dyr,dyd}` using parameters read directly from the
active case files.
"""


def configure_reader(reader, dpsimpy):
    """Register explicit study-level Reader options for the Four Generator benchmark."""
    # 1) Voltage bases: RAW already defines 20 kV (generators) and 230 kV (network).
    reader.require_valid_voltage_bases(1.0)

    # 2) Transformer impedance reference: higher-voltage (230 kV) winding.
    reader.set_transformer_reference_winding_policy(
        dpsimpy.PSSETransformerReferencePolicy.HigherVoltage
    )

    # 3) Zero-sequence inductance L0 is absent from PSS/E GENROE records.
    #    SP/DP are positive-sequence single-phase domains (Zero). For EMT, use
    #    each machine's own DYR leakage reactance Xl (0.20 pu).
    zero_l0 = dpsimpy.PSSEL0Policy()
    zero_l0.kind = dpsimpy.PSSEL0PolicyKind.Zero
    reader.set_default_l0_policy(zero_l0, "SP")
    reader.set_default_l0_policy(zero_l0, "DP")

    emt_l0 = dpsimpy.PSSEL0Policy()
    emt_l0.kind = dpsimpy.PSSEL0PolicyKind.FromXl
    reader.set_default_l0_policy(emt_l0, "EMT")

    # 4) GENROE records carry S1=0.0392, S12=0.2672 in the DYR file. DPsim's
    #    reduced-order VBR API does not represent magnetic saturation curves.
    reader.set_machine_saturation_policy(
        dpsimpy.PSSEMachineSaturationPolicy.IgnoreWithWarning,
        "DPsim reduced-order VBR machines do not model PSS/E S1/S12 magnetic saturation.",
    )

    # 5) Map ESST1A exciters and IEEEST stabilizers natively from the DYR records.
    #    In the TGR variant TC=1.0 s (p[5]) and TB=10.0 s (p[6]); in PSSmod/PSSori
    #    TC=1.0 s and TB=1.0 s with 4 IEEEST stabilizers. Because TA=0.0 s in the
    #    source DYR and DPsim ExciterStatic requires Te > 0, apply the minimal
    #    controller numerical regularization minimum_exciter_te_s = 1e-3 s.
    map_options = dpsimpy.PSSESourceControllerMapOptions()
    map_options.use_exciter = True
    map_options.use_pss = True
    map_options.allow_approximate_exciters = True
    reader.map_source_controllers(map_options)

    ctrl_opts = dpsimpy.PSSEControllerNumericalOptions()
    ctrl_opts.minimum_exciter_te_s = 1e-3
    reader.set_controller_numerical_options(ctrl_opts)

    # 6) Dynamic loads: replaces PSLF WLWSCC load characteristic with native
    #    constant-impedance loads parameterized at the solved PF voltage.
    reader.set_dynamic_load_representation(
        dpsimpy.PSSEDynamicLoadRepresentation.ConstantImpedance,
        "Four Generator dynamic study: represent RAW loads as constant impedance at solved PF voltage.",
    )

    return reader
