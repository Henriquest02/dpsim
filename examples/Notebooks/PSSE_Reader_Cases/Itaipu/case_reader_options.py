"""Case-specific Reader modelling policies for Itaipu (Brazilian Seven Bus System).

Every policy below is grounded in the supplied PSS/E RAW/DYR files
(`Brazilian_7_bus_Equiv_Model.{RAW,dyr}`) or documents an explicit DPsim API
requirement where the source format does not define a parameter.
"""


def configure_reader(reader, dpsimpy):
    """Register explicit study-level Reader options for the Itaipu 7-bus benchmark."""
    # 1) Voltage bases: RAW already defines 500 kV and 765 kV bases.
    reader.require_valid_voltage_bases(1.0)

    # 2) Transformer impedance reference: higher-voltage (765 kV) winding.
    reader.set_transformer_reference_winding_policy(
        dpsimpy.PSSETransformerReferencePolicy.HigherVoltage
    )

    # 3) Zero-sequence inductance L0 is absent from PSS/E DYR records.
    #    Use each machine's own DYR leakage reactance Xl (0.15 pu for G1-G3,
    #    0.18 pu for G4 and G7).
    l0_policy = dpsimpy.PSSEL0Policy()
    l0_policy.kind = dpsimpy.PSSEL0PolicyKind.FromXl
    reader.set_default_l0_policy(l0_policy, "ALL")

    # 4) All 5 machines use GENSAE (5th-order salient-pole) which has no
    #    independent q-axis transient circuit (Xq_t, Tq0_t). Pass each
    #    machine's own DYR Xq and Tq0_s for the DPsim VBR5 API.
    for generator in reader.generators:
        if generator.status != 1:
            continue
        gensae = reader.find_dynamic_model(generator.bus, generator.id, "GENSAE")
        if gensae is not None:
            params = list(gensae.parameters)
            reader.set_machine_parameter(
                generator.bus,
                generator.id,
                "Xq_t",
                float(params[6]),
                "GENSAE salient-pole identity: Xq_t = source DYR Xq for DPsim VBR5 API.",
            )
            reader.set_machine_parameter(
                generator.bus,
                generator.id,
                "Tq0_t",
                float(params[2]),
                "GENSAE lacks an independent Tq0_t; pass source DYR Tq0_s for DPsim VBR5 API.",
            )

    # 5) GENSAE records carry S1=0.001, S12=0.010 in the DYR file. DPsim's
    #    reduced-order VBR API does not represent magnetic saturation curves.
    reader.set_machine_saturation_policy(
        dpsimpy.PSSEMachineSaturationPolicy.IgnoreWithWarning,
        "DPsim reduced-order VBR machines do not model PSS/E S1/S12 magnetic saturation.",
    )

    # 6) Map all DYR SEXS exciters (G1-G4, G7) and IEEEST stabilizers (G1-G4)
    #    directly from the source records (exact transfer-function mapping,
    #    with Tr=0 since SEXS has no transducer filter).
    map_options = dpsimpy.PSSESourceControllerMapOptions()
    map_options.use_exciter = True
    map_options.use_pss = True
    map_options.simple_exciter_tr = 0.0
    map_options.allow_approximate_exciters = False
    reader.map_source_controllers(map_options)

    # 7) Dynamic loads: RAW/DYR do not define dynamic load models.
    reader.set_dynamic_load_representation(
        dpsimpy.PSSEDynamicLoadRepresentation.ConstantImpedance,
        "Itaipu dynamic study: represent RAW loads as constant impedance at solved PF voltage.",
    )

    return reader
