"""Case-specific Reader modelling policies for 3MIB (Three Machines Infinite Bus).

Every policy below is grounded in the supplied PSS/E RAW/DYR and PSLF DYD files
(`ThreeMIB_Benchmark_System.{RAW,dyr,dyd}`) or documents an explicit DPsim API
requirement where the source format does not define a parameter.
"""


def configure_reader(reader, dpsimpy):
    """Register explicit study-level Reader options for the 3MIB benchmark."""
    # 1) Voltage bases: RAW already defines 18 kV (generator) and 500 kV (network).
    reader.require_valid_voltage_bases(1.0)

    # 2) Transformer impedance reference: higher-voltage (500 kV) winding.
    reader.set_transformer_reference_winding_policy(
        dpsimpy.PSSETransformerReferencePolicy.HigherVoltage
    )

    # 2b) The two 500 kV transmission lines in ThreeMIB_Benchmark_System.RAW
    #     have R=0 and B=0. Without a minimal series resistance and shunt
    #     capacitance, the dynamic MNA matrix for PiLine becomes numerically
    #     singular. Use the explicit 3MIB study regularization values.
    net_opts = dpsimpy.PSSENumericalOptions()
    net_opts.minimum_line_resistance_pu = 1e-6
    net_opts.line_capacitance_f = 1e-8
    reader.set_numerical_options(net_opts)

    # 3) Bus 6 has GENCLS (H=0) on the type-3 slack bus: the benchmark models
    #    bus 6 explicitly as an ideal infinite bus (NetworkInjection).
    reader.set_generator_representation(
        6, "1", dpsimpy.PSSEGeneratorRepresentation.NetworkInjection
    )

    # 4) Zero-sequence inductance L0 is absent from PSS/E DYR records.
    #    Use each machine's own DYR leakage reactance Xl (0.28 pu for G1/G2,
    #    0.266 pu for G3).
    l0_policy = dpsimpy.PSSEL0Policy()
    l0_policy.kind = dpsimpy.PSSEL0PolicyKind.FromXl
    reader.set_default_l0_policy(l0_policy, "ALL")

    # 5) GENSAE (buses 1 and 2) is a 5th-order salient-pole model with no
    #    independent q-axis transient circuit (Xq_t, Tq0_t), whereas DPsim's
    #    shared VBR5 operational-parameter setter requires both arguments.
    #    Use the machine's own DYR Xq and Tq0_s (unused by SG5Order equations).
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

    # 6) GENSAE (S1=0.087, S12=0.257) and GENROE (S1=0.130, S12=1.067) carry
    #    non-zero magnetic saturation in the DYR file. DPsim's reduced-order
    #    VBR machine API does not represent saturation curves.
    reader.set_machine_saturation_policy(
        dpsimpy.PSSEMachineSaturationPolicy.IgnoreWithWarning,
        "DPsim reduced-order VBR machines do not model PSS/E S1/S12 magnetic saturation.",
    )

    # 7) Map the DYR SCRX exciters (G1/G2 Ka=100, G3 Ka=150) directly from the
    #    source records into ExciterStatic. SCRX has no transducer lag (Tr=0).
    #    Note: the DYD file marks IEEEST at buses 1 and 2 out of service, so no
    #    PSS or governor is added.
    map_options = dpsimpy.PSSESourceControllerMapOptions()
    map_options.use_exciter = True
    map_options.use_pss = True
    map_options.simple_exciter_tr = 0.0
    map_options.allow_approximate_exciters = True
    reader.map_source_controllers(map_options)

    # 8) Dynamic loads: RAW only specifies static PQ loads (and PSLF WLWSCC/BLWSCC
    #    load characteristics are not natively implemented in DPsim).
    reader.set_dynamic_load_representation(
        dpsimpy.PSSEDynamicLoadRepresentation.ConstantImpedance,
        "3MIB dynamic study: represent RAW loads as constant impedance at solved PF voltage.",
    )

    return reader
