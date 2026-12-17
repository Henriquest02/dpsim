"""Case-specific Reader modelling policies for New England (IEEE 39-Bus System).

Every policy below is grounded in the supplied PSS/E RAW/DYR and PSLF DYD files
(`IEEE 39 bus.{RAW,dyr,dyd}`) or documents an explicit benchmark/DPsim API
requirement.
"""


def configure_reader(reader, dpsimpy):
    """Register explicit study-level Reader options for the IEEE 39-Bus benchmark."""
    # 1) Voltage bases: the supplied RAW variant stores BASKV=1.0 kV as a
    #    normalized placeholder on all 39 buses. The IEEE 39-Bus New England
    #    system operates on a 345 kV transmission voltage base.
    for bus in reader.buses:
        reader.set_bus_base_voltage_override(bus.number, 345.0)
    reader.require_valid_voltage_bases(1.0)

    # 2) Transformer impedance reference: higher-voltage winding (ties -> W1).
    #    For T 31-6 (345 kV / 345 kV, WINDV1=0.993 < WINDV2=1.0), Winding 2 is
    #    the higher-effective-voltage side.
    reader.set_transformer_reference_winding_policy(
        dpsimpy.PSSETransformerReferencePolicy.HigherVoltage
    )
    reader.set_transformer_reference_winding(
        31, 6, "1", dpsimpy.PSSETransformerReferenceWinding.Winding2
    )

    # 3) Zero-sequence inductance L0 is absent from PSS/E GENROU records.
    #    Use each machine's own DYR leakage reactance Xl.
    l0_policy = dpsimpy.PSSEL0Policy()
    l0_policy.kind = dpsimpy.PSSEL0PolicyKind.FromXl
    reader.set_default_l0_policy(l0_policy, "ALL")

    # 3b) Use 4th-order VBR4 for the 10 New England GENROU machines (as in the
    #     New England benchmark study): bus 30 in IEEE 39 bus.dyr has
    #     Tq0_t = 0.01 s < Tq0_s = 0.035 s, which destabilizes 6th-order DP.
    for generator in reader.generators:
        if generator.status == 1:
            reader.set_generator_model_override(
                generator.bus,
                generator.id,
                dpsimpy.PSSEGeneratorModelKind.VBR4,
                "New England benchmark: VBR4 avoids inverted q-axis subtransient "
                "time constants (bus 30 Tq0_t=0.01 s < Tq0_s=0.035 s).",
            )

    # 4) Map all 10 EXST1 exciters (PSLF DYD, using active regulator limits
    #    VAMAX/VAMIN = +/-5.0) and all 10 IEEEST stabilizers (DYR) natively.
    map_options = dpsimpy.PSSESourceControllerMapOptions()
    map_options.use_exciter = True
    map_options.use_pss = True
    map_options.allow_approximate_exciters = True
    reader.map_source_controllers(map_options)

    # 5) Dynamic loads: replaces PSLF WLWSCC load characteristic with native
    #    constant-impedance loads parameterized at the solved PF voltage.
    reader.set_dynamic_load_representation(
        dpsimpy.PSSEDynamicLoadRepresentation.ConstantImpedance,
        "New England dynamic study: represent RAW loads as constant impedance at solved PF voltage.",
    )

    return reader
