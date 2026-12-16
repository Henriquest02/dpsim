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

    # 4) Map EXST1 exciters from the PSLF DYD records using the active
    #    regulator ceiling VAMAX/VAMIN (p[14]=5.0, p[15]=-5.0; VRMAX/VRMIN are
    #    unconstrained +/-999 in the PSLF DYD record).
    for generator in reader.generators:
        if generator.status != 1:
            continue
        exst1 = reader.find_dynamic_model(generator.bus, generator.id, "EXST1")
        if exst1 is None:
            continue
        p = list(exst1.parameters)
        if len(p) < 16:
            raise ValueError(
                f"EXST1 at {generator.bus}/{generator.id} has fewer than 16 parameters."
            )
        override = dpsimpy.PSSEExciterStaticOverride()
        override.Tr = float(p[0])
        override.Ta = float(p[3])   # TC (lead numerator)
        override.Tb = float(p[4])   # TB (lag denominator)
        override.Ka = float(p[5])
        override.Te = float(p[6])   # TA (regulator lag)
        override.MaxEfd = float(p[14]) if exst1.source == "DYD" else float(p[7])
        override.MinEfd = float(p[15]) if exst1.source == "DYD" else float(p[8])
        override.Kbc = 0.0
        reader.set_exciter_static(
            generator.bus,
            generator.id,
            override,
            "EXST1-to-ExciterStatic from PSLF DYD (uses VAMAX/VAMIN limits; "
            "omits VIMAX/VIMIN and KC/KF/TF feedback paths).",
        )

    # 5) Map all 10 DYR IEEEST stabilizers directly from the source records
    #    (exact linear transfer-function mapping to PSS1A).
    map_options = dpsimpy.PSSESourceControllerMapOptions()
    map_options.use_exciter = False
    map_options.use_pss = True
    reader.map_source_controllers(map_options)

    # 6) Dynamic loads: replaces PSLF WLWSCC load characteristic with native
    #    constant-impedance loads parameterized at the solved PF voltage.
    reader.set_dynamic_load_representation(
        dpsimpy.PSSEDynamicLoadRepresentation.ConstantImpedance,
        "New England dynamic study: represent RAW loads as constant impedance at solved PF voltage.",
    )

    return reader
