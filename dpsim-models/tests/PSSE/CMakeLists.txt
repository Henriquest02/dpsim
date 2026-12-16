# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# Smoke and regression tests of the native PSS/E Reader. They need the Texas
# A&M benchmark cases (Cases/ folder), passed as -DDPSIM_PSSE_CASES_DIR=<path>.
if(NOT DPSIM_PSSE_CASES_DIR)
	message(FATAL_ERROR "DPSIM_BUILD_PSSE_TESTS=ON requires -DDPSIM_PSSE_CASES_DIR=<path to the extracted Cases folder>")
endif()

set(C "${DPSIM_PSSE_CASES_DIR}")
set(TGR "${C}/Four Generator System/1.Benchmark_4ger_ESST1A_TGR_2015/Benchmark_4ger_33_2015")
set(MOD "${C}/Four Generator System/2.Benchmark_4ger_ESST1A_noTGR_PSSmod_2015/Benchmark_4ger_33_2015")
set(ORI "${C}/Four Generator System/3.Benchmark_4ger_ESST1A_noTGR_PSSori_2015/Benchmark_4ger_33_2015")
set(NE  "${C}/New England IEEE 39-Bus System/New England IEEE 39-Bus System")
set(MIB "${C}/Three Machines Infinite Bus Benchmark System")

add_executable(psse-reader-smoke-tests reader_smoke_tests.cpp)
target_link_libraries(psse-reader-smoke-tests PRIVATE dpsim-models)
# The tests are written with assert(); keep them active in Release builds.
target_compile_options(psse-reader-smoke-tests PRIVATE -UNDEBUG)

# Argument order is fixed by reader_smoke_tests.cpp.
add_test(NAME psse-reader-smoke
	COMMAND psse-reader-smoke-tests
		"${MIB}/PSSE/ThreeMIB_Benchmark_System.RAW"
		"${MIB}/PSSE/ThreeMIB_Benchmark_System.dyr"
		"${MIB}/PSLF/ThreeMIB_Benchmark_System.dyd"
		"${C}/Brazilian Seven Bus System/PSSE/Brazilian_7_bus_Equiv_Model.RAW"
		"${C}/Brazilian Seven Bus System/PSSE/Brazilian_7_bus_Equiv_Model.dyr"
		"${TGR}.RAW" "${TGR}.dyr"
		"${MOD}.RAW" "${MOD}.dyr"
		"${ORI}.RAW" "${ORI}.dyr"
		"${NE}/PSSE/IEEE 39 bus.RAW"
		"${NE}/PSSE/IEEE 39 bus.dyr"
		"${NE}/PSLF/IEEE 39 bus.dyd"
		"${TGR}.dyd" "${MOD}.dyd" "${ORI}.dyd"
)
