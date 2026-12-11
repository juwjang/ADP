"""Emit a compiled GoogleTest from the Phase 1 dataclass without importing it."""
import ast
from pathlib import Path
import sys

source, output = map(Path, sys.argv[1:])
params = next(node for node in ast.parse(source.read_text()).body
              if isinstance(node, ast.ClassDef) and node.name == "MPPIParams")
fields = [field for field in params.body if isinstance(field, ast.AnnAssign)]
assert len(fields) == 83, "unexpected Phase 1 reference field count"
expected = [(f.target.id, {"float": "double", "int": "int"}[f.annotation.id],
             ast.literal_eval(f.value)) for f in fields]
ix = next(i for i, field in enumerate(expected) if field[0] == "half_length") + 1
expected[ix:ix] = [("footprint", "int", 0), ("fp_front", "double", 0.435),
                   ("fp_rear", "double", 0.105), ("fp_half_width", "double", 0.1016),
                   ("fp_margin", "double", 0.03)]
expected += [("margin_squeeze", "int", 0), ("squeeze_floor_d", "double", 0.10),
             ("squeeze_slack", "double", 0.04)]
expected += [("gap_close", "double", 0.0), ("wall_corner", "int", 0), ("plan_vref", "int", 0)]
expected += [("grp_sliver_mppi", "double", 0.0)]
expected += [("under_slope", "double", 0.0), ("under_look", "double", 3.0)]
expected += [("grp_extent_mem", "int", 0), ("grp_extent_only", "double", 0.0)]
expected += [("wall_lag_tau", "double", 0.0), ("wall_lag_hit", "int", 0)]
ix = next(i for i, field in enumerate(expected) if field[0] == "model_st_substeps") + 1
expected[ix:ix] = [("st_init_obs", "int", 0), ("st_cmd_brake", "double", 0.0), ("st_cmd_acc", "double", 0.0),
                   ("st_cmd_look", "int", 6), ("st_cmd_steps", "int", 0), ("st_imu", "int", 0),
                   ("st_imu_acc_steps", "int", 0)]
names = [name for name, _, _ in expected]
lines = ['#include <gtest/gtest.h>', '#include <type_traits>',
         '#include "mppi_racer/params.hpp"', 'TEST(Parameters, Phase1Dataclass) {',
         '    mppi_racer::MPPIParams p;',
         # The decomposition also rejects additional C++-only fields.
         '    auto& [' + ', '.join(names) + '] = p;']
for name, cpp_type, value in expected:
    lines.append(f'    static_assert(std::is_same_v<decltype(p.{name}), {cpp_type}>);')
    lines.append(f'    EXPECT_EQ(p.{name}, {value!r}) << "{name}";')
lines.append('}')
output.write_text('\n'.join(lines) + '\n')
